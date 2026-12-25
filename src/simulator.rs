//! 主仿真循环：脏拓扑重编译、信号同步与 1D 动力流求解。

use std::sync::Arc;

use crate::compiler::{CompileError, CompiledVehicle, compile_with_capabilities};
use crate::payload::PortPayloads;
use crate::solver_1d;
use crate::topology::VehicleTopology;

/// 载具仿真器：持有编辑态拓扑、编译产物与运行态载荷。
///
/// 空间域与轮胎接触由宿主物理后端负责：适配层读取
/// [`CompiledVehicle::spatial_links`] 与信号载荷，构建或更新原生约束；
/// 悬挂法向力由 [`crate::units::spatial::Suspension::normal_force`] 按宿主回传的
/// 压缩量计算。
pub struct Simulator {
    topology: VehicleTopology,
    compiled: CompiledVehicle,
    payloads: PortPayloads,
    capabilities: u64,
}

pub(crate) enum InheritError {
    Unrelated,
    DirtyPlan,
    IncompatibleSlot,
}

impl Simulator {
    /// 编译初始拓扑并对齐载荷槽位；宿主能力位默认为 0。
    pub fn new(topology: VehicleTopology) -> Result<Self, CompileError> {
        Self::with_capabilities(topology, 0)
    }

    fn with_capabilities(
        mut topology: VehicleTopology,
        capabilities: u64,
    ) -> Result<Self, CompileError> {
        let compiled = compile_with_capabilities(&topology, capabilities)?;
        let mut payloads = PortPayloads::new();
        payloads.rebuild(&topology);
        topology.clear_dirty();

        Ok(Self {
            topology,
            compiled,
            payloads,
            capabilities,
        })
    }

    pub(crate) fn fork_topology(&self) -> Result<Self, CompileError> {
        Self::with_capabilities(self.topology.clone(), self.capabilities)
    }

    pub(crate) fn inherit_payloads(&mut self, source: &Self) -> Result<(), InheritError> {
        if !self.topology.same_lineage(&source.topology) {
            return Err(InheritError::Unrelated);
        }
        if self.topology.is_dirty() || source.topology.is_dirty() {
            return Err(InheritError::DirtyPlan);
        }

        // 端口表在节点插入后固定。兄弟分支可独立分配相同的键，只有行为实例也相同才继承。
        let shared_ports = || {
            self.topology
                .nodes()
                .iter()
                .filter_map(|(key, node)| {
                    let other = source.topology.nodes().get(key)?;
                    Arc::ptr_eq(&node.unit, &other.unit).then_some(&node.ports)
                })
                .flatten()
                .copied()
        };
        // 先完整校验，再原位拷贝；物理线程无需分配或回滚暂存表。
        for port in shared_ports() {
            let domain = Some(self.topology.ports()[port].desc.domain);
            if self.payloads.read(port).map(|p| p.domain()) != domain
                || source.payloads.read(port).map(|p| p.domain()) != domain
            {
                return Err(InheritError::IncompatibleSlot);
            }
        }
        for port in shared_ports() {
            *self.payloads.get_mut(port).expect("validated target slot") =
                source.payloads.read(port).expect("validated source slot");
        }
        Ok(())
    }

    /// 编辑态拓扑的只读访问。
    pub fn topology(&self) -> &VehicleTopology {
        &self.topology
    }

    /// 编辑态拓扑的可变访问；结构变更会在下一次信号同步或步进时触发重编译。
    pub fn topology_mut(&mut self) -> &mut VehicleTopology {
        &mut self.topology
    }

    /// 当前编译产物。
    pub fn compiled(&self) -> &CompiledVehicle {
        &self.compiled
    }

    /// 运行态载荷的只读访问。
    pub fn payloads(&self) -> &PortPayloads {
        &self.payloads
    }

    /// 运行态载荷的可变访问，用于写入驾驶输入等外部信号。
    pub fn payloads_mut(&mut self) -> &mut PortPayloads {
        &mut self.payloads
    }

    /// 查询旋转端口折算到该端口的等效转动惯量（kg·m²）。
    ///
    /// 用于宿主显式轮胎力耦合：轮胎冲量模型应使用该值，使锁止轴与低挡位工况
    /// 下的车轮端惯量与传动链一致。
    pub fn port_effective_inertia(&self, port: crate::types::PortId) -> Option<f32> {
        solver_1d::port_effective_inertia(&self.topology, &self.compiled, &self.payloads, port)
    }

    /// 宿主能力位；参与外部模块执行模式解析。
    pub fn capabilities(&self) -> u64 {
        self.capabilities
    }

    /// 设置宿主能力位；需调用 [`Simulator::recompile`] 或等待脏拓扑重建以生效。
    pub fn set_capabilities(&mut self, capabilities: u64) {
        self.capabilities = capabilities;
    }

    /// 按当前拓扑与宿主能力立即重编译，并对齐载荷槽位。
    pub fn recompile(&mut self) -> Result<(), CompileError> {
        self.compiled = compile_with_capabilities(&self.topology, self.capabilities)?;
        self.payloads.rebuild(&self.topology);
        self.topology.clear_dirty();
        Ok(())
    }

    /// 拓扑变更时先重编译并对齐载荷槽位，再同步控制信号；不推进 1D 动力流。
    pub fn sync_signals(&mut self) -> Result<(), CompileError> {
        if self.topology.is_dirty() {
            self.recompile()?;
        }

        self.compiled.sync_signals(&mut self.payloads);
        Ok(())
    }

    /// 同步控制信号并推进一个物理帧。
    /// 空间刚体积分与轮胎接触由宿主适配层在调用本方法前后完成。
    pub fn step(&mut self, dt: f32) -> Result<(), CompileError> {
        self.sync_signals()?;
        solver_1d::step(&self.topology, &self.compiled, &mut self.payloads, dt);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::Simulator;
    use crate::payload::PortPayload;
    use crate::topology::VehicleTopology;
    use crate::units::rotational::{Engine, Wheel};
    use crate::units::signal::CockpitInput;
    use crate::units::transmission::Gearbox;

    fn angular_velocity(
        payloads: &crate::payload::PortPayloads,
        port: crate::types::PortId,
    ) -> f32 {
        match payloads.read(port) {
            Some(PortPayload::Rotational {
                angular_velocity,
                ..
            }) => angular_velocity,
            _ => panic!("端口应持有旋转载荷"),
        }
    }

    #[test]
    fn sync_signals_preserves_pending_torque_and_angular_velocity() {
        let mut topology = VehicleTopology::new();
        let wheel = topology.add_node(Wheel::new(1.0, 0.0, 0.3));
        let shaft = topology.nodes()[wheel].ports[Wheel::SHAFT_PORT];
        let mut simulator = Simulator::new(topology).unwrap();
        let pending = PortPayload::Rotational {
            torque: 8.0,
            angular_velocity: 3.0,
        };
        assert!(simulator.payloads_mut().write(shaft, pending));

        let topology = simulator.topology_mut();
        let engine = topology.add_node(Engine::new(100.0, 100.0, 1.0));
        let engine_shaft = topology.nodes()[engine].ports[Engine::SHAFT_PORT];
        topology.connect(engine_shaft, shaft).unwrap();

        simulator.sync_signals().unwrap();
        assert_eq!(simulator.payloads().read(shaft), Some(pending));
        assert_eq!(angular_velocity(simulator.payloads(), engine_shaft), 0.0);
    }

    #[test]
    fn effective_inertia_reflects_gear_ratio() {
        let mut topology = VehicleTopology::new();
        let engine = topology.add_node(Engine::new(100.0, 100.0, 1.0));
        let gearbox = topology.add_node(Gearbox::new([0.5], 0.2));
        let wheel = topology.add_node(Wheel::new(2.0, 0.0, 0.3));

        let engine_ports = topology.nodes()[engine].ports.clone();
        let gearbox_ports = topology.nodes()[gearbox].ports.clone();
        let wheel_ports = topology.nodes()[wheel].ports.clone();

        topology
            .connect(engine_ports[Engine::SHAFT_PORT], gearbox_ports[Gearbox::INPUT_PORT])
            .unwrap();
        topology
            .connect(gearbox_ports[Gearbox::OUTPUT_PORT], wheel_ports[Wheel::SHAFT_PORT])
            .unwrap();

        let mut simulator = Simulator::new(topology).unwrap();
        simulator.payloads_mut().write(gearbox_ports[Gearbox::GEAR_PORT], PortPayload::Signal(1.0));

        // 参考轴在发动机输入端：J_eq = 1.0 + 0.2 + 2.0·0.5² = 1.7；折算到车轮端除以 0.5²。
        let inertia = simulator.port_effective_inertia(wheel_ports[Wheel::SHAFT_PORT]).unwrap();
        assert!((inertia - 6.8).abs() < 1e-4);
    }

    #[test]
    fn hot_swap_rewires_drivetrain_without_code_changes() {
        let mut topology = VehicleTopology::new();
        let cockpit = topology.add_node(CockpitInput);
        let engine = topology.add_node(Engine::new(100.0, 100.0, 1.0));
        let gearbox = topology.add_node(Gearbox::new([0.5], 1.0));
        let wheel = topology.add_node(Wheel::new(1.0, 0.0, 0.3));

        let cockpit_ports = topology.nodes()[cockpit].ports.clone();
        let engine_ports = topology.nodes()[engine].ports.clone();
        let gearbox_ports = topology.nodes()[gearbox].ports.clone();
        let wheel_ports = topology.nodes()[wheel].ports.clone();

        topology
            .connect(
                cockpit_ports[CockpitInput::THROTTLE_PORT],
                engine_ports[Engine::THROTTLE_PORT],
            )
            .unwrap();
        topology
            .connect(engine_ports[Engine::SHAFT_PORT], gearbox_ports[Gearbox::INPUT_PORT])
            .unwrap();
        topology
            .connect(gearbox_ports[Gearbox::OUTPUT_PORT], wheel_ports[Wheel::SHAFT_PORT])
            .unwrap();

        let mut simulator = Simulator::new(topology).unwrap();
        simulator
            .payloads_mut()
            .write(cockpit_ports[CockpitInput::THROTTLE_PORT], PortPayload::Signal(1.0));
        simulator.payloads_mut().write(gearbox_ports[Gearbox::GEAR_PORT], PortPayload::Signal(1.0));
        simulator.step(0.01).unwrap();

        let engine_omega = angular_velocity(simulator.payloads(), engine_ports[Engine::SHAFT_PORT]);
        let wheel_omega = angular_velocity(simulator.payloads(), wheel_ports[Wheel::SHAFT_PORT]);
        assert!((wheel_omega - 0.5 * engine_omega).abs() < 1e-4);

        let topology = simulator.topology_mut();
        topology.remove_node(gearbox);
        topology.connect(engine_ports[Engine::SHAFT_PORT], wheel_ports[Wheel::SHAFT_PORT]).unwrap();

        simulator.step(0.01).unwrap();

        let engine_omega = angular_velocity(simulator.payloads(), engine_ports[Engine::SHAFT_PORT]);
        let wheel_omega = angular_velocity(simulator.payloads(), wheel_ports[Wheel::SHAFT_PORT]);
        assert!(engine_omega > 0.0);
        assert!((engine_omega - wheel_omega).abs() < 1e-6);
    }
}
