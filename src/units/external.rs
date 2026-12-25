//! 宿主定义的外部模块：只由调用方声明端口，不含内置行为。
//!
//! 外部模块用于打开类型闭合：宿主可以把自己的模块放入多域图，参与拓扑校验、
//! 信号同步、动力岛与空间树，而无需为每种模块新增 C ABI 构造器。
//! 行为由宿主执行器承担；库只保证端口与拓扑契约。

use smallvec::SmallVec;

use crate::modules::ExecutionModeDesc;
use crate::types::{ExecutionClass, ModuleMetadata, PortDescriptor};
use crate::units::VehicleUnit;

/// 调用方声明端口的外部模块。
#[derive(Debug, Clone)]
pub struct ExternalModule {
    module_type: u64,
    stable_id: u64,
    execution_class: ExecutionClass,
    ports: Vec<PortDescriptor>,
    modes: Vec<ExecutionModeDesc>,
}

impl ExternalModule {
    /// 创建外部模块；端口描述按声明顺序孵化。
    ///
    /// 默认执行类别为 `Effector`，稳定 ID 为 0；注册表路径应使用
    /// [`ExternalModule::with_metadata`]。
    pub fn new(module_type: u64, ports: Vec<PortDescriptor>) -> Self {
        Self::with_metadata(module_type, 0, ExecutionClass::Effector, ports)
    }

    /// 创建带稳定 ID 与执行类别的外部模块。
    pub fn with_metadata(
        module_type: u64,
        stable_id: u64,
        execution_class: ExecutionClass,
        ports: Vec<PortDescriptor>,
    ) -> Self {
        Self::with_metadata_and_modes(module_type, stable_id, execution_class, ports, Vec::new())
    }

    /// 创建带稳定 ID、执行类别与可选执行模式的外部模块。
    pub fn with_metadata_and_modes(
        module_type: u64,
        stable_id: u64,
        execution_class: ExecutionClass,
        ports: Vec<PortDescriptor>,
        modes: Vec<ExecutionModeDesc>,
    ) -> Self {
        Self {
            module_type,
            stable_id,
            execution_class,
            ports,
            modes,
        }
    }

    /// 宿主自定义的类型标识，仅用于诊断与后续注册表扩展。
    pub const fn module_type(&self) -> u64 {
        self.module_type
    }

    /// 稳定 ID；0 表示未分配。
    pub const fn stable_id(&self) -> u64 {
        self.stable_id
    }

    /// 执行类别。
    pub const fn execution_class(&self) -> ExecutionClass {
        self.execution_class
    }

    /// 显式声明的执行模式；空表示沿用元数据执行类别。
    pub fn modes(&self) -> &[ExecutionModeDesc] {
        &self.modes
    }
}

impl VehicleUnit for ExternalModule {
    fn port_descriptors(&self) -> SmallVec<[PortDescriptor; 8]> {
        self.ports.iter().cloned().collect()
    }

    fn module_metadata(&self) -> Option<ModuleMetadata> {
        Some(ModuleMetadata {
            module_type: self.module_type,
            stable_id: self.stable_id,
            execution_class: self.execution_class,
        })
    }

    fn module_modes(&self) -> SmallVec<[ExecutionModeDesc; 4]> {
        self.modes.iter().cloned().collect()
    }
}

#[cfg(test)]
mod tests {
    use super::ExternalModule;
    use crate::compiler::compile;
    use crate::topology::VehicleTopology;
    use crate::types::{PortDescriptor, PortDirection, PortDomain};
    use crate::units::VehicleUnit;

    #[test]
    fn external_module_exposes_declared_ports() {
        let module = ExternalModule::new(
            7,
            vec![
                PortDescriptor {
                    name: "in".into(),
                    domain: PortDomain::SignalScalar,
                    direction: PortDirection::Input,
                    max_connections: 1,
                },
                PortDescriptor {
                    name: "out".into(),
                    domain: PortDomain::SignalScalar,
                    direction: PortDirection::Output,
                    max_connections: 1,
                },
            ],
        );

        let descriptors = module.port_descriptors();
        assert_eq!(module.module_type(), 7);
        assert_eq!(descriptors.len(), 2);
        assert_eq!(descriptors[0].domain, PortDomain::SignalScalar);
        assert_eq!(descriptors[1].direction, PortDirection::Output);
    }

    #[test]
    fn external_module_participates_in_topology() {
        let mut topology = VehicleTopology::new();
        let left = topology.add_node(ExternalModule::new(
            1,
            vec![PortDescriptor {
                name: "a".into(),
                domain: PortDomain::SignalScalar,
                direction: PortDirection::Bidirectional,
                max_connections: 1,
            }],
        ));
        let right = topology.add_node(ExternalModule::new(
            2,
            vec![PortDescriptor {
                name: "b".into(),
                domain: PortDomain::SignalScalar,
                direction: PortDirection::Bidirectional,
                max_connections: 1,
            }],
        ));

        let left_port = topology.nodes()[left].ports[0];
        let right_port = topology.nodes()[right].ports[0];
        topology.connect(left_port, right_port).unwrap();

        let compiled = compile(&topology).unwrap();
        assert_eq!(compiled.signal_plan().len(), 1);
    }
}
