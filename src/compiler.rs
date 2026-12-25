//! 拓扑编译器：将编辑态的端口图拍平为运行态执行数据。

use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt;

use slotmap::Key;
use smallvec::{SmallVec, smallvec};

use crate::payload::{PortPayload, PortPayloads};
use crate::spatial::{Frame, SpatialJointDesc};
use crate::topology::VehicleTopology;
use crate::types::{EdgeId, ExecutionClass, ModuleMetadata, NodeId, PortDomain, PortId};

/// 拓扑编译失败的原因。
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CompileError {
    /// 信号域存在有向环，无法拓扑排序。
    SignalCycle {
        ports: SmallVec<[PortId; 8]>,
    },
    /// 空间域存在环，无法展开为运动学树。
    SpatialCycle {
        ports: SmallVec<[PortId; 8]>,
    },
    /// 空间连接未连接到根节点，无法纳入运动学树。
    SpatialDisconnected {
        ports: SmallVec<[PortId; 8]>,
    },
    /// 模块声明的执行模式均不满足连接或能力条件。
    ModeUnresolved {
        node: NodeId,
        module_type: u64,
        mode_ids: SmallVec<[u32; 4]>,
    },
    /// 模块有多个同等特异度与优先级的候选执行模式。
    ModeAmbiguous {
        node: NodeId,
        module_type: u64,
        mode_ids: SmallVec<[u32; 4]>,
    },
    /// 同一非零稳定 ID 被多个模块实例占用。
    DuplicateStableId {
        stable_id: u64,
        first: NodeId,
        second: NodeId,
    },
}

impl fmt::Display for CompileError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SignalCycle {
                ports,
            } => {
                write!(f, "信号域存在有向环，未能排序的端口：{ports:?}")
            }
            Self::SpatialCycle {
                ports,
            } => {
                write!(f, "空间域存在环，无法展开为运动学树：{ports:?}")
            }
            Self::SpatialDisconnected {
                ports,
            } => {
                write!(f, "空间连接未连接到根节点：{ports:?}")
            }
            Self::ModeUnresolved {
                node,
                module_type,
                mode_ids,
            } => {
                write!(
                    f,
                    "模块执行模式无法解析：节点 {node:?} 类型 {module_type} 候选模式 {mode_ids:?}"
                )
            }
            Self::ModeAmbiguous {
                node,
                module_type,
                mode_ids,
            } => {
                write!(
                    f,
                    "模块执行模式存在歧义：节点 {node:?} 类型 {module_type} 候选模式 {mode_ids:?}"
                )
            }
            Self::DuplicateStableId {
                stable_id,
                first,
                second,
            } => {
                write!(f, "稳定 ID {stable_id} 重复：节点 {first:?} 与 {second:?}")
            }
        }
    }
}

impl std::error::Error for CompileError {}

/// 1D 旋转动力岛：通过旋转边或单元内部潜在耦合相互连通的端口组。
///
/// 岛描述静态结构；单元内部的传动比与断开状态（如空挡）在求解时按载荷动态解析，
/// 因此一个岛内可能同时存在多个转速不同的旋转连通组。
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DrivetrainIsland {
    ports: SmallVec<[PortId; 8]>,
    nodes: SmallVec<[NodeId; 8]>,
    links: SmallVec<[(PortId, PortId); 8]>,
}

impl DrivetrainIsland {
    /// 岛内的旋转端口。
    pub fn ports(&self) -> &[PortId] {
        &self.ports
    }

    /// 岛内端口所属的去重节点。
    pub fn nodes(&self) -> &[NodeId] {
        &self.nodes
    }

    /// 岛内由旋转边直接连接（1:1 刚性）的端口对。
    pub fn links(&self) -> &[(PortId, PortId)] {
        &self.links
    }
}

/// 空间运动学树中的一条父子连接。
#[derive(Debug, Clone, PartialEq)]
pub struct SpatialLink {
    parent: NodeId,
    child: NodeId,
    joint: SpatialJointDesc,
    control_port: Option<PortId>,
    /// 静止位形下子节点相对父节点的位姿。
    rest_pose: Frame,
    /// 静止位形下子节点相对运动学树根（底盘）的位姿。
    pose_in_root: Frame,
}

impl SpatialLink {
    /// 父节点。
    pub fn parent(&self) -> NodeId {
        self.parent
    }

    /// 子节点。
    pub fn child(&self) -> NodeId {
        self.child
    }

    /// 子节点在连接上附加的相对运动自由度。
    pub fn joint(&self) -> SpatialJointDesc {
        self.joint
    }

    /// 驱动该关节的信号端口，供宿主适配层读取目标角等控制量。
    pub fn control_port(&self) -> Option<PortId> {
        self.control_port
    }

    /// 静止位形下子节点相对父节点的位姿：`T_parentMount ∘ T_childMount⁻¹`。
    pub fn rest_pose(&self) -> Frame {
        self.rest_pose
    }

    /// 静止位形下子节点相对运动学树根的位姿，由链式复合求得。
    pub fn pose_in_root(&self) -> Frame {
        self.pose_in_root
    }
}

/// 编译计划中的模块实例元数据。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CompiledModule {
    node: NodeId,
    metadata: ModuleMetadata,
    ports: SmallVec<[PortId; 8]>,
    mode_id: u32,
    class_mask: u32,
}

impl CompiledModule {
    /// 运行态节点。
    pub fn node(&self) -> NodeId {
        self.node
    }

    /// 模块元数据。
    pub fn metadata(&self) -> ModuleMetadata {
        self.metadata
    }

    /// 节点端口，按声明顺序。
    pub fn ports(&self) -> &[PortId] {
        &self.ports
    }

    /// 解析出的执行模式 ID；0 表示未声明显式模式。
    pub fn mode_id(&self) -> u32 {
        self.mode_id
    }

    /// 解析出的执行类别位掩码；未声明模式时为 `1 << execution_class`。
    pub fn class_mask(&self) -> u32 {
        self.class_mask
    }
}

/// 拓扑编译产物：运行态使用的扁平化执行数据。
#[derive(Debug, Default)]
pub struct CompiledVehicle {
    signal_plan: Vec<(PortId, PortId)>,
    drivetrain_islands: Vec<DrivetrainIsland>,
    spatial_links: Vec<SpatialLink>,
    modules: Vec<CompiledModule>,
}

impl CompiledVehicle {
    /// 信号域的扁平指令表：按单元拓扑序排列的边拷贝与单元内部转发。
    pub fn signal_plan(&self) -> &[(PortId, PortId)] {
        &self.signal_plan
    }

    /// 1D 旋转域的动力岛列表。
    pub fn drivetrain_islands(&self) -> &[DrivetrainIsland] {
        &self.drivetrain_islands
    }

    /// 空间域的运动学树连接。
    pub fn spatial_links(&self) -> &[SpatialLink] {
        &self.spatial_links
    }

    /// 暴露元数据的模块实例（当前为外部模块）。
    pub fn modules(&self) -> &[CompiledModule] {
        &self.modules
    }

    /// 按指令表同步一轮信号载荷。
    ///
    /// 源端口未持有信号载荷时跳过该指令；槽位由 `PortPayloads::rebuild` 保证存在。
    pub fn sync_signals(&self, payloads: &mut PortPayloads) {
        for &(source, target) in &self.signal_plan {
            if let Some(PortPayload::Signal(value)) = payloads.read(source) {
                payloads.write(target, PortPayload::Signal(value));
            }
        }
    }
}

/// 将拓扑编译为运行态执行数据。
///
/// 信号域按单元级数据流拓扑排序，生成边拷贝与内部转发的扁平指令；旋转域执行连通分量分解，
/// 将动力链打包为可独立求解的岛；空间域从底盘出发生成运动学树，
/// 并沿挂载位姿链推导每个子节点的静止位形。
pub fn compile(topology: &VehicleTopology) -> Result<CompiledVehicle, CompileError> {
    compile_with_capabilities(topology, 0)
}

/// 在给定宿主能力位下将拓扑编译为运行态执行数据。
///
/// 能力位参与外部模块的执行模式解析；`capabilities` 为 0 等价于不声明任何能力。
pub fn compile_with_capabilities(
    topology: &VehicleTopology,
    capabilities: u64,
) -> Result<CompiledVehicle, CompileError> {
    let signal_plan = compile_signal_plan(topology)?;
    let drivetrain_islands = compile_drivetrain_islands(topology);
    let spatial_links = compile_spatial_tree(topology)?;
    let modules = compile_modules(topology, capabilities)?;

    Ok(CompiledVehicle {
        signal_plan,
        drivetrain_islands,
        spatial_links,
        modules,
    })
}

fn compile_modules(
    topology: &VehicleTopology,
    capabilities: u64,
) -> Result<Vec<CompiledModule>, CompileError> {
    let mut seen_stable: HashMap<u64, NodeId> = HashMap::new();
    let mut modules = Vec::new();
    for (node, entry) in topology.nodes().iter() {
        let Some(metadata) = entry.unit.module_metadata() else {
            continue;
        };
        if metadata.stable_id != 0 {
            if let Some(&first) = seen_stable.get(&metadata.stable_id) {
                return Err(CompileError::DuplicateStableId {
                    stable_id: metadata.stable_id,
                    first,
                    second: node,
                });
            }
            seen_stable.insert(metadata.stable_id, node);
        }

        let modes = entry.unit.module_modes();
        let (metadata, mode_id, class_mask) = if modes.is_empty() {
            let class_mask = 1u32 << metadata.execution_class.as_u32();
            (metadata, 0, class_mask)
        } else {
            resolve_mode(topology, node, &entry.ports, metadata, &modes, capabilities)?
        };
        modules.push(CompiledModule {
            node,
            metadata,
            ports: entry.ports.clone(),
            mode_id,
            class_mask,
        });
    }
    // 稳定 ID 优先；未分配稳定 ID 时用运行态节点做次序，避免编辑顺序改变计划。
    modules.sort_by_key(|module| (module.metadata.stable_id, module.node.data().as_ffi()));
    Ok(modules)
}

/// 按连接端口与宿主能力解析执行模式，特异度优先于优先级，平局视为歧义。
fn resolve_mode(
    topology: &VehicleTopology,
    node: NodeId,
    ports: &[PortId],
    mut metadata: ModuleMetadata,
    modes: &[crate::modules::ExecutionModeDesc],
    capabilities: u64,
) -> Result<(ModuleMetadata, u32, u32), CompileError> {
    let connected: SmallVec<[usize; 8]> = ports
        .iter()
        .enumerate()
        .filter(|&(_, &port)| {
            topology.ports().get(port).is_some_and(|entry| !entry.connected_edges.is_empty())
        })
        .map(|(index, _)| index)
        .collect();

    let candidates: SmallVec<[&crate::modules::ExecutionModeDesc; 4]> = modes
        .iter()
        .filter(|mode| {
            mode.required_capabilities & !capabilities == 0
                && mode.required_ports.iter().all(|port| connected.contains(port))
                && mode.forbidden_ports.iter().all(|port| !connected.contains(port))
        })
        .collect();
    let Some(max_specificity) = candidates.iter().map(|mode| mode.required_ports.len()).max()
    else {
        return Err(CompileError::ModeUnresolved {
            node,
            module_type: metadata.module_type,
            mode_ids: modes.iter().map(|mode| mode.mode_id).collect(),
        });
    };
    let top_specificity: SmallVec<[&crate::modules::ExecutionModeDesc; 4]> = candidates
        .into_iter()
        .filter(|mode| mode.required_ports.len() == max_specificity)
        .collect();
    let max_priority =
        top_specificity.iter().map(|mode| mode.priority).max().expect("候选集合非空");
    let tied: SmallVec<[&crate::modules::ExecutionModeDesc; 4]> =
        top_specificity.into_iter().filter(|mode| mode.priority == max_priority).collect();
    if tied.len() > 1 {
        return Err(CompileError::ModeAmbiguous {
            node,
            module_type: metadata.module_type,
            mode_ids: tied.iter().map(|mode| mode.mode_id).collect(),
        });
    }

    let mode = tied[0];
    let Some(execution_class) = ExecutionClass::from_u32(mode.class_mask.trailing_zeros()) else {
        return Err(CompileError::ModeUnresolved {
            node,
            module_type: metadata.module_type,
            mode_ids: smallvec![mode.mode_id],
        });
    };
    metadata.execution_class = execution_class;
    Ok((metadata, mode.mode_id, mode.class_mask))
}

fn compile_signal_plan(topology: &VehicleTopology) -> Result<Vec<(PortId, PortId)>, CompileError> {
    let mut outgoing: HashMap<NodeId, SmallVec<[(PortId, PortId); 8]>> = HashMap::new();
    let mut indegree: HashMap<NodeId, usize> = HashMap::new();
    for edge in topology.edges().values() {
        if edge.domain != PortDomain::SignalScalar {
            continue;
        }
        let Some(source) = topology.ports().get(edge.source_port) else {
            continue;
        };
        let Some(target) = topology.ports().get(edge.target_port) else {
            continue;
        };
        outgoing.entry(source.owner).or_default().push((edge.source_port, edge.target_port));
        *indegree.entry(target.owner).or_insert(0) += 1;
    }

    let mut routes: HashMap<NodeId, SmallVec<[(PortId, PortId); 4]>> = HashMap::new();
    let mut signal_units: SmallVec<[NodeId; 16]> = SmallVec::new();
    for (node_id, node) in topology.nodes().iter() {
        if !node.ports.iter().any(|&port| is_signal(topology, port)) {
            continue;
        }
        signal_units.push(node_id);

        let mut mapped: SmallVec<[(PortId, PortId); 4]> = SmallVec::new();
        for &(input, output) in node.unit.signal_routes().iter() {
            let Some(&source) = node.ports.get(input) else {
                continue;
            };
            let Some(&target) = node.ports.get(output) else {
                continue;
            };
            if is_signal(topology, source) && is_signal(topology, target) {
                mapped.push((source, target));
            }
        }
        if !mapped.is_empty() {
            routes.insert(node_id, mapped);
        }
    }

    let mut queue = VecDeque::new();
    for &node_id in &signal_units {
        if !indegree.contains_key(&node_id) {
            queue.push_back(node_id);
        }
    }

    let mut plan = Vec::with_capacity(topology.edges().len());
    let mut processed: HashSet<NodeId> = HashSet::new();
    while let Some(unit) = queue.pop_front() {
        processed.insert(unit);

        if let Some(unit_routes) = routes.get(&unit) {
            plan.extend(unit_routes.iter().copied());
        }

        let Some(edges) = outgoing.get(&unit) else {
            continue;
        };
        for &(source_port, target_port) in edges {
            plan.push((source_port, target_port));
            let Some(target) = topology.ports().get(target_port) else {
                continue;
            };
            let remaining =
                indegree.get_mut(&target.owner).expect("信号边的目标单元必然已登记入度");
            *remaining -= 1;
            if *remaining == 0 {
                queue.push_back(target.owner);
            }
        }
    }

    if processed.len() != signal_units.len() {
        let mut ports = SmallVec::new();
        for &node_id in &signal_units {
            if processed.contains(&node_id) {
                continue;
            }
            if let Some(node) = topology.nodes().get(node_id) {
                for &port in &node.ports {
                    if is_signal(topology, port) {
                        ports.push(port);
                    }
                }
            }
        }
        return Err(CompileError::SignalCycle {
            ports,
        });
    }

    Ok(plan)
}

fn is_signal(topology: &VehicleTopology, port: PortId) -> bool {
    topology.ports().get(port).is_some_and(|entry| entry.desc.domain == PortDomain::SignalScalar)
}

fn compile_drivetrain_islands(topology: &VehicleTopology) -> Vec<DrivetrainIsland> {
    let mut adjacency: HashMap<PortId, SmallVec<[PortId; 4]>> = HashMap::new();
    for edge in topology.edges().values() {
        if edge.domain != PortDomain::Rotational1D {
            continue;
        }
        adjacency.entry(edge.source_port).or_default().push(edge.target_port);
        adjacency.entry(edge.target_port).or_default().push(edge.source_port);
    }

    // 单元内部旋转端口默认刚性耦合（传动比 1），使动力可穿越多端口单元。
    for node in topology.nodes().values() {
        let rotational_ports: SmallVec<[PortId; 4]> = node
            .ports
            .iter()
            .copied()
            .filter(|&port| {
                topology
                    .ports()
                    .get(port)
                    .is_some_and(|entry| entry.desc.domain == PortDomain::Rotational1D)
            })
            .collect();
        let Some((&first, rest)) = rotational_ports.split_first() else {
            continue;
        };
        for &port in rest {
            adjacency.entry(first).or_default().push(port);
            adjacency.entry(port).or_default().push(first);
        }
    }

    let mut visited: HashSet<PortId> = HashSet::new();
    let mut islands = Vec::new();
    for (port_id, port) in topology.ports().iter() {
        if port.desc.domain != PortDomain::Rotational1D || !visited.insert(port_id) {
            continue;
        }

        let mut island = DrivetrainIsland::default();
        let mut stack = vec![port_id];
        while let Some(current) = stack.pop() {
            island.ports.push(current);
            if let Some(owner_port) = topology.ports().get(current)
                && !island.nodes.contains(&owner_port.owner)
            {
                island.nodes.push(owner_port.owner);
            }
            if let Some(neighbors) = adjacency.get(&current) {
                for &neighbor in neighbors {
                    if visited.insert(neighbor) {
                        stack.push(neighbor);
                    }
                }
            }
        }
        islands.push(island);
    }

    let mut island_of: HashMap<PortId, usize> = HashMap::new();
    for (index, island) in islands.iter().enumerate() {
        for &port in island.ports() {
            island_of.insert(port, index);
        }
    }
    for edge in topology.edges().values() {
        if edge.domain != PortDomain::Rotational1D {
            continue;
        }
        if let Some(&index) = island_of.get(&edge.source_port) {
            islands[index].links.push((edge.source_port, edge.target_port));
        }
    }

    islands
}

fn compile_spatial_tree(topology: &VehicleTopology) -> Result<Vec<SpatialLink>, CompileError> {
    let Some(root) = topology
        .nodes()
        .iter()
        .find(|(_, node)| node.unit.is_spatial_root())
        .map(|(node_id, _)| node_id)
    else {
        if let Some(edge) =
            topology.edges().values().find(|edge| edge.domain == PortDomain::Spatial6DoF)
        {
            return Err(CompileError::SpatialDisconnected {
                ports: smallvec![edge.source_port, edge.target_port],
            });
        }
        return Ok(Vec::new());
    };

    let mut owners: HashMap<PortId, NodeId> = HashMap::new();
    for (port_id, port) in topology.ports().iter() {
        if port.desc.domain == PortDomain::Spatial6DoF {
            owners.insert(port_id, port.owner);
        }
    }

    let mut adjacency: HashMap<PortId, SmallVec<[(PortId, EdgeId); 4]>> = HashMap::new();
    for edge in topology.edges().values() {
        if edge.domain != PortDomain::Spatial6DoF {
            continue;
        }
        adjacency.entry(edge.source_port).or_default().push((edge.target_port, edge.id));
        adjacency.entry(edge.target_port).or_default().push((edge.source_port, edge.id));
    }

    let mut visited_nodes: HashSet<NodeId> = HashSet::new();
    let mut visited_edges: HashSet<EdgeId> = HashSet::new();
    // 队列携带节点相对树根的静止位姿，根节点为单位变换。
    let mut queue: VecDeque<(NodeId, Frame)> = VecDeque::new();
    let mut links = Vec::new();
    visited_nodes.insert(root);
    queue.push_back((root, Frame::IDENTITY));

    while let Some((parent, parent_pose)) = queue.pop_front() {
        let Some(node) = topology.nodes().get(parent) else {
            continue;
        };
        for (parent_index, &port) in node.ports.iter().enumerate() {
            let Some(neighbors) = adjacency.get(&port) else {
                continue;
            };
            for &(neighbor, edge_id) in neighbors {
                // 无向边只沿树展开一次；再次遇到已遍历边是回边，不是新连接。
                if !visited_edges.insert(edge_id) {
                    continue;
                }
                let Some(&child) = owners.get(&neighbor) else {
                    continue;
                };
                if !visited_nodes.insert(child) {
                    return Err(CompileError::SpatialCycle {
                        ports: smallvec![port, neighbor],
                    });
                }
                let Some(child_node) = topology.nodes().get(child) else {
                    continue;
                };
                let Some(child_index) = child_node.ports.iter().position(|&p| p == neighbor) else {
                    continue;
                };

                // 静止位形下两端挂载位姿重合：T_childInParent = T_parentMount ∘ T_childMount⁻¹。
                let parent_mount = node.unit.port_mount(parent_index).unwrap_or(Frame::IDENTITY);
                let child_mount =
                    child_node.unit.port_mount(child_index).unwrap_or(Frame::IDENTITY);
                let rest_pose = parent_mount.then(&child_mount.inverse());
                let pose_in_root = parent_pose.then(&rest_pose);

                let control_port = child_node
                    .unit
                    .spatial_control_port()
                    .and_then(|index| child_node.ports.get(index).copied());
                links.push(SpatialLink {
                    parent,
                    child,
                    joint: child_node.unit.spatial_joint(),
                    control_port,
                    rest_pose,
                    pose_in_root,
                });
                queue.push_back((child, pose_in_root));
            }
        }
    }

    for edge in topology.edges().values() {
        if edge.domain == PortDomain::Spatial6DoF && !visited_edges.contains(&edge.id) {
            return Err(CompileError::SpatialDisconnected {
                ports: smallvec![edge.source_port, edge.target_port],
            });
        }
    }

    Ok(links)
}

#[cfg(test)]
mod tests {
    use super::compile;
    use crate::spatial::Frame;
    use crate::topology::VehicleTopology;
    use crate::types::{PortDescriptor, PortDirection, PortDomain};
    use crate::units::VehicleUnit;
    use crate::units::spatial::{Chassis, Suspension};
    use smallvec::{SmallVec, smallvec};

    struct Shaft;

    impl VehicleUnit for Shaft {
        fn port_descriptors(&self) -> SmallVec<[PortDescriptor; 8]> {
            smallvec![
                PortDescriptor {
                    name: "a".into(),
                    domain: PortDomain::Rotational1D,
                    direction: PortDirection::Bidirectional,
                    max_connections: 1,
                },
                PortDescriptor {
                    name: "b".into(),
                    domain: PortDomain::Rotational1D,
                    direction: PortDirection::Bidirectional,
                    max_connections: 1,
                },
            ]
        }
    }

    #[test]
    fn spatial_cycle_is_rejected() {
        let mut topology = VehicleTopology::new();
        let chassis = topology.add_node(Chassis::new(vec![Frame::IDENTITY, Frame::IDENTITY]));
        let suspension = topology.add_node(Suspension::new(30.0, 3.0, 0.2, 0.1, 0.3));
        let chassis_ports = topology.nodes()[chassis].ports.clone();
        let suspension_ports = topology.nodes()[suspension].ports.clone();

        topology.connect(chassis_ports[0], suspension_ports[Suspension::TOP_PORT]).unwrap();
        topology.connect(chassis_ports[1], suspension_ports[Suspension::BOTTOM_PORT]).unwrap();

        assert!(matches!(compile(&topology), Err(super::CompileError::SpatialCycle { .. })));
    }

    #[test]
    fn disconnected_spatial_component_is_rejected() {
        let mut topology = VehicleTopology::new();
        topology.add_node(Chassis::new(vec![Frame::IDENTITY]));
        let orphan_chassis = topology.add_node(Chassis::new(vec![Frame::IDENTITY]));
        let orphan = topology.add_node(Suspension::new(30.0, 3.0, 0.2, 0.1, 0.3));
        let orphan_ports = topology.nodes()[orphan_chassis].ports.clone();
        let suspension_ports = topology.nodes()[orphan].ports.clone();

        topology.connect(orphan_ports[0], suspension_ports[Suspension::TOP_PORT]).unwrap();

        assert!(matches!(compile(&topology), Err(super::CompileError::SpatialDisconnected { .. })));
    }

    #[test]
    fn internal_coupling_and_edges_form_islands() {
        let mut topology = VehicleTopology::new();
        let first = topology.add_node(Shaft);
        let second = topology.add_node(Shaft);
        topology.add_node(Shaft);
        let first_ports = topology.nodes()[first].ports.clone();
        let second_ports = topology.nodes()[second].ports.clone();

        topology.connect(first_ports[0], second_ports[0]).unwrap();

        let compiled = compile(&topology).unwrap();
        let islands = compiled.drivetrain_islands();

        assert_eq!(islands.len(), 2);
        let coupled = islands.iter().find(|island| island.ports().len() == 4).unwrap();
        assert!(coupled.nodes().contains(&first));
        assert!(coupled.nodes().contains(&second));
        assert!(coupled.ports().contains(&first_ports[0]));
        assert!(coupled.ports().contains(&second_ports[0]));

        let total_ports: usize = islands.iter().map(|island| island.ports().len()).sum();
        assert_eq!(total_ports, 6);
    }
}
