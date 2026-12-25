//! 仿真运行态状态快照的版本化序列化。
//!
//! 快照按拓扑节点与端口顺序排布端口载荷，导入前完整校验并暂存，
//! 失败时不修改仿真器状态。

use std::fmt;

use crate::payload::PortPayload;
use crate::simulator::Simulator;
use crate::types::{PortDomain, PortId};

const MAGIC: &[u8; 8] = b"LMINSTAT";
const VERSION: u32 = 1;

/// 状态快照编解码失败的原因。
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StateError {
    /// 文件头魔数不匹配。
    InvalidMagic,
    /// 快照版本不受支持。
    UnsupportedVersion(u32),
    /// 数据长度不足以读取声明内容。
    Truncated,
    /// 数据末尾存在未消费字节。
    TrailingBytes,
    /// 节点或端口结构与当前拓扑不一致。
    TopologyMismatch,
    /// 端口物理域与拓扑声明不一致。
    DomainMismatch,
    /// 载荷包含 NaN 或无穷大。
    NonFinite,
}

impl fmt::Display for StateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMagic => f.write_str("状态快照魔数无效"),
            Self::UnsupportedVersion(version) => {
                write!(f, "不支持的状态快照版本：{version}")
            }
            Self::Truncated => f.write_str("状态快照数据被截断"),
            Self::TrailingBytes => f.write_str("状态快照末尾存在多余字节"),
            Self::TopologyMismatch => f.write_str("状态快照与当前拓扑不匹配"),
            Self::DomainMismatch => f.write_str("状态快照端口物理域不匹配"),
            Self::NonFinite => f.write_str("状态快照包含非有限浮点值"),
        }
    }
}

impl std::error::Error for StateError {}

/// 将仿真器当前端口载荷导出为版本化字节流。
pub fn export_state(simulator: &Simulator) -> Result<Vec<u8>, StateError> {
    let topology = simulator.topology();
    let payloads = simulator.payloads();
    let node_count =
        u32::try_from(topology.nodes().len()).map_err(|_| StateError::TopologyMismatch)?;

    let mut bytes = Vec::new();
    bytes.extend_from_slice(MAGIC);
    bytes.extend_from_slice(&VERSION.to_le_bytes());
    bytes.extend_from_slice(&node_count.to_le_bytes());

    for (_, node) in topology.nodes().iter() {
        let port_count =
            u32::try_from(node.ports.len()).map_err(|_| StateError::TopologyMismatch)?;
        bytes.extend_from_slice(&port_count.to_le_bytes());
        for &port in &node.ports {
            let payload = payloads.read(port).ok_or(StateError::TopologyMismatch)?;
            write_payload(&mut bytes, payload)?;
        }
    }
    Ok(bytes)
}

/// 将字节流中的端口载荷导入仿真器。
///
/// 先完整解码并校验，再一次性写入载荷；任何校验失败都不会留下部分修改。
pub fn import_state(simulator: &mut Simulator, bytes: &[u8]) -> Result<(), StateError> {
    let mut reader = Reader::new(bytes);
    if reader.take(MAGIC.len())? != MAGIC {
        return Err(StateError::InvalidMagic);
    }
    let version = reader.u32()?;
    if version != VERSION {
        return Err(StateError::UnsupportedVersion(version));
    }
    let node_count = reader.u32()? as usize;

    let topology = simulator.topology();
    if node_count != topology.nodes().len() {
        return Err(StateError::TopologyMismatch);
    }

    let mut decoded: Vec<(PortId, PortPayload)> = Vec::new();
    for (_, node) in topology.nodes().iter() {
        if reader.u32()? as usize != node.ports.len() {
            return Err(StateError::TopologyMismatch);
        }
        for &port in &node.ports {
            let expected = topology
                .ports()
                .get(port)
                .map(|entry| entry.desc.domain)
                .ok_or(StateError::TopologyMismatch)?;
            let tag = reader.u8()?;
            let domain = domain_from_tag(tag).ok_or(StateError::DomainMismatch)?;
            if domain != expected {
                return Err(StateError::DomainMismatch);
            }
            decoded.push((port, read_payload(&mut reader, domain)?));
        }
    }
    if reader.remaining() != 0 {
        return Err(StateError::TrailingBytes);
    }

    let payloads = simulator.payloads_mut();
    if decoded.iter().any(|(port, _)| payloads.read(*port).is_none()) {
        return Err(StateError::TopologyMismatch);
    }
    for (port, payload) in decoded {
        if let Some(slot) = payloads.get_mut(port) {
            *slot = payload;
        }
    }
    Ok(())
}

fn write_payload(bytes: &mut Vec<u8>, payload: PortPayload) -> Result<(), StateError> {
    match payload {
        PortPayload::Rotational {
            torque,
            angular_velocity,
        } => {
            ensure_finite(torque)?;
            ensure_finite(angular_velocity)?;
            bytes.push(domain_tag(PortDomain::Rotational1D));
            push_f32(bytes, torque);
            push_f32(bytes, angular_velocity);
        }
        PortPayload::Spatial {
            translation,
            rotation,
        } => {
            for value in translation.into_iter().chain(rotation) {
                ensure_finite(value)?;
            }
            bytes.push(domain_tag(PortDomain::Spatial6DoF));
            for value in translation.into_iter().chain(rotation) {
                push_f32(bytes, value);
            }
        }
        PortPayload::Signal(value) => {
            ensure_finite(value)?;
            bytes.push(domain_tag(PortDomain::SignalScalar));
            push_f32(bytes, value);
        }
        PortPayload::Fluid {
            mass_flow,
        } => {
            ensure_finite(mass_flow)?;
            bytes.push(domain_tag(PortDomain::FluidFuel));
            push_f32(bytes, mass_flow);
        }
    }
    Ok(())
}

fn read_payload(reader: &mut Reader<'_>, domain: PortDomain) -> Result<PortPayload, StateError> {
    Ok(match domain {
        PortDomain::Rotational1D => PortPayload::Rotational {
            torque: read_finite(reader)?,
            angular_velocity: read_finite(reader)?,
        },
        PortDomain::Spatial6DoF => PortPayload::Spatial {
            translation: [read_finite(reader)?, read_finite(reader)?, read_finite(reader)?],
            rotation: [
                read_finite(reader)?,
                read_finite(reader)?,
                read_finite(reader)?,
                read_finite(reader)?,
            ],
        },
        PortDomain::SignalScalar => PortPayload::Signal(read_finite(reader)?),
        PortDomain::FluidFuel => PortPayload::Fluid {
            mass_flow: read_finite(reader)?,
        },
    })
}

fn read_finite(reader: &mut Reader<'_>) -> Result<f32, StateError> {
    let value = reader.f32()?;
    ensure_finite(value)?;
    Ok(value)
}

fn ensure_finite(value: f32) -> Result<(), StateError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(StateError::NonFinite)
    }
}

fn push_f32(bytes: &mut Vec<u8>, value: f32) {
    bytes.extend_from_slice(&value.to_le_bytes());
}

fn domain_tag(domain: PortDomain) -> u8 {
    match domain {
        PortDomain::Rotational1D => 0,
        PortDomain::Spatial6DoF => 1,
        PortDomain::SignalScalar => 2,
        PortDomain::FluidFuel => 3,
    }
}

fn domain_from_tag(tag: u8) -> Option<PortDomain> {
    match tag {
        0 => Some(PortDomain::Rotational1D),
        1 => Some(PortDomain::Spatial6DoF),
        2 => Some(PortDomain::SignalScalar),
        3 => Some(PortDomain::FluidFuel),
        _ => None,
    }
}

struct Reader<'a> {
    data: &'a [u8],
    offset: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            offset: 0,
        }
    }

    fn take(&mut self, len: usize) -> Result<&'a [u8], StateError> {
        let end = self.offset.checked_add(len).ok_or(StateError::Truncated)?;
        let slice = self.data.get(self.offset..end).ok_or(StateError::Truncated)?;
        self.offset = end;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8, StateError> {
        Ok(self.take(1)?[0])
    }

    fn u32(&mut self) -> Result<u32, StateError> {
        let bytes: [u8; 4] = self.take(4)?.try_into().expect("长度为 4");
        Ok(u32::from_le_bytes(bytes))
    }

    fn f32(&mut self) -> Result<f32, StateError> {
        let bytes: [u8; 4] = self.take(4)?.try_into().expect("长度为 4");
        Ok(f32::from_le_bytes(bytes))
    }

    fn remaining(&self) -> usize {
        self.data.len() - self.offset
    }
}

#[cfg(test)]
mod tests {
    use super::{StateError, export_state, import_state};
    use crate::payload::PortPayload;
    use crate::simulator::Simulator;
    use crate::topology::VehicleTopology;
    use crate::types::{NodeId, PortDescriptor, PortDirection, PortDomain, PortId};
    use crate::units::external::ExternalModule;

    const ROTATIONAL: usize = 0;
    const SPATIAL: usize = 1;
    const SIGNAL: usize = 2;
    const FLUID: usize = 3;

    fn descriptor(domain: PortDomain) -> PortDescriptor {
        PortDescriptor {
            name: "port".into(),
            domain,
            direction: PortDirection::Bidirectional,
            max_connections: 1,
        }
    }

    fn topology_with_all_domains() -> (VehicleTopology, NodeId, [PortId; 4]) {
        let mut topology = VehicleTopology::new();
        let node = topology.add_node(ExternalModule::new(
            1,
            vec![
                descriptor(PortDomain::Rotational1D),
                descriptor(PortDomain::Spatial6DoF),
                descriptor(PortDomain::SignalScalar),
                descriptor(PortDomain::FluidFuel),
            ],
        ));
        let ports: [PortId; 4] = [
            topology.nodes()[node].ports[ROTATIONAL],
            topology.nodes()[node].ports[SPATIAL],
            topology.nodes()[node].ports[SIGNAL],
            topology.nodes()[node].ports[FLUID],
        ];
        (topology, node, ports)
    }

    fn simulator_with_payloads() -> (Simulator, [PortId; 4]) {
        let (topology, _, ports) = topology_with_all_domains();
        let mut simulator = Simulator::new(topology).unwrap();
        {
            let payloads = simulator.payloads_mut();
            assert!(payloads.write(
                ports[ROTATIONAL],
                PortPayload::Rotational {
                    torque: 1.5,
                    angular_velocity: 2.5,
                }
            ));
            assert!(payloads.write(
                ports[SPATIAL],
                PortPayload::Spatial {
                    translation: [1.0, 2.0, 3.0],
                    rotation: [0.0, 0.0, 0.0, 1.0],
                }
            ));
            assert!(payloads.write(ports[SIGNAL], PortPayload::Signal(0.75)));
            assert!(payloads.write(
                ports[FLUID],
                PortPayload::Fluid {
                    mass_flow: 0.25,
                }
            ));
        }
        (simulator, ports)
    }

    #[test]
    fn export_and_import_round_trip() {
        let (simulator, ports) = simulator_with_payloads();
        let bytes = export_state(&simulator).unwrap();
        assert_eq!(&bytes[..8], b"LMINSTAT");
        assert_eq!(u32::from_le_bytes(bytes[8..12].try_into().unwrap()), 1);

        let mut restored = Simulator::new(simulator.topology().clone()).unwrap();
        import_state(&mut restored, &bytes).unwrap();

        assert_eq!(export_state(&restored).unwrap(), bytes);
        assert_eq!(restored.payloads().read(ports[SIGNAL]), Some(PortPayload::Signal(0.75)));
        assert_eq!(
            restored.payloads().read(ports[ROTATIONAL]),
            Some(PortPayload::Rotational {
                torque: 1.5,
                angular_velocity: 2.5,
            })
        );
    }

    #[test]
    fn imported_payloads_are_isolated_from_source() {
        let (mut simulator, ports) = simulator_with_payloads();
        let bytes = export_state(&simulator).unwrap();
        let mut restored = Simulator::new(simulator.topology().clone()).unwrap();
        import_state(&mut restored, &bytes).unwrap();

        restored.payloads_mut().write(ports[SIGNAL], PortPayload::Signal(-1.0));
        assert_eq!(simulator.payloads().read(ports[SIGNAL]), Some(PortPayload::Signal(0.75)));

        simulator.payloads_mut().write(ports[SIGNAL], PortPayload::Signal(0.125));
        assert_eq!(restored.payloads().read(ports[SIGNAL]), Some(PortPayload::Signal(-1.0)));
    }

    #[test]
    fn import_rejects_invalid_headers_and_lengths() {
        let (simulator, _) = simulator_with_payloads();
        let bytes = export_state(&simulator).unwrap();
        let mut restored = Simulator::new(simulator.topology().clone()).unwrap();

        let mut bad_magic = bytes.clone();
        bad_magic[0] = b'X';
        assert_eq!(import_state(&mut restored, &bad_magic), Err(StateError::InvalidMagic));

        let mut bad_version = bytes.clone();
        bad_version[8..12].copy_from_slice(&2u32.to_le_bytes());
        assert_eq!(
            import_state(&mut restored, &bad_version),
            Err(StateError::UnsupportedVersion(2))
        );

        assert_eq!(
            import_state(&mut restored, &bytes[..bytes.len() - 1]),
            Err(StateError::Truncated)
        );

        let mut trailing = bytes.clone();
        trailing.push(0);
        assert_eq!(import_state(&mut restored, &trailing), Err(StateError::TrailingBytes));

        let other_topology = topology_with_all_domains().0;
        let mut other = Simulator::new(other_topology).unwrap();
        let mut empty_topology = VehicleTopology::new();
        empty_topology.add_node(ExternalModule::new(2, Vec::new()));
        let mut incompatible = Simulator::new(empty_topology).unwrap();
        assert_eq!(import_state(&mut incompatible, &bytes), Err(StateError::TopologyMismatch));
        assert_eq!(import_state(&mut other, &bytes), Ok(()));
    }

    #[test]
    fn import_rejects_domain_mismatch_and_non_finite_values() {
        let (simulator, _) = simulator_with_payloads();
        let bytes = export_state(&simulator).unwrap();
        let mut restored = Simulator::new(simulator.topology().clone()).unwrap();

        // 头部 16 字节 + 节点端口数 4 字节后即首个端口域标签。
        let mut bad_domain = bytes.clone();
        bad_domain[20] = 3;
        assert_eq!(import_state(&mut restored, &bad_domain), Err(StateError::DomainMismatch));

        let mut bad_value = bytes.clone();
        bad_value[21..25].copy_from_slice(&f32::NAN.to_le_bytes());
        assert_eq!(import_state(&mut restored, &bad_value), Err(StateError::NonFinite));
    }

    #[test]
    fn failed_import_does_not_mutate_payloads() {
        let (simulator, ports) = simulator_with_payloads();
        let bytes = export_state(&simulator).unwrap();
        let mut restored = Simulator::new(simulator.topology().clone()).unwrap();
        restored.payloads_mut().write(
            ports[ROTATIONAL],
            PortPayload::Rotational {
                torque: 0.0,
                angular_velocity: 0.0,
            },
        );

        // 首个端口为合法新值，末尾端口注入 NaN，验证失败早于任何写入。
        let mut corrupted = bytes.clone();
        corrupted[21..25].copy_from_slice(&99.0f32.to_le_bytes());
        corrupted[64..68].copy_from_slice(&f32::INFINITY.to_le_bytes());
        assert_eq!(import_state(&mut restored, &corrupted), Err(StateError::NonFinite));
        assert_eq!(
            restored.payloads().read(ports[ROTATIONAL]),
            Some(PortPayload::Rotational {
                torque: 0.0,
                angular_velocity: 0.0,
            })
        );
        assert_eq!(restored.payloads().read(ports[SIGNAL]), Some(PortPayload::Signal(0.0)));
    }

    #[test]
    fn export_rejects_non_finite_payload() {
        let (mut simulator, ports) = simulator_with_payloads();
        simulator.payloads_mut().write(ports[SIGNAL], PortPayload::Signal(f32::NAN));
        assert_eq!(export_state(&simulator), Err(StateError::NonFinite));
    }
}
