//! 模块类型注册表：把宿主声明的类型描述与实例分开。
//!
//! 注册表属于编辑态数据；实例化仍由 `VehicleTopology` 完成。保存端口、执行类别与
//! 可选执行模式，模式在编译期结合拓扑连接与宿主能力解析。

use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::types::{ExecutionClass, PortDescriptor};

/// 合法的执行类别位掩码：仅包含 [`ExecutionClass`] 的 0..=7 位。
const VALID_CLASS_MASK: u32 = 0xFF;

/// 模块的一种执行模式；编译期按拓扑连接与宿主能力自动解析。
///
/// `class_mask` 的位对应 [`ExecutionClass`] 的数值，非零且只允许 0..=7 位；
/// 解析后最低置位决定模块的主执行类别。端口索引指向模块类型声明的端口顺序。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExecutionModeDesc {
    /// 模式标识；0 保留为「无显式模式」。
    pub mode_id: u32,
    /// 同等特异度下的优先级，数值越大越优先。
    pub priority: i32,
    /// 允许的执行类别位掩码。
    pub class_mask: u32,
    /// 宿主必须全部具备的能力位。
    pub required_capabilities: u64,
    /// 必须存在连接的端口索引。
    pub required_ports: Vec<usize>,
    /// 必须不存在连接的端口索引。
    pub forbidden_ports: Vec<usize>,
}

/// 宿主注册的模块类型描述。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModuleTypeDesc {
    pub module_type: u64,
    pub execution_class: ExecutionClass,
    pub ports: Vec<PortDescriptor>,
    pub modes: Vec<ExecutionModeDesc>,
}

impl ModuleTypeDesc {
    /// 创建不带执行模式的模块类型描述。
    pub fn new(
        module_type: u64,
        execution_class: ExecutionClass,
        ports: Vec<PortDescriptor>,
    ) -> Self {
        Self {
            module_type,
            execution_class,
            ports,
            modes: Vec::new(),
        }
    }
}

/// 注册执行模式失败的原因。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeRegisterError {
    /// 目标模块类型未注册。
    TypeNotFound,
    /// 模式标识或类别掩码非法。
    InvalidMode,
    /// 端口索引越界或在同一列表内重复。
    InvalidPort,
}

impl fmt::Display for ModeRegisterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TypeNotFound => f.write_str("模块类型不存在"),
            Self::InvalidMode => f.write_str("执行模式标识或类别掩码非法"),
            Self::InvalidPort => f.write_str("执行模式端口索引越界或重复"),
        }
    }
}

impl std::error::Error for ModeRegisterError {}

/// 模块类型注册表；重复注册同 ID 时以最后一次为准。
#[derive(Debug, Clone, Default)]
pub struct ModuleTypeRegistry {
    types: HashMap<u64, ModuleTypeDesc>,
}

impl ModuleTypeRegistry {
    /// 注册或替换模块类型。
    pub fn register(&mut self, descriptor: ModuleTypeDesc) {
        self.types.insert(descriptor.module_type, descriptor);
    }

    /// 查询模块类型。
    pub fn get(&self, module_type: u64) -> Option<&ModuleTypeDesc> {
        self.types.get(&module_type)
    }

    /// 为已注册类型添加或替换执行模式。
    pub fn register_mode(
        &mut self,
        module_type: u64,
        mode: ExecutionModeDesc,
    ) -> Result<(), ModeRegisterError> {
        let Some(descriptor) = self.types.get_mut(&module_type) else {
            return Err(ModeRegisterError::TypeNotFound);
        };
        if mode.mode_id == 0 || mode.class_mask == 0 || mode.class_mask & !VALID_CLASS_MASK != 0 {
            return Err(ModeRegisterError::InvalidMode);
        }

        let port_count = descriptor.ports.len();
        for ports in [&mode.required_ports, &mode.forbidden_ports] {
            let mut seen = HashSet::with_capacity(ports.len());
            for &index in ports {
                if index >= port_count || !seen.insert(index) {
                    return Err(ModeRegisterError::InvalidPort);
                }
            }
        }

        if let Some(existing) = descriptor.modes.iter_mut().find(|m| m.mode_id == mode.mode_id) {
            *existing = mode;
        } else {
            descriptor.modes.push(mode);
        }
        Ok(())
    }

    /// 已注册类型数量。
    pub fn len(&self) -> usize {
        self.types.len()
    }

    /// 是否为空。
    pub fn is_empty(&self) -> bool {
        self.types.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::{ExecutionModeDesc, ModeRegisterError, ModuleTypeDesc, ModuleTypeRegistry};
    use crate::types::{ExecutionClass, PortDescriptor, PortDirection, PortDomain};

    fn signal_descriptor() -> PortDescriptor {
        PortDescriptor {
            name: "trigger".into(),
            domain: PortDomain::SignalScalar,
            direction: PortDirection::Input,
            max_connections: 1,
        }
    }

    fn mode(mode_id: u32) -> ExecutionModeDesc {
        ExecutionModeDesc {
            mode_id,
            priority: 0,
            class_mask: 1 << ExecutionClass::Effector.as_u32(),
            required_capabilities: 0,
            required_ports: Vec::new(),
            forbidden_ports: Vec::new(),
        }
    }

    #[test]
    fn register_and_replace_module_type() {
        let mut registry = ModuleTypeRegistry::default();
        registry.register(ModuleTypeDesc::new(
            7,
            ExecutionClass::Effector,
            vec![signal_descriptor()],
        ));

        assert_eq!(registry.len(), 1);
        assert_eq!(registry.get(7).unwrap().execution_class, ExecutionClass::Effector);

        registry.register(ModuleTypeDesc::new(7, ExecutionClass::Constraint, Vec::new()));

        assert_eq!(registry.len(), 1);
        assert_eq!(registry.get(7).unwrap().execution_class, ExecutionClass::Constraint);
    }

    #[test]
    fn register_mode_validates_type_mode_and_ports() {
        let mut registry = ModuleTypeRegistry::default();
        assert_eq!(registry.register_mode(1, mode(1)), Err(ModeRegisterError::TypeNotFound));

        registry.register(ModuleTypeDesc::new(
            7,
            ExecutionClass::Effector,
            vec![signal_descriptor()],
        ));

        let mut invalid_id = mode(0);
        invalid_id.mode_id = 0;
        assert_eq!(registry.register_mode(7, invalid_id), Err(ModeRegisterError::InvalidMode));

        let mut invalid_mask = mode(1);
        invalid_mask.class_mask = 1 << 8;
        assert_eq!(registry.register_mode(7, invalid_mask), Err(ModeRegisterError::InvalidMode));

        let mut out_of_range = mode(1);
        out_of_range.required_ports = vec![1];
        assert_eq!(registry.register_mode(7, out_of_range), Err(ModeRegisterError::InvalidPort));

        let mut duplicate = mode(1);
        duplicate.forbidden_ports = vec![0, 0];
        assert_eq!(registry.register_mode(7, duplicate), Err(ModeRegisterError::InvalidPort));

        let mut valid = mode(3);
        valid.required_ports = vec![0];
        registry.register_mode(7, valid.clone()).unwrap();
        assert_eq!(registry.get(7).unwrap().modes, vec![valid.clone()]);

        valid.priority = 5;
        registry.register_mode(7, valid.clone()).unwrap();
        assert_eq!(registry.get(7).unwrap().modes, vec![valid]);
    }
}
