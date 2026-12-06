//! Error types of the engine kernel: build-time rejection and run-time failures.

use std::fmt;

use crate::monitor::ViolationReport;

/// Why a [`crate::PlantSpec`] was rejected at build time.
///
/// Every variant names the component table id and the field at fault, so a rejected
/// description points at the offending declaration (design document section 2.4).
#[derive(Debug, Clone, PartialEq)]
pub enum BuildError {
    /// Two components (volumes, boundaries, edges, shafts, actuators) share an id.
    DuplicateId {
        /// The repeated id.
        id: String,
    },
    /// A component port names an id that is neither a node nor an edge.
    UnknownPort {
        /// Id of the component whose port is wrong.
        component: String,
        /// Port field (`from`, `to`, `intake`, `exhaust`, ...).
        field: &'static str,
        /// The unresolvable id.
        port: String,
    },
    /// A component port names another edge: two pressure-drop elements in series without
    /// a volume between them (design document sections 2.4 and 5.2). The design inserts
    /// a node instead.
    EdgeToEdge {
        /// Id of the component whose port is wrong.
        component: String,
        /// Port field.
        field: &'static str,
        /// The edge id the port names.
        port: String,
    },
    /// A control volume has zero or negative size (design document section 2.4, check 2).
    InvalidVolume {
        /// Id of the volume.
        volume: String,
        /// The rejected volume (m^3).
        value: f64,
    },
    /// A volume or a boundary has no edge at all (design document section 2.4, check 3).
    IsolatedNode {
        /// Id of the node.
        node: String,
    },
    /// The graph has more than one connected component (design document section 2.4,
    /// check 3).
    Disconnected {
        /// Id of a node in the smaller component.
        node: String,
    },
    /// A compressor or turbine names a shaft that does not exist (design document
    /// section 2.4, check 4).
    UnknownShaft {
        /// Id of the machine.
        machine: String,
        /// The shaft id it names.
        shaft: String,
    },
    /// More than one `[crank]` table (design document section 2.4, check 5).
    DuplicateCrank,
    /// A `[[cylinders]]` table exists without a `[crank]` (design document section 2.4,
    /// check 5).
    CylindersWithoutCrank {
        /// Id of the cylinder bank.
        cylinders: String,
    },
    /// An actuator is not referenced by exactly one component (design document section
    /// 2.4, check 6).
    ActuatorReference {
        /// Id of the actuator.
        actuator: String,
        /// How many components reference it.
        references: usize,
    },
    /// A `cold = "coolant"` cooler or a walled volume exists without a thermal network
    /// (design document section 2.4, check 7).
    MissingThermal {
        /// Id of the component that needs the thermal network.
        component: String,
    },
    /// A parameter or setting is outside its valid range; the name and the value.
    InvalidParameter {
        /// Name of the offending parameter or setting.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// A modifier (`restriction_actuator`, `restriction_cooler`, `turbine_vgt`) names
    /// an id that is not an edge of the kind it modifies.
    UnknownEdge {
        /// The id the modifier names.
        edge: String,
        /// The modified field (`actuator`, `cooler`, `vgt`).
        field: &'static str,
    },
    /// A component references an actuator id that is not declared (design document
    /// section 2.4, check 6).
    UnknownActuator {
        /// Id of the referencing component.
        component: String,
        /// The referencing field (`actuator`, `vgt`).
        field: &'static str,
        /// The unresolvable actuator id.
        actuator: String,
    },
    /// A sensor location names a signal that is not in the signal table (design
    /// document section 2.2, `[[sensor_location]]`).
    UnknownSignal {
        /// Id of the sensor location.
        location: String,
        /// The unresolvable signal name.
        signal: String,
    },
    /// A component constructor of `esim-plant` rejected a parameter; the message names
    /// it.
    Component(String),
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicateId { id } => write!(f, "duplicate component id {id:?}"),
            Self::UnknownPort {
                component,
                field,
                port,
            } => write!(
                f,
                "component {component:?}: port {field} names unknown node {port:?}"
            ),
            Self::EdgeToEdge {
                component,
                field,
                port,
            } => write!(
                f,
                "component {component:?}: port {field} names edge {port:?}; two pressure-drop \
                 elements in series need a volume between them"
            ),
            Self::InvalidVolume { volume, value } => {
                write!(f, "volume {volume:?}: volume {value} m^3 is not positive")
            }
            Self::IsolatedNode { node } => {
                write!(f, "node {node:?}: no edge attaches to it")
            }
            Self::Disconnected { node } => {
                write!(f, "node {node:?}: the graph is not connected")
            }
            Self::UnknownShaft { machine, shaft } => {
                write!(f, "machine {machine:?}: shaft {shaft:?} does not exist")
            }
            Self::DuplicateCrank => write!(f, "more than one crankshaft declared"),
            Self::CylindersWithoutCrank { cylinders } => {
                write!(f, "cylinder bank {cylinders:?}: a crankshaft is required")
            }
            Self::ActuatorReference {
                actuator,
                references,
            } => write!(
                f,
                "actuator {actuator:?}: referenced by {references} components, expected exactly one"
            ),
            Self::MissingThermal { component } => {
                write!(
                    f,
                    "component {component:?}: needs a thermal network (cold coolant side or wall)"
                )
            }
            Self::InvalidParameter { name, value } => {
                write!(f, "parameter {name} outside its valid range, got {value}")
            }
            Self::UnknownEdge { edge, field } => {
                write!(
                    f,
                    "{field} modifier names {edge:?}, which is no edge of that kind"
                )
            }
            Self::UnknownActuator {
                component,
                field,
                actuator,
            } => write!(
                f,
                "component {component:?}: {field} names unknown actuator {actuator:?}"
            ),
            Self::UnknownSignal { location, signal } => {
                write!(f, "sensor location {location:?}: unknown signal {signal:?}")
            }
            Self::Component(msg) => write!(f, "{msg}"),
        }
    }
}

impl std::error::Error for BuildError {}

impl From<esim_plant::PlantError> for BuildError {
    fn from(e: esim_plant::PlantError) -> Self {
        Self::Component(e.to_string())
    }
}

impl From<esim_plant::turbo::TurboError> for BuildError {
    fn from(e: esim_plant::turbo::TurboError) -> Self {
        Self::Component(e.to_string())
    }
}

impl From<esim_plant::CylinderError> for BuildError {
    fn from(e: esim_plant::CylinderError) -> Self {
        Self::Component(e.to_string())
    }
}

impl From<esim_plant::ThermalError> for BuildError {
    fn from(e: esim_plant::ThermalError) -> Self {
        Self::Component(e.to_string())
    }
}

impl From<esim_plant::HeatExchangerError> for BuildError {
    fn from(e: esim_plant::HeatExchangerError) -> Self {
        Self::Component(e.to_string())
    }
}

impl From<esim_flow::FlowError> for BuildError {
    fn from(e: esim_flow::FlowError) -> Self {
        Self::Component(e.to_string())
    }
}

/// Why a run stopped.
///
/// [`EngineError::Invariant`] carries the full violation report (design document section
/// 8.2): the run stops after the report is written.
#[derive(Debug)]
pub enum EngineError {
    /// An invariant was violated; the run stops with the report holding the state.
    Invariant(Box<ViolationReport>),
    /// A component rejected the state at the start of a tick: the right-hand side is
    /// not a function of the state there, and the tick cannot begin.
    InvalidState {
        /// Topology id of the component that rejected the state.
        component: String,
        /// The state quantity it rejected.
        quantity: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// The truth log is full: the run went past the ticks its log was sized for
    /// (design document section 12.5, A17: no allocation after the first tick).
    LogFull {
        /// The row capacity of the log.
        rows: usize,
    },
}

impl fmt::Display for EngineError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invariant(report) => {
                write!(f, "invariant violated at tick {}: {report}", report.tick)
            }
            Self::InvalidState {
                component,
                quantity,
                value,
            } => write!(f, "component {component:?} rejected {quantity} = {value}"),
            Self::LogFull { rows } => {
                write!(f, "truth log full after {rows} rows; size the run longer")
            }
        }
    }
}

impl std::error::Error for EngineError {}
