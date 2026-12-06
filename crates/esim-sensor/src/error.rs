//! Errors of the sensor build and the fault hooks.

use std::fmt;

/// A sensor build or fault error.
#[derive(Debug, Clone, PartialEq)]
pub enum SensorError {
    /// A location names no truth column.
    UnknownLocation(String),
    /// A fault targets no channel, supply or wheel.
    UnknownTarget(String),
    /// A fault does not apply to its target.
    FaultNotApplicable {
        /// Target.
        target: String,
        /// Fault.
        fault: String,
    },
    /// A thermistor table needs at least two points, strictly ascending in temperature
    /// and strictly descending in resistance, all positive.
    BadTable(String),
    /// An invalid parameter.
    BadParameter(String),
    /// The oil viscosity fit was rejected.
    Viscosity(String),
}

impl fmt::Display for SensorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownLocation(n) => write!(f, "no truth column {n:?} for a sensor location"),
            Self::UnknownTarget(n) => write!(f, "no sensor channel, supply or wheel {n:?}"),
            Self::FaultNotApplicable { target, fault } => {
                write!(f, "fault {fault} does not apply to {target}")
            }
            Self::BadTable(e) => write!(f, "thermistor table: {e}"),
            Self::BadParameter(e) => write!(f, "invalid parameter: {e}"),
            Self::Viscosity(e) => write!(f, "oil viscosity fit: {e}"),
        }
    }
}

impl std::error::Error for SensorError {}
