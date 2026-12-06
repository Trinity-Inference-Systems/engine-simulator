//! Errors of the crank-angle level.

use core::fmt;

use esim_thermo::ThermoError;

/// A rejected parameter or input, a failed property inversion, or a state that left the
/// model's domain during integration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CycleError {
    /// A parameter is out of its domain; the name says which.
    InvalidParameter {
        /// Parameter name.
        name: &'static str,
        /// Rejected value.
        value: f64,
    },
    /// An input is out of its domain; the name says which.
    InvalidInput {
        /// Input name.
        name: &'static str,
        /// Rejected value.
        value: f64,
    },
    /// A cylinder state left the physical domain (non-positive mass, burned fraction
    /// outside [0, 1], non-finite energy) during integration.
    InvalidState {
        /// Cylinder index (0-based).
        cylinder: usize,
        /// Quantity that left its domain.
        quantity: &'static str,
        /// Its value.
        value: f64,
    },
    /// A temperature inversion failed.
    Thermo(ThermoError),
    /// A steady cycle did not become periodic within the cycle cap.
    NotPeriodic {
        /// Cycles run.
        cycles: usize,
        /// Last relative change of the cycle averages.
        change: f64,
    },
}

impl fmt::Display for CycleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter { name, value } => {
                write!(f, "crank-angle parameter {name} out of range: {value}")
            }
            Self::InvalidInput { name, value } => {
                write!(f, "crank-angle input {name} out of range: {value}")
            }
            Self::InvalidState {
                cylinder,
                quantity,
                value,
            } => write!(
                f,
                "cylinder {} state {quantity} left its domain: {value}",
                cylinder + 1
            ),
            Self::Thermo(e) => write!(f, "cylinder gas properties: {e}"),
            Self::NotPeriodic { cycles, change } => write!(
                f,
                "steady cycle not periodic after {cycles} cycles (last change {change:.3e})"
            ),
        }
    }
}

impl std::error::Error for CycleError {}

impl From<ThermoError> for CycleError {
    fn from(e: ThermoError) -> Self {
        Self::Thermo(e)
    }
}
