//! Errors of the plant components.

use std::fmt;

use esim_thermo::ThermoError;

/// Invalid input to a control volume or a conservative-state operation, or a property
/// inversion that could not be completed.
///
/// Each invalid-input variant carries the rejected value; the [`fmt::Display`] message
/// names the offending quantity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlantError {
    /// Volume must be positive and finite (m^3).
    InvalidVolume(f64),
    /// Mass must be positive and finite (kg).
    InvalidMass(f64),
    /// Temperature must be positive and finite (K).
    InvalidTemperature(f64),
    /// Pressure must be positive and finite (Pa).
    InvalidPressure(f64),
    /// Burned-gas mass fraction must lie in [0, 1] (dimensionless) within a tolerance of
    /// 1e-12; smaller deviations are clamped to the nearest bound instead of rejected.
    InvalidBurnedFraction(f64),
    /// A temperature inversion failed; the wrapped error says which property could not
    /// be reached.
    Thermo(ThermoError),
}

impl fmt::Display for PlantError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidVolume(v) => {
                write!(f, "volume must be positive and finite, got {v} m^3")
            }
            Self::InvalidMass(v) => write!(f, "mass must be positive and finite, got {v} kg"),
            Self::InvalidTemperature(v) => {
                write!(f, "temperature must be positive and finite, got {v} K")
            }
            Self::InvalidPressure(v) => {
                write!(f, "pressure must be positive and finite, got {v} Pa")
            }
            Self::InvalidBurnedFraction(v) => write!(
                f,
                "burned-gas mass fraction must lie in [0, 1] within a tolerance of 1e-12, \
                 got {v}"
            ),
            Self::Thermo(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for PlantError {}

impl From<ThermoError> for PlantError {
    fn from(e: ThermoError) -> Self {
        Self::Thermo(e)
    }
}
