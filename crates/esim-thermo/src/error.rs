//! Errors of the thermodynamic property functions.

use std::fmt;

/// Invalid input to a property function, or a property inversion that cannot succeed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThermoError {
    /// A species fraction is negative or not finite.
    InvalidFraction {
        /// Species name.
        species: &'static str,
        /// The rejected fraction.
        value: f64,
    },
    /// The fractions do not sum to one within 1e-9.
    FractionsDoNotSumToOne {
        /// The sum of the given fractions.
        sum: f64,
    },
    /// A humidity ratio (kg water per kg dry air) that is negative or not finite.
    InvalidHumidityRatio(f64),
    /// A fuel atom ratio that is negative or not finite.
    InvalidFuel {
        /// Field name.
        field: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// A mixture without oxygen cannot burn fuel.
    NoOxygen,
    /// An air-fuel equivalence ratio below one: rich products contain CO and H2, which
    /// the five-species working gas does not represent.
    RichMixture(f64),
    /// A blend or burned-gas mass fraction outside [0, 1].
    InvalidBlendFraction(f64),
    /// A temperature outside the supported range.
    TemperatureOutOfRange(f64),
    /// No temperature in the supported range has the requested property value.
    TargetOutOfRange {
        /// Name of the property being inverted.
        property: &'static str,
        /// The requested value.
        target: f64,
    },
}

impl fmt::Display for ThermoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFraction { species, value } => {
                write!(
                    f,
                    "fraction of {species} is {value}; it must be finite and >= 0"
                )
            }
            Self::FractionsDoNotSumToOne { sum } => {
                write!(f, "fractions sum to {sum}; they must sum to 1")
            }
            Self::InvalidHumidityRatio(w) => {
                write!(f, "humidity ratio {w} kg/kg must be finite and >= 0")
            }
            Self::InvalidFuel { field, value } => {
                write!(f, "fuel {field} is {value}; it must be finite and >= 0")
            }
            Self::NoOxygen => write!(f, "the oxidizer contains no oxygen"),
            Self::RichMixture(lambda) => write!(
                f,
                "air-fuel equivalence ratio {lambda} is below 1; rich products are not \
                 represented"
            ),
            Self::InvalidBlendFraction(x) => {
                write!(f, "blend mass fraction {x} must lie in [0, 1]")
            }
            Self::TemperatureOutOfRange(t) => write!(
                f,
                "temperature {t} K is outside the supported range {} to {} K",
                crate::T_MIN_K,
                crate::T_MAX_K
            ),
            Self::TargetOutOfRange { property, target } => write!(
                f,
                "no temperature between {} and {} K gives {property} = {target}",
                crate::T_MIN_K,
                crate::T_MAX_K
            ),
        }
    }
}

impl std::error::Error for ThermoError {}
