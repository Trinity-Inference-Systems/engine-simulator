//! Errors of the degradation layer.

use std::fmt;

use esim_engine::DescriptionError;

/// An error of the degradation layer.
#[derive(Clone, Debug, PartialEq)]
pub enum WearError {
    /// The wear parameter set or its calibration overlay is missing a leaf or has a leaf
    /// of the wrong shape.
    Params(DescriptionError),
    /// A parameter value outside its admissible range; the message names it.
    Invalid(String),
    /// A duty cycle is malformed (lengths differ, weights do not sum to one).
    Duty(String),
    /// A calibration or a time-to-limit search found no solution; the message says which.
    NoSolution(String),
    /// The stress model failed to give the operating stress (a plant solve that did not
    /// converge, for example); the message comes from it.
    Stress(String),
}

impl fmt::Display for WearError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Params(e) => write!(f, "wear parameters: {e}"),
            Self::Invalid(m) => write!(f, "invalid wear parameter: {m}"),
            Self::Duty(m) => write!(f, "invalid duty cycle: {m}"),
            Self::NoSolution(m) => write!(f, "no solution: {m}"),
            Self::Stress(m) => write!(f, "stress model: {m}"),
        }
    }
}

impl std::error::Error for WearError {}

impl From<DescriptionError> for WearError {
    fn from(e: DescriptionError) -> Self {
        Self::Params(e)
    }
}
