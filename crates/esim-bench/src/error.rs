//! Errors of the test bench.

use std::fmt;

use esim_engine::{DescriptionError, EngineError};

/// Why a bench operation failed.
#[derive(Debug)]
pub enum BenchError {
    /// Reading a description file failed.
    Io(String),
    /// The engine description was rejected.
    Description(DescriptionError),
    /// The kernel failed: an invariant violation, a rejected state.
    Engine(EngineError),
    /// A steady operating point did not converge; the message names it.
    NotConverged(String),
    /// The calibration did not reach its tolerance; the message gives the last change.
    Calibration(String),
    /// A derived quantity could not be computed; the message names it.
    Derivation(String),
    /// Variant id is not a recognised modelled engine.
    UnknownVariant(String),
}

impl fmt::Display for BenchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(m) => write!(f, "io: {m}"),
            Self::Description(e) => write!(f, "{e}"),
            Self::Engine(e) => write!(f, "engine: {e:?}"),
            Self::NotConverged(m) => write!(f, "steady point did not converge: {m}"),
            Self::Calibration(m) => write!(f, "calibration: {m}"),
            Self::Derivation(m) => write!(f, "derivation: {m}"),
            Self::UnknownVariant(v) => write!(f, "unknown engine variant: {v}"),
        }
    }
}

impl std::error::Error for BenchError {}

impl From<DescriptionError> for BenchError {
    fn from(e: DescriptionError) -> Self {
        Self::Description(e)
    }
}

impl From<EngineError> for BenchError {
    fn from(e: EngineError) -> Self {
        Self::Engine(e)
    }
}
