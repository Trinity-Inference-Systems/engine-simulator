//! Errors of the coupled degradation runs.

use std::fmt;

use esim_bench::BenchError;
use esim_engine::DescriptionError;
use esim_wear::WearError;

/// An error of a coupled degradation run.
#[derive(Debug)]
pub enum MaintError {
    /// The engine bench or plant failed.
    Bench(BenchError),
    /// The degradation layer failed.
    Wear(WearError),
    /// A file could not be read or written; the message names it.
    Io(String),
}

impl fmt::Display for MaintError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bench(e) => write!(f, "bench: {e}"),
            Self::Wear(e) => write!(f, "{e}"),
            Self::Io(m) => write!(f, "io: {m}"),
        }
    }
}

impl std::error::Error for MaintError {}

impl From<BenchError> for MaintError {
    fn from(e: BenchError) -> Self {
        Self::Bench(e)
    }
}

impl From<WearError> for MaintError {
    fn from(e: WearError) -> Self {
        Self::Wear(e)
    }
}

impl From<DescriptionError> for MaintError {
    fn from(e: DescriptionError) -> Self {
        Self::Wear(WearError::Params(e))
    }
}
