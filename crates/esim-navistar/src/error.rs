//! Errors of the DT 466 ECM description.

use esim_bench::BenchError;

/// An error of the ECM's description.
#[derive(Debug)]
pub enum NavistarError {
    /// A file could not be read.
    Io(String),
    /// A description, code table or message set is invalid.
    Spec(String),
    /// A parameter of the engine model is missing or invalid.
    Bench(BenchError),
}

impl std::fmt::Display for NavistarError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(s) => write!(f, "io: {s}"),
            Self::Spec(s) => write!(f, "spec: {s}"),
            Self::Bench(e) => write!(f, "bench: {e}"),
        }
    }
}

impl std::error::Error for NavistarError {}

impl From<BenchError> for NavistarError {
    fn from(e: BenchError) -> Self {
        Self::Bench(e)
    }
}
