//! Errors of the DDEC IV controller and its runs.

use esim_bench::BenchError;

/// An error of the DDEC IV controller, its description or a run.
#[derive(Debug)]
pub enum DdecError {
    /// A file could not be read or written.
    Io(String),
    /// A description, code table, message set or scenario is invalid.
    Spec(String),
    /// The bench (model, steady start, plant step) failed.
    Bench(BenchError),
}

impl std::fmt::Display for DdecError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DdecError::Io(s) => write!(f, "io: {s}"),
            DdecError::Spec(s) => write!(f, "spec: {s}"),
            DdecError::Bench(e) => write!(f, "bench: {e}"),
        }
    }
}

impl std::error::Error for DdecError {}

impl From<BenchError> for DdecError {
    fn from(e: BenchError) -> Self {
        DdecError::Bench(e)
    }
}

impl From<std::io::Error> for DdecError {
    fn from(e: std::io::Error) -> Self {
        DdecError::Io(e.to_string())
    }
}
