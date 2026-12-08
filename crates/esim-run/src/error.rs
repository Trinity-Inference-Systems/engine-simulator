//! Errors of a composed run.

use std::fmt;

/// A run error.
#[derive(Debug)]
pub enum RunError {
    /// A file could not be read or written.
    Io(String),
    /// An invalid scenario, channel table or calibration.
    Spec(String),
    /// The bench or the engine model.
    Bench(esim_bench::BenchError),
    /// A log writer.
    Log(esim_log::LogError),
    /// The live bus.
    Bus(esim_bus::BusError),
    /// The sensor bank.
    Sensor(esim_sensor::SensorError),
    /// The controller.
    Ecu(esim_ecu::EcuError),
    /// The DDEC IV controller (engine 2).
    Ddec(esim_ddec::DdecError),
}

impl fmt::Display for RunError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "I/O: {e}"),
            Self::Spec(e) => write!(f, "specification: {e}"),
            Self::Bench(e) => write!(f, "bench: {e}"),
            Self::Log(e) => write!(f, "{e}"),
            Self::Bus(e) => write!(f, "{e}"),
            Self::Sensor(e) => write!(f, "sensor: {e}"),
            Self::Ecu(e) => write!(f, "controller: {e}"),
            Self::Ddec(e) => write!(f, "DDEC IV: {e}"),
        }
    }
}

impl std::error::Error for RunError {}

impl From<esim_bench::BenchError> for RunError {
    fn from(e: esim_bench::BenchError) -> Self {
        Self::Bench(e)
    }
}

impl From<esim_log::LogError> for RunError {
    fn from(e: esim_log::LogError) -> Self {
        Self::Log(e)
    }
}

impl From<esim_bus::BusError> for RunError {
    fn from(e: esim_bus::BusError) -> Self {
        Self::Bus(e)
    }
}

impl From<esim_sensor::SensorError> for RunError {
    fn from(e: esim_sensor::SensorError) -> Self {
        Self::Sensor(e)
    }
}

impl From<esim_ecu::EcuError> for RunError {
    fn from(e: esim_ecu::EcuError) -> Self {
        Self::Ecu(e)
    }
}

impl From<std::io::Error> for RunError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e.to_string())
    }
}

impl From<esim_ddec::DdecError> for RunError {
    fn from(e: esim_ddec::DdecError) -> Self {
        Self::Ddec(e)
    }
}
