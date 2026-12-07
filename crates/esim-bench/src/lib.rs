//! The engine test bench: an engine model read from its description
//! (`data/engines/<engine>/model/`), steady operating points at an imposed speed, the
//! calibration of Engine 1 (cylinder design, "Calibration of Engine 1"; turbomachinery
//! design, section 10), the minimal controller (speed governor, full-load torque limit,
//! smoke limit, one-tick delay), the speed-controlled dynamometer, and duty cycles run with
//! every invariant monitored.
//!
//! The calibration writes the calibration overlay
//! (`<variant>.calibration.toml`) next to the parameter set: the values the parameter
//! build cannot compute without the kernel's equations (class `derived`) and the fitted
//! ones (class `calibrated`), each with its derivation or calibration record.

pub mod bench;
pub mod ca;
pub mod calibrate;
pub mod controller;
pub mod derive;
pub mod dt466;
pub mod duty;
pub mod error;
pub mod it4;
pub mod model;
pub mod point;
pub mod ratings;
pub mod sensitivity;
pub mod turbo_map;
pub mod validate;

pub use bench::{
    Bench, BenchConfig, ControlHook, DynoMode, IdealMeasurement, RunSummary, Schedule, Setpoints,
    TickTruth,
};
pub use calibrate::{Calibration, calibrate};
pub use error::BenchError;
pub use model::{EngineFamily, EngineModel, Overlay, OverlayLeaf};
pub use point::{Point, PointSpec, solve_point};
