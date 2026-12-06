//! The engine controller (sensors design, Section 5): input processing of ADC counts and
//! tooth edges, engine state, diagnostics, fault manager, reactions, the control law moved
//! from the M3 bench, and the values the controller publishes for the datalink.
//!
//! The crate never sees plant types: its inputs are [`esim_sensor::EcuInputs`] (counts and
//! edge timestamps) and the operator's governor mode; its outputs are the fuel command,
//! the rail set point and [`EcuPublished`].

#![forbid(unsafe_code)]

pub mod control;
pub mod diag;
pub mod ecu;
pub mod egr_vgt;
pub mod spec;
pub mod speed;

pub use control::{Controller, ControllerParams, Demand, Limit};
pub use diag::{Alarm, DtcChange, DtcState};
pub use ecu::{
    DiagService, Dtc, Ecu, EcuError, EcuEvent, EcuPublished, EngineState, GovernorMode, Lamps,
    PUBLISHED, Published, SpeedSource, Status,
};
pub use spec::{
    Defaults, Derates, DiagCal, EcuSpec, EstimatorCal, InputCal, InputKind, Protection, RailCal,
    SpeedCal, StateCal,
};
