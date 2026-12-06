//! Sensor chains between the plant and the controller (sensors design, Section 4).
//!
//! Each analog channel runs six stages at the tick boundary `t_k`: location (a truth
//! value in SI), element dynamics (first-order lag), transfer function (thermistor curve,
//! ratiometric or potentiometric output, level, divider), wiring and supply (one linear
//! node per input pin, clamped by the input protection), ADC (12 bits, floor), and the
//! controller's input processing, which lives in `esim-ecu`. The crank and pump wheels
//! give tooth-edge timestamps from a cubic Hermite interpolant of crank angle between tick
//! boundaries. Every stage has fault hooks. The output of a tick is an [`EcuInputs`]: ADC
//! counts and edge timestamps, nothing else.

#![forbid(unsafe_code)]

pub mod aux;
pub mod bank;
pub mod edges;
pub mod error;
pub mod transfer;

pub use aux::{AuxSpec, OilPressureModel};
pub use bank::{
    Adc, ChannelSpec, Circuit, EcuInputs, Location, Scenario, SensorBank, SensorFault, SensorSpec,
    SupplySpec, Tolerance, TruthView,
};
pub use edges::{EdgeBuf, WheelSpec};
pub use error::SensorError;
pub use transfer::{ThermistorTable, Transfer};
