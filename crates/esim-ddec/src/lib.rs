//! The DDEC IV controller of engine 2, the Detroit Diesel Series 60 12.7 L
//! (design `docs/design/ddec-iv-eui-j1587.md`).
//!
//! - [`spec`]: the controller's description from the parameter set, the code table and
//!   the J1587 and J1939 message sets.
//! - [`ecu`]: input processing, speed, diagnostic codes, engine protection, lamps, flash
//!   codes, governor and limits.
//! - [`eui`]: the electronic unit injectors and their response-time diagnosis.
//! - [`flash`]: the flash-code lamp sequence.
//!
//! Composed runs of engine 2 (plant, sensor chains, this controller, the J1587 and J1939
//! nodes and the logs) are `esim-run`'s.

#![forbid(unsafe_code)]

pub mod ecu;
pub mod error;
pub mod eui;
pub mod flash;
pub mod spec;

pub use ecu::{Ddec, Switches};
pub use error::DdecError;
pub use spec::DdecSpec;
