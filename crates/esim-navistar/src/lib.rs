//! Electronic control of engine 3, the Navistar DT 466 EPA04 (both variants; design
//! `docs/design/vgt-egr-icp.md` and sensors design Section 8.2).
//!
//! - [`spec`]: the ECM's description from the parameter set's `ecm` group, the code table
//!   and the J1587 and J1939 message sets.
//! - [`ecm`]: input processing, speed from the 60-2 crank wheel, diagnostic codes with the
//!   amber and red ENGINE lamps, the Engine Warning and Protection System (EWPS), the
//!   governor and the air-path and ICP control with its EGR pressure-difference check.
//! - [`can2`]: the private CAN 2 link between the ECM, the injector drive module (IDM)
//!   and the EGR drive module, with both modules.
//!
//! Composed runs of engine 3 (plant, sensor chains, this controller, the J1587 and J1939
//! nodes, CAN 2 and the logs) are `esim-run`'s.

#![forbid(unsafe_code)]

pub mod can2;
pub mod ecm;
pub mod error;
pub mod spec;

pub use can2::{Can2, Can2Fault};
pub use ecm::Ecm;
pub use error::NavistarError;
pub use spec::EcmSpec;
