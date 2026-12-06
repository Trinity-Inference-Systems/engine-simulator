//! The J1939 datalink of the simulated engine controller (sensors design, Section 7).
//!
//! - [`id`]: 29-bit identifiers, PGNs, the NAME.
//! - [`codec`]: parameter encoding (resolution, offset, error and not-available patterns,
//!   clamping), DTC bytes and the DM1/DM2 payload.
//! - [`layout`]: the protocol layouts (`data/datalink/j1939-layouts.toml`) and an engine's
//!   message set (`<variant>.j1939.toml`), read from TOML.
//! - [`node`]: the engine's node: address claim, periodic schedule with seeded jitter,
//!   requests, acknowledgements, BAM and RTS/CTS transport, datalink fault hooks.
//! - [`bus`]: the CAN bus timing model with exact bit stuffing, and candump log lines.
//!
//! The crate knows nothing of sensors or plants: the controller's published values reach
//! it as a [`node::Published`] view of SI values with status.

#![forbid(unsafe_code)]

pub mod bus;
pub mod codec;
pub mod id;
pub mod layout;
pub mod node;
pub mod wire;

pub use bus::{BusModel, Origin, TimedFrame, candump_line, frame_bits, parse_candump_line};
pub use codec::{EncodeState, dtc_bytes, encode_param, lamp_byte};
pub use id::{CanFrame, Name, Pgn};
pub use layout::{GroupKind, GroupSpec, LayoutError, MessageSet, ParamLayout, ParamSpec};
pub use node::{
    CAUSE_CHANGE, DtcEntry, GroupFault, Lamps, Node, NodeConfig, NodeEvent, NodeOutput, PgRecord,
    Published, Service, SpnRecord, TxFrame, ValueStatus,
};
