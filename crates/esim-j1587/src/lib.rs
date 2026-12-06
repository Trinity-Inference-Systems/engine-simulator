//! The SAE J1708/J1587 link of the simulated DDEC IV controller (sensors design, Section 8).
//!
//! - [`codec`]: message framing, checksum, parameter blocks by PID class, page-2 PIDs,
//!   value encoding in the printed units, and framing of a byte stream without timing.
//! - [`diag`]: the PID 194 code table, PID 195 requests, PID 196 answers and PID 192
//!   sectioning with its reassembly.
//! - [`node`]: the engine's node: MID, broadcasts at the printed rates, diagnostic codes,
//!   requests.
//! - [`link`]: J1708 bus timing on the simulation clock, the `j1708.log` capture and the
//!   pseudo-terminal transport.
//!
//! The crate knows nothing of sensors or plants: the controller's published values reach
//! it as a [`node::Published`] view of SI values and its code table.

#![forbid(unsafe_code)]

pub mod codec;
pub mod diag;
pub mod link;
pub mod node;
pub mod wire;

pub use codec::{CodecError, MAX_MESSAGE, Message, Param, Unit, checksum, split_stream};
pub use diag::{Code, Ident, Reassembler, Request, RequestKind};
pub use link::{Bus, Pty, Timed, log_line, parse_log_line};
pub use node::{CodeState, MessageSet, Node, Output, PidFault, Published, Service, TxMessage};
