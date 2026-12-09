//! OBD-II diagnostic protocol over classic CAN: ISO 15765-2 (ISO-TP) segmentation and
//! reassembly plus SAE J1979 Services `0x01` (current data), `0x03` (confirmed DTCs),
//! `0x04` (clear DTCs), `0x07` (pending DTCs), and `0x09` (vehicle information) on both
//! 11-bit standard and 29-bit extended CAN identifiers.

#![forbid(unsafe_code)]

pub mod isotp;
pub mod j1979;
pub mod j2012;
pub mod node;

pub use isotp::{Addressing, IsoTp, MAX_PDU, RxKind};
pub use j1979::{Dtc, EcuName, LiveData, VehicleInfo};
pub use node::{Node, NodeConfig};
