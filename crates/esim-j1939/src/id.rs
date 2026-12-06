//! Identifiers and the NAME.
//!
//! A J1939 29-bit identifier is priority (3 bits), reserved and data page (2 bits), PDU
//! format PF (8), PDU specific PS (8) and source address (8). For PF < 240 (PDU1) PS is
//! the destination address and not part of the PGN; for PF ≥ 240 (PDU2) PS is the group
//! extension and the message is global.

/// A parameter group number.
pub type Pgn = u32;

/// PGN of the Request (PF 234).
pub const PGN_REQUEST: Pgn = 59904;
/// PGN of Acknowledgement (PF 232).
pub const PGN_ACK: Pgn = 59392;
/// PGN of Address Claimed / Cannot Claim (PF 238).
pub const PGN_ADDRESS_CLAIMED: Pgn = 60928;
/// PGN of TP.CM (PF 236).
pub const PGN_TP_CM: Pgn = 60416;
/// PGN of TP.DT (PF 235).
pub const PGN_TP_DT: Pgn = 60160;
/// Global destination address.
pub const GLOBAL: u8 = 255;
/// The null address, source of Cannot Claim.
pub const NULL_ADDRESS: u8 = 254;

/// A classic CAN 2.0 data frame with either a 29-bit extended identifier (J1939,
/// 29-bit OBD-II) or an 11-bit standard identifier (11-bit OBD-II).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CanFrame {
    /// The 29-bit (when `extended`) or 11-bit (when `!extended`) identifier.
    pub id: u32,
    /// True for a 29-bit extended CAN 2.0B frame, false for an 11-bit standard CAN 2.0A frame.
    pub extended: bool,
    /// Data length (0–8).
    pub len: u8,
    /// Data; bytes past `len` are zero.
    pub data: [u8; 8],
}

impl CanFrame {
    /// A 29-bit extended frame from an identifier and up to 8 data bytes.
    /// Returns `None` when `data` is longer than 8 bytes.
    #[must_use]
    pub fn try_new(id: u32, data: &[u8]) -> Option<Self> {
        if data.len() > 8 {
            return None;
        }
        let mut d = [0u8; 8];
        d[..data.len()].copy_from_slice(data);
        Some(Self {
            id: id & 0x1FFF_FFFF,
            extended: true,
            len: data.len() as u8,
            data: d,
        })
    }

    /// An 11-bit standard CAN 2.0A frame from an identifier and up to 8 data bytes.
    /// Returns `None` when `data` is longer than 8 bytes.
    #[must_use]
    pub fn try_new_standard(id: u32, data: &[u8]) -> Option<Self> {
        if data.len() > 8 {
            return None;
        }
        let mut d = [0u8; 8];
        d[..data.len()].copy_from_slice(data);
        Some(Self {
            id: id & 0x7FF,
            extended: false,
            len: data.len() as u8,
            data: d,
        })
    }

    /// A 29-bit extended frame from a fixed 8-byte buffer and length (clamped to `<= 8`).
    #[must_use]
    pub const fn from_bytes(id: u32, data: [u8; 8], len: u8) -> Self {
        let len = if len <= 8 { len } else { 8 };
        Self {
            id: id & 0x1FFF_FFFF,
            extended: true,
            len,
            data,
        }
    }

    /// An 11-bit standard CAN 2.0A frame from a fixed 8-byte buffer and length (clamped to `<= 8`).
    #[must_use]
    pub const fn from_bytes_standard(id: u32, data: [u8; 8], len: u8) -> Self {
        let len = if len <= 8 { len } else { 8 };
        Self {
            id: id & 0x7FF,
            extended: false,
            len,
            data,
        }
    }

    /// True if this frame uses a 29-bit extended identifier.
    #[must_use]
    pub fn is_extended(&self) -> bool {
        self.extended
    }

    /// The data bytes (clamped to at most 8 bytes).
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.data[..usize::from(self.len.min(8))]
    }

    /// Priority (0–7).
    #[must_use]
    pub fn priority(&self) -> u8 {
        ((self.id >> 26) & 7) as u8
    }

    /// PDU format.
    #[must_use]
    pub fn pf(&self) -> u8 {
        ((self.id >> 16) & 0xFF) as u8
    }

    /// PDU specific.
    #[must_use]
    pub fn ps(&self) -> u8 {
        ((self.id >> 8) & 0xFF) as u8
    }

    /// Source address.
    #[must_use]
    pub fn sa(&self) -> u8 {
        (self.id & 0xFF) as u8
    }

    /// Destination address: PS for PDU1, global for PDU2.
    #[must_use]
    pub fn da(&self) -> u8 {
        if self.pf() < 240 { self.ps() } else { GLOBAL }
    }

    /// The PGN (data page, PF, and PS for PDU2).
    #[must_use]
    pub fn pgn(&self) -> Pgn {
        let dp = (self.id >> 24) & 3;
        let pf = u32::from(self.pf());
        let ps = if pf >= 240 { u32::from(self.ps()) } else { 0 };
        (dp << 16) | (pf << 8) | ps
    }
}

/// The identifier of `pgn` at `priority` from `sa` to `da` (`da` ignored for PDU2).
#[must_use]
pub const fn make_id(priority: u8, pgn: Pgn, da: u8, sa: u8) -> u32 {
    let pf = (pgn >> 8) & 0xFF;
    let base = if pf < 240 {
        (pgn & 0x3FF00) | (da as u32)
    } else {
        pgn & 0x3FFFF
    };
    (((priority & 7) as u32) << 26) | (base << 8) | (sa as u32)
}

/// The 64-bit NAME, fields as laid out in the Kvaser J1939 introduction (sent least
/// significant byte first).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Name {
    /// Identity number (21 bits).
    pub identity: u32,
    /// Manufacturer code (11 bits).
    pub manufacturer: u16,
    /// ECU instance (3 bits).
    pub ecu_instance: u8,
    /// Function instance (5 bits).
    pub function_instance: u8,
    /// Function (8 bits).
    pub function: u8,
    /// Vehicle system (7 bits).
    pub vehicle_system: u8,
    /// Vehicle system instance (4 bits).
    pub vehicle_system_instance: u8,
    /// Industry group (3 bits).
    pub industry_group: u8,
    /// Arbitrary address capable.
    pub arbitrary_address_capable: bool,
}

impl Name {
    /// The NAME as a 64-bit number (bit 0 = identity bit 0); the reserved bit 48 is 0.
    #[must_use]
    pub fn to_u64(&self) -> u64 {
        u64::from(self.identity & 0x1F_FFFF)
            | (u64::from(self.manufacturer & 0x7FF) << 21)
            | (u64::from(self.ecu_instance & 7) << 32)
            | (u64::from(self.function_instance & 0x1F) << 35)
            | (u64::from(self.function) << 40)
            | (u64::from(self.vehicle_system & 0x7F) << 49)
            | (u64::from(self.vehicle_system_instance & 0xF) << 56)
            | (u64::from(self.industry_group & 7) << 60)
            | (u64::from(self.arbitrary_address_capable) << 63)
    }

    /// The fields of a 64-bit NAME.
    #[must_use]
    pub fn from_u64(v: u64) -> Self {
        Self {
            identity: (v & 0x1F_FFFF) as u32,
            manufacturer: ((v >> 21) & 0x7FF) as u16,
            ecu_instance: ((v >> 32) & 7) as u8,
            function_instance: ((v >> 35) & 0x1F) as u8,
            function: ((v >> 40) & 0xFF) as u8,
            vehicle_system: ((v >> 49) & 0x7F) as u8,
            vehicle_system_instance: ((v >> 56) & 0xF) as u8,
            industry_group: ((v >> 60) & 7) as u8,
            arbitrary_address_capable: (v >> 63) & 1 == 1,
        }
    }

    /// The 8 bytes as sent, least significant first.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; 8] {
        self.to_u64().to_le_bytes()
    }
}

#[cfg(test)]
mod tests {
    use super::{Pgn, make_id};

    #[test]
    fn make_id_exhaustive_pdu1_and_pdu2_boundaries() {
        let edges = [0u8, 1, 127, 128, 239, 240, 254, 255];
        for pri in 0u8..16 {
            for dp in 0u32..4 {
                for pf in 0u32..=255 {
                    for &ps in &edges {
                        let pgn: Pgn = (dp << 16) | (pf << 8) | u32::from(ps);
                        for &da in &edges {
                            for &sa in &[0u8, 0x21, 0xF9, 0xFE, 0xFF] {
                                let id = make_id(pri, pgn, da, sa);
                                assert!(id < (1u32 << 29));
                                assert_eq!((id >> 26) & 7, u32::from(pri & 7));
                                assert_eq!((id >> 24) & 3, dp);
                                assert_eq!((id >> 16) & 0xFF, pf);
                                assert_eq!(id & 0xFF, u32::from(sa));
                                let out_ps = (id >> 8) & 0xFF;
                                let decoded_pgn = if pf < 240 {
                                    assert_eq!(out_ps, u32::from(da));
                                    (dp << 16) | (pf << 8)
                                } else {
                                    assert_eq!(out_ps, u32::from(ps));
                                    (dp << 16) | (pf << 8) | u32::from(ps)
                                };
                                assert_eq!(
                                    decoded_pgn,
                                    if pf < 240 {
                                        (dp << 16) | (pf << 8)
                                    } else {
                                        pgn & 0x3_FFFF
                                    }
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
