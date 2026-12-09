//! Pure SAE J2012 DTC bit-packing primitives (no external or crate dependencies).

/// Deterministic manufacturer-specific `P1xxx` SAE J2012 fallback hash for unmapped
/// arbitrary J1939 `(spn, fmi)` pairs, preserving all 5 FMI bits (`0..=31`) in bits `4..=0`
/// and folding the 19-bit SPN across bits `11..=5` while fixing the top nibble to `0x1`.
///
/// Note: because `P1xxx` leaves 7 bits after the 5-bit FMI, distinct arbitrary 19-bit SPNs
/// can collide under this fallback. Catalogued DTCs without an explicit code in
/// `Dtc::explicit_j1939` are checked not to alias another SPN of the same engine by
/// `esim-run`'s `catalogued_j1939_fallback_codes_do_not_alias_other_spns`.
#[must_use]
pub const fn fallback_p1xxx(spn: u32, fmi: u8) -> u16 {
    let spn_fold = ((spn ^ (spn >> 7) ^ (spn >> 14)) & 0x7F) as u16;
    0x1000 | (spn_fold << 5) | ((fmi & 0x1F) as u16)
}

/// Deterministic manufacturer-specific `P1xxx` SAE J2012 fallback code for unmapped J1587
/// `(sid, fmi)` pairs. Keeps every unmapped SID strictly in `P1xxx` (`0x1000..=0x1FFF`,
/// never spoofing SAE generic `P2xxx` codes), preserves all 5 FMI bits (`0..=31`), and mixes
/// bit 7 of the 8-bit SID across bits `11..=5` so decimal-modulo collisions (e.g. SID 12 vs
/// SID 112) cannot occur.
#[must_use]
pub const fn fallback_j1587_sid_p1xxx(sid: u8, fmi: u8) -> u16 {
    let s = sid as u16;
    let sid_fold = (s ^ ((s >> 7) * 0x55)) & 0x7F;
    0x1000 | (sid_fold << 5) | ((fmi & 0x1F) as u16)
}

#[cfg(test)]
mod tests {
    use super::{fallback_j1587_sid_p1xxx, fallback_p1xxx};

    #[test]
    fn fallback_p1xxx_exhaustive_19bit_spn_and_u8_fmi() {
        for spn in 0u32..(1u32 << 19) {
            for fmi in [0u8, 1, 15, 31, 32, 255] {
                let code = fallback_p1xxx(spn, fmi);
                assert!((0x1000..0x2000).contains(&code));
                assert_eq!((code >> 14) & 3, 0);
                assert_eq!((code >> 12) & 3, 1);
                assert_eq!(code & 0x1F, u16::from(fmi & 0x1F));
                let expected_fold = ((spn ^ (spn >> 7) ^ (spn >> 14)) & 0x7F) as u16;
                assert_eq!((code >> 5) & 0x7F, expected_fold);
            }
        }
        for fmi in 0u8..=255 {
            for spn in [0u32, 1, 100, 110, 524_287, u32::MAX] {
                let code = fallback_p1xxx(spn, fmi);
                assert!((0x1000..0x2000).contains(&code));
                assert_eq!(code & 0x1F, u16::from(fmi & 0x1F));
            }
        }
    }

    #[test]
    fn fallback_j1587_sid_p1xxx_exhaustive_sid_and_fmi() {
        for sid in 0u8..=255 {
            for fmi in 0u8..=255 {
                let code = fallback_j1587_sid_p1xxx(sid, fmi);
                assert!((0x1000..0x2000).contains(&code));
                assert_eq!((code >> 12) & 0xF, 1);
                assert_eq!(code & 0x1F, u16::from(fmi & 0x1F));
            }
        }
    }
}
