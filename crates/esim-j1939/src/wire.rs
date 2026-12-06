//! Pure SAE J1939-71 / J1939-73 wire bit-packing primitives (no external or crate
//! dependencies).

/// The largest valid raw value of a parameter of `bits` bits: 250, 64 255 and
/// 4 211 081 215 for 1, 2 and 4 bytes (the J1939 valid ranges `00–FA`, `0000–FAFF`,
/// `00000000–FAFFFFFF`); for sub-byte fields (2–7 bits), excludes both the Error
/// (`all ones - 1`) and Not Available (`all ones`) patterns per SAE J1939-71 Table 1.
#[must_use]
pub const fn raw_max(bits: u8) -> u64 {
    if bits <= 1 {
        0
    } else if bits < 8 {
        (1u64 << bits) - 3
    } else if bits == 8 {
        0xFA
    } else if bits == 16 {
        0xFAFF
    } else if bits == 24 {
        0xFA_FFFF
    } else if bits == 32 {
        0xFAFF_FFFF
    } else if bits < 64 {
        (1u64 << bits) - 1
    } else {
        u64::MAX
    }
}

/// The four bytes of a DTC, conversion method 0: SPN bits 1–8, 9–16, then SPN bits 17–19
/// in bits 8–6 with the FMI in bits 5–1, then CM = 0 in bit 8 and the occurrence count
/// (0–126) in bits 7–1.
#[must_use]
pub const fn dtc_bytes(spn: u32, fmi: u8, oc: u8) -> [u8; 4] {
    let oc_clamped = if oc < 126 { oc } else { 126 };
    [
        (spn & 0xFF) as u8,
        ((spn >> 8) & 0xFF) as u8,
        ((((spn >> 16) & 7) as u8) << 5) | (fmi & 0x1F),
        oc_clamped & 0x7F,
    ]
}

/// The DM1/DM2 lamp byte: bits 8–7 malfunction lamp, 6–5 red stop lamp, 4–3 amber warning
/// lamp, 2–1 protect lamp, each a 2-bit state (`00` off, `01` on, `11` not available).
#[must_use]
pub const fn lamp_byte(mil: u8, rsl: u8, awl: u8, protect: u8) -> u8 {
    ((mil & 3) << 6) | ((rsl & 3) << 4) | ((awl & 3) << 2) | (protect & 3)
}

#[cfg(test)]
mod tests {
    use super::raw_max;

    #[test]
    fn raw_max_exhaustive_u8() {
        for bits in 0u8..=255 {
            let r = raw_max(bits);
            if bits <= 1 {
                assert_eq!(r, 0, "bits={bits}");
            } else if bits < 8 {
                assert_eq!(r + 3, 1u64 << bits, "bits={bits}");
            } else if bits == 8 {
                assert_eq!(r, 250);
            } else if bits == 16 {
                assert_eq!(r, 64_255);
            } else if bits == 24 {
                assert_eq!(r, 16_449_535);
            } else if bits == 32 {
                assert_eq!(r, 4_211_081_215);
            } else if bits < 64 {
                assert_eq!(r + 1, 1u64 << bits, "bits={bits}");
            } else {
                assert_eq!(r, u64::MAX, "bits={bits}");
            }
            if bits < 64 {
                assert!(r < (1u64 << bits), "bits={bits}");
            }
        }
    }
}
