//! Property-based tests for `esim-j1939`: 29-bit CAN ID bijection, 64-bit NAME round-trip,
//! DTC bit-packing, and parameter encoding invariants.

use esim_j1939::{
    CanFrame, EncodeState, Name, ParamLayout,
    codec::raw_max,
    dtc_bytes, encode_param,
    id::{GLOBAL, make_id},
    layout::Unit,
    parse_candump_line,
};
use proptest::prelude::*;

proptest! {
    #[test]
    fn can_id_pdu1_round_trips_bijectively(
        priority in 0u8..=7,
        dp in 0u32..=3,
        pf in 0u32..240,
        da in any::<u8>(),
        sa in any::<u8>(),
    ) {
        let pgn = (dp << 16) | (pf << 8);
        let id = make_id(priority, pgn, da, sa);
        prop_assert!(id <= 0x1FFF_FFFF);
        let frame = CanFrame::from_bytes(id, [0; 8], 0);
        prop_assert_eq!(frame.priority(), priority);
        prop_assert_eq!(frame.pgn(), pgn);
        prop_assert_eq!(frame.da(), da);
        prop_assert_eq!(frame.sa(), sa);
    }

    #[test]
    fn can_id_pdu2_round_trips_and_ignores_da(
        priority in 0u8..=7,
        dp in 0u32..=3,
        pf in 240u32..=255,
        ps in 0u32..=255,
        da1 in any::<u8>(),
        da2 in any::<u8>(),
        sa in any::<u8>(),
    ) {
        let pgn = (dp << 16) | (pf << 8) | ps;
        let id1 = make_id(priority, pgn, da1, sa);
        let id2 = make_id(priority, pgn, da2, sa);
        prop_assert_eq!(id1, id2);
        let frame = CanFrame::from_bytes(id1, [0; 8], 0);
        prop_assert_eq!(frame.priority(), priority);
        prop_assert_eq!(frame.pgn(), pgn);
        prop_assert_eq!(frame.da(), GLOBAL);
        prop_assert_eq!(frame.sa(), sa);
    }

    #[test]
    fn name_64bit_round_trips_all_fields(
        identity in 0u32..=0x1F_FFFF,
        manufacturer in 0u16..=0x7FF,
        ecu_instance in 0u8..=7,
        function_instance in 0u8..=31,
        function in any::<u8>(),
        vehicle_system in 0u8..=127,
        vehicle_system_instance in 0u8..=15,
        industry_group in 0u8..=7,
        arbitrary_address_capable in any::<bool>(),
    ) {
        let n = Name {
            identity,
            manufacturer,
            ecu_instance,
            function_instance,
            function,
            vehicle_system,
            vehicle_system_instance,
            industry_group,
            arbitrary_address_capable,
        };
        let decoded = Name::from_u64(u64::from_le_bytes(n.to_bytes()));
        prop_assert_eq!(decoded, n);
        // Reserved bit 48 must always be 0.
        prop_assert_eq!((n.to_u64() >> 48) & 1, 0);
    }

    #[test]
    fn dtc_bytes_round_trip_spn_fmi_and_capped_oc(
        spn in 0u32..=0x7_FFFF,
        fmi in 0u8..=31,
        oc in any::<u8>(),
    ) {
        let b = dtc_bytes(spn, fmi, oc);
        let spn_out = u32::from(b[0]) | (u32::from(b[1]) << 8) | (u32::from(b[2] >> 5) << 16);
        let fmi_out = b[2] & 0x1F;
        let cm_bit = b[3] >> 7;
        let oc_out = b[3] & 0x7F;
        prop_assert_eq!(spn_out, spn);
        prop_assert_eq!(fmi_out, fmi);
        prop_assert_eq!(cm_bit, 0);
        prop_assert_eq!(oc_out, oc.min(126));
    }

    #[test]
    fn encode_param_leaves_other_bytes_untouched_and_respects_flags(
        sentinel in any::<[u8; 8]>(),
        val in -1.0e5f64..1.0e5,
        available in any::<bool>(),
        error in any::<bool>(),
    ) {
        let layout = ParamLayout {
            spn: 190,
            byte: 4,
            bit: 1,
            bits: 16,
            resolution: 0.125,
            offset: 0.0,
            unit: Unit::Rpm,
        };
        let mut out = sentinel;
        let (raw, state) = encode_param(&layout, val, available, error, &mut out);
        // Bytes outside [3, 4] (1-based bytes 4..=5) must be unchanged.
        prop_assert_eq!(&out[..3], &sentinel[..3]);
        prop_assert_eq!(&out[5..], &sentinel[5..]);
        let written = u64::from(u16::from_le_bytes([out[3], out[4]]));
        prop_assert_eq!(written, raw);
        if !available {
            prop_assert_eq!(state, EncodeState::NotAvailable);
            prop_assert_eq!(raw, 0xFFFF);
        } else if error {
            prop_assert_eq!(state, EncodeState::Error);
            prop_assert_eq!(raw, 0xFE00);
        } else {
            prop_assert!(raw <= 0xFAFF);
        }
    }

    #[test]
    fn parse_candump_line_never_panics_on_arbitrary_utf8(s in "\\PC{0,64}") {
        if let Some((_, _, f)) = parse_candump_line(&s) {
            prop_assert!(f.bytes().len() <= 8);
            if f.extended {
                prop_assert!(f.id <= 0x1FFF_FFFF);
            } else {
                prop_assert!(f.id <= 0x7FF);
            }
        }
    }

    #[test]
    fn sub_byte_raw_max_never_collides_with_error_or_na(bits in 2u8..8) {
        let ones = (1u64 << bits) - 1;
        let err = ones - 1;
        let max = raw_max(bits);
        prop_assert!(max < err);
        prop_assert!(err < ones);
    }

    #[test]
    fn wire_lamp_byte_packs_all_four_two_bit_fields(
        mil in 0u8..=3,
        rsl in 0u8..=3,
        awl in 0u8..=3,
        pl in 0u8..=3,
    ) {
        let b = esim_j1939::wire::lamp_byte(mil, rsl, awl, pl);
        prop_assert_eq!((b >> 6) & 3, mil);
        prop_assert_eq!((b >> 4) & 3, rsl);
        prop_assert_eq!((b >> 2) & 3, awl);
        prop_assert_eq!(b & 3, pl);
    }
}

#[test]
fn raw_max_multi_word_and_boundary_bit_widths() {
    assert_eq!(raw_max(8), 0xFA);
    assert_eq!(raw_max(16), 0xFAFF);
    assert_eq!(raw_max(24), 0x00FA_FFFF);
    assert_eq!(raw_max(32), 0xFAFF_FFFF);
    assert_eq!(raw_max(33), (1u64 << 33) - 1);
    assert_eq!(raw_max(40), (1u64 << 40) - 1);
    assert_eq!(raw_max(63), (1u64 << 63) - 1);
    assert_eq!(raw_max(64), u64::MAX);
}
