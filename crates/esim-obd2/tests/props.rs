//! Property-based tests and malformed wire-frame fuzzing for `esim-obd2`:
//! SAE J2012 DTC round-trips, UTF-8 parse hardening, 5-bit J1939 FMI fallback preservation,
//! ISO 15765-2 (ISO-TP) segmentation/reassembly invariants, and arbitrary wire-frame fuzzing.

use std::collections::BTreeSet;

use esim_j1939::CanFrame;
use esim_obd2::{
    Addressing, Dtc, IsoTp, LiveData, MAX_PDU, Node, NodeConfig, RxKind, VehicleInfo, j1979,
};
use proptest::prelude::*;

proptest! {
    #[test]
    fn dtc_format_parse_and_bytes_round_trip(raw in any::<u16>()) {
        let dtc = Dtc(raw);
        prop_assert_eq!(Dtc::from_bytes(dtc.to_bytes()), dtc);
        let text = dtc.format();
        prop_assert_eq!(text.len(), 5);
        prop_assert_eq!(Dtc::parse(&text), Some(dtc));
    }

    #[test]
    fn dtc_parse_never_panics_on_arbitrary_utf8(s in "\\PC{0,32}") {
        if let Some(dtc) = Dtc::parse(&s) {
            prop_assert_eq!(Dtc::parse(&dtc.format()), Some(dtc));
        }
    }

    #[test]
    fn from_j1939_fallback_preserves_all_32_fmis_for_unmapped_spn(spn in 10_000u32..500_000) {
        let mut seen = BTreeSet::new();
        for fmi in 0..32u8 {
            let dtc = Dtc::from_j1939(spn, fmi);
            let formatted = dtc.format();
            prop_assert!(
                formatted.starts_with("P1"),
                "fallback DTC for SPN {spn} FMI {fmi} must stay in manufacturer P1xxx range, got {formatted}"
            );
            prop_assert!((0x1000..=0x1FFF).contains(&dtc.0));
            prop_assert_eq!(Dtc::parse(&formatted), Some(dtc));
            prop_assert!(seen.insert(dtc));
        }
        prop_assert_eq!(seen.len(), 32);
    }

    #[test]
    fn isotp_round_trips_arbitrary_pdu_with_flow_control(
        extended in any::<bool>(),
        pdu in prop::collection::vec(any::<u8>(), 1..=MAX_PDU),
        block_size in prop_oneof![Just(0u8), 1u8..=4],
        st_min in prop_oneof![Just(0u8), 1u8..=5, Just(0xF1u8), Just(0x80u8)],
        tick_ms in prop_oneof![Just(1.0f64), Just(5.0), Just(10.0)],
    ) {
        let addr = if extended {
            Addressing::extended_29bit()
        } else {
            Addressing::standard_11bit()
        };
        let phys_rx = match addr {
            Addressing::Standard11 { phys_rx, .. } | Addressing::Extended29 { phys_rx, .. } => phys_rx,
        };
        // Transmit from `sender` and manually reassemble on client side.
        let mut sender = IsoTp::with_tick_ms(addr, tick_ms);
        let mut tx = Vec::new();
        sender.start_tx(0, &pdu, &mut tx);
        prop_assert_eq!(tx.len(), 1);
        let first = tx.pop().unwrap();
        prop_assert_eq!(first.extended, extended);
        let fb = first.bytes();
        let mut got = Vec::new();
        if pdu.len() <= 7 {
            prop_assert_eq!(fb[0] >> 4, 0);
            let len = usize::from(fb[0] & 0x0F);
            prop_assert_eq!(len, pdu.len());
            got.extend_from_slice(&fb[1..1 + len]);
        } else {
            prop_assert_eq!(fb[0] >> 4, 1);
            let total = (usize::from(fb[0] & 0x0F) << 8) | usize::from(fb[1]);
            prop_assert_eq!(total, pdu.len());
            got.extend_from_slice(&fb[2..8]);
            let fc_frame = if extended {
                CanFrame::from_bytes(phys_rx, [0x30, block_size, st_min, 0, 0, 0, 0, 0], 8)
            } else {
                CanFrame::from_bytes_standard(phys_rx, [0x30, block_size, st_min, 0, 0, 0, 0, 0], 8)
            };
            let mut k = 1u64;
            let mut block_got = 0u8;
            let _ = sender.on_frame(k, &fc_frame, &mut tx);
            let mut expected_seq = 1u8;
            let step_limit = 10_000u64;
            let mut fc_out = Vec::new();
            while got.len() < total && k < step_limit {
                tx.clear();
                sender.tick(k, &mut tx);
                for f in &tx {
                    let b = f.bytes();
                    prop_assert_eq!(b[0] >> 4, 2);
                    prop_assert_eq!(b[0] & 0x0F, expected_seq);
                    expected_seq = (expected_seq + 1) & 0x0F;
                    let rem = total - got.len();
                    let take = rem.min(7);
                    got.extend_from_slice(&b[1..1 + take]);
                    block_got = block_got.saturating_add(1);
                    if got.len() < total && block_size > 0 && block_got >= block_size {
                        block_got = 0;
                        fc_out.clear();
                        let _ = sender.on_frame(k, &fc_frame, &mut fc_out);
                    }
                }
                k += 1;
            }
        }
        prop_assert_eq!(got, pdu);
    }

    #[test]
    fn malformed_wire_frames_never_panic_and_respect_functional_rules(
        extended in any::<bool>(),
        frames in prop::collection::vec(
            (any::<u8>(), any::<u8>(), prop::collection::vec(any::<u8>(), 0..=8)),
            1..48,
        ),
    ) {
        let addr = if extended {
            Addressing::extended_29bit()
        } else {
            Addressing::standard_11bit()
        };
        let (func_id, phys_id) = match addr {
            Addressing::Standard11 { func_rx, phys_rx, .. }
            | Addressing::Extended29 { func_rx, phys_rx, .. } => (func_rx, phys_rx),
        };
        let mut node = Node::new(NodeConfig {
            addressing: addr,
            info: VehicleInfo::default(),
        });
        let data = LiveData {
            rpm: Some(1500.0),
            ect_c: Some(85.0),
            ..LiveData::default()
        };
        let confirmed = [Dtc::from_j1939(110, 3)];
        let pending = [Dtc::from_j1939(105, 3)];
        let mut tx = Vec::new();

        for (step, (target_sel, raw_len, payload)) in frames.into_iter().enumerate() {
            let id = match target_sel % 3 {
                0 => func_id,
                1 => phys_id,
                _ => phys_id ^ 0x0F,
            };
            let mut f = if extended {
                CanFrame::try_new(id, &payload).expect("payload len <= 8")
            } else {
                CanFrame::try_new_standard(id, &payload).expect("payload len <= 8")
            };
            // Exercise malformed DLCs beyond 8 on a subset of frames.
            if target_sel & 0x80 != 0 {
                f.len = raw_len;
            }
            tx.clear();
            node.tick(step as u64, &[f], &data, &confirmed, &pending, &mut tx);
            for out_f in &tx {
                prop_assert!(out_f.bytes().len() <= 8);
                prop_assert_eq!(out_f.extended, extended);
                // If this frame was purely a functional request and no prior multi-frame TX
                // was active, we never expect a Flow Control frame from functional FF.
                if id == func_id && !payload.is_empty() && (payload[0] >> 4) == 1 {
                    prop_assert_ne!(out_f.bytes()[0] >> 4, 3);
                }
            }
        }
    }

    #[test]
    fn j1979_handle_request_never_panics_for_any_req_and_buffer_size(
        req in prop::collection::vec(any::<u8>(), 0..=16),
        out_len in 0usize..=64,
        functional in any::<bool>(),
    ) {
        let data = LiveData {
            load_pct: Some(50.0),
            ect_c: Some(90.0),
            map_kpa: Some(200.0),
            rpm: Some(1800.0),
            iat_c: Some(40.0),
            maf_g_per_s: Some(120.0),
            throttle_pct: Some(60.0),
            rail_p_kpa: Some(120_000.0),
            bap_kpa: Some(100.0),
            battery_v: Some(13.8),
            eot_c: Some(95.0),
        };
        let confirmed = [Dtc::from_j1939(110, 3), Dtc::from_j1939(102, 4)];
        let pending = [Dtc::from_j1939(105, 3)];
        let info = VehicleInfo::default();
        let mut out = vec![0u8; out_len];
        let kind = if functional {
            RxKind::Functional
        } else {
            RxKind::Physical
        };
        let n = j1979::handle_request_addressed(
            &req,
            kind,
            &data,
            &confirmed,
            &pending,
            &info,
            &mut out,
        );
        prop_assert!(n <= out_len);
        if functional && n >= 3 && out[0] == j1979::SID_NEGATIVE_RESPONSE {
            prop_assert_ne!(out[2], j1979::NRC_SERVICE_NOT_SUPPORTED);
            prop_assert_ne!(out[2], j1979::NRC_SUBFUNCTION_NOT_SUPPORTED);
        }
    }
}
