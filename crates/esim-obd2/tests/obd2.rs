//! Tests for ISO 15765-2 (ISO-TP) transport and SAE J1979 Services 01, 03, 07, and 09
//! over both 11-bit standard and 29-bit extended CAN addressing.

use esim_j1939::{CanFrame, candump_line, parse_candump_line};
use esim_obd2::{Addressing, Dtc, EcuName, LiveData, Node, NodeConfig, VehicleInfo};

/// Reassembles an ISO-TP response from the node, sending Flow Control CTS when a First
/// Frame is emitted and ticking until all Consecutive Frames arrive.
#[allow(clippy::too_many_arguments)]
fn query_obd2(
    node: &mut Node,
    k: &mut u64,
    req_frame: CanFrame,
    fc_id: u32,
    extended: bool,
    data: &LiveData,
    confirmed: &[Dtc],
    pending: &[Dtc],
) -> Vec<u8> {
    let mut tx = Vec::new();
    node.tick(*k, &[req_frame], data, confirmed, pending, &mut tx);
    assert!(!tx.is_empty(), "expected response frame");
    let first = tx[0];
    assert_eq!(first.extended, extended);
    let b = first.bytes();
    match b[0] >> 4 {
        0 => {
            let len = (b[0] & 0x0F) as usize;
            b[1..1 + len].to_vec()
        }
        1 => {
            let total = (usize::from(b[0] & 0x0F) << 8) | usize::from(b[1]);
            let mut out = b[2..8].to_vec();
            let fc = if extended {
                CanFrame::from_bytes(fc_id, [0x30, 0x00, 0x00, 0, 0, 0, 0, 0], 8)
            } else {
                CanFrame::from_bytes_standard(fc_id, [0x30, 0x00, 0x00, 0, 0, 0, 0, 0], 8)
            };
            *k += 1;
            tx.clear();
            node.tick(*k, &[fc], data, confirmed, pending, &mut tx);
            for _ in 0..32 {
                for f in tx.drain(..) {
                    let fb = f.bytes();
                    assert_eq!(fb[0] >> 4, 2, "expected CF frame");
                    let rem = total - out.len();
                    let take = rem.min(7);
                    out.extend_from_slice(&fb[1..1 + take]);
                }
                if out.len() >= total {
                    break;
                }
                *k += 1;
                node.tick(*k, &[], data, confirmed, pending, &mut tx);
            }
            assert_eq!(out.len(), total);
            out
        }
        pci => panic!("unexpected ISO-TP PCI {pci:#x}"),
    }
}

#[test]
fn service_01_live_pids_and_support_bitmask_11bit() {
    let mut node = Node::new(NodeConfig::default());
    let data = LiveData {
        load_pct: Some(50.0),
        ect_c: Some(88.0),
        map_kpa: Some(215.0),
        rpm: Some(1800.0),
        iat_c: Some(42.0),
        bap_kpa: Some(101.0),
        battery_v: Some(13.8),
        eot_c: Some(95.0),
        ..LiveData::default()
    };
    let mut k = 10;
    // Functional request on 0x7DF: Service 01 PID 0x0C (RPM).
    let req = CanFrame::from_bytes_standard(0x7DF, [0x02, 0x01, 0x0C, 0, 0, 0, 0, 0], 8);
    let resp = query_obd2(&mut node, &mut k, req, 0x7E0, false, &data, &[], &[]);
    assert_eq!(resp[0], 0x41);
    assert_eq!(resp[1], 0x0C);
    let rpm_decoded = f64::from(u16::from_be_bytes([resp[2], resp[3]])) / 4.0;
    assert!((rpm_decoded - 1800.0).abs() < 0.5);

    // Multi-PID request (ECT + MAP + RPM) -> 8-byte response triggers ISO-TP multi-frame.
    let multi = CanFrame::from_bytes_standard(0x7E0, [0x04, 0x01, 0x05, 0x0B, 0x0C, 0, 0, 0], 8);
    let resp = query_obd2(&mut node, &mut k, multi, 0x7E0, false, &data, &[], &[]);
    assert_eq!(resp, vec![0x41, 0x05, 128, 0x0B, 215, 0x0C, 0x1C, 0x20]);

    // PID 0x00 support bitmask advertises 0x05 (ECT) and 0x0C (RPM) but not 0x10 (MAF=None).
    let sup = CanFrame::from_bytes_standard(0x7DF, [0x02, 0x01, 0x00, 0, 0, 0, 0, 0], 8);
    let resp = query_obd2(&mut node, &mut k, sup, 0x7E0, false, &data, &[], &[]);
    assert_eq!(resp.len(), 6);
    let mask = u32::from_be_bytes([resp[2], resp[3], resp[4], resp[5]]);
    assert_ne!(mask & (1 << (32 - 0x05)), 0);
    assert_ne!(mask & (1 << (32 - 0x0C)), 0);
    assert_eq!(mask & (1 << (32 - 0x10)), 0);
}

#[test]
fn service_03_07_dtcs_and_service_09_vin_multiframe_29bit() {
    let mut node = Node::new(NodeConfig {
        addressing: Addressing::extended_29bit(),
        info: VehicleInfo::from_strings(
            "1HTMMAAN45H123456",
            "DT466-EPA04-0001",
            EcuName::new("ECM", "NavistarDT466"),
        ),
    });
    let confirmed = vec![
        Dtc::from_j1939(110, 3),       // P0118
        Dtc::from_j1939(102, 4),       // P0107
        Dtc::from_j1939(100, 1),       // P0524
        Dtc::from_j1587(true, 146, 7), // P0405
    ];
    let pending = vec![Dtc::from_j1939(105, 3)]; // P0113
    let data = LiveData::default();
    let mut k = 1;

    // Service 03 with 4 DTCs -> 2 + 8 = 10 bytes (ISO-TP FF + FC + CF).
    let req03 = CanFrame::from_bytes(0x18DB_33F1, [0x01, 0x03, 0, 0, 0, 0, 0, 0], 8);
    let resp03 = query_obd2(
        &mut node,
        &mut k,
        req03,
        0x18DA_00F1,
        true,
        &data,
        &confirmed,
        &pending,
    );
    assert_eq!(resp03[0], 0x43);
    assert_eq!(resp03[1], 4);
    let decoded: Vec<String> = resp03[2..]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&c| Dtc::from_bytes(c).format())
        .collect();
    assert_eq!(decoded, vec!["P0118", "P0107", "P0524", "P0405"]);

    // Service 07 pending DTCs.
    let req07 = CanFrame::from_bytes(0x18DA_00F1, [0x01, 0x07, 0, 0, 0, 0, 0, 0], 8);
    let resp07 = query_obd2(
        &mut node,
        &mut k,
        req07,
        0x18DA_00F1,
        true,
        &data,
        &confirmed,
        &pending,
    );
    assert_eq!(resp07, vec![0x47, 1, 0x01, 0x13]);

    // Service 09 PID 02 (VIN): 20-byte ISO-TP response.
    let req09 = CanFrame::from_bytes(0x18DA_00F1, [0x02, 0x09, 0x02, 0, 0, 0, 0, 0], 8);
    let resp09 = query_obd2(
        &mut node,
        &mut k,
        req09,
        0x18DA_00F1,
        true,
        &data,
        &confirmed,
        &pending,
    );
    assert_eq!(&resp09[..3], &[0x49, 0x02, 0x01]);
    assert_eq!(&resp09[3..], b"1HTMMAAN45H123456");

    // Unsupported service returns NRC 0x11.
    let bad = CanFrame::from_bytes(0x18DA_00F1, [0x01, 0x22, 0, 0, 0, 0, 0, 0], 8);
    let nrc = query_obd2(
        &mut node,
        &mut k,
        bad,
        0x18DA_00F1,
        true,
        &data,
        &confirmed,
        &pending,
    );
    assert_eq!(nrc, vec![0x7F, 0x22, 0x11]);
}

#[test]
fn candump_roundtrips_11bit_standard_and_29bit_extended_frames() {
    let std_frame = CanFrame::try_new_standard(0x7DF, &[0x02, 0x01, 0x0C]).unwrap();
    let ext_frame = CanFrame::try_new(0x18DA_F100, &[0x04, 0x41, 0x0C, 0x1C, 0x20]).unwrap();
    let mut s = String::new();
    candump_line(1_250_000_000, "esim0", &std_frame, &mut s);
    let (t, iface, parsed) = parse_candump_line(&s).expect("parse 11-bit candump");
    assert_eq!(t, 1_250_000_000);
    assert_eq!(iface, "esim0");
    assert_eq!(parsed, std_frame);
    assert!(!parsed.is_extended());
    assert!(s.contains(" 7DF#02010C\n"));

    s.clear();
    candump_line(2_000_000_000, "esim0", &ext_frame, &mut s);
    let (_, _, parsed_ext) = parse_candump_line(&s).expect("parse 29-bit candump");
    assert_eq!(parsed_ext, ext_frame);
    assert!(parsed_ext.is_extended());
}

/// Functional addressing accepts Single Frames only (FF/CF/FC ignored) and suppresses
/// 0x7F NRC 0x11 / 0x12 negative responses while physical requests emit them.
#[test]
fn functional_addressing_sf_only_and_nrc_suppression() {
    let mut node = Node::new(NodeConfig::default());
    let data = LiveData::default();
    let mut tx = Vec::new();

    // FF on functional 0x7DF must be ignored (no FC CTS emitted).
    let func_ff = CanFrame::from_bytes_standard(0x7DF, [0x10, 0x0A, 0x01, 0x0C, 0, 0, 0, 0], 8);
    node.tick(1, &[func_ff], &data, &[], &[], &mut tx);
    assert!(tx.is_empty(), "functional FF must not elicit Flow Control");

    // Unsupported service (0x22) on functional 0x7DF must be suppressed (NRC 0x11).
    let func_bad_sid = CanFrame::from_bytes_standard(0x7DF, [0x01, 0x22, 0, 0, 0, 0, 0, 0], 8);
    node.tick(2, &[func_bad_sid], &data, &[], &[], &mut tx);
    assert!(tx.is_empty(), "functional NRC 0x11 must be suppressed");

    // Unsupported PID (0x01 0x99) on functional 0x7DF must be suppressed (NRC 0x12).
    let func_bad_pid = CanFrame::from_bytes_standard(0x7DF, [0x02, 0x01, 0x99, 0, 0, 0, 0, 0], 8);
    node.tick(3, &[func_bad_pid], &data, &[], &[], &mut tx);
    assert!(tx.is_empty(), "functional NRC 0x12 must be suppressed");

    // Same unsupported PID on physical 0x7E0 MUST emit 0x7F 0x01 0x12.
    let phys_bad_pid = CanFrame::from_bytes_standard(0x7E0, [0x02, 0x01, 0x99, 0, 0, 0, 0, 0], 8);
    let mut k = 4;
    let resp = query_obd2(
        &mut node,
        &mut k,
        phys_bad_pid,
        0x7E0,
        false,
        &data,
        &[],
        &[],
    );
    assert_eq!(resp, vec![0x7F, 0x01, 0x12]);

    // FC sent on functional 0x7DF must NOT advance a physical multi-frame TX waiting for FC!
    let req_vin = CanFrame::from_bytes_standard(0x7E0, [0x02, 0x09, 0x02, 0, 0, 0, 0, 0], 8);
    tx.clear();
    node.tick(20, &[req_vin], &data, &[], &[], &mut tx);
    assert_eq!(tx.len(), 1);
    assert_eq!(tx[0].bytes()[0] >> 4, 1); // FF
    tx.clear();
    let func_fc = CanFrame::from_bytes_standard(0x7DF, [0x30, 0x00, 0x00, 0, 0, 0, 0, 0], 8);
    node.tick(21, &[func_fc], &data, &[], &[], &mut tx);
    assert!(tx.is_empty(), "functional FC must be ignored");
}

/// Reserved STmin uses 127 ms per ISO 15765-2 Table 18, and `tick_ms` scales STmin and
/// N_Bs/N_Cr timeouts accurately.
#[test]
fn reserved_stmin_127ms_and_tick_ms_scaling() {
    // 1. At tick_ms = 1.0, reserved STmin 0x80 paces CFs by 127 ticks (ECUNAME = 23 bytes = FF + 3 CFs).
    let mut node_1ms = Node::new(NodeConfig::default());
    let data = LiveData::default();
    let mut tx = Vec::new();
    let req_ecuname = CanFrame::from_bytes_standard(0x7E0, [0x02, 0x09, 0x0A, 0, 0, 0, 0, 0], 8);
    node_1ms.tick(10, &[req_ecuname], &data, &[], &[], &mut tx);
    assert_eq!(tx.len(), 1); // FF

    // Send FC with BS = 0 and reserved STmin = 0x80 -> must map to 127 ticks.
    let fc_reserved = CanFrame::from_bytes_standard(0x7E0, [0x30, 0x00, 0x80, 0, 0, 0, 0, 0], 8);
    let mut cf_ticks = Vec::new();
    for k in 11..=300u64 {
        tx.clear();
        let rx: &[CanFrame] = if k == 11 {
            std::slice::from_ref(&fc_reserved)
        } else {
            &[]
        };
        node_1ms.tick(k, rx, &data, &[], &[], &mut tx);
        for f in &tx {
            if f.bytes()[0] >> 4 == 2 {
                cf_ticks.push(k);
            }
        }
    }
    assert_eq!(cf_ticks, vec![11, 138, 265]);

    // 2. At tick_ms = 10.0, reserved STmin 0xFF (127 ms) paces by ceil(127/10) = 13 ticks,
    // and WaitFc timeout (1000 ms) expires after 100 ticks.
    let mut node_10ms = Node::with_tick_ms(NodeConfig::default(), 10.0);
    tx.clear();
    node_10ms.tick(10, &[req_ecuname], &data, &[], &[], &mut tx);
    assert_eq!(tx.len(), 1);
    let fc_ff = CanFrame::from_bytes_standard(0x7E0, [0x30, 0x00, 0xFF, 0, 0, 0, 0, 0], 8);
    let mut cf_ticks_10ms = Vec::new();
    for k in 11..=60u64 {
        tx.clear();
        let rx: &[CanFrame] = if k == 11 {
            std::slice::from_ref(&fc_ff)
        } else {
            &[]
        };
        node_10ms.tick(k, rx, &data, &[], &[], &mut tx);
        for f in &tx {
            if f.bytes()[0] >> 4 == 2 {
                cf_ticks_10ms.push(k);
            }
        }
    }
    assert_eq!(cf_ticks_10ms, vec![11, 24, 37]);

    // Timeout test at tick_ms = 10.0: FF at tick 100 -> WaitFc expires at tick 200 (1000 ms).
    tx.clear();
    node_10ms.tick(100, &[req_ecuname], &data, &[], &[], &mut tx);
    assert_eq!(tx.len(), 1);
    node_10ms.tick(200, &[], &data, &[], &[], &mut tx);
    tx.clear();
    let fc_late = CanFrame::from_bytes_standard(0x7E0, [0x30, 0x00, 0x00, 0, 0, 0, 0, 0], 8);
    node_10ms.tick(201, &[fc_late], &data, &[], &[], &mut tx);
    assert!(
        tx.is_empty(),
        "WaitFc must time out after 1000 ms (100 ticks at 10 ms)"
    );
}

/// Safe `Dtc::parse`, no orphan bytes on buffer truncation, PID `0x01` + dynamic
/// `0x20`/`0x40` support masks, and 5-bit FMI preservation.
#[test]
fn j1979_dtc_parse_pid01_dynamic_masks_truncation_and_fmi() {
    use esim_obd2::j1979;

    // H10.3: UTF-8 and '+' signs do not panic or parse.
    assert_eq!(Dtc::parse("P\u{00e9}00"), None);
    assert_eq!(Dtc::parse("P0+12"), None);
    assert_eq!(Dtc::parse("P+012"), None);
    assert_eq!(Dtc::parse("P0118"), Some(Dtc(0x0118)));

    // H10.4: No orphan PID bytes on short output buffers in Service 0x01 or Service 0x09 0x00.
    let data = LiveData {
        ect_c: Some(88.0),
        rpm: Some(1800.0),
        ..LiveData::default()
    };
    let info = VehicleInfo::default();
    let mut short = [0xAAu8; 5];
    // 0x41 (1) + 0x05 + val (2) = 3 bytes; 0x0C needs 3 bytes (total 6 > 5) -> must NOT write orphan 0x0C.
    let n = j1979::handle_request(&[0x01, 0x05, 0x0C], &data, &[], &[], &info, &mut short);
    assert_eq!(n, 3);
    assert_eq!(&short[..n], &[0x41, 0x05, 128]);
    assert_eq!(short[3], 0xAA);
    // Service 0x09 0x00 requires 6 bytes; with 5-byte buffer returns NRC 0x13 cleanly.
    let n9 = j1979::handle_request(&[0x09, 0x00], &data, &[], &[], &info, &mut short);
    assert_eq!(n9, 3);
    assert_eq!(&short[..3], &[0x7F, 0x09, 0x13]);

    // H10.5: PID 0x01 reports MIL + confirmed DTC count + diesel monitor status;
    // empty LiveData does NOT falsely advertise 0x20 / 0x40.
    let empty = LiveData::default();
    let mut buf = [0u8; 32];
    let n_sup = j1979::handle_request(&[0x01, 0x00], &empty, &[], &[], &info, &mut buf);
    assert_eq!(n_sup, 6);
    let mask00 = u32::from_be_bytes([buf[2], buf[3], buf[4], buf[5]]);
    assert_ne!(mask00 & (1 << 31), 0, "PID 0x01 must be advertised");
    assert_eq!(
        mask00 & 1,
        0,
        "PID 0x20 bit must be 0 when no >0x20 PIDs exist"
    );
    let n20 = j1979::handle_request(&[0x01, 0x20], &empty, &[], &[], &info, &mut buf);
    assert_eq!(&buf[..n20], &[0x7F, 0x01, 0x12]);

    // SAE J1979 Service 09 InfoType 0A: acronym padded to 4 bytes, '-' at byte index 4,
    // name from byte 5 padded with 0x00; the parser lays out the same bytes and rejects
    // names that cannot be laid out without truncation.
    assert_eq!(&info.ecuname.as_bytes()[..5], b"ECM -");
    assert_eq!(&info.ecuname.as_bytes()[5..18], b"EngineControl");
    assert_eq!(&info.ecuname.as_bytes()[18..], &[0, 0]);
    assert_eq!(EcuName::parse("ECM-EngineControl"), Some(info.ecuname));
    assert_eq!(
        EcuName::parse("ECU1-EngineControl").map(|n| n.as_bytes()[4]),
        Some(b'-')
    );
    for bad in [
        "DEERE-4045-ECU",
        "ECM",
        "-Engine",
        "ECM-",
        "ECM-ThisNameIsTooLong1",
    ] {
        assert_eq!(EcuName::parse(bad), None, "{bad}");
    }

    let non_emission_only = [Dtc::from_j1939(100, 1)]; // low oil pressure (engine protection)
    let n01_prot = j1979::handle_request(
        &[0x01, 0x01],
        &empty,
        &non_emission_only,
        &[],
        &info,
        &mut buf,
    );
    assert_eq!(n01_prot, 6);
    assert_eq!(
        buf[2], 0x00,
        "non-emission protection fault must not light MIL"
    );

    let dtcs = [
        Dtc::from_j1939(110, 3), // P0118 (emission-related)
        Dtc::from_j1939(102, 4), // P0107 (emission-related)
        Dtc::from_j1939(100, 1), // P0524 (non-emission protection)
    ];
    let n01_clear = j1979::handle_request(&[0x01, 0x01], &empty, &[], &[], &info, &mut buf);
    assert_eq!(n01_clear, 6);
    assert_eq!(buf[2], 0x00); // MIL off, 0 DTCs
    assert_ne!(buf[3] & 0x08, 0); // compression ignition (diesel) bit set

    let n01_set = j1979::handle_request(&[0x01, 0x01], &empty, &dtcs, &[], &info, &mut buf);
    assert_eq!(n01_set, 6);
    assert_eq!(buf[2], 0x80 | 2); // MIL on, 2 confirmed emission-related DTCs

    // H10.6: 5-bit FMI preservation and exact SPN fold golden checks in fallback_p1xxx.
    let mut codes = std::collections::BTreeSet::new();
    for fmi in 0..32u8 {
        let dtc = Dtc::from_j1939(5000, fmi);
        assert_eq!(Dtc::parse(&dtc.format()), Some(dtc));
        assert!(
            codes.insert(dtc),
            "FMI {fmi} collided in Dtc::from_j1939 fallback"
        );
    }
    assert_eq!(codes.len(), 32);
    // Exact SPN XOR fold across all three 7-bit bands (bits 0..7, 7..14, 14..19) and FMI mask.
    assert_eq!(
        esim_obd2::j2012::fallback_p1xxx(0x0001_55AA, 0x25),
        0x1000
            | (((0x0001_55AAu32 ^ (0x0001_55AAu32 >> 7) ^ (0x0001_55AAu32 >> 14)) as u16 & 0x7F)
                << 5)
            | 0x05
    );
    assert_ne!(
        esim_obd2::j2012::fallback_p1xxx(0x0000_0080, 0),
        esim_obd2::j2012::fallback_p1xxx(0x0000_0000, 0)
    );
    assert_ne!(
        esim_obd2::j2012::fallback_p1xxx(0x0000_4000, 0),
        esim_obd2::j2012::fallback_p1xxx(0x0000_0000, 0)
    );
    assert_eq!(
        esim_obd2::j2012::fallback_p1xxx(0x0000_0081, 0),
        esim_obd2::j2012::fallback_p1xxx(0x0000_0000, 0),
        "bits 0 and 7 must XOR-cancel to distinguish ^ from | and &"
    );
    assert_eq!(
        esim_obd2::j2012::fallback_p1xxx(0x0000_4001, 0),
        esim_obd2::j2012::fallback_p1xxx(0x0000_0000, 0),
        "bits 0 and 14 must XOR-cancel to distinguish ^ from | and &"
    );
}

#[test]
fn cam_vs_crank_spn_mapping_and_service_04_clear() {
    // SPN 636 (camshaft / pump position) -> P0340; SPN 637 (crankshaft timing) -> P0335;
    // SPN 190 overspeed -> P0219, other FMIs -> P0335.
    assert_eq!(Dtc::from_j1939(636, 8).format(), "P0340");
    assert_eq!(Dtc::from_j1939(636, 2).format(), "P0340");
    assert_eq!(Dtc::from_j1939(637, 8).format(), "P0335");
    assert_eq!(Dtc::from_j1939(190, 0).format(), "P0219");
    assert_eq!(Dtc::from_j1939(190, 2).format(), "P0335");

    let mut node = Node::new(NodeConfig::default());
    let data = LiveData::default();
    let mut k = 1;
    assert!(!node.take_clear_requested());

    // Malformed Service 04 (extra payload byte) returns NRC 0x13 without latching clear.
    let bad04 = CanFrame::from_bytes_standard(0x7E0, [0x02, 0x04, 0x00, 0, 0, 0, 0, 0], 8);
    let resp_bad = query_obd2(&mut node, &mut k, bad04, 0x7E0, false, &data, &[], &[]);
    assert_eq!(resp_bad, vec![0x7F, 0x04, 0x13]);
    assert!(!node.take_clear_requested());

    // Valid Service 04 returns 0x44 and latches clear_requested once.
    let req04 = CanFrame::from_bytes_standard(0x7DF, [0x01, 0x04, 0, 0, 0, 0, 0, 0], 8);
    let resp04 = query_obd2(&mut node, &mut k, req04, 0x7E0, false, &data, &[], &[]);
    assert_eq!(resp04, vec![0x44]);
    assert!(node.take_clear_requested());
    assert!(!node.take_clear_requested());

    // Golden SAE J2012 codes for representative catalogued SPNs (fallback aliasing across
    // each engine's full catalogue is checked in esim-run's `catalogued_j1939_*` test).
    for (spn, fmi, expected) in [
        (110, 3, "P0118"),
        (105, 3, "P0113"),
        (102, 3, "P0108"),
        (108, 3, "P2229"),
        (100, 4, "P0522"),
        (175, 3, "P0198"),
        (174, 3, "P0183"),
        (91, 3, "P0123"),
        (190, 0, "P0219"),
        (637, 8, "P0335"),
        (636, 8, "P0340"),
        (168, 4, "P0562"),
        (157, 3, "P0193"),
        (1347, 7, "P0089"),
        (2791, 7, "P0401"),
        (412, 16, "P040D"),
        (1209, 3, "P0473"),
        (3464, 7, "P0475"),
        (3251, 0, "P2453"),
        (3719, 0, "P2463"),
        (3246, 0, "P2428"),
        (641, 7, "P0045"),
        (97, 16, "P2269"),
        (1136, 0, "P0669"),
        (1231, 9, "U0100"),
        (3509, 4, "P0641"),
        (3510, 4, "P0651"),
        (3511, 4, "P0697"),
        (1569, 31, "P3000"),
        (651, 5, "P0201"),
    ] {
        let dtc = Dtc::from_j1939(spn, fmi);
        assert_eq!(dtc.format(), expected, "SPN {spn} FMI {fmi}");
    }
}
