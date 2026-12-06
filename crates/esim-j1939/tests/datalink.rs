//! Datalink encoding and protocol tests DL1–DL12 of the sensors design (Section 13.3),
//! on the design's reference message set (`tests/fixtures/design-reference-set.toml`, the
//! Engine 1 set of Section 7 before the assumption audit), on which the design's worked
//! examples are computed. The audited Deere set is tested in `deere_set.rs`.

use std::f64::consts::PI;

use esim_j1939::bus::{BIT_NS, stuff_bits};
use esim_j1939::id::make_id;
use esim_j1939::layout::{GroupKind, Unit};
use esim_j1939::{
    BusModel, CanFrame, DtcEntry, EncodeState, GroupFault, Lamps, MessageSet, Name, Node,
    NodeConfig, NodeEvent, NodeOutput, ParamLayout, Published, TxFrame, ValueStatus, candump_line,
    dtc_bytes, encode_param, frame_bits, parse_candump_line,
};

const QUANTITIES: [&str; 24] = [
    "engine_speed",
    "torque_mode",
    "demand_torque",
    "actual_torque",
    "accelerator",
    "load",
    "friction_torque",
    "desired_speed",
    "coolant_temperature",
    "fuel_temperature",
    "oil_temperature",
    "fuel_delivery_pressure",
    "oil_pressure",
    "boost_pressure",
    "intake_manifold_temperature",
    "barometric_pressure",
    "rail_pressure",
    "fuel_rate",
    "battery_potential",
    "engine_hours",
    "engine_revolutions",
    "low_idle_speed",
    "high_idle_speed",
    "reference_torque",
];

fn root() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn message_set() -> MessageSet {
    let r = root();
    let layouts = std::fs::read_to_string(r.join("data/datalink/j1939-layouts.toml")).unwrap();
    let set = std::fs::read_to_string(
        r.join("crates/esim-j1939/tests/fixtures/design-reference-set.toml"),
    )
    .unwrap();
    MessageSet::parse(&layouts, &set, &QUANTITIES, 1_000_000).unwrap()
}

fn node() -> Node {
    Node::new(&NodeConfig {
        set: message_set(),
        seed: 1,
        jitter_ticks: vec![],
    })
}

fn q(name: &str) -> usize {
    QUANTITIES.iter().position(|n| *n == name).unwrap()
}

/// Published values of the worked examples (Section 7.4), SI.
fn values() -> Vec<(f64, ValueStatus)> {
    let mut v = vec![(0.0, ValueStatus::NotAvailable); QUANTITIES.len()];
    let rpm = |n: f64| n * PI / 30.0;
    let set = |v: &mut Vec<(f64, ValueStatus)>, n: &str, x: f64| v[q(n)] = (x, ValueStatus::Valid);
    set(&mut v, "torque_mode", 1.0);
    set(&mut v, "demand_torque", 0.85);
    set(&mut v, "actual_torque", 0.85);
    set(&mut v, "engine_speed", rpm(1500.0));
    set(&mut v, "accelerator", 0.500203);
    set(&mut v, "load", 0.75);
    set(&mut v, "friction_torque", 0.10);
    set(&mut v, "desired_speed", rpm(2200.0));
    set(&mut v, "coolant_temperature", 90.0048 + 273.15);
    set(&mut v, "fuel_temperature", 40.0 + 273.15);
    set(&mut v, "oil_pressure", 399.9268e3);
    set(&mut v, "boost_pressure", (234.7815 - 98.9876) * 1e3);
    set(&mut v, "intake_manifold_temperature", 64.3202 + 273.15);
    set(&mut v, "barometric_pressure", 98.9876e3);
    set(&mut v, "rail_pressure", 159.9341e6);
    set(&mut v, "fuel_rate", 20.0 / 3600.0 / 853.0);
    set(&mut v, "battery_potential", 13.9990);
    set(&mut v, "engine_hours", 1234.5 * 3600.0);
    set(&mut v, "engine_revolutions", 150_000_000.0);
    set(&mut v, "low_idle_speed", rpm(800.0));
    set(&mut v, "high_idle_speed", rpm(2400.0));
    set(&mut v, "reference_torque", 480.0);
    v
}

fn published<'a>(
    v: &'a [(f64, ValueStatus)],
    active: &'a [DtcEntry],
    previous: &'a [DtcEntry],
) -> Published<'a> {
    Published {
        values: v,
        active,
        previous,
        lamps: Lamps {
            awl: u8::from(!active.is_empty()),
            rsl: 0,
            ..Lamps::default()
        },
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02X}")).collect()
}

fn frame_str(f: &CanFrame) -> String {
    format!("{:08X}#{}", f.id, hex(f.bytes()))
}

fn payload(n: &mut Node, pgn: u32, v: &[(f64, ValueStatus)]) -> String {
    hex(n.encode_group(pgn, &published(v, &[], &[])).unwrap())
}

/// DL1: every worked example of Section 7.4, byte for byte.
#[test]
fn dl1_encoding_examples() {
    let mut n = node();
    let mut v = values();
    assert_eq!(payload(&mut n, 61444, &v), "F1D2D2E02EFFFFFF");
    assert_eq!(payload(&mut n, 61443, &v), "FF7D4BFFFFFFFFFF");
    assert_eq!(payload(&mut n, 65247, &v), "87C044FFFFFFFFFF");
    assert_eq!(payload(&mut n, 65262, &v), "8250FFFFFFFFFFFF");
    assert_eq!(payload(&mut n, 65263, &v), "FFFFFF64FFFFFFFF");
    assert_eq!(payload(&mut n, 65270, &v), "FF4468FFFFFFFFFF");
    assert_eq!(payload(&mut n, 65269, &v), "C6FFFFFFFFFFFFFF");
    assert_eq!(payload(&mut n, 65243, &v), "FFFFEF9FFFFFFFFF");
    assert_eq!(payload(&mut n, 65266, &v), "D501FFFFFFFFFFFF");
    assert_eq!(payload(&mut n, 65271, &v), "FFFFFFFF1801FFFF");
    assert_eq!(payload(&mut n, 65253, &v), "72600000F0490200");
    v[q("coolant_temperature")].1 = ValueStatus::Error;
    assert_eq!(payload(&mut n, 65262, &v), "FE50FFFFFFFFFFFF");
    v[q("coolant_temperature")] = (215.0 + 273.15, ValueStatus::Valid);
    assert_eq!(&payload(&mut n, 65262, &v)[..2], "FA");
    assert_eq!(
        Name {
            identity: 1,
            ..Name::default()
        }
        .to_bytes(),
        [1, 0, 0, 0, 0, 0, 0, 0]
    );
}

fn temp_layout() -> ParamLayout {
    ParamLayout {
        spn: 110,
        byte: 1,
        bit: 1,
        bits: 8,
        resolution: 1.0,
        offset: -40.0,
        unit: Unit::DegC,
    }
}

/// DL2: round half up on the raw scale and clamping to the valid range.
#[test]
fn dl2_rounding_and_clamping() {
    let p = temp_layout();
    let mut b = [0xFFu8; 8];
    for (x, raw, state) in [
        (90.4999, 130, EncodeState::Valid),
        (90.5, 131, EncodeState::Valid),
        (-45.0, 0, EncodeState::Clamped),
        (215.0, 250, EncodeState::Clamped),
    ] {
        assert_eq!(
            encode_param(&p, x, true, false, &mut b),
            (raw, state),
            "{x}"
        );
        assert_eq!(u64::from(b[0]), raw);
    }
}

/// DL3: error and not-available patterns for 1, 2 and 4-byte parameters.
#[test]
fn dl3_error_and_not_available() {
    for (bits, err, na) in [
        (8u8, vec![0xFE], vec![0xFF]),
        (16, vec![0x00, 0xFE], vec![0xFF, 0xFF]),
        (32, vec![0, 0, 0, 0xFE], vec![0xFF; 4]),
    ] {
        let p = ParamLayout {
            bits,
            ..temp_layout()
        };
        let n = usize::from(bits / 8);
        let mut b = [0x55u8; 8];
        assert_eq!(
            encode_param(&p, 1.0, true, true, &mut b).1,
            EncodeState::Error
        );
        assert_eq!(&b[..n], &err[..]);
        assert_eq!(b[n..], [0x55; 8][n..]);
        assert_eq!(
            encode_param(&p, 1.0, false, false, &mut b).1,
            EncodeState::NotAvailable
        );
        assert_eq!(&b[..n], &na[..]);
    }
}

/// DL4: DTC bytes of Section 7.6, including SPN 524037 whose middle bytes look like
/// padding.
#[test]
fn dl4_dtc_bytes() {
    assert_eq!(dtc_bytes(110, 3, 1), [0x6E, 0x00, 0x03, 0x01]);
    assert_eq!(dtc_bytes(100, 18, 1), [0x64, 0x00, 0x12, 0x01]);
    assert_eq!(dtc_bytes(157, 3, 1), [0x9D, 0x00, 0x03, 0x01]);
    assert_eq!(dtc_bytes(1109, 31, 1), [0x55, 0x04, 0x1F, 0x01]);
    assert_eq!(dtc_bytes(3509, 4, 2), [0xB5, 0x0D, 0x04, 0x02]);
    assert_eq!(dtc_bytes(524_037, 31, 1), [0x05, 0xFF, 0xFF, 0x01]);
    assert_eq!(dtc_bytes(110, 3, 200)[3], 126);
}

/// Runs the node over ticks `0..=last` with the given rx frames per tick, collecting the
/// frames released.
fn run(
    n: &mut Node,
    last: u64,
    rx: &[(u64, &str)],
    active: &[DtcEntry],
    previous: &[DtcEntry],
) -> (Vec<TxFrame>, Vec<NodeEvent>) {
    let v = values();
    let mut out = NodeOutput::with_capacity();
    let (mut tx, mut ev) = (Vec::new(), Vec::new());
    for k in 0..=last {
        let frames: Vec<CanFrame> = rx
            .iter()
            .filter(|(t, _)| *t == k)
            .map(|(_, s)| parse_candump_line(&format!("(0.000000) x {s}")).unwrap().2)
            .collect();
        n.tick(k, &frames, &published(&v, active, previous), &mut out);
        tx.extend_from_slice(&out.tx);
        ev.extend_from_slice(&out.events);
    }
    (tx, ev)
}

fn strs(tx: &[TxFrame], pred: impl Fn(&TxFrame) -> bool) -> Vec<(u64, String)> {
    tx.iter()
        .filter(|f| pred(f))
        .map(|f| (f.tick, frame_str(&f.frame)))
        .collect()
}

const DM1_PGN_ID: u32 = 0x18FECA00;

/// DL5: DM1 with no code, one code (single frame) and two codes (BAM, 50 ms apart).
#[test]
fn dl5_dm1_frames() {
    let dm1_at = 250 + 37;
    let (tx, _) = run(&mut node(), dm1_at, &[], &[], &[]);
    let dm1 = strs(&tx, |f| f.frame.id == DM1_PGN_ID);
    assert_eq!(dm1, vec![(dm1_at, "18FECA00#C3FF00000000FFFF".to_string())]);
    let one = [DtcEntry {
        spn: 110,
        fmi: 3,
        oc: 1,
    }];
    let (tx, _) = run(&mut node(), dm1_at, &[], &one, &[]);
    assert_eq!(
        strs(&tx, |f| f.frame.id == DM1_PGN_ID)[0].1,
        "18FECA00#C7FF6E000301FFFF"
    );
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let (tx, _) = run(&mut node(), dm1_at + 100, &[], &two, &[]);
    // The engine configuration's BAM (phase 41 ms) waits for the DM1 session and starts
    // in the tick of its last packet.
    let tp = strs(&tx, |f| {
        (f.frame.id >> 8) & 0xFFFF == 0xECFF || (f.frame.id >> 8) & 0xFFFF == 0xEBFF
    });
    assert_eq!(
        tp[3],
        (dm1_at + 100, "1CECFF00#201C0004FFE3FE00".to_string())
    );
    assert_eq!(
        tp[..3],
        vec![
            (dm1_at, "1CECFF00#200A0002FFCAFE00".to_string()),
            (dm1_at + 50, "1CEBFF00#01C7FF6E00030164".to_string()),
            (dm1_at + 100, "1CEBFF00#02001201FFFFFFFF".to_string()),
        ]
    );
}

/// DL6: the engine configuration's BAM, five frames, 50 ms apart.
#[test]
fn dl6_engine_configuration_bam() {
    let at = 250 + 41;
    let (tx, _) = run(&mut node(), at + 200, &[], &[], &[]);
    let tp = strs(&tx, |f| {
        (f.frame.id >> 16) & 0xFF == 0xEC || (f.frame.id >> 16) & 0xFF == 0xEB
    });
    assert_eq!(
        tp,
        vec![
            (at, "1CECFF00#201C0004FFE3FE00".to_string()),
            (at + 50, "1CEBFF00#010019FFFFFFFFFF".to_string()),
            (at + 100, "1CEBFF00#02FFFFFFFFFFFFFF".to_string()),
            (at + 150, "1CEBFF00#03FF004BFFFFE001".to_string()),
            (at + 200, "1CEBFF00#04FFFFFFFFFFFFFF".to_string()),
        ]
    );
}

/// DL7: NAME encoding of 7.1 and decoding of the two captured NAMEs.
#[test]
fn dl7_name() {
    assert_eq!(message_set().name.to_bytes(), [1, 0, 0, 0, 0, 0, 0, 0]);
    let a = Name::from_u64(u64::from_le_bytes([
        0xD0, 0x6B, 0x01, 0x01, 0x00, 0x00, 0x00, 0x80,
    ]));
    assert_eq!(
        (
            a.identity,
            a.manufacturer,
            a.function,
            a.industry_group,
            a.arbitrary_address_capable
        ),
        (93136, 8, 0, 0, true)
    );
    let b = Name::from_u64(u64::from_le_bytes([
        0x64, 0x00, 0x40, 0x00, 0x00, 0x03, 0x03, 0x10,
    ]));
    assert_eq!(
        (
            b.identity,
            b.manufacturer,
            b.function,
            b.vehicle_system,
            b.industry_group
        ),
        (100, 2, 3, 1, 1)
    );
    assert!(!b.arbitrary_address_capable);
}

/// DL8: the request examples of Section 7.5, answered in the delivery tick.
#[test]
fn dl8_requests() {
    let k = 10;
    for (req, answer) in [
        ("18EA00F9#E5FE00", Some("18FEE500#72600000F0490200")),
        ("18EAFFF9#E5FE00", Some("18FEE500#72600000F0490200")),
        ("18EA00F9#ECFE00", Some("18E8FF00#01FFFFFFF9ECFE00")),
        ("18EAFFF9#ECFE00", None),
        ("18EAFFF9#00EE00", Some("18EEFF00#0100000000000000")),
    ] {
        let (tx, _) = run(&mut node(), k, &[(k, req)], &[], &[]);
        let at_k = strs(&tx, |f| f.tick == k);
        assert_eq!(
            at_k,
            answer
                .map(|a| (k, a.to_string()))
                .into_iter()
                .collect::<Vec<_>>(),
            "{req}"
        );
    }
}

/// DL9: a competing claim with a lower NAME makes the engine send Cannot Claim and fall
/// silent except for Cannot Claim on request; a higher NAME makes it repeat its claim.
#[test]
fn dl9_address_claim() {
    let k = 300;
    let (tx, ev) = run(
        &mut node(),
        2000,
        &[(k, "18EEFF00#0000000000000000"), (1500, "18EAFFF9#00EE00")],
        &[],
        &[],
    );
    let after = strs(&tx, |f| f.tick >= k);
    assert_eq!(
        after,
        vec![
            (k, "18EEFFFE#0100000000000000".to_string()),
            (1500, "18EEFFFE#0100000000000000".to_string())
        ]
    );
    assert!(ev.iter().any(|e| matches!(
        e,
        NodeEvent::CannotClaim {
            sa: 0,
            competitor: 0
        }
    )));
    let (tx, _) = run(
        &mut node(),
        k,
        &[(k, "18EEFF00#FFFFFFFFFFFFFFFF")],
        &[],
        &[],
    );
    assert!(strs(&tx, |f| f.tick == k).contains(&(k, "18EEFF00#0100000000000000".to_string())));
}

/// DL10: the DM2 exchange of Section 7.7 by RTS/CTS, and the T3 abort without a CTS.
#[test]
fn dl10_rts_cts() {
    let prev = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let rx = [
        (10, "18EA00F9#CBFE00"),
        (12, "1CEC00F9#110201FFFFCBFE00"),
        (14, "1CEC00F9#130A0002FFCBFE00"),
    ];
    let (tx, _) = run(&mut node(), 2000, &rx, &[], &prev);
    let tp = strs(&tx, |f| f.frame.da() == 0xF9);
    assert_eq!(
        tp,
        vec![
            (10, "1CECF900#100A0002FFCBFE00".to_string()),
            (12, "1CEBF900#01C3FF6E00030164".to_string()),
            (12, "1CEBF900#02001201FFFFFFFF".to_string()),
        ]
    );
    let (tx, ev) = run(&mut node(), 2000, &rx[..1], &[], &prev);
    let tp = strs(&tx, |f| f.frame.da() == 0xF9);
    assert_eq!(
        tp.last().unwrap(),
        &(10 + 1250, "1CECF900#FF03FFFFFFCBFE00".to_string())
    );
    assert!(ev.iter().any(|e| matches!(
        e,
        NodeEvent::TpAbort {
            pgn: 65227,
            peer: 0xF9,
            reason: 3
        }
    )));
}

/// DL11: the frame durations of Section 7.8, and the stuff-bit bounds over 10^5 random
/// frames.
#[test]
fn dl11_frame_bits() {
    for (s, stuff, bits, us) in [
        ("0CF00400#F1D2D2E02EFFFFFF", 9, 137, 548),
        ("18FEEE00#8250FFFFFFFFFFFF", 15, 143, 572),
        ("18FECA00#C3FF00000000FFFF", 14, 142, 568),
        ("18EEFF00#0100000000000000", 17, 145, 580),
        ("1CECFF00#200A0002FFCAFE00", 12, 140, 560),
        ("18EA00F9#E5FE00", 6, 94, 376),
    ] {
        let f = parse_candump_line(&format!("(0.000000) x {s}")).unwrap().2;
        assert_eq!((stuff_bits(&f), frame_bits(&f)), (stuff, bits), "{s}");
        assert_eq!(u64::from(frame_bits(&f)) * BIT_NS, us * 1000);
    }
    let g = esim_rng::Philox4x32::new(11);
    for k in 0..100_000u64 {
        let w = g.block(5, k);
        let w2 = g.block(6, k);
        let len = (w[1] % 9) as usize;
        let mut d = [0u8; 8];
        d[..4].copy_from_slice(&w[2].to_le_bytes());
        d[4..].copy_from_slice(&w[3].to_le_bytes());
        if w2[0] & 1 == 0 {
            // Long equal runs exercise the stuffing.
            d = [if w2[1] & 1 == 0 { 0 } else { 0xFF }; 8];
        }
        let f = CanFrame::from_bytes(w[0] & 0x1FFF_FFFF, d, len as u8);
        let n = 8 * len as u32;
        let b = frame_bits(&f);
        assert!(64 + n <= b && b <= 64 + n + (54 + n - 1) / 4, "{f:?}: {b}");
    }
}

/// DL12: the first capture lines of an Engine 1 run with the data of the worked examples:
/// the address claim ending at 580 µs, EEC1 and EEC2 at their phases plus their frame
/// durations.
#[test]
fn dl12_candump_first_lines() {
    let mut n = node();
    let (tx, _) = run(&mut n, 255, &[], &[], &[]);
    let mut bus = BusModel::new(64);
    let mut out = String::new();
    for f in &tx {
        bus.push(f.frame, f.tick * 1_000_000, f.seq);
    }
    bus.advance(u64::MAX, true, &mut |t| {
        candump_line(t.end_ns, "esim0", &t.frame, &mut out)
    });
    let lines: Vec<&str> = out.lines().collect();
    assert_eq!(
        lines[0],
        "(0000000000.000580) esim0 18EEFF00#0100000000000000"
    );
    assert_eq!(
        lines[1],
        "(0000000000.250548) esim0 0CF00400#F1D2D2E02EFFFFFF"
    );
    assert_eq!(
        lines[2],
        "(0000000000.255568) esim0 0CF00300#FF7D4BFFFFFFFFFF"
    );
    assert_eq!(lines.len(), 3);
    assert_eq!(parse_candump_line(lines[1]).unwrap().0, 250_548_000);
}

/// The layouts transcribed from DDEC IV agree with the facts `datalink.j1939.signals` of
/// the Series 60 (bytes, resolution and offset as printed).
#[test]
fn ddec_layouts_match_facts() {
    let facts: toml::Table = toml::from_str(
        &std::fs::read_to_string(root().join("data/engines/ddc-s60/facts/datalink.toml")).unwrap(),
    )
    .unwrap();
    let mut rows = Vec::new();
    for f in facts["fact"].as_array().unwrap() {
        if f["key"].as_str() == Some("datalink.j1939.signals") {
            for r in f["value"].as_array().unwrap() {
                let c: Vec<&str> = r
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|x| x.as_str().unwrap())
                    .collect();
                rows.push((
                    u32::from_str_radix(c[0].trim_start_matches("0x"), 16).unwrap(),
                    c[1].to_string(),
                    c[3].to_string(),
                ));
            }
        }
    }
    let num = |s: &str| -> f64 {
        let t = s.trim();
        match t.split_once('/') {
            Some((a, b)) => a.trim().parse::<f64>().unwrap() / b.trim().parse::<f64>().unwrap(),
            None => t.parse().unwrap(),
        }
    };
    let set = message_set();
    let mut checked = 0;
    for g in &set.groups {
        let GroupKind::Params(params) = &g.kind else {
            continue;
        };
        for p in params {
            let first = p.layout.byte;
            let last = first + u16::from(p.layout.bits / 8).max(1) - 1;
            let Some((_, _, scale)) = rows.iter().find(|(pgn, bytes, _)| {
                *pgn == g.pgn && {
                    let b: Vec<u16> = bytes
                        .split([',', '-'])
                        .map(|x| x.trim().parse().unwrap())
                        .collect();
                    b[0] == first && *b.last().unwrap() == last
                }
            }) else {
                continue;
            };
            // "0.125 rpm / Bit, 0 rpm offset", "1/256 MPa / Bit, 0 MPa offset", "0.4% / Bit, 0% offset".
            let (res, off) = scale.split_once(',').unwrap();
            let res_num: String = res
                .split_whitespace()
                .next()
                .unwrap()
                .trim_end_matches('%')
                .to_string();
            let off_num: String = off
                .split_whitespace()
                .next()
                .unwrap()
                .trim_end_matches('%')
                .to_string();
            assert!(
                (num(&res_num) - p.layout.resolution).abs() < 1e-12,
                "{} SPN {}: {scale}",
                g.acronym,
                p.layout.spn
            );
            assert!(
                (num(&off_num) - p.layout.offset).abs() < 1e-12,
                "{} SPN {}: {scale}",
                g.acronym,
                p.layout.spn
            );
            checked += 1;
        }
    }
    assert!(checked >= 14, "only {checked} parameters checked");
}

/// Periodic schedule with jitter (TT2 at the node): releases at `start + φ + nP + δ_n`
/// with `δ_n ∈ {0,…,3}`, no drift over 10^4 instances, every value reached, other groups
/// unchanged.
#[test]
fn tt2_jitter_without_drift() {
    let cfg = |j: Vec<(u32, u64)>| NodeConfig {
        set: message_set(),
        seed: 3,
        jitter_ticks: j,
    };
    let v = values();
    let p = published(&v, &[], &[]);
    let mut a = Node::new(&cfg(vec![(65262, 3)]));
    let mut b = Node::new(&cfg(vec![]));
    let (mut oa, mut ob) = (NodeOutput::with_capacity(), NodeOutput::with_capacity());
    let mut et1 = Vec::new();
    let end = 250 + 23 + 10_000 * 1000;
    let mut seen = [false; 4];
    for k in 0..end {
        a.tick(k, &[], &p, &mut oa);
        b.tick(k, &[], &p, &mut ob);
        for f in &oa.tx {
            if f.frame.pgn() == 65262 {
                et1.push(f.tick);
            }
        }
        let other = |o: &NodeOutput| {
            o.tx.iter()
                .filter(|f| f.frame.pgn() != 65262)
                .map(|f| (f.tick, f.frame))
                .collect::<Vec<_>>()
        };
        assert_eq!(other(&oa), other(&ob));
    }
    assert_eq!(et1.len(), 10_000);
    for (n, t) in et1.iter().enumerate() {
        let d = t - (250 + 23 + 1000 * n as u64);
        assert!(d <= 3);
        seen[d as usize] = true;
    }
    assert!(seen.iter().all(|x| *x));
    assert_eq!(make_id(6, 65262, 255, 0), 0x18FEEE00);
}

/// DL13 (M5 transport hook): with `TpDrop(1)` on DM1, a two-code DM1 BAM goes out as its
/// TP.CM and packet 2 only; the node reports the packet it did not send.
#[test]
fn dl13_tp_drop() {
    let dm1_at = 250 + 37;
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let mut n = node();
    assert!(n.set_group_fault(65226, Some(GroupFault::TpDrop(1))));
    let (tx, ev) = run(&mut n, dm1_at + 100, &[], &two, &[]);
    let tp = strs(&tx, |f| {
        (f.frame.id >> 8) & 0xFFFF == 0xECFF || (f.frame.id >> 8) & 0xFFFF == 0xEBFF
    });
    assert_eq!(
        tp[..2],
        vec![
            (dm1_at, "1CECFF00#200A0002FFCAFE00".to_string()),
            (dm1_at + 100, "1CEBFF00#02001201FFFFFFFF".to_string()),
        ]
    );
    assert!(ev.iter().any(|e| matches!(
        e,
        NodeEvent::TpDtDropped {
            pgn: 65226,
            packet: 1,
            ..
        }
    )));
}

/// Periodic payloads of `pgn` released by `n` over ticks `from..to` with values `v`.
fn payloads(
    n: &mut Node,
    from: u64,
    to: u64,
    v: &[(f64, ValueStatus)],
    pgn: u32,
) -> Vec<(Vec<u8>, Vec<u64>)> {
    let p = published(v, &[], &[]);
    let mut out = NodeOutput::with_capacity();
    let mut got = Vec::new();
    for k in from..to {
        n.tick(k, &[], &p, &mut out);
        for r in &out.records {
            if r.pgn == pgn {
                got.push((
                    r.payload().to_vec(),
                    r.spn_rows().iter().map(|s| s.value.to_bits()).collect(),
                ));
            }
        }
    }
    got
}

/// DL14 (M5 group hooks): `Freeze` repeats the payload and the logged values of the last
/// ET1 sent before it while the coolant changes, and releasing it sends the current value;
/// `Corrupt` flips the masked bits of one EEC1 byte and nothing else.
#[test]
fn dl14_freeze_and_corrupt() {
    let mut v = values();
    let mut n = node();
    let first = payloads(&mut n, 0, 1000, &v, 65262);
    assert_eq!(first.len(), 1);
    assert_eq!(first[0].0[0], 130);
    assert!(n.set_group_fault(65262, Some(GroupFault::Freeze)));
    v[q("coolant_temperature")].0 = 100.0 + 273.15;
    let frozen = payloads(&mut n, 1000, 3000, &v, 65262);
    assert_eq!(frozen.len(), 2);
    assert!(frozen.iter().all(|x| *x == first[0]));
    assert!(n.set_group_fault(65262, None));
    let free = payloads(&mut n, 3000, 4000, &v, 65262);
    assert_eq!(free[0].0[0], 140);

    let (mut sound, mut faulty) = (node(), node());
    assert!(faulty.set_group_fault(61444, Some(GroupFault::Corrupt { byte: 4, xor: 0x01 })));
    let a = payloads(&mut sound, 0, 400, &v, 61444);
    let b = payloads(&mut faulty, 0, 400, &v, 61444);
    assert_eq!(a.len(), b.len());
    for (x, y) in a.iter().zip(&b) {
        let diff: Vec<u8> = x.0.iter().zip(&y.0).map(|(p, q)| p ^ q).collect();
        assert_eq!(diff, vec![0, 0, 0, 0, 1, 0, 0, 0]);
        assert_eq!(x.1, y.1);
    }
}

/// DL15 (M5 network hook): bus-off silences the node; afterwards the periodic groups
/// resume on their original schedule without a new address claim.
#[test]
fn dl15_bus_off() {
    let v = values();
    let p = published(&v, &[], &[]);
    let mut n = node();
    let mut out = NodeOutput::with_capacity();
    let mut tx = Vec::new();
    for k in 0..5000 {
        n.set_bus_off((1000..3000).contains(&k));
        n.tick(k, &[], &p, &mut out);
        tx.extend(out.tx.iter().map(|f| (f.tick, f.frame)));
    }
    assert!(tx.iter().all(|(k, _)| !(1000..3000).contains(k)));
    assert_eq!(tx.iter().filter(|(_, f)| f.pgn() == 60928).count(), 1);
    let et1: Vec<u64> = tx
        .iter()
        .filter(|(_, f)| f.pgn() == 65262)
        .map(|(k, _)| *k)
        .collect();
    assert_eq!(et1, vec![273, 3273, 4273]);
}

/// No allocation in `Node::tick` and `BusModel::advance` after the first ticks (A17 extended
/// to the datalink): 10^4 ticks with periodic groups, BAM sessions and requests.
#[test]
fn node_and_bus_do_not_allocate() {
    let v = values();
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let p = published(&v, &two, &two);
    let mut n = node();
    let mut out = NodeOutput::with_capacity();
    let mut bus = BusModel::new(256);
    let req = parse_candump_line("(0.000000) x 18EA00F9#E5FE00")
        .unwrap()
        .2;
    let mut ends = 0u64;
    let step = |k: u64, n: &mut Node, out: &mut NodeOutput, bus: &mut BusModel, ends: &mut u64| {
        let rx: &[CanFrame] = if k % 1000 == 500 {
            std::slice::from_ref(&req)
        } else {
            &[]
        };
        n.tick(k, rx, &p, out);
        for f in &out.tx {
            bus.push(f.frame, f.tick * 1_000_000, f.seq);
        }
        bus.advance((k + 1) * 1_000_000, false, &mut |f| *ends += f.end_ns);
    };
    for k in 0..6000 {
        step(k, &mut n, &mut out, &mut bus, &mut ends);
    }
    let info = allocation_counter::measure(|| {
        for k in 6000..16_000 {
            step(k, &mut n, &mut out, &mut bus, &mut ends);
        }
    });
    assert_eq!(info.count_total, 0);
    assert!(ends > 0);
}

/// Sub-byte `raw_max` excludes Error (`ones-1`) and N/A (`ones`), handles 0/1/64 without
/// panic, and `encode_param` maps `NaN` to Error.
#[test]
fn sub_byte_raw_max_and_nan_error() {
    use esim_j1939::codec::raw_max;

    assert_eq!(raw_max(0), 0);
    assert_eq!(raw_max(1), 0);
    assert_eq!(raw_max(2), 1);
    assert_eq!(raw_max(4), 13);
    assert_eq!(raw_max(7), 125);
    assert_eq!(raw_max(8), 0xFA);
    assert_eq!(raw_max(16), 0xFAFF);
    assert_eq!(raw_max(32), 0xFAFF_FFFF);
    assert_eq!(raw_max(64), u64::MAX);

    let spn899 = ParamLayout {
        spn: 899,
        byte: 1,
        bit: 1,
        bits: 4,
        resolution: 1.0,
        offset: 0.0,
        unit: Unit::State,
    };
    let mut buf = [0xFFu8; 8];
    // 14 must clamp to 13 (0xD), NOT collide with 0xE (Error).
    assert_eq!(
        encode_param(&spn899, 14.0, true, false, &mut buf),
        (0xD, EncodeState::Clamped)
    );
    assert_eq!(buf[0] & 0x0F, 0xD);
    // Error writes 0xE; N/A writes 0xF.
    assert_eq!(
        encode_param(&spn899, 0.0, true, true, &mut buf),
        (0xE, EncodeState::Error)
    );
    assert_eq!(buf[0] & 0x0F, 0xE);
    assert_eq!(
        encode_param(&spn899, 0.0, false, false, &mut buf),
        (0xF, EncodeState::NotAvailable)
    );
    assert_eq!(buf[0] & 0x0F, 0xF);
    // NaN maps to Error (0xE for 4-bit, 0xFE for 8-bit).
    assert_eq!(
        encode_param(&spn899, f64::NAN, true, false, &mut buf),
        (0xE, EncodeState::Error)
    );
    let t = temp_layout();
    assert_eq!(
        encode_param(&t, f64::NAN, true, false, &mut buf),
        (0xFE, EncodeState::Error)
    );
    assert_eq!(buf[0], 0xFE);
}

/// Regression H1: BAM wait queue drains past shrunk <=8-byte groups, re-checks `quiet_dm1`,
/// and deduplicates periodic DM1 entries.
#[test]
fn bam_wait_queue_drains_and_respects_quiet_dm1() {
    let mut set = message_set();
    set.dm1_only_when_active = true;
    set.dm1_all_clear_on_heal = false;
    let mut n = Node::new(&NodeConfig {
        set,
        seed: 1,
        jitter_ticks: vec![],
    });
    let v = values();
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let one = [two[0]];
    let mut out = NodeOutput::with_capacity();
    let mut saw_dm2_bam = false;
    let mut saw_empty_dm1 = false;

    // EC1 starts BAM at tick 250+41=291 (ends at 291+200=491).
    // Start DM1 at tick 250+37=287 (with 1 code, single frame) so EC1 starts BAM at 291.
    // While EC1 BAM is busy (ticks 291..491), make DM1 have 2 codes and fire a global
    // DM2 request at tick 300, then drop DM1 to 1 code before tick 491.
    let dm2_global_req = parse_candump_line("(0.000000) x 18EAFFF9#CBFE00")
        .unwrap()
        .2;
    let dm1_global_req = parse_candump_line("(0.000000) x 18EAFFF9#CAFE00")
        .unwrap()
        .2;
    for k in 0..=700u64 {
        let active: &[DtcEntry] = if (295..450).contains(&k) {
            &two
        } else if (450..=700).contains(&k) {
            &one
        } else {
            &[]
        };
        let rx: Vec<CanFrame> = if k == 300 {
            // Queue two global multi-packet requests while EC1 BAM is active:
            // DM1 (which will shrink to 1 DTC = 8 bytes by tick 491) and DM2 (10 bytes).
            vec![dm1_global_req, dm2_global_req]
        } else {
            vec![]
        };
        n.tick(k, &rx, &published(&v, active, &two), &mut out);
        for r in &out.records {
            if r.pgn == 65227 && r.transport == 1 {
                saw_dm2_bam = true;
            }
            if r.pgn == 65226 && r.cause == 0 && r.payload()[2..6] == [0, 0, 0, 0] {
                saw_empty_dm1 = true;
            }
        }
    }
    assert!(
        saw_dm2_bam,
        "DM2 BAM queued behind a shrunk DM1 must not be stranded"
    );
    assert!(!saw_empty_dm1);

    // Second check: periodic DM1 queued while BAM is busy, then active faults clear before
    // BAM finishes -> quiet_dm1 must suppress the queued periodic DM1.
    let mut set2 = message_set();
    set2.dm1_only_when_active = true;
    set2.dm1_all_clear_on_heal = false;
    // Align EC1 phase (30 ms) so EC1 BAM (280..480) overlaps periodic DM1 at tick 287.
    for g in &mut set2.groups {
        if g.pgn == 65251 {
            g.phase_ticks = 30;
        }
    }
    let mut n2 = Node::new(&NodeConfig {
        set: set2,
        seed: 1,
        jitter_ticks: vec![],
    });
    let mut periodic_dm1_after_heal = 0;
    for k in 0..=600u64 {
        let active: &[DtcEntry] = if (280..=350).contains(&k) { &two } else { &[] };
        n2.tick(k, &[], &published(&v, active, &[]), &mut out);
        if k > 350 {
            periodic_dm1_after_heal += out
                .records
                .iter()
                .filter(|r| r.pgn == 65226 && r.cause == 0)
                .count();
        }
    }
    assert_eq!(
        periodic_dm1_after_heal, 0,
        "queued periodic DM1 must re-check quiet_dm1 when dequeued"
    );
}

/// Regression H2: aborted BAM/RTS close their `seq` on `bus_off` and `CannotClaim`,
/// RTS sets `r.da = dest`, and queued RTS defers its `PgRecord` until actual start.
#[test]
fn transport_record_closure_rts_da_and_deferred_queue() {
    let v = values();
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let mut n = node();
    let mut out = NodeOutput::with_capacity();
    let req_dm2 = parse_candump_line("(0.000000) x 18EA00F9#CBFE00")
        .unwrap()
        .2;
    let req_ec1 = parse_candump_line("(0.000000) x 18EA00F9#E3FE00")
        .unwrap()
        .2;
    let cts_dm2 = parse_candump_line("(0.000000) x 1CEC00F9#110201FFFFCBFE00")
        .unwrap()
        .2;
    let eom_dm2 = parse_candump_line("(0.000000) x 1CEC00F9#130A0002FFCBFE00")
        .unwrap()
        .2;

    // Two destination-specific multi-packet requests to 0xF9 on tick 10:
    // only DM2 starts at tick 10 with da=0xF9; EC1 waits without creating a PgRecord yet.
    n.tick(0, &[], &published(&v, &[], &two), &mut out);
    n.tick(10, &[req_dm2, req_ec1], &published(&v, &[], &two), &mut out);
    assert_eq!(out.records.len(), 1);
    assert_eq!(out.records[0].pgn, 65227);
    assert_eq!(out.records[0].da, 0xF9);
    assert_eq!(out.records[0].transport, 2);
    assert_eq!(out.records[0].tick_release, 10);

    // Complete DM2 at tick 14 -> EC1 now starts at tick 14 with tick_release = 14, da = 0xF9.
    n.tick(12, &[cts_dm2], &published(&v, &[], &two), &mut out);
    n.tick(14, &[eom_dm2], &published(&v, &[], &two), &mut out);
    let ec1_rec = out
        .records
        .iter()
        .find(|r| r.pgn == 65251)
        .expect("deferred EC1 RTS record");
    assert_eq!(ec1_rec.tick_release, 14);
    assert_eq!(ec1_rec.da, 0xF9);
    let ec1_seq = ec1_rec.seq;

    // Bus-off aborts active RTS and pushes its seq to out.closed.
    n.set_bus_off(true);
    n.tick(15, &[], &published(&v, &[], &two), &mut out);
    assert!(
        out.closed.contains(&ec1_seq),
        "bus_off must close active RTS seq"
    );

    // CannotClaim aborts active BAM and closes its seq.
    let mut n2 = node();
    let mut bam_seq = None;
    for k in 0..=295u64 {
        let rx: Vec<CanFrame> = if k == 295 {
            vec![
                parse_candump_line("(0.000000) x 18EEFF00#0000000000000000")
                    .unwrap()
                    .2,
            ]
        } else {
            vec![]
        };
        n2.tick(k, &rx, &published(&v, &two, &two), &mut out);
        for r in &out.records {
            if r.transport == 1 {
                bam_seq = Some(r.seq);
            }
        }
        if k == 295 {
            let seq = bam_seq.expect("BAM active before CannotClaim");
            assert!(
                out.closed.contains(&seq),
                "CannotClaim must close active BAM seq"
            );
        }
    }
}

/// Regression H3: competing Address Claim on tick 0 transmits once and preserves competitor NAME.
#[test]
fn tick0_competing_claim_single_tx_and_true_competitor() {
    let v = values();
    let p = published(&v, &[], &[]);
    let mut out = NodeOutput::with_capacity();

    // Case 1: competitor has higher NAME on tick 0 -> we win and send claim ONCE.
    let mut n_win = node();
    let higher = parse_candump_line("(0.000000) x 18EEFF00#FFFFFFFFFFFFFFFF")
        .unwrap()
        .2;
    n_win.tick(0, &[higher], &p, &mut out);
    let claims: Vec<_> = out.tx.iter().filter(|f| f.frame.pgn() == 60928).collect();
    assert_eq!(claims.len(), 1, "must not double-transmit claim at tick 0");

    // Case 2: competitor has lower non-zero NAME on tick 0 -> Cannot Claim ONCE,
    // and subsequent request repeats the true competitor NAME (not 0).
    let mut set = message_set();
    set.name.identity = 100;
    let mut n_lose = Node::new(&NodeConfig {
        set,
        seed: 1,
        jitter_ticks: vec![],
    });
    let comp_name: u64 = 42;
    let lower = CanFrame::from_bytes(make_id(6, 60928, 255, 0), comp_name.to_le_bytes(), 8);
    n_lose.tick(0, &[lower], &p, &mut out);
    assert_eq!(out.tx.len(), 1, "must send Cannot Claim once at tick 0");
    assert_eq!(
        out.events,
        vec![NodeEvent::CannotClaim {
            sa: 0,
            competitor: comp_name
        }]
    );
    let req_claim = parse_candump_line("(0.000000) x 18EAFFF9#00EE00")
        .unwrap()
        .2;
    n_lose.tick(10, &[req_claim], &p, &mut out);
    assert!(out.events.contains(&NodeEvent::CannotClaim {
        sa: 0,
        competitor: comp_name
    }));
}

/// Regression H4: positive ACK for DM3 also uses DA = GLOBAL (0xFF) and byte 5 = requester SA.
#[test]
fn dm3_ack_uses_global_da_and_byte5() {
    let k = 10;
    let (tx, _) = run(&mut node(), k, &[(k, "18EA00F9#CCFE00")], &[], &[]);
    let at_k = strs(&tx, |f| f.tick == k);
    assert_eq!(at_k, vec![(k, "18E8FF00#00FFFFFFF9CCFE00".to_string())]);
}

/// Regression H5: malformed layout/set TOML returns `LayoutError` instead of panicking or looping.
#[test]
fn layout_validation_rejects_malformed_configs() {
    let r = root();
    let layouts = std::fs::read_to_string(r.join("data/datalink/j1939-layouts.toml")).unwrap();
    let set = std::fs::read_to_string(
        r.join("crates/esim-j1939/tests/fixtures/design-reference-set.toml"),
    )
    .unwrap();

    // tick_ns == 0
    assert!(MessageSet::parse(&layouts, &set, &QUANTITIES, 0).is_err());

    // period_ms == 0
    let zero_period = set.replacen("period_ms = 20", "period_ms = 0", 1);
    assert!(MessageSet::parse(&layouts, &zero_period, &QUANTITIES, 1_000_000).is_err());

    // bam_packet_interval_ms == 0
    let zero_bam = set.replacen(
        "bam_packet_interval_ms = 50",
        "bam_packet_interval_ms = 0",
        1,
    );
    assert!(MessageSet::parse(&layouts, &zero_bam, &QUANTITIES, 1_000_000).is_err());

    // byte = 0 must not underflow-panic
    let zero_byte = layouts.replacen("byte = 1", "byte = 0", 1);
    assert!(MessageSet::parse(&zero_byte, &set, &QUANTITIES, 1_000_000).is_err());

    // bit = 0 must not underflow-panic
    let zero_bit = layouts.replacen("byte = 1\nbits = 4", "byte = 1\nbit = 0\nbits = 4", 1);
    assert!(MessageSet::parse(&zero_bit, &set, &QUANTITIES, 1_000_000).is_err());

    // length > MAX_PAYLOAD
    let huge_len = layouts.replacen("length = 8", "length = 300", 1);
    assert!(MessageSet::parse(&huge_len, &set, &QUANTITIES, 1_000_000).is_err());

    // non-finite resolution and offset
    let inf_res = layouts.replacen("resolution = 1.0", "resolution = inf", 1);
    assert!(MessageSet::parse(&inf_res, &set, &QUANTITIES, 1_000_000).is_err());
    let nan_off = layouts.replacen("offset = 0.0", "offset = nan", 1);
    assert!(MessageSet::parse(&nan_off, &set, &QUANTITIES, 1_000_000).is_err());

    // overflow in ms_to_ticks
    let huge_phase = set.replacen("phase_ms = 0", "phase_ms = 9000000000000000000", 1);
    assert!(MessageSet::parse(&layouts, &huge_phase, &QUANTITIES, 1_000_000).is_err());
}

/// Regression H6: `jitter >= period` never silences a periodic PGN or hangs during `bus_off`.
#[test]
fn jitter_exceeding_period_stays_alive() {
    let mut n = Node::new(&NodeConfig {
        set: message_set(),
        seed: 7,
        jitter_ticks: vec![(61444, 50)], // period is 20, jitter is 50
    });
    let v = values();
    let p = published(&v, &[], &[]);
    let mut out = NodeOutput::with_capacity();
    let mut late_eec1 = 0;
    for k in 0..1000u64 {
        n.set_bus_off((400..500).contains(&k));
        n.tick(k, &[], &p, &mut out);
        if k >= 600 {
            late_eec1 += out.tx.iter().filter(|f| f.frame.pgn() == 61444).count();
        }
    }
    assert!(late_eec1 >= 15, "EEC1 must remain alive, got {late_eec1}");
}

/// Regression H7, L3d & M4: candump parsing rejects invalid UTF-8 / overflow / >29-bit IDs,
/// `candump_line` masks extended IDs, and `CanFrame::bytes`/`frame_bits` bound `len` to 8.
#[test]
fn candump_and_canframe_safety() {
    assert!(parse_candump_line("(0.000000) can0 123#a\u{00e9}a").is_none());
    assert!(parse_candump_line("(99999999999999999999.000000) can0 123#00").is_none());
    assert!(parse_candump_line("(0.000000) can0 20000000#00").is_none());
    assert!(parse_candump_line("(0.000000) can0 +12#00").is_none());
    assert!(parse_candump_line("(0.000000) can0 123#+1").is_none());

    assert!(CanFrame::try_new(0x18F00400, &[0u8; 9]).is_none());
    assert!(CanFrame::try_new_standard(0x7DF, &[0u8; 9]).is_none());
    assert_eq!(
        CanFrame::from_bytes(0x18F00400, [1, 2, 3, 4, 5, 6, 7, 8], 99).len,
        8
    );

    let bad = CanFrame {
        id: 0xFFFF_FFFF,
        extended: true,
        len: 250,
        data: [1, 2, 3, 4, 5, 6, 7, 8],
    };
    assert_eq!(bad.bytes().len(), 8);
    assert!(frame_bits(&bad) >= 64 + 64);
    let mut line = String::new();
    candump_line(0, "esim0", &bad, &mut line);
    assert_eq!(
        line,
        "(0000000000.000000) esim0 1FFFFFFF#0102030405060708\n"
    );
}

/// Regression M1: `GroupFault::Freeze` activated before the first periodic frame freezes on
/// that first frame.
#[test]
fn freeze_before_first_frame() {
    let mut v = values();
    let mut n = node();
    assert!(n.set_group_fault(65262, Some(GroupFault::Freeze)));
    let first = payloads(&mut n, 0, 1000, &v, 65262);
    assert_eq!(first.len(), 1);
    assert_eq!(first[0].0[0], 130);
    v[q("coolant_temperature")].0 = 105.0 + 273.15;
    let next = payloads(&mut n, 1000, 3000, &v, 65262);
    assert_eq!(next.len(), 2);
    assert!(next.iter().all(|x| *x == first[0]));
}

/// Regression M2: RTS/CTS rejects premature/mismatched `0x13` EOM ACK, aborts invalid CTS
/// sequence with J1939-21 reason 7, and allows `TpDrop` on request-triggered BAMs (DM2).
#[test]
fn rts_validation_and_request_bam_tp_drop() {
    let v = values();
    let two = [
        DtcEntry {
            spn: 110,
            fmi: 3,
            oc: 1,
        },
        DtcEntry {
            spn: 100,
            fmi: 18,
            oc: 1,
        },
    ];
    let p = published(&v, &[], &two);
    let mut out = NodeOutput::with_capacity();
    let req_dm2 = parse_candump_line("(0.000000) x 18EA00F9#CBFE00")
        .unwrap()
        .2;

    // 1. Premature EOM (in WaitCts) and partial-CTS EOM and wrong-count EOM are ignored.
    let mut n = node();
    n.tick(0, &[], &p, &mut out);
    n.tick(10, &[req_dm2], &p, &mut out);
    let eom_ok = parse_candump_line("(0.000000) x 1CEC00F9#130A0002FFCBFE00")
        .unwrap()
        .2;
    n.tick(11, &[eom_ok], &p, &mut out);
    assert!(out.closed.is_empty(), "premature EOM must not close RTS");
    assert!(
        out.events
            .iter()
            .any(|e| matches!(e, NodeEvent::RxFrameIgnored { .. }))
    );
    // Partial CTS (1 of 2 packets) leaves state in WaitCts -> EOM still ignored.
    let cts_one = parse_candump_line("(0.000000) x 1CEC00F9#110101FFFFCBFE00")
        .unwrap()
        .2;
    n.tick(12, &[cts_one], &p, &mut out);
    n.tick(13, &[eom_ok], &p, &mut out);
    assert!(
        out.closed.is_empty(),
        "EOM after partial CTS must not close RTS"
    );
    // Second CTS (packet 2 of 2) transitions to WaitEom; wrong count EOM ignored, right count closes.
    let cts_two = parse_candump_line("(0.000000) x 1CEC00F9#110102FFFFCBFE00")
        .unwrap()
        .2;
    n.tick(14, &[cts_two], &p, &mut out);
    let eom_wrong = parse_candump_line("(0.000000) x 1CEC00F9#13090002FFCBFE00")
        .unwrap()
        .2;
    n.tick(15, &[eom_wrong], &p, &mut out);
    assert!(out.closed.is_empty());
    n.tick(16, &[eom_ok], &p, &mut out);
    assert_eq!(out.closed.len(), 1);

    // 2. Bad CTS sequence number (next = 0) aborts with reason 7 (Bad sequence number).
    let mut n2 = node();
    n2.tick(0, &[], &p, &mut out);
    n2.tick(10, &[req_dm2], &p, &mut out);
    let cts_bad = parse_candump_line("(0.000000) x 1CEC00F9#110100FFFFCBFE00")
        .unwrap()
        .2;
    n2.tick(12, &[cts_bad], &p, &mut out);
    assert!(out.events.contains(&NodeEvent::TpAbort {
        pgn: 65227,
        peer: 0xF9,
        reason: 7,
    }));

    // 3. TpDrop works on non-periodic request-triggered DM2 BAM.
    let mut n3 = node();
    assert!(n3.set_group_fault(65227, Some(GroupFault::TpDrop(2))));
    assert!(!n3.set_group_fault(65227, Some(GroupFault::Stop)));
    let (tx, ev) = run(&mut n3, 200, &[(10, "18EAFFF9#CBFE00")], &[], &two);
    assert!(ev.iter().any(|e| matches!(
        e,
        NodeEvent::TpDtDropped {
            pgn: 65227,
            packet: 2,
            ..
        }
    )));
    let dts: Vec<_> = tx
        .iter()
        .filter(|f| f.frame.pgn() == 60160 && f.frame.bytes()[0] == 2)
        .collect();
    assert!(dts.is_empty());
}

/// Regression M3: DM1/DM2 encodes MIL (SPN 1213) and Protect (SPN 987) lamps from `Lamps`.
#[test]
fn lamps_mil_and_protect() {
    let mut n = node();
    let v = values();
    let p = Published {
        values: &v,
        active: &[],
        previous: &[],
        lamps: Lamps {
            mil: 1,
            rsl: 0,
            awl: 1,
            protect: 1,
        },
    };
    let bytes = n.encode_group(65226, &p).unwrap();
    // bits 8-7 MIL=01, 6-5 RSL=00, 4-3 AWL=01, 2-1 Protect=01 => 0b01_00_01_01 = 0x45
    assert_eq!(bytes[0], 0x45);
    assert_eq!(Lamps::default().mil, 3);
    assert_eq!(Lamps::default().protect, 3);
}
