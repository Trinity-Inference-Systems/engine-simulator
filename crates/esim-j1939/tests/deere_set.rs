//! The audited J1939 behaviour of Engine 1's message set
//! (`data/engines/deere-4045/model/deere-4045-hf285-t3.j1939.toml`, assumptions J3–J18 as
//! the assumption audit applied them from a published capture of a Deere engine controller):
//! broadcasts 3 ms after the claim, no DM1 while no fault is active, requests answered on a
//! 50 ms service cycle, the complete engine configuration and total fuel used.

use std::f64::consts::PI;

use esim_j1939::{
    CanFrame, DtcEntry, Lamps, MessageSet, Node, NodeConfig, NodeOutput, Published, ValueStatus,
    parse_candump_line,
};

const QUANTITIES: [&str; 34] = [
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
    "ec1_torque_1",
    "ec1_speed_2",
    "ec1_torque_2",
    "ec1_speed_3",
    "ec1_torque_3",
    "ec1_speed_4",
    "ec1_torque_4",
    "ec1_speed_5",
    "ec1_torque_5",
    "total_fuel",
];

fn set() -> MessageSet {
    let r = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let layouts = std::fs::read_to_string(r.join("data/datalink/j1939-layouts.toml")).unwrap();
    let set = std::fs::read_to_string(
        r.join("data/engines/deere-4045/model/deere-4045-hf285-t3.j1939.toml"),
    )
    .unwrap();
    MessageSet::parse(&layouts, &set, &QUANTITIES, 1_000_000).unwrap()
}

fn values() -> Vec<(f64, ValueStatus)> {
    let mut v = vec![(0.0, ValueStatus::Valid); QUANTITIES.len()];
    let rpm = |n: f64| n * PI / 30.0;
    let mut put = |n: &str, x: f64| v[QUANTITIES.iter().position(|q| *q == n).unwrap()].0 = x;
    put("low_idle_speed", rpm(800.0));
    put("ec1_torque_1", 0.5);
    put("ec1_speed_2", rpm(2200.0));
    put("ec1_torque_2", 0.75);
    put("high_idle_speed", rpm(2400.0));
    put("reference_torque", 481.0);
    put("total_fuel", 1.25);
    v
}

/// Runs a fresh node over ticks `0..=last` with `rx` frames at their ticks.
fn run(last: u64, rx: &[(u64, &str)], active: &[DtcEntry]) -> Vec<(u64, u32, Vec<u8>)> {
    let mut n = Node::new(&NodeConfig {
        set: set(),
        seed: 1,
        jitter_ticks: vec![],
    });
    let v = values();
    let p = Published {
        values: &v,
        active,
        previous: &[],
        lamps: Lamps {
            awl: u8::from(!active.is_empty()),
            rsl: 0,
            ..Lamps::default()
        },
    };
    let mut out = NodeOutput::with_capacity();
    let mut tx = Vec::new();
    for k in 0..=last {
        let frames: Vec<CanFrame> = rx
            .iter()
            .filter(|(t, _)| *t == k)
            .map(|(_, s)| parse_candump_line(&format!("(0.000000) x {s}")).unwrap().2)
            .collect();
        n.tick(k, &frames, &p, &mut out);
        tx.extend(
            out.tx
                .iter()
                .map(|f| (f.tick, f.frame.id, f.frame.bytes().to_vec())),
        );
    }
    tx
}

fn pgn(id: u32) -> u32 {
    let pf = (id >> 16) & 0xFF;
    if pf < 240 {
        (id >> 8) & 0x3FF00
    } else {
        (id >> 8) & 0x3FFFF
    }
}

/// The first EEC1 goes out 3 ms after the address claim, and the claim carries
/// manufacturer code 33 (John Deere) in the NAME.
#[test]
fn broadcasts_start_3_ms_after_the_claim_with_a_deere_name() {
    let tx = run(20, &[], &[]);
    let claim = tx.iter().find(|f| pgn(f.1) == 60928).unwrap();
    assert_eq!(claim.0, 0);
    let name = u64::from_le_bytes(claim.2[..8].try_into().unwrap());
    assert_eq!((name >> 21) & 0x7FF, 33);
    let eec1 = tx.iter().find(|f| pgn(f.1) == 61444).unwrap();
    assert_eq!(eec1.0, 3);
}

/// No DM1 while no fault is active; with a fault, DM1 every second at priority 7.
#[test]
fn dm1_only_while_a_fault_is_active() {
    let quiet = run(3000, &[], &[]);
    assert!(!quiet.iter().any(|f| pgn(f.1) == 65226));
    let one = [DtcEntry {
        spn: 110,
        fmi: 3,
        oc: 1,
    }];
    let dm1: Vec<_> = run(3000, &[], &one)
        .into_iter()
        .filter(|f| pgn(f.1) == 65226)
        .collect();
    assert_eq!(dm1.len(), 3);
    assert_eq!(dm1[1].0 - dm1[0].0, 1000);
    assert_eq!(dm1[0].1 >> 26, 7);
}

/// A request is answered at the next point of the 50 ms service cycle, not in the tick it
/// arrives; a request for the address claim is answered at once.
#[test]
fn requests_wait_for_the_50_ms_service_cycle() {
    let tx = run(
        120,
        &[(57, "18EA00F9#E5FE00"), (60, "18EAFFF9#00EE00")],
        &[],
    );
    let hours: Vec<_> = tx.iter().filter(|f| pgn(f.1) == 65253).collect();
    assert_eq!(hours.len(), 1);
    assert_eq!(hours[0].0, 100);
    assert!(tx.iter().any(|f| f.0 == 60 && pgn(f.1) == 60928));
}

/// The engine configuration carries every point of the torque map, and total fuel used
/// is answered on request in its 0.5 L resolution.
#[test]
fn engine_configuration_is_complete_and_fuel_used_is_on_request() {
    let mut n = Node::new(&NodeConfig {
        set: set(),
        seed: 1,
        jitter_ticks: vec![],
    });
    let v = values();
    let p = Published {
        values: &v,
        active: &[],
        previous: &[],
        lamps: Lamps::default(),
    };
    let ec1 = n.encode_group(65251, &p).unwrap().to_vec();
    assert_eq!(u16::from_le_bytes([ec1[0], ec1[1]]), 6400);
    assert_eq!(ec1[2], 50 + 125);
    assert_eq!(u16::from_le_bytes([ec1[3], ec1[4]]), 17600);
    assert_eq!(ec1[5], 75 + 125);
    assert_eq!(u16::from_le_bytes([ec1[15], ec1[16]]), 19200);
    assert_eq!(u16::from_le_bytes([ec1[19], ec1[20]]), 481);
    let lfc = n.encode_group(65257, &p).unwrap().to_vec();
    assert_eq!(u32::from_le_bytes(lfc[4..8].try_into().unwrap()), 2500);
    assert!(
        !set()
            .groups
            .iter()
            .any(|g| g.pgn == 65257 && g.period_ticks.is_some())
    );
}

/// DM1 frames of a run whose active list holds one code from tick 500 to 2499 and none
/// otherwise, with or without the all-clear DM1 at the heal (J20): (tick, codes present,
/// cause of the record).
fn heal_run(all_clear: bool) -> Vec<(u64, bool, u8)> {
    let mut set = set();
    set.dm1_all_clear_on_heal = all_clear;
    let mut n = Node::new(&NodeConfig {
        set,
        seed: 1,
        jitter_ticks: vec![],
    });
    let v = values();
    let one = [DtcEntry {
        spn: 110,
        fmi: 3,
        oc: 1,
    }];
    let mut out = NodeOutput::with_capacity();
    let mut dm1 = Vec::new();
    for k in 0..=6000 {
        let active: &[DtcEntry] = if (500..2500).contains(&k) { &one } else { &[] };
        let p = Published {
            values: &v,
            active,
            previous: &[],
            lamps: Lamps {
                awl: u8::from(!active.is_empty()),
                rsl: 0,
                ..Lamps::default()
            },
        };
        n.tick(k, &[], &p, &mut out);
        for f in out.tx.iter().filter(|f| pgn(f.frame.id) == 65226) {
            let cause = out
                .records
                .iter()
                .find(|r| r.seq == f.seq)
                .map_or(0, |r| r.cause);
            dm1.push((f.tick, f.frame.bytes()[2..6] != [0, 0, 0, 0], cause));
        }
    }
    dm1
}

/// J20 nominal: once the list is empty the engine falls silent, without an all-clear DM1.
/// The alternative (scenario option `[j1939] dm1_all_clear`): one DM1 without codes in the
/// tick the list becomes empty, logged as a change of state, then silence.
#[test]
fn dm1_at_the_heal_silent_or_one_all_clear() {
    let silent = heal_run(false);
    assert!(
        silent
            .iter()
            .all(|&(t, codes, _)| codes && (500..2500).contains(&t))
    );
    assert_eq!(silent.len(), 2);
    let clear = heal_run(true);
    assert_eq!(&clear[..2], &silent[..]);
    assert_eq!(&clear[2..], &[(2500, false, esim_j1939::CAUSE_CHANGE)]);
}
