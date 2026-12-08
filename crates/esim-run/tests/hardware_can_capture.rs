//! Cross-check of `esim-run`'s J1939 DM1 output against the committed John Deere 5055E
//! tractor CAN capture tables under `data/reference/`:
//! - `data/reference/tractorhacking-can-data-5055e-checkengine-1of3/engine-dm1.toml`
//! - `data/reference/tractorhacking-can-data-5055e-idle10sec/engine-controller-messages.toml`
//!
//! Caveat stated in those files: the 5055E is a later-generation Deere tractor controller
//! (not a 4045HF285 Level 16 ECU), and `deere-4045-hf285-t3.j1939.toml` uses these captures
//! for J1939 addressing and broadcast timing (assumptions J11/J12). This test parses the
//! committed capture tables directly (no hard-coded capture byte constants) and checks that
//! unplugging the oil-pressure sensor produces matching DM1 arbitration ID, period, AWL/RSL
//! lamp state, flash byte, and SPN 100 / FMI 4 bytes, alongside three documented
//! SAE J1939-73 vs 5055E byte differences.

use std::path::{Path, PathBuf};

use esim_j1939::parse_candump_line;
use esim_run::{RunOptions, Scenario, run_scenario};
use serde::Deserialize;

#[derive(Deserialize)]
struct Dm1CaptureFile {
    dm1: Vec<CapturedDm1Row>,
}

#[derive(Deserialize)]
struct CapturedDm1Row {
    time: String,
    identifier: String,
    dlc: usize,
    data: String,
}

#[derive(Deserialize)]
struct IdleCaptureFile {
    active_fault_message_without_fault: bool,
    group: Vec<IdleGroup>,
}

#[derive(Deserialize)]
struct IdleGroup {
    pgn: u32,
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("repo root")
}

fn parse_scope_time_s(s: &str) -> f64 {
    if let Some(ms) = s.strip_suffix("ms") {
        ms.trim().parse::<f64>().expect("valid ms timestamp") * 1e-3
    } else if let Some(sec) = s.strip_suffix('s') {
        sec.trim().parse::<f64>().expect("valid s timestamp")
    } else {
        panic!("unexpected timestamp unit in capture: {s:?}");
    }
}

fn parse_hex_bytes(s: &str) -> Vec<u8> {
    s.split_whitespace()
        .map(|tok| u8::from_str_radix(tok, 16).expect("valid hex byte"))
        .collect()
}

/// Unplugging the oil-pressure sensor (`oil_p`, `open_signal`) on Deere 4045HF285 matches
/// the parsed John Deere 5055E tractor capture (`engine-dm1.toml`) on arbitration ID,
/// steady DM1 broadcast period, AWL/RSL lamp bits, flash byte, and SPN 100 / FMI 4 bytes,
/// while staying silent on DM1 while healthy as recorded in `engine-controller-messages.toml`.
#[test]
fn unplugged_oil_pressure_sensor_matches_deere_5055e_can_capture() {
    let root = repo_root();
    let dm1_toml = std::fs::read_to_string(
        root.join("data/reference/tractorhacking-can-data-5055e-checkengine-1of3/engine-dm1.toml"),
    )
    .expect("read engine-dm1.toml");
    let dm1_cap: Dm1CaptureFile = toml::from_str(&dm1_toml).expect("parse engine-dm1.toml");
    assert!(
        dm1_cap.dm1.len() >= 3,
        "expected >= 3 DM1 rows in capture file"
    );

    let idle_toml = std::fs::read_to_string(root.join(
        "data/reference/tractorhacking-can-data-5055e-idle10sec/engine-controller-messages.toml",
    ))
    .expect("read engine-controller-messages.toml");
    let idle_cap: IdleCaptureFile =
        toml::from_str(&idle_toml).expect("parse engine-controller-messages.toml");

    // Extract captured arbitration ID, bytes, and steady period directly from the file.
    let cap_id = u32::from_str_radix(&dm1_cap.dm1[0].identifier, 16).expect("parse capture ID");
    let cap_bytes = parse_hex_bytes(&dm1_cap.dm1[0].data);
    assert_eq!(cap_bytes.len(), dm1_cap.dm1[0].dlc);
    for row in &dm1_cap.dm1[1..] {
        assert_eq!(
            u32::from_str_radix(&row.identifier, 16).unwrap(),
            cap_id,
            "capture file ID changed across rows"
        );
        assert_eq!(parse_hex_bytes(&row.data), cap_bytes);
    }
    let cap_times: Vec<f64> = dm1_cap
        .dm1
        .iter()
        .map(|r| parse_scope_time_s(&r.time))
        .collect();
    // Steady periodic intervals (skipping the first trigger-aligned segment).
    let cap_period_s = cap_times.last().unwrap() - cap_times[cap_times.len() - 2];

    let text = r#"description = "Unplugged oil-pressure sensor cross-check against Deere 5055E capture"
variant = "deere-4045-hf285-t3"

[run]
seed = 1
duration_s = 6.0

[start]
speed_rpm = 1200.0
fuel_fraction = 0.25

[ecu]
t_run_s = 200.0

[schedule]
governor = "all_speed"
lever = [[0.0, 0.25], [6.0, 0.25]]
dyno = "torque"
dyno_setpoint = [[0.0, 60.0], [6.0, 60.0]]

[[fault]]
id = "oil_p_unplugged"
layer = "sensor"
target = "oil_p"
hook = "open_signal"
t_on_s = 2.0
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-hw-5055e-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let report = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(report.violation.is_none(), "{:?}", report.violation);

    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let _ = std::fs::remove_dir_all(&out);

    let mut dm1_frames: Vec<(f64, u32, Vec<u8>)> = Vec::new();
    let mut seen_pgns = std::collections::BTreeSet::new();

    for line in bus.lines() {
        let Some((t_ns, _, f)) = parse_candump_line(line) else {
            continue;
        };
        if !f.extended || f.sa() != 0 {
            continue;
        }
        let t_s = t_ns as f64 * 1e-9;
        let pgn = f.pgn();
        seen_pgns.insert(pgn);
        if pgn == 0xFECA {
            dm1_frames.push((t_s, f.id, f.bytes().to_vec()));
        }
    }

    // Core PGNs present in the 5055E idle capture also appear in our Deere broadcast stream.
    for core_pgn in [60928u32, 61444, 65263] {
        assert!(
            idle_cap.group.iter().any(|g| g.pgn == core_pgn),
            "expected PGN {core_pgn} in idle capture"
        );
        assert!(
            seen_pgns.contains(&core_pgn),
            "missing core PGN {core_pgn} from SA 0x00"
        );
    }

    // Healthy silence matches `active_fault_message_without_fault` from the idle capture.
    if !idle_cap.active_fault_message_without_fault {
        assert!(
            dm1_frames.iter().all(|(t, _, _)| *t >= 2.0),
            "unexpected DM1 before fault onset: {dm1_frames:?}"
        );
    }
    assert!(
        dm1_frames.len() >= 3,
        "expected >= 3 periodic DM1 frames after fault onset, got {}",
        dm1_frames.len()
    );

    // SAE J1939-73 full 8-byte payload emitted by our node (`C7FF64000401FFFF`).
    // Documented differences vs the parsed 6-byte 5055E capture (`04FF64000400`):
    // - unused MIL/Protect bits: 0xC3 (NotAvailable) vs 5055E 0x00 (Off)
    // - occurrence count: 1 vs 5055E 0
    // - 8-byte 0xFF padding vs 5055E 6-byte DLC
    const J1939_73_EXPECTED_DM1: [u8; 8] = [0xC7, 0xFF, 0x64, 0x00, 0x04, 0x01, 0xFF, 0xFF];

    for (t, id, d) in &dm1_frames {
        assert_eq!(
            *id, cap_id,
            "at {t:.3} s expected captured ID {cap_id:08X}, got {id:08X}"
        );
        assert_eq!(
            d.as_slice(),
            &J1939_73_EXPECTED_DM1,
            "at {t:.3} s unexpected SAE J1939-73 DM1 payload: {d:02X?}"
        );
        // Shared fields compared directly against the bytes parsed from `engine-dm1.toml`:
        // AWL/RSL lamp bits, flash byte, and SPN 100 / FMI 4 bytes.
        assert_eq!(d[0] & 0x3C, cap_bytes[0] & 0x3C, "AWL/RSL mismatch");
        assert_eq!(d[1], cap_bytes[1], "flash lamp byte mismatch");
        assert_eq!(&d[2..5], &cap_bytes[2..5], "SPN/FMI bytes mismatch");
    }
    for w in dm1_frames.windows(2) {
        let dt = w[1].0 - w[0].0;
        assert!(
            (dt - cap_period_s).abs() < 0.01,
            "DM1 period {dt:.4} s vs captured {cap_period_s:.4} s"
        );
    }
}
