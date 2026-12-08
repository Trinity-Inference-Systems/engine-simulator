//! Engine 3 (DT 466 EPA04) through `esim-run`: the scenario of
//! `data/scenarios/navistar-dt466/ops-faults-and-links.toml` sets the CAN 2 and sensor
//! codes at their printed or assumed times, answers the service tool on J1587, reports the
//! request and the CAN 2 module states as events and writes every log.

use std::path::Path;

use esim_run::{RunOptions, Scenario, run_scenario};

/// The silent EGR drive module sets DTC 368 (SID 146 FMI 7) one second after its last
/// message, the open ECT sensor DTC 115 (PID 110 FMI 3) after its printed 0.35 s, the
/// amber ENGINE lamp lights, PID 194 carries both on the ATA link, CAN 2 is captured, the
/// events show the module's safe state at once, its loss with DTC 368 and the service
/// tool's request, and no invariant is violated.
#[test]
fn can2_loss_and_open_sensor_set_their_codes() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../data/scenarios/navistar-dt466/ops-faults-and-links.toml");
    let text = std::fs::read_to_string(&path).unwrap();
    let s = Scenario::parse(&text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-dt466-test-{}", std::process::id()));
    let r = run_scenario(
        &text,
        &s,
        &RunOptions {
            out: out.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    assert_eq!(r.ticks, 8000);
    let names: Vec<String> = r
        .files
        .iter()
        .filter_map(|(p, _)| p.file_name().map(|n| n.to_string_lossy().into_owned()))
        .collect();
    for f in [
        "truth.parquet",
        "events.parquet",
        "bus.log",
        "j1708.log",
        "can2.log",
    ] {
        assert!(names.iter().any(|n| n == f), "{f} missing from {names:?}");
    }
    let j1708 = std::fs::read_to_string(out.join("j1708.log")).unwrap();
    // PID 194 with SID 146 FMI 7 (active, count follows) after 2 s.
    let t368 = j1708
        .lines()
        .find(|l| l.contains("80C2") && l.contains("92B7"))
        .and_then(|l| l[1..l.find(')').unwrap()].parse::<f64>().ok())
        .expect("DTC 368 on PID 194");
    assert!((1.9..2.1).contains(&t368), "DTC 368 at {t368} s");
    // PID 110 FMI 3 (6E A3) joins it after the open sensor at 3 s.
    assert!(
        j1708
            .lines()
            .any(|l| l.contains("80C2") && l.contains("6EA3") && l.contains("92B7")),
        "DTC 115 and 368 on PID 194"
    );
    let can2 = std::fs::read_to_string(out.join("can2.log")).unwrap();
    // The EGR drive module's position (0xFF03 from 0x02) stops at the fault.
    let last_pos = can2
        .lines()
        .rfind(|l| l.contains("0CFF0302#"))
        .and_then(|l| l[1..l.find(')').unwrap()].parse::<f64>().ok())
        .unwrap();
    assert!(last_pos < 1.0, "position reports until {last_pos} s");
    let events: Vec<(f64, String, String, serde_json::Value)> =
        std::fs::read_to_string(out.join("live.jsonl"))
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
            .filter(|v| v["k"] == "event")
            .map(|v| {
                (
                    v["t"].as_f64().unwrap(),
                    v["kind"].as_str().unwrap().to_string(),
                    v["source"].as_str().unwrap().to_string(),
                    v["payload"].clone(),
                )
            })
            .collect();
    let at = |kind: &str, source: &str| {
        events
            .iter()
            .find(|e| e.1 == kind && e.2 == source)
            .map(|e| (e.0, e.3.clone()))
            .unwrap_or_else(|| panic!("no {kind} event of {source} in {events:?}"))
    };
    // The unpowered module closes the valve at once; the ECM misses it after 1 s.
    let (t_safe, p) = at("can2_safe_state", "egr_module");
    assert!(
        (0.99..1.02).contains(&t_safe) && p["on"] == 1,
        "{t_safe} {p}"
    );
    let (t_lost, _) = at("can2_lost", "egr_module");
    let (t_dtc, _) = at("dtc_active", "s146.7");
    assert!((1.9..2.1).contains(&t_lost) && (t_dtc - t_lost).abs() < 0.01);
    // The IDM keeps its link.
    assert!(!events.iter().any(|e| e.2 == "idm"), "{events:?}");
    // The service tool (MID 172) asks for PID 194 (PID 0, data C2) at 6 s.
    let (t_rx, p) = at("j1587_rx", "j1587");
    assert!((5.99..6.01).contains(&t_rx));
    assert_eq!(p["mid"], 172);
    assert_eq!(p["params"][0]["pid"], 0);
    assert_eq!(p["params"][0]["data"], "C2");
    let _ = std::fs::remove_dir_all(&out);
}

/// With the pedal released and no load the ECM holds low idle, the printed 700 rpm, instead
/// of letting the engine stall.
#[test]
fn released_pedal_holds_low_idle() {
    let text = r#"
description = "DT 466: pedal released, no load"
variant = "navistar-dt466-epa04"

[run]
seed = 3
duration_s = 20.0

[start]
speed_rpm = 1000.0
fuel_fraction = 0.1

[schedule]
governor = "pedal"
lever = [[0.0, 0.0]]
dyno = "torque"
dyno_setpoint = [[0.0, 0.0]]
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-dt466-idle-{}", std::process::id()));
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let mut lines = live.lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    let i = header["measured"]
        .as_array()
        .unwrap()
        .iter()
        .position(|n| n == "ecu.speed_rad_per_s")
        .unwrap();
    let rpm: Vec<f64> = lines
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .filter(|v| v["k"] == "measured" && v["v"][1].as_f64().unwrap() > 15.0)
        .map(|v| v["v"][i].as_f64().unwrap() * 30.0 / std::f64::consts::PI)
        .collect();
    assert!(!rpm.is_empty());
    for n in rpm {
        assert!((680.0..720.0).contains(&n), "{n} rpm at low idle");
    }
    let _ = std::fs::remove_dir_all(&out);
}

/// SID codes (such as DTC 368 / SID 146 -> SPN 2791) appear in J1939 DM1, and a J1939 DM11
/// request clears active codes rather than leaving them set.
#[test]
fn j1939_dm1_includes_sid_codes_and_dm11_clears_active() {
    // Request PGN 65235 (DM11 = 0xFED3) from service tool 0xF9 to ECM 0x00:
    // CAN ID 0x18EA00F9, payload D3 FE 00.
    let text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 4
duration_s = 6.0
[start]
speed_rpm = 1800.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "can2"
target = "egr_module"
hook = "silent"
t_on_s = 0.5
t_off_s = 3.2
[[bus_input]]
t_s = 3.5
frame = "18EA00F9#D3FE00"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-dt466-dm11-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    // SPN 2791 = 0x0AE7, FMI 7, OC 1 -> DM1 DTC bytes: E7 0A 07 01.
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let dm1_with_2791 = bus
        .lines()
        .any(|l| l.contains("18FECA00#") && l.contains("E70A07"));
    assert!(
        dm1_with_2791,
        "expected SPN 2791 FMI 7 in J1939 DM1:\n{bus}"
    );
    // After DM11 at 3.5 s (while DTC 368 was still in its 1 s heal window), the next DM1
    // before 4.4 s must already be empty (not waiting until ~4.2 s + period to heal).
    let cleared_by_4s = bus.lines().any(|l| {
        let Some(t) = l
            .strip_prefix('(')
            .and_then(|s| s.split_once(')'))
            .and_then(|(ts, _)| ts.parse::<f64>().ok())
        else {
            return false;
        };
        t > 3.5 && t < 4.4 && l.contains("18FECA00#") && l.ends_with("00000000FFFF")
    });
    assert!(cleared_by_4s, "expected empty DM1 right after DM11:\n{bus}");
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    assert!(
        live.lines()
            .any(|l| l.contains("\"dtc_cleared\"") && l.contains("\"active\"")),
        "expected DM11 active clear event"
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// Engine 3 parity: cold start, crank-angle level, `suppress` + `dtc_pending`, `sup1`
/// ratiometric supply offset, `wrong_transfer`, and `layer = "j1587"` stop fault all run
/// cleanly with zero invariant violations.
#[test]
fn cold_start_crank_angle_suppress_and_j1587_faults() {
    let text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 5
duration_s = 2.0
level = "crank_angle"
[start]
speed_rpm = 1800.0
fuel_fraction = 0.5
cold = true
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "sensor"
target = "ect"
hook = "open_signal"
t_on_s = 0.2
[[fault]]
layer = "ecu"
target = "p110.3"
hook = "suppress"
t_on_s = 0.1
t_off_s = 1.0
[[fault]]
layer = "sensor"
target = "sup1"
hook = "supply_offset"
value = -0.3
t_on_s = 0.3
t_off_s = 0.8
[[fault]]
layer = "sensor"
target = "eot"
hook = "wrong_transfer"
t_on_s = 0.3
[[fault]]
layer = "j1587"
target = "190"
hook = "stop"
t_on_s = 0.8
t_off_s = 1.6
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-dt466-parity-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let mut t_pend = None;
    let mut t_act = None;
    for l in live.lines() {
        let v: serde_json::Value = serde_json::from_str(l).unwrap();
        if v["k"] == "event" && v["source"] == "p110.3" {
            if v["kind"] == "dtc_pending" {
                t_pend = Some(v["t"].as_f64().unwrap());
            } else if v["kind"] == "dtc_active" {
                t_act = Some(v["t"].as_f64().unwrap());
            }
        }
    }
    let tp = t_pend.expect("expected dtc_pending for DT 466 p110.3");
    let ta = t_act.expect("expected dtc_active for DT 466 p110.3");
    assert!(tp >= 1.0, "pending fired during suppression at {tp}");
    assert!(ta > tp, "active {ta} not after pending {tp}");
    let _ = std::fs::remove_dir_all(&out);
}

fn live_col_tail(out: &Path, stream: &str, col: &str, t_min: f64) -> Vec<f64> {
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let mut lines = live.lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    let idx = header[stream]
        .as_array()
        .unwrap()
        .iter()
        .position(|v| v == col)
        .unwrap_or_else(|| panic!("missing {stream} column {col}"));
    lines
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .filter(|v| v["k"] == stream && v["v"][1].as_f64().unwrap() >= t_min)
        .map(|v| v["v"][idx].as_f64().unwrap())
        .collect()
}

/// Low idle (700 rpm, no load) and high idle (full pedal, no load) meet Navistar
/// EGES-270-1 Appendix A (`p. 602`): low idle ICP `4.5 ± 0.5 MPa`, EOP `>= 205 kPa`;
/// high idle ICP `15 ± 2 MPa`, EOP `>= 480 kPa`.
#[test]
fn low_and_high_idle_meet_eges_270_1_appendix_a() {
    let low_text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 10
duration_s = 15.0
noise = false
[start]
speed_rpm = 1000.0
fuel_fraction = 0.1
[schedule]
governor = "pedal"
lever = [[0.0, 0.0]]
dyno = "torque"
dyno_setpoint = [[0.0, 0.0]]
"#;
    let out_low = std::env::temp_dir().join(format!("esim-dt466-appa-low-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out_low);
    let r_low = run_scenario(
        low_text,
        &Scenario::parse(low_text).unwrap(),
        &RunOptions {
            out: out_low.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r_low.violation.is_none(), "{:?}", r_low.violation);
    let icp_low = *live_col_tail(&out_low, "measured", "icp.value", 12.0)
        .last()
        .unwrap();
    let eop_low = *live_col_tail(&out_low, "measured", "eop.value", 12.0)
        .last()
        .unwrap();
    assert!(
        (4.0e6..=5.0e6).contains(&icp_low),
        "low-idle ICP {:.2} MPa outside EGES-270-1 4.5 ± 0.5 MPa",
        icp_low / 1e6
    );
    assert!(
        eop_low >= 205.0e3,
        "low-idle EOP {:.1} kPa below EGES-270-1 min 205 kPa",
        eop_low / 1e3
    );
    let _ = std::fs::remove_dir_all(&out_low);

    let high_text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 11
duration_s = 10.0
noise = false
[start]
speed_rpm = 2400.0
fuel_fraction = 0.1
[schedule]
governor = "pedal"
lever = [[0.0, 1.0]]
dyno = "torque"
dyno_setpoint = [[0.0, 0.0]]
"#;
    let out_hi = std::env::temp_dir().join(format!("esim-dt466-appa-hi-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out_hi);
    let r_hi = run_scenario(
        high_text,
        &Scenario::parse(high_text).unwrap(),
        &RunOptions {
            out: out_hi.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r_hi.violation.is_none(), "{:?}", r_hi.violation);
    let icp_hi = *live_col_tail(&out_hi, "measured", "icp.value", 8.0)
        .last()
        .unwrap();
    let eop_hi = *live_col_tail(&out_hi, "measured", "eop.value", 8.0)
        .last()
        .unwrap();
    assert!(
        (13.0e6..=17.0e6).contains(&icp_hi),
        "high-idle ICP {:.2} MPa outside EGES-270-1 15 ± 2 MPa",
        icp_hi / 1e6
    );
    assert!(
        eop_hi >= 480.0e3,
        "high-idle EOP {:.1} kPa below EGES-270-1 min 480 kPa",
        eop_hi / 1e3
    );
    let _ = std::fs::remove_dir_all(&out_hi);
}

/// Regression checks for Navistar DT 466:
/// 1. Clean tick-0 start & ICP open-loop `steady_duty` fallback (no 0.0/1.0 IPR slam);
/// 2. CAN 2 `BusOpen` waits for timeout before safe-state cutoff AND emits DTC 543 as
///    SPN 1231 on J1939 DM1 (not ABS fallback SPN 805);
/// 3. `[wear] inj` + `coolant_pump` flow fault affect delivered fuel and EGR-mixed `im.t_k`;
/// 4. `navistar-dt466-epa04-245hp` with `cac_leak` + `injector` open in `crank_angle` mode.
#[test]
fn dt466_open_loop_wear_coolant_bus_open_245hp_and_ca_injector_regressions() {
    // 1. Tick-0 clean start + ICP open sensor -> open-loop steady_duty fallback (no IPR slam).
    let icp_text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 12
duration_s = 3.0
noise = false
[start]
speed_rpm = 1800.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "sensor"
target = "icp"
hook = "open_signal"
t_on_s = 1.0
"#;
    let out1 = std::env::temp_dir().join(format!("esim-dt466-reg1-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out1);
    let r1 = run_scenario(
        icp_text,
        &Scenario::parse(icp_text).unwrap(),
        &RunOptions {
            out: out1.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r1.violation.is_none(), "{:?}", r1.violation);
    let ipr = live_col_tail(&out1, "measured", "ecu.ipr_duty", 0.0);
    assert!(
        ipr.iter().all(|&u| (0.12..=0.88).contains(&u)),
        "IPR slammed to rail during tick-0 or open-loop fallback: min={:.3} max={:.3}",
        ipr.iter().copied().fold(f64::INFINITY, f64::min),
        ipr.iter().copied().fold(f64::NEG_INFINITY, f64::max),
    );
    let live1 = std::fs::read_to_string(out1.join("live.jsonl")).unwrap();
    assert!(
        live1
            .lines()
            .any(|l| l.contains("\"dtc_active\"") && l.contains("\"p164.4\"")),
        "expected DTC 124 (p164.4) on open ratiometric ICP sensor"
    );
    let _ = std::fs::remove_dir_all(&out1);

    // 2. CAN 2 `bus` silent (BusOpen): modules stay powered so safe state waits for timeout,
    //    and DTC 543 (s155.7) emits SPN 1231 (0x04CF -> CF0407) on J1939 DM1.
    let bus_text = r#"
variant = "navistar-dt466-epa04"
[run]
seed = 13
duration_s = 4.0
noise = false
[start]
speed_rpm = 1800.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "can2"
target = "bus"
hook = "silent"
t_on_s = 1.0
"#;
    let out2 = std::env::temp_dir().join(format!("esim-dt466-reg2-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out2);
    let r2 = run_scenario(
        bus_text,
        &Scenario::parse(bus_text).unwrap(),
        &RunOptions {
            out: out2.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r2.violation.is_none(), "{:?}", r2.violation);
    let live2 = std::fs::read_to_string(out2.join("live.jsonl")).unwrap();
    let t_safe_idm = live2
        .lines()
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .find(|v| v["k"] == "event" && v["kind"] == "can2_safe_state" && v["source"] == "idm")
        .map(|v| v["t"].as_f64().unwrap())
        .expect("expected idm can2_safe_state on BusOpen");
    assert!(
        t_safe_idm >= 1.4,
        "BusOpen should wait for module timeout before safe state, fired at {t_safe_idm}"
    );
    // Both IDM (DTC 543 -> SPN 1231 FMI 7 = CF 04 07) and EGR module (DTC 368 -> SPN 2791
    // FMI 7 = E7 0A 07) are lost on CAN 2 BusOpen, so DM1 transmits as a 2-DTC BAM message
    // over TP.DT (`1CEBFF00#`). Reassemble the TP.DT payload stream and check both codes.
    let bus2 = std::fs::read_to_string(out2.join("bus.log")).unwrap();
    let mut bam_payload = Vec::new();
    for line in bus2.lines() {
        if let Some((_, hex)) = line.split_once("EBFF00#")
            && hex.len() >= 16
        {
            for i in (2..16).step_by(2) {
                bam_payload.push(u8::from_str_radix(&hex[i..i + 2], 16).unwrap());
            }
        }
    }
    assert!(
        bam_payload.windows(3).any(|w| w == [0xCF, 0x04, 0x07]),
        "expected SPN 1231 FMI 7 (CF 04 07) in BAM DM1 for DTC 543"
    );
    assert!(
        bam_payload.windows(3).any(|w| w == [0xE7, 0x0A, 0x07]),
        "expected SPN 2791 FMI 7 (E7 0A 07) in BAM DM1 for DTC 368"
    );
    let _ = std::fs::remove_dir_all(&out2);

    // 3. `[wear] inj = 1.0` reduces delivered fuel, and `coolant_pump` flow fault raises EGR-mixed im.t_k.
    let base_wear = |extra: &str| {
        format!(
            r#"
variant = "navistar-dt466-epa04"
[run]
seed = 14
duration_s = 3.0
noise = false
[start]
speed_rpm = 1800.0
fuel_fraction = 0.6
[schedule]
governor = "pedal"
lever = [[0.0, 0.6]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
{extra}
"#
        )
    };
    let out3a = std::env::temp_dir().join(format!("esim-dt466-reg3a-{}", std::process::id()));
    let out3b = std::env::temp_dir().join(format!("esim-dt466-reg3b-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out3a);
    let _ = std::fs::remove_dir_all(&out3b);
    let t3a = base_wear("");
    let t3b = base_wear(
        r#"
[wear]
inj = 1.0
[[fault]]
layer = "plant"
target = "coolant_pump"
hook = "flow_factor"
value = 0.25
t_on_s = 0.2
"#,
    );
    assert!(
        run_scenario(
            &t3a,
            &Scenario::parse(&t3a).unwrap(),
            &RunOptions {
                out: out3a.clone(),
                live: true,
                ..RunOptions::default()
            }
        )
        .unwrap()
        .violation
        .is_none()
    );
    assert!(
        run_scenario(
            &t3b,
            &Scenario::parse(&t3b).unwrap(),
            &RunOptions {
                out: out3b.clone(),
                live: true,
                ..RunOptions::default()
            }
        )
        .unwrap()
        .violation
        .is_none()
    );
    let q_a = *live_col_tail(&out3a, "measured", "ecu.q_delivered_kg", 2.5)
        .last()
        .unwrap();
    let q_b = *live_col_tail(&out3b, "measured", "ecu.q_delivered_kg", 2.5)
        .last()
        .unwrap();
    assert!(
        q_b < 0.98 * q_a,
        "wear inj=1.0 must reduce delivered fuel: fresh={q_a:.6e}, worn={q_b:.6e}"
    );
    let tim_a = *live_col_tail(&out3a, "truth", "im.t_k", 2.5)
        .last()
        .unwrap();
    let tim_b = *live_col_tail(&out3b, "truth", "im.t_k", 2.5)
        .last()
        .unwrap();
    let tegr_a = *live_col_tail(&out3a, "truth", "egr.t_out_k", 2.5)
        .last()
        .unwrap();
    let tegr_b = *live_col_tail(&out3b, "truth", "egr.t_out_k", 2.5)
        .last()
        .unwrap();
    assert!(
        tim_b > tim_a + 0.2 && tegr_b > tegr_a + 5.0,
        "coolant_pump fault must raise EGR cooler & manifold temps: im {tim_a:.2}->{tim_b:.2} K, egr {tegr_a:.2}->{tegr_b:.2} K"
    );
    let _ = std::fs::remove_dir_all(&out3a);
    let _ = std::fs::remove_dir_all(&out3b);

    // 4. `navistar-dt466-epa04-245hp` with `cac_leak` + single-cylinder open injector in crank_angle mode.
    let ca_text = r#"
variant = "navistar-dt466-epa04-245hp"
[run]
seed = 15
duration_s = 2.0
level = "crank_angle"
noise = false
[start]
speed_rpm = 1800.0
fuel_fraction = 0.6
[schedule]
governor = "pedal"
lever = [[0.0, 0.6]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "plant"
target = "cac_leak"
hook = "area_factor"
value = 0.2
t_on_s = 0.3
[[fault]]
layer = "injector"
target = "3"
hook = "open"
t_on_s = 0.8
"#;
    let out4 = std::env::temp_dir().join(format!("esim-dt466-reg4-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out4);
    let r4 = run_scenario(
        ca_text,
        &Scenario::parse(ca_text).unwrap(),
        &RunOptions {
            out: out4.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r4.violation.is_none(), "{:?}", r4.violation);
    let live4 = std::fs::read_to_string(out4.join("live.jsonl")).unwrap();
    assert!(
        live4
            .lines()
            .any(|l| l.contains("\"dtc_active\"") && l.contains("\"s3.5\"")),
        "expected injector #3 open code s3.5"
    );
    let _ = std::fs::remove_dir_all(&out4);
}
