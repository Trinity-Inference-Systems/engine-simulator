//! Integration tests for vehicle road-load, generator-set constant-power load, and
//! `[wear]` initial degradation state loading across `esim-run`.

use std::path::PathBuf;

use esim_run::{RunOptions, Scenario, run_scenario};

fn temp_out(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("esim-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

/// Extracts `(t_s, value)` rows for `col` from a `live.jsonl` stream's truth header and
/// rows.
fn live_truth_series(live_path: &std::path::Path, col: &str) -> Vec<(f64, f64)> {
    let raw = std::fs::read_to_string(live_path).unwrap();
    let mut idx = None;
    let mut out = Vec::new();
    for line in raw.lines() {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        if v["k"] == "header" {
            let cols = v["truth"].as_array().unwrap();
            idx = cols.iter().position(|c| c.as_str() == Some(col));
        } else if v["k"] == "truth" {
            let i = idx.unwrap_or_else(|| panic!("column {col} missing from live header"));
            let vals = v["v"].as_array().unwrap();
            let t = vals[1].as_f64().unwrap();
            let y = vals[i].as_f64().unwrap();
            out.push((t, y));
        }
    }
    out
}

/// A rigid-driveline vehicle climbing a grade increases load torque and slows the crank
/// under constant pedal without violating any kernel invariant.
#[test]
fn vehicle_grade_climb_loads_and_slows_engine() {
    let text = r#"description = "Vehicle grade climb"
variant = "deere-4045-hf285-t3"

[run]
seed = 7
duration_s = 3.0

[start]
speed_rpm = 1800.0
fuel_fraction = 0.45

[schedule]
governor = "pedal"
lever = [[0.0, 0.50], [3.0, 0.50]]
dyno = "vehicle"
dyno_setpoint = [[0.0, 0.0], [1.0, 0.0], [1.2, 0.08], [3.0, 0.08]]

[schedule.vehicle]
m_kg = 9000.0
c_rr = 0.01
cd_a_m2 = 4.0
r_wheel_m = 0.48
i_gear = 2.0
i_axle = 4.1
eta_drive = 0.90
j_wheel_kg_m2 = 12.0
"#;
    let s = Scenario::parse(text).unwrap();
    let out = temp_out("vehicle-grade");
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
    assert_eq!(r.ticks, 3000);
    let tq = live_truth_series(&out.join("live.jsonl"), "dyno.torque_n_m");
    let om = live_truth_series(&out.join("live.jsonl"), "crank.omega_rad_per_s");
    let tq_flat = tq.iter().find(|(t, _)| *t >= 0.5).unwrap().1;
    let tq_hill = tq.iter().rfind(|(t, _)| *t >= 2.5).unwrap().1;
    let om_flat = om.iter().find(|(t, _)| *t >= 0.8).unwrap().1;
    let om_hill = om.last().unwrap().1;
    assert!(
        tq_hill > tq_flat + 150.0,
        "uphill torque {tq_hill:.1} should exceed flat {tq_flat:.1}"
    );
    assert!(
        om_hill < om_flat - 1.0,
        "uphill speed {om_hill:.2} rad/s should fall below flat {om_flat:.2} rad/s"
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// A constant-electrical-power genset load step raises load torque proportionally while the
/// all-speed governor holds crank speed near its setpoint with zero invariant violations.
#[test]
fn genset_load_step_increases_torque_under_isochronous_governor() {
    let text = r#"description = "Genset step load"
variant = "deere-4045-hf285-t3"

[run]
seed = 9
duration_s = 3.0

[start]
speed_rpm = 1800.0
fuel_fraction = 0.35

[schedule]
governor = "all_speed"
lever = [[0.0, 0.65], [3.0, 0.65]]
dyno = "genset"
dyno_setpoint = [[0.0, 20000.0], [1.0, 20000.0], [1.05, 65000.0], [3.0, 65000.0]]

[schedule.genset]
eta_gen = 0.92
j_kg_m2 = 1.5
"#;
    let s = Scenario::parse(text).unwrap();
    let out = temp_out("genset-step");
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
    assert_eq!(r.ticks, 3000);
    let tq = live_truth_series(&out.join("live.jsonl"), "dyno.torque_n_m");
    let om = live_truth_series(&out.join("live.jsonl"), "crank.omega_rad_per_s");
    let tq_lo = tq.iter().find(|(t, _)| *t >= 0.8).unwrap().1;
    let tq_hi = tq.last().unwrap().1;
    let om_end = om.last().unwrap().1;
    assert!(
        tq_hi > tq_lo * 2.5,
        "high-load torque {tq_hi:.1} should be ~3x low-load {tq_lo:.1}"
    );
    assert!(
        (om_end * 30.0 / std::f64::consts::PI - 1800.0).abs() < 250.0,
        "governed genset speed stayed near target: {:.1} rpm",
        om_end * 30.0 / std::f64::consts::PI
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// Loading a worn state via `[wear]` (both `state_file` and inline fields) measurably
/// lowers intake manifold boost compared with a new engine at the same speed and pedal.
#[test]
fn wear_section_degrades_boost_and_supports_state_file() {
    let base_text = r#"description = "Baseline new engine"
variant = "deere-4045-hf285-t3"

[run]
seed = 3
duration_s = 2.0

[start]
speed_rpm = 2200.0
fuel_fraction = 0.9

[schedule]
governor = "pedal"
lever = [[0.0, 0.95], [2.0, 0.95]]
dyno = "speed"
dyno_setpoint = [[0.0, 2200.0], [2.0, 2200.0]]
"#;
    let state_file =
        std::env::temp_dir().join(format!("esim-wear-snap-{}.toml", std::process::id()));
    std::fs::write(
        &state_file,
        "dust_kg = 0.65\ncomp = 0.85\nturb = 0.85\ncac = 0.80\n",
    )
    .unwrap();
    let worn_text = format!(
        "{base_text}\n[wear]\nstate_file = {:?}\ninj = 0.6\n",
        state_file.to_string_lossy()
    );

    let out_new = temp_out("wear-new");
    let out_worn = temp_out("wear-aged");
    let s_new = Scenario::parse(base_text).unwrap();
    let s_worn = Scenario::parse(&worn_text).unwrap();
    let r_new = run_scenario(
        base_text,
        &s_new,
        &RunOptions {
            out: out_new.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    let r_worn = run_scenario(
        &worn_text,
        &s_worn,
        &RunOptions {
            out: out_worn.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r_new.violation.is_none(), "{:?}", r_new.violation);
    assert!(r_worn.violation.is_none(), "{:?}", r_worn.violation);

    let p_new = live_truth_series(&out_new.join("live.jsonl"), "im.p_pa")
        .last()
        .unwrap()
        .1;
    let p_worn = live_truth_series(&out_worn.join("live.jsonl"), "im.p_pa")
        .last()
        .unwrap()
        .1;
    let tq_new = live_truth_series(&out_new.join("live.jsonl"), "dyno.torque_n_m")
        .last()
        .unwrap()
        .1;
    let tq_worn = live_truth_series(&out_worn.join("live.jsonl"), "dyno.torque_n_m")
        .last()
        .unwrap()
        .1;
    let t_im_new = live_truth_series(&out_new.join("live.jsonl"), "im.t_k")
        .last()
        .unwrap()
        .1;
    let t_im_worn = live_truth_series(&out_worn.join("live.jsonl"), "im.t_k")
        .last()
        .unwrap()
        .1;
    assert!(
        p_worn < p_new - 1_500.0,
        "worn boost {p_worn:.0} Pa should be visibly lower than new {p_new:.0} Pa"
    );
    assert!(
        tq_worn < tq_new - 10.0,
        "worn torque {tq_worn:.1} N m should be visibly lower than new {tq_new:.1} N m"
    );
    assert!(
        t_im_worn > t_im_new + 1.0,
        "fouled CAC intake temp {t_im_worn:.2} K should exceed new {t_im_new:.2} K"
    );
    let _ = std::fs::remove_file(&state_file);
    let _ = std::fs::remove_dir_all(&out_new);
    let _ = std::fs::remove_dir_all(&out_worn);
}
