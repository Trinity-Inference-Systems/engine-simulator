//! Layer 5 runtime verification & deterministic replay across all three engines:
//! identical seeds produce byte-identical telemetry/bus logs, distinct seeds perturb
//! sensor noise deterministically, and every logged truth/measured tick stays finite and
//! free of runtime invariant violations.

use std::path::{Path, PathBuf};

use esim_run::{RunOptions, RunReport, Scenario, run_scenario};

fn out_dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("det-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn scenario_for(variant: &str, speed_rpm: f64, seed: u64) -> String {
    format!(
        r#"
description = "Deterministic replay check for {variant}"
variant = "{variant}"

[run]
duration_s = 0.5
seed = {seed}
mode = "afap"

[start]
speed_rpm = {speed_rpm}
fuel_fraction = 0.7

[schedule]
governor = "all_speed"
lever = [[0.0, 0.7], [0.5, 0.7]]
dyno = "speed"
dyno_setpoint = [[0.0, {speed_rpm}], [0.5, {speed_rpm}]]
"#
    )
}

fn run_once(text: &str, tag: &str) -> (RunReport, PathBuf) {
    let s = Scenario::parse(text).expect("valid scenario");
    let out = out_dir(tag);
    let opts = RunOptions {
        out: out.clone(),
        live: true,
        ..RunOptions::default()
    };
    let rep = run_scenario(text, &s, &opts).expect("scenario run");
    (rep, out)
}

fn file_digests(rep: &RunReport) -> Vec<(String, String)> {
    let mut pairs: Vec<(String, String)> = rep
        .files
        .iter()
        .filter_map(|(p, sha)| {
            let name = p.file_name()?.to_string_lossy().into_owned();
            // `manifest.json` contains output directory paths; compare every data artifact.
            (name != "manifest.json").then_some((name, sha.clone()))
        })
        .collect();
    pairs.sort();
    pairs
}

fn assert_live_values_finite_and_physical(out: &Path) {
    let raw = std::fs::read_to_string(out.join("live.jsonl")).expect("live.jsonl");
    let mut truth_cols: Vec<String> = Vec::new();
    let mut measured_cols: Vec<String> = Vec::new();
    let mut rows = 0usize;
    let mut checked_values = 0usize;
    let mut checked_physical = 0usize;
    for line in raw.lines() {
        let v: serde_json::Value = serde_json::from_str(line).expect("json line");
        match v["k"].as_str() {
            Some("header") => {
                truth_cols = v["truth"]
                    .as_array()
                    .expect("header truth column array")
                    .iter()
                    .map(|c| c.as_str().expect("col name").to_string())
                    .collect();
                measured_cols = v["measured"]
                    .as_array()
                    .expect("header measured column array")
                    .iter()
                    .map(|c| c.as_str().expect("col name").to_string())
                    .collect();
            }
            Some(kind @ ("truth" | "measured")) => {
                let cols = if kind == "truth" {
                    &truth_cols
                } else {
                    &measured_cols
                };
                assert!(
                    !cols.is_empty(),
                    "saw {kind} row before header in live.jsonl"
                );
                let arr = v["v"]
                    .as_array()
                    .expect("live.jsonl row v must be a JSON array");
                assert_eq!(
                    arr.len(),
                    cols.len(),
                    "{kind} row width {} != header width {}",
                    arr.len(),
                    cols.len()
                );
                rows += 1;
                for (key, val) in cols.iter().zip(arr.iter()) {
                    // Optional scenario override channels (`scn.*`) are legitimately null when
                    // unset; every physical plant/thermal/sensor truth channel must be finite.
                    if kind == "truth" {
                        if key.starts_with("scn.") && val.is_null() {
                            continue;
                        }
                        let x = val.as_f64().unwrap_or_else(|| {
                            panic!("non-numeric/NaN truth value for {key}: {val}")
                        });
                        assert!(x.is_finite(), "non-finite truth value for {key}: {x}");
                        checked_values += 1;
                        if key.ends_with(".p_pa")
                            || key.ends_with(".t_k")
                            || key == "crank.omega_rad_per_s"
                            || key == "thermal.t_coolant_k"
                            || key == "thermal.t_oil_k"
                            || key == "thermal.t_metal_k"
                        {
                            assert!(x > 0.0, "non-positive physical truth state {key}={x}");
                            checked_physical += 1;
                        }
                    } else if let Some(x) = val.as_f64() {
                        assert!(x.is_finite(), "non-finite measured value for {key}: {x}");
                        checked_values += 1;
                    }
                }
            }
            _ => {}
        }
    }
    assert!(rows >= 6, "expected logged truth/measured rows, saw {rows}");
    assert!(
        checked_values >= 200,
        "non-vacuity check failed: checked only {checked_values} values"
    );
    assert!(
        checked_physical >= 20,
        "non-vacuity check failed: checked only {checked_physical} physical positivity bounds"
    );
}

#[test]
fn all_five_variants_replay_byte_identically_with_runtime_invariants() {
    for (tag, variant, rpm) in [
        ("deere-t3", "deere-4045-hf285-t3", 1800.0),
        ("deere-it4", "deere-4045-it4-below-130kw", 1800.0),
        ("s60", "ddc-s60-12.7-ddec4", 1800.0),
        ("dt466", "navistar-dt466-epa04", 1800.0),
        ("dt466-245", "navistar-dt466-epa04-245hp", 1800.0),
    ] {
        let text = scenario_for(variant, rpm, 2026);
        let (r1, out1) = run_once(&text, &format!("{tag}-a"));
        let (r2, out2) = run_once(&text, &format!("{tag}-b"));

        assert!(
            r1.violation.is_none(),
            "{variant} violation: {:?}",
            r1.violation
        );
        assert!(
            r2.violation.is_none(),
            "{variant} violation: {:?}",
            r2.violation
        );
        assert_eq!(r1.ticks, r2.ticks);
        assert_eq!(
            file_digests(&r1),
            file_digests(&r2),
            "{variant}: identical seed must produce byte-identical artifacts"
        );
        assert_eq!(
            std::fs::read(out1.join("live.jsonl")).unwrap(),
            std::fs::read(out2.join("live.jsonl")).unwrap(),
            "{variant}: live.jsonl must replay byte-identically"
        );
        assert_live_values_finite_and_physical(&out1);
    }
}

#[test]
fn crank_angle_mode_replays_byte_identically_with_runtime_invariants() {
    let text = r#"
description = "Crank-angle deterministic replay check"
variant = "deere-4045-hf285-t3"

[run]
duration_s = 0.25
seed = 4242
mode = "afap"
level = "crank_angle"

[start]
speed_rpm = 1800.0
fuel_fraction = 0.7

[schedule]
governor = "pedal"
lever = [[0.0, 0.7], [0.25, 0.7]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0], [0.25, 1800.0]]
"#;
    let (r1, out1) = run_once(text, "ca-a");
    let (r2, out2) = run_once(text, "ca-b");
    assert!(r1.violation.is_none(), "CA violation: {:?}", r1.violation);
    assert_eq!(r1.ticks, r2.ticks);
    assert_eq!(file_digests(&r1), file_digests(&r2));
    assert_eq!(
        std::fs::read(out1.join("live.jsonl")).unwrap(),
        std::fs::read(out2.join("live.jsonl")).unwrap()
    );
    assert_live_values_finite_and_physical(&out1);
}

#[test]
fn distinct_seeds_perturb_measured_sensor_stream_deterministically() {
    let (r1, _) = run_once(
        &scenario_for("deere-4045-hf285-t3", 1800.0, 101),
        "seed-101",
    );
    let (r2, _) = run_once(
        &scenario_for("deere-4045-hf285-t3", 1800.0, 202),
        "seed-202",
    );
    assert!(r1.violation.is_none() && r2.violation.is_none());
    let d1 = file_digests(&r1);
    let d2 = file_digests(&r2);
    let m1 = d1.iter().find(|(n, _)| n == "measured.parquet").unwrap();
    let m2 = d2.iter().find(|(n, _)| n == "measured.parquet").unwrap();
    assert_ne!(
        m1.1, m2.1,
        "different seeds must produce distinct sensor noise streams"
    );
}
