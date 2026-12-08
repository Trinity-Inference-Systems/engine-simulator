//! Full-stack composed runs of the Deere PowerTech PWX 4045HFC92 Interim Tier 4 variant
//! (`deere-4045-it4-below-130kw`): live cooled EGR, exhaust throttle, plant-coupled
//! DOC/DPF aftertreatment with active regeneration, CTM114619 supervisory diagnostics on
//! J1939 DM1 & OBD-II, crank-angle mode with per-cylinder misfire, and deterministic
//! bit-for-bit replay.

use std::path::{Path, PathBuf};

use esim_run::{RunOptions, RunReport, Scenario, run_scenario};

fn out_dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("it4-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn live_rows(out: &Path) -> (Vec<String>, Vec<Vec<f64>>, Vec<serde_json::Value>) {
    let text = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let mut lines = text.lines();
    let header: serde_json::Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    let truth_cols: Vec<String> = header["truth"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap().to_string())
        .collect();
    let mut truth = Vec::new();
    let mut events = Vec::new();
    for line in lines {
        let v: serde_json::Value = serde_json::from_str(line).unwrap();
        match v["k"].as_str() {
            Some("truth") => {
                let row: Vec<f64> = v["v"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|x| x.as_f64().unwrap_or(f64::NAN))
                    .collect();
                truth.push(row);
            }
            Some("event") => events.push(v),
            _ => {}
        }
    }
    (truth_cols, truth, events)
}

/// The IT4 scenario runs with live cooled EGR, DPF soot loading triggering active
/// regeneration (exhaust throttle closure + DOC HC dosing + DPF soot oxidation), EGR
/// valve stuck closed (SPN 2791.7), and DPF plugging > 17 kPa (SPN 3251.0) on J1939 DM1.
#[test]
fn it4_egr_dpf_regen_and_supervisory_dtcs() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../data/scenarios/deere-4045/it4-egr-dpf-faults.toml");
    let text = std::fs::read_to_string(&path).unwrap();
    let s = Scenario::parse(&text).unwrap();
    let out = out_dir("egr-dpf");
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
    assert_eq!(r.ticks, 14_000);
    for f in [
        "truth.parquet",
        "measured.parquet",
        "events.parquet",
        "datalink_pg.parquet",
        "datalink_spn.parquet",
        "bus.log",
        "summary.json",
    ] {
        assert!(out.join(f).is_file(), "missing {f}");
    }

    let (cols, rows, events) = live_rows(&out);
    let col = |name: &str| {
        cols.iter()
            .position(|c| c == name)
            .unwrap_or_else(|| panic!("missing truth column {name}"))
    };
    let i_t = col("t_s");
    let i_egr = col("at.egr_fraction");
    let i_soot = col("at.m_soot_g");
    let i_dp = col("at.dp_dpf_pa");
    let i_dose = col("at.mdot_hc_dose_kg_per_s");
    let i_thr = col("at.u_exh_throttle");
    let i_regen = col("at.regen_active");
    let i_tdoc = col("at.t_doc_k");
    let i_tdpf = col("at.t_dpf_k");

    // 1. Live cooled EGR flows before t = 1 s (> 10 % fraction) and drops near 0 when stuck closed.
    let egr_before = rows.iter().find(|r| (r[i_t] - 0.5).abs() < 0.06).unwrap()[i_egr];
    let egr_stuck = rows.iter().find(|r| (r[i_t] - 2.5).abs() < 0.06).unwrap()[i_egr];
    assert!(
        egr_before > 0.10,
        "expected > 10 % live EGR before fault, got {:.3}",
        egr_before
    );
    assert!(
        egr_stuck < 0.01,
        "expected ~0 % EGR when stuck closed, got {:.3}",
        egr_stuck
    );

    // 2. DPF soot injection at 6.5 s triggers active regeneration, exhaust throttle closure,
    // HC dosing, > 100 K DOC exotherm heating, and rising DPF substrate temperature.
    assert!(
        events
            .iter()
            .any(|e| e["kind"] == "dpf_regen" && e["payload"]["active"] == 1),
        "expected dpf_regen activation event"
    );
    let max_dose = rows.iter().map(|r| r[i_dose]).fold(0.0_f64, f64::max);
    let max_thr = rows.iter().map(|r| r[i_thr]).fold(0.0_f64, f64::max);
    let max_tdoc = rows.iter().map(|r| r[i_tdoc]).fold(0.0_f64, f64::max);
    let tdpf_pre = rows.iter().find(|r| (r[i_t] - 7.5).abs() < 0.06).unwrap()[i_tdpf];
    let tdpf_end = rows.last().unwrap()[i_tdpf];
    let soot_peak = rows
        .iter()
        .filter(|r| r[i_t] >= 6.5 && r[i_t] <= 8.0)
        .map(|r| r[i_soot])
        .fold(0.0_f64, f64::max);
    assert!(
        rows.iter().any(|r| r[i_regen] > 0.5),
        "regen_active never set"
    );
    assert!(
        max_thr > 0.10,
        "exhaust throttle did not close for regen: {max_thr}"
    );
    assert!(max_dose > 1e-4, "DOC HC dosing did not engage: {max_dose}");
    assert!(
        max_tdoc > 750.0,
        "DOC did not heat > 750 K during regen: {max_tdoc} K"
    );
    assert!(
        tdpf_end > tdpf_pre + 5.0,
        "DPF did not begin heating behind DOC: pre={tdpf_pre:.1} K, end={tdpf_end:.1} K"
    );
    assert!(
        soot_peak >= 44.99,
        "soot ramp did not reach 45 g target: {soot_peak:.3} g"
    );

    // 3. DPF plugging pushes ΔP > 17 kPa and sets SPN 3251.0; EGR stuck closed sets SPN 2791.7.
    let max_dp = rows.iter().map(|r| r[i_dp]).fold(0.0_f64, f64::max);
    assert!(
        max_dp > 17_000.0,
        "expected DPF ΔP > 17 kPa, got {max_dp:.0} Pa"
    );
    let has_dtc = |src: &str| {
        events
            .iter()
            .any(|e| e["kind"] == "dtc_active" && e["source"] == src)
    };
    assert!(has_dtc("2791.7"), "expected SPN 2791.7 (EGR stuck)");
    assert!(has_dtc("3251.0"), "expected SPN 3251.0 (DPF ΔP > 17 kPa)");
    assert!(
        events
            .iter()
            .any(|e| e["kind"] == "dtc_healed" && e["source"] == "2791.7"),
        "expected SPN 2791.7 to heal after EGR fault cleared at 4.0 s"
    );

    // 4. J1939 DM1 carries active DTCs on bus.log.
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    assert!(
        bus.lines()
            .any(|l| l.contains("1CFECA00#") || l.contains("1CECFF00#")),
        "expected J1939 DM1 broadcast on bus.log"
    );
}

/// IT4 runs cleanly at crank-angle level with cold start and cylinder 3 misfire, and
/// identical scenarios replay bit-for-bit deterministically.
#[test]
fn it4_crank_angle_misfire_and_deterministic_replay() {
    let text = r#"
variant = "deere-4045-it4-below-130kw"
[run]
seed = 7
duration_s = 2.0
level = "crank_angle"
[start]
speed_rpm = 1800.0
fuel_fraction = 0.6
cold = true
[schedule]
governor = "pedal"
lever = [[0.0, 0.6]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "plant"
target = "cyl3"
hook = "fuel_factor"
value = 0.0
t_on_s = 0.5
"#;
    let s = Scenario::parse(text).unwrap();
    let run_once = |name: &str| -> RunReport {
        let out = out_dir(name);
        run_scenario(
            text,
            &s,
            &RunOptions {
                out,
                ..RunOptions::default()
            },
        )
        .unwrap()
    };
    let a = run_once("ca-det-a");
    let b = run_once("ca-det-b");
    assert!(a.violation.is_none(), "{:?}", a.violation);
    let hashes = |r: &RunReport| -> Vec<(String, String)> {
        r.files
            .iter()
            .map(|(p, h)| {
                (
                    p.file_name().unwrap().to_string_lossy().into_owned(),
                    h.clone(),
                )
            })
            .collect()
    };
    assert_eq!(hashes(&a), hashes(&b));
}

/// Sustained active regeneration heats the cordierite DPF monolith past 800 K and
/// measurably oxidizes accumulated soot while lowering DPF differential pressure.
#[test]
fn it4_sustained_active_regen_heats_dpf_and_burns_soot() {
    let text = r#"
variant = "deere-4045-it4-below-130kw"
[run]
seed = 2
duration_s = 60.0
[start]
speed_rpm = 2200.0
fuel_fraction = 0.85
[schedule]
governor = "pedal"
lever = [[0.0, 0.85], [40.0, 0.85]]
dyno = "speed"
dyno_setpoint = [[0.0, 2200.0], [40.0, 2200.0]]
[[fault]]
layer = "aftertreatment"
target = "dpf"
hook = "soot_g"
value = 45.0
t_on_s = 0.5
ramp_s = 0.5
"#;
    let s = Scenario::parse(text).unwrap();
    let out = out_dir("regen-burn");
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
    let (cols, rows, _) = live_rows(&out);
    let col = |name: &str| cols.iter().position(|c| c == name).unwrap();
    let i_soot = col("at.m_soot_g");
    let i_tdpf = col("at.t_dpf_k");
    let i_dp = col("at.dp_dpf_pa");
    let soot_peak = rows.iter().map(|r| r[i_soot]).fold(0.0_f64, f64::max);
    let soot_end = rows.last().unwrap()[i_soot];
    let tdpf_max = rows.iter().map(|r| r[i_tdpf]).fold(0.0_f64, f64::max);
    let dp_peak = rows.iter().map(|r| r[i_dp]).fold(0.0_f64, f64::max);
    let dp_end = rows.last().unwrap()[i_dp];
    assert!(
        tdpf_max > 800.0 && tdpf_max < 923.15,
        "DPF temp out of active regen window (800..923 K): {tdpf_max:.1} K"
    );
    assert!(
        soot_end < soot_peak - 0.5,
        "expected measurable soot burn-down: peak={soot_peak:.2} g, end={soot_end:.2} g"
    );
    assert!(
        dp_end < dp_peak,
        "expected DPF ΔP to drop as soot burns: peak={dp_peak:.0} Pa, end={dp_end:.0} Pa"
    );
}
