//! Seeded multi-fault fuzzing and deterministic replay across all five modelled engine
//! variants and crank-angle mode, checking conservation invariants, physical bounds, and
//! byte-identical replay.
//!
//! For each seed and engine variant, the suite deterministically generates:
//! - an operating point and randomized piecewise-linear lever / dyno setpoint schedule;
//! - 2 to 4 overlapping faults sampled from the variant's verified `.faults.toml` catalogue
//!   (with randomized magnitudes inside `[min, max]`, onset/offset times, and ramps when
//!   permitted by the hook);
//! - randomized valid and malformed inbound CAN / J1939 / OBD-II frames (and J1587 frames
//!   on Series 60 and DT 466).
//!
//! Every generated scenario is executed twice with the same seed and must satisfy:
//! 1. zero panics and zero unexpected runner errors;
//! 2. zero `InvariantMonitor` conservation/bounds violations;
//! 3. every truth and measured value in `live.jsonl` is finite, with strictly positive
//!    physical pressures, temperatures, and speeds;
//! 4. exact byte-for-byte / SHA-256 identical replay across every output artifact.
//!
//! Set `ESIM_FUZZ_SEEDS=<N>` to scale seed coverage (default `3` per variant = 15 mean-value
//! multi-fault scenarios + 2 crank-angle scenarios, runnable in CI).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use esim_rng::Philox4x32;
use esim_run::{RunOptions, RunReport, Scenario, run_scenario};
use serde::Deserialize;

struct FuzzRng {
    rng: Philox4x32,
    counter: u64,
}

impl FuzzRng {
    fn seed(seed: u64) -> Self {
        Self {
            rng: Philox4x32::new(seed),
            counter: 0,
        }
    }

    fn next_u64(&mut self) -> u64 {
        let b = self.rng.block(0xD57_0001, self.counter);
        self.counter += 1;
        u64::from(b[0]) | (u64::from(b[1]) << 32)
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = self.rng.uniform(0xD57_0002, self.counter);
        self.counter += 1;
        lo + (hi - lo) * u
    }
}

#[derive(Deserialize)]
struct Catalogue {
    #[serde(default)]
    point: Vec<CatPoint>,
    #[serde(default)]
    fault: Vec<CatFault>,
}

#[derive(Deserialize)]
struct CatPoint {
    speed_rpm: f64,
    fuel_fraction: f64,
    governor: String,
    lever: f64,
    dyno: String,
    dyno_setpoint: f64,
}

#[derive(Deserialize)]
struct CatFault {
    id: String,
    layer: String,
    target: String,
    hook: String,
    #[serde(default)]
    range: Option<[f64; 2]>,
    #[serde(default)]
    matrix: Option<f64>,
    #[serde(default)]
    level: Option<String>,
    #[serde(default)]
    text: Option<String>,
    #[serde(default)]
    byte: Option<u8>,
    #[serde(default)]
    mask: Option<u8>,
    #[serde(default)]
    packet: Option<u8>,
    #[serde(default)]
    tau_on_s: Option<f64>,
    #[serde(default)]
    tau_off_s: Option<f64>,
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("repo root")
}

fn out_dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("fuzz-replay-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn load_catalogue(rel_path: &str) -> Catalogue {
    let text = std::fs::read_to_string(repo_root().join(rel_path)).expect("read catalogue");
    toml::from_str(&text).expect("parse catalogue")
}

fn seeds_per_variant() -> usize {
    std::env::var("ESIM_FUZZ_SEEDS")
        .ok()
        .and_then(|s| s.parse::<usize>().ok())
        .filter(|&n| n >= 1)
        .unwrap_or(3)
}

fn hook_supports_ramp(f: &CatFault) -> bool {
    if f.hook == "stuck" {
        return false;
    }
    if f.layer == "plant" {
        return true;
    }
    if f.layer == "sensor" {
        return matches!(
            f.hook.as_str(),
            "bias" | "gain" | "drift" | "noise" | "lag" | "quantize" | "supply_drift" | "jitter"
        );
    }
    false
}

fn generate_scenario(
    variant: &str,
    cat: &Catalogue,
    seed: u64,
    crank_angle: bool,
    has_j1587: bool,
) -> String {
    let mut rng = FuzzRng::seed(seed);
    let dur_s = if crank_angle { 0.25 } else { 0.6 };

    // Pick a valid operating point from the catalogue; avoid torque=0 idle on crank-angle
    // short windows so the engine stays actively loaded across combustion cycles.
    let valid_pts: Vec<&CatPoint> = cat
        .point
        .iter()
        .filter(|p| !crank_angle || p.speed_rpm >= 1200.0)
        .collect();
    let pt = valid_pts[rng.next_u64() as usize % valid_pts.len()];

    let cold = !crank_angle && rng.next_u64().is_multiple_of(4);
    let noise = !rng.next_u64().is_multiple_of(5);
    let tolerance = rng.next_u64().is_multiple_of(3);

    // Perturb lever and dyno setpoint smoothly around the operating point.
    let lever_mid = (pt.lever + rng.uniform(-0.12, 0.12)).clamp(0.05, 1.0);
    let lever_end = (pt.lever + rng.uniform(-0.12, 0.12)).clamp(0.05, 1.0);
    let sp_mid = if pt.dyno == "speed" {
        (pt.dyno_setpoint * rng.uniform(0.94, 1.04)).max(750.0)
    } else {
        (pt.dyno_setpoint * rng.uniform(0.85, 1.15)).max(0.0)
    };
    let sp_end = if pt.dyno == "speed" {
        (pt.dyno_setpoint * rng.uniform(0.94, 1.04)).max(750.0)
    } else {
        (pt.dyno_setpoint * rng.uniform(0.85, 1.15)).max(0.0)
    };

    let mut toml = String::new();
    let _ = writeln!(
        toml,
        "description = \"Fuzz replay seed {seed} for {variant}\""
    );
    let _ = writeln!(toml, "variant = \"{variant}\"");
    let _ = writeln!(toml, "\n[run]");
    let _ = writeln!(toml, "seed = {seed}");
    let _ = writeln!(toml, "duration_s = {dur_s:.3}");
    let _ = writeln!(toml, "mode = \"afap\"");
    let _ = writeln!(toml, "noise = {noise}");
    let _ = writeln!(toml, "tolerance = {tolerance}");
    if crank_angle {
        let _ = writeln!(toml, "level = \"crank_angle\"");
    }
    let _ = writeln!(toml, "\n[start]");
    let _ = writeln!(toml, "speed_rpm = {:.2}", pt.speed_rpm);
    let _ = writeln!(toml, "fuel_fraction = {:.3}", pt.fuel_fraction);
    let _ = writeln!(toml, "cold = {cold}");

    let _ = writeln!(toml, "\n[schedule]");
    let _ = writeln!(toml, "governor = \"{}\"", pt.governor);
    let _ = writeln!(
        toml,
        "lever = [[0.0, {:.4}], [{:.4}, {:.4}], [{:.4}, {:.4}]]",
        pt.lever,
        dur_s * 0.5,
        lever_mid,
        dur_s,
        lever_end
    );
    let _ = writeln!(toml, "dyno = \"{}\"", pt.dyno);
    let _ = writeln!(
        toml,
        "dyno_setpoint = [[0.0, {:.2}], [{:.4}, {:.2}], [{:.4}, {:.2}]]",
        pt.dyno_setpoint,
        dur_s * 0.5,
        sp_mid,
        dur_s,
        sp_end
    );

    let _ = writeln!(toml, "\n[obd2]\nenabled = true");

    // Choose 2..=4 faults compatible with the fidelity level.
    let eligible: Vec<&CatFault> = cat
        .fault
        .iter()
        .filter(|f| {
            let needs_ca = f.level.as_deref() == Some("crank_angle");
            if crank_angle { true } else { !needs_ca }
        })
        .collect();
    let n_faults = if crank_angle {
        2
    } else {
        2 + (rng.next_u64() as usize % 3)
    };
    let mut chosen: Vec<&CatFault> = Vec::with_capacity(n_faults);
    if crank_angle {
        let ca_faults: Vec<&CatFault> = eligible
            .iter()
            .copied()
            .filter(|f| f.level.as_deref() == Some("crank_angle"))
            .collect();
        if !ca_faults.is_empty() {
            chosen.push(ca_faults[rng.next_u64() as usize % ca_faults.len()]);
        }
    }
    while chosen.len() < n_faults && !eligible.is_empty() {
        let f = eligible[rng.next_u64() as usize % eligible.len()];
        // Avoid duplicating the exact same fault ID twice in one scenario unless needed.
        if !chosen.iter().any(|c| c.id == f.id) {
            chosen.push(f);
        }
    }

    for f in chosen {
        let t_on = rng.uniform(0.02, dur_s * 0.45);
        let has_off = rng.next_u64().is_multiple_of(2);
        let t_off = if has_off {
            Some(rng.uniform(t_on + 0.04, dur_s * 0.92))
        } else {
            None
        };
        let ramp = if hook_supports_ramp(f) && rng.next_u64().is_multiple_of(2) {
            rng.uniform(0.01, 0.08)
        } else {
            0.0
        };
        let value = match (f.range, f.matrix) {
            (Some([lo, hi]), _) if hi > lo => rng.uniform(lo, hi),
            (_, Some(m)) => m,
            _ => 0.0,
        };

        let _ = writeln!(toml, "\n[[fault]]");
        let _ = writeln!(toml, "id = {:?}", f.id);
        let _ = writeln!(toml, "layer = {:?}", f.layer);
        let _ = writeln!(toml, "target = {:?}", f.target);
        let _ = writeln!(toml, "hook = {:?}", f.hook);
        let _ = writeln!(toml, "t_on_s = {t_on:.4}");
        if let Some(off) = t_off {
            let _ = writeln!(toml, "t_off_s = {off:.4}");
        }
        if ramp > 0.0 {
            let _ = writeln!(toml, "ramp_s = {ramp:.4}");
        }
        if f.range.is_some() || f.matrix.is_some() {
            let _ = writeln!(toml, "value = {value:.6}");
        }
        if let Some(t) = &f.text {
            let _ = writeln!(toml, "text = {t:?}");
        }
        if let Some(b) = f.byte {
            let _ = writeln!(toml, "byte = {b}");
        }
        if let Some(m) = f.mask {
            let _ = writeln!(toml, "mask = {m}");
        }
        if let Some(p) = f.packet {
            let _ = writeln!(toml, "packet = {p}");
        }
        if let Some(ton) = f.tau_on_s {
            let _ = writeln!(toml, "tau_on_s = {ton:.4}");
        }
        if let Some(toff) = f.tau_off_s {
            let _ = writeln!(toml, "tau_off_s = {toff:.4}");
        }
    }

    // Scripted inbound bus traffic: mix valid J1939 requests (DM3, DM11, DM2, Component ID),
    // valid OBD-II Mode 01/03/04/07/09 requests, and malformed/truncated CAN frames.
    let valid_can_frames = [
        // J1939 Request PGN 65227 (DM2) from tool 0xF9 to 0x00
        "18EA00F9#CBFE00",
        // J1939 Request PGN 65228 (DM3 ClearPrevious)
        "18EA00F9#CCFE00",
        // J1939 Request PGN 65235 (DM11 ClearActive)
        "18EA00F9#D3FE00",
        // J1939 Request PGN 65259 (Component ID)
        "18EA00F9#EBFE00",
        // OBD-II functional Mode 01 PID 0C (RPM)
        "18DB33F1#02010C0000000000",
        // OBD-II functional Mode 03 (Confirmed DTCs)
        "18DB33F1#0103000000000000",
        // OBD-II functional Mode 07 (Pending DTCs)
        "18DB33F1#0107000000000000",
        // OBD-II functional Mode 09 PID 02 (VIN)
        "18DB33F1#0209020000000000",
        // OBD-II Mode 04 (Clear DTCs)
        "18DB33F1#0104000000000000",
        // Malformed / unknown frames that must never panic or corrupt state
        "18DB33F1#FF",
        "18DB33F1#0001020304050607",
        "18EA00F9#FF",
        "1CFF99F9#DEADBEEF",
    ];
    let n_rx = 4 + (rng.next_u64() as usize % 5);
    for _ in 0..n_rx {
        let t = rng.uniform(0.03, dur_s * 0.90);
        let frame = valid_can_frames[rng.next_u64() as usize % valid_can_frames.len()];
        let _ = writeln!(toml, "\n[[bus_input]]\nt_s = {t:.4}\nframe = \"{frame}\"");
    }

    if has_j1587 {
        // Mix valid J1587 PID 0 requests (PID 190 RPM, PID 194 DTCs, unknown PID 250) and
        // valid-checksum malformed-payload frames (truncated variable-length PID 192,
        // truncated page-2 escape 0xFF, PID 195 diagnostic request) so they pass outer
        // J1708 checksum validation and exercise the runtime J1587 decoder directly.
        let j1587_msgs = [
            "AC00BE96",     // Request PID 190 (0xAC+0x00+0xBE+0x96 = 0x200)
            "AC00C292",     // Request PID 194 (0xAC+0x00+0xC2+0x92 = 0x200)
            "AC00FA5A",     // Request unknown PID 250 (0xAC+0x00+0xFA+0x5A = 0x200)
            "ACC0058F",     // Valid checksum, truncated variable-length PID 192
            "ACFF55",       // Valid checksum, truncated page-2 escape
            "ACC302C200CD", // Valid checksum, PID 195 diagnostic data request
        ];
        for _ in 0..3 {
            let t = rng.uniform(0.05, dur_s * 0.85);
            let hex = j1587_msgs[rng.next_u64() as usize % j1587_msgs.len()];
            let _ = writeln!(toml, "\n[[j1587_input]]\nt_s = {t:.4}\nhex = \"{hex}\"");
        }
    }

    toml
}

fn file_digests(rep: &RunReport) -> Vec<(String, String)> {
    let mut pairs: Vec<(String, String)> = rep
        .files
        .iter()
        .filter_map(|(p, sha)| {
            let name = p.file_name()?.to_string_lossy().into_owned();
            (name != "manifest.json").then_some((name, sha.clone()))
        })
        .collect();
    pairs.sort();
    pairs
}

fn assert_invariants(out: &Path, label: &str) {
    let raw = std::fs::read_to_string(out.join("live.jsonl"))
        .unwrap_or_else(|e| panic!("{label}: read live.jsonl: {e}"));
    let mut truth_cols: Vec<String> = Vec::new();
    let mut measured_cols: Vec<String> = Vec::new();
    let mut truth_rows = 0usize;
    let mut checked_physical = 0usize;

    for line in raw.lines() {
        let v: serde_json::Value = serde_json::from_str(line)
            .unwrap_or_else(|e| panic!("{label}: invalid live.jsonl line: {e}"));
        match v["k"].as_str() {
            Some("header") => {
                truth_cols = v["truth"]
                    .as_array()
                    .expect("truth header")
                    .iter()
                    .map(|c| c.as_str().expect("col").to_string())
                    .collect();
                measured_cols = v["measured"]
                    .as_array()
                    .expect("measured header")
                    .iter()
                    .map(|c| c.as_str().expect("col").to_string())
                    .collect();
            }
            Some("truth") => {
                truth_rows += 1;
                let arr = v["v"].as_array().expect("truth row array");
                assert_eq!(arr.len(), truth_cols.len(), "{label}: truth width mismatch");
                for (col, val) in truth_cols.iter().zip(arr.iter()) {
                    if col.starts_with("scn.") && val.is_null() {
                        continue;
                    }
                    let x = val
                        .as_f64()
                        .unwrap_or_else(|| panic!("{label}: non-numeric truth {col}={val}"));
                    assert!(x.is_finite(), "{label}: non-finite truth {col}={x}");
                    if col.ends_with(".p_pa")
                        || col.ends_with(".t_k")
                        || col == "crank.omega_rad_per_s"
                        || col == "thermal.t_coolant_k"
                        || col == "thermal.t_oil_k"
                        || col == "thermal.t_metal_k"
                        || col == "at.t_doc_k"
                        || col == "at.t_dpf_k"
                    {
                        assert!(x > 0.0, "{label}: non-positive truth {col}={x}");
                        checked_physical += 1;
                    }
                }
            }
            Some("measured") => {
                let arr = v["v"].as_array().expect("measured row array");
                assert_eq!(
                    arr.len(),
                    measured_cols.len(),
                    "{label}: measured width mismatch"
                );
                for (col, val) in measured_cols.iter().zip(arr.iter()) {
                    if let Some(x) = val.as_f64() {
                        assert!(x.is_finite(), "{label}: non-finite measured {col}={x}");
                    }
                }
            }
            _ => {}
        }
    }
    assert!(
        truth_rows >= 2,
        "{label}: expected >= 2 truth rows, saw {truth_rows}"
    );
    assert!(
        checked_physical >= 10,
        "{label}: non-vacuity check failed ({checked_physical} physical checks)"
    );
}

fn run_fuzz_case(variant: &str, cat: &Catalogue, seed: u64, crank_angle: bool, has_j1587: bool) {
    let label = format!(
        "{variant}-seed{seed}{}",
        if crank_angle { "-ca" } else { "" }
    );
    let toml_text = generate_scenario(variant, cat, seed, crank_angle, has_j1587);
    let scenario = Scenario::parse(&toml_text)
        .unwrap_or_else(|e| panic!("{label}: generated scenario failed parse: {e}\n{toml_text}"));

    let out_a = out_dir(&format!("{label}-a"));
    let out_b = out_dir(&format!("{label}-b"));
    let rep_a = run_scenario(
        &toml_text,
        &scenario,
        &RunOptions {
            out: out_a.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap_or_else(|e| panic!("{label}: run A failed: {e}\n{toml_text}"));
    let rep_b = run_scenario(
        &toml_text,
        &scenario,
        &RunOptions {
            out: out_b.clone(),
            live: true,
            ..RunOptions::default()
        },
    )
    .unwrap_or_else(|e| panic!("{label}: run B failed: {e}\n{toml_text}"));

    assert!(
        rep_a.violation.is_none(),
        "{label}: invariant violation: {:?}\n{toml_text}",
        rep_a.violation
    );
    assert!(
        rep_b.violation.is_none(),
        "{label}: invariant violation on replay: {:?}",
        rep_b.violation
    );
    assert_eq!(rep_a.ticks, rep_b.ticks, "{label}: tick count diverged");
    assert_eq!(
        file_digests(&rep_a),
        file_digests(&rep_b),
        "{label}: SHA-256 artifact digests diverged on deterministic replay"
    );
    assert_eq!(
        std::fs::read(out_a.join("live.jsonl")).expect("live A"),
        std::fs::read(out_b.join("live.jsonl")).expect("live B"),
        "{label}: live.jsonl diverged on deterministic replay"
    );
    assert_invariants(&out_a, &label);
}

#[test]
fn fuzz_replay_all_five_variants_multi_fault_and_bus() {
    let variants = [
        (
            "deere-4045-hf285-t3",
            "data/engines/deere-4045/model/deere-4045-hf285-t3.faults.toml",
            false,
            0xD3E0_u64,
        ),
        (
            "deere-4045-it4-below-130kw",
            "data/engines/deere-4045/model/deere-4045-it4-below-130kw.faults.toml",
            false,
            0x1740_u64,
        ),
        (
            "ddc-s60-12.7-ddec4",
            "data/engines/ddc-s60/model/ddc-s60-12.7-ddec4.faults.toml",
            true,
            0x5600_u64,
        ),
        (
            "navistar-dt466-epa04",
            "data/engines/navistar-dt466/model/navistar-dt466-epa04.faults.toml",
            true,
            0x4660_u64,
        ),
        (
            "navistar-dt466-epa04-245hp",
            "data/engines/navistar-dt466/model/navistar-dt466-epa04.faults.toml",
            true,
            0x4662_u64,
        ),
    ];
    let n = seeds_per_variant();
    for (variant, cat_path, has_j1587, base_seed) in variants {
        let cat = load_catalogue(cat_path);
        for i in 0..n {
            run_fuzz_case(variant, &cat, base_seed + i as u64, false, has_j1587);
        }
    }
}

#[test]
fn fuzz_replay_crank_angle_per_cylinder_multi_fault() {
    let t3_cat = load_catalogue("data/engines/deere-4045/model/deere-4045-hf285-t3.faults.toml");
    run_fuzz_case("deere-4045-hf285-t3", &t3_cat, 0xCA01, true, false);

    let it4_cat =
        load_catalogue("data/engines/deere-4045/model/deere-4045-it4-below-130kw.faults.toml");
    run_fuzz_case("deere-4045-it4-below-130kw", &it4_cat, 0xCA02, true, false);
}
