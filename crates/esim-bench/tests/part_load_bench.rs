//! Part-load BSFC benchmark checks against published sibling datasets stored in `sources/`
//! (clearly separated from primary full-load acceptance targets per `docs/validation.md`):
//!
//! 1. Series 60 12.7 L vs DDC 6063HV35 14 L genset 1800 rpm load sweep (25–100 % load,
//!    [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.1]).
//! 2. Series 60 12.7 L vs SwRI / EPA 40-point steady-state part-load map across 4 speeds
//!    (1179–1867 rpm, 25–94 % load, [src:epa-420-r-08-005-pems-measurement-allowance-2008 p.470]).
//! 3. Deere 4045HF285 vs Nebraska/OECD Test 2417 varying-power PTO sweep on the Deere 6330
//!    4045 tractor (23–100 % load, [src:nttl-s629-john-deere-6330-2007 p.2]).

use std::f64::consts::PI;

use esim_bench::model::{DEERE, EngineModel, variant_dir};
use esim_bench::point::{PointSpec, solve_continued_or_relaxed};
use esim_engine::CrankMode;

const S60: &str = "ddc-s60-12.7-ddec4";

/// Solves `model` at `rpm` and target brake torque `target_tq_n_m` by secant/bisection on
/// fuel per cylinder per cycle, returning BSFC (g/kWh).
fn solve_bsfc_at_torque(model: &EngineModel, rpm: f64, target_tq_n_m: f64, q_hi: f64) -> f64 {
    let cond = model.conditions().unwrap();
    let omega = rpm * PI / 30.0;
    let eval = |q: f64| -> (f64, f64) {
        let mut plant = model.plant(CrankMode::Speed, &cond).unwrap();
        let spec = PointSpec {
            omega_rad_per_s: omega,
            q_fuel_kg: q,
            fan_on_crank: false,
        };
        let (pt, _) = solve_continued_or_relaxed(&mut plant, &spec, None, None).unwrap();
        (pt.torque_n_m, pt.bsfc_kg_per_j * 3.6e9)
    };
    let mut lo = 0.08 * q_hi;
    let mut hi = q_hi;
    let (mut tq_lo, _) = eval(lo);
    let (mut tq_hi, _) = eval(hi);
    for _ in 0..18 {
        if (tq_hi - target_tq_n_m).abs() < 0.25 {
            return eval(hi).1;
        }
        let frac = ((target_tq_n_m - tq_lo) / (tq_hi - tq_lo)).clamp(0.15, 0.85);
        let mid = lo + frac * (hi - lo);
        let (tq_mid, bsfc_mid) = eval(mid);
        if (tq_mid - target_tq_n_m).abs() < 0.5 {
            return bsfc_mid;
        }
        if tq_mid < target_tq_n_m {
            lo = mid;
            tq_lo = tq_mid;
        } else {
            hi = mid;
            tq_hi = tq_mid;
        }
    }
    eval(0.5 * (lo + hi)).1
}

/// Series 60 12.7 L 1800 rpm part-load BSFC shape (normalised to 100 % load) tracks the
/// published DDC 6063HV35 14 L genset standby/prime 25–100 % load sweep.
#[test]
fn s60_part_load_bsfc_tracks_6063hv35_genset_sweep() {
    let m = EngineModel::load(&variant_dir(S60).unwrap(), S60).unwrap();
    // 1800 rpm standard-power calibration point (code 1164): 1701.1 N m at q = 2.094e-4 kg.
    let tq_full = 1701.1;
    let q_full = 2.094e-4;
    let bsfc_100 = solve_bsfc_at_torque(&m, 1800.0, tq_full, 1.05 * q_full);

    // Published 6063HV35 1800 rpm standby BSFC (lb/hp-h): 100%=0.362, 75%=0.384, 50%=0.390, 25%=0.415.
    // Published prime BSFC (lb/hp-h): 100%=0.374, 75%=0.381, 50%=0.383, 25%=0.429.
    let cases = [
        (0.75, 0.384 / 0.362, 0.381 / 0.374),
        (0.50, 0.390 / 0.362, 0.383 / 0.374),
        (0.25, 0.415 / 0.362, 0.429 / 0.374),
    ];
    for (frac, standby_ratio, prime_ratio) in cases {
        let bsfc = solve_bsfc_at_torque(&m, 1800.0, frac * tq_full, 1.05 * q_full);
        let model_ratio = bsfc / bsfc_100;
        let pub_mid = 0.5 * (standby_ratio + prime_ratio);
        let err = (model_ratio / pub_mid - 1.0).abs();
        println!(
            "S60 1800 rpm {:>3.0}% load: bsfc={bsfc:.1} g/kWh, ratio={model_ratio:.3} vs pub standby={standby_ratio:.3} prime={prime_ratio:.3} (err {:+.1}%)",
            100.0 * frac,
            100.0 * (model_ratio / pub_mid - 1.0),
        );
        // Sibling 14 L genset vs 12.7 L truck engine: check monotone part-load rise within 8 %.
        assert!(
            err < 0.08,
            "S60 {:>3.0}% load BSFC ratio {model_ratio:.3} vs pub {pub_mid:.3}",
            100.0 * frac
        );
    }
}

/// Series 60 12.7 L part-load BSFC shape across 1179–1867 rpm tracks the SwRI / EPA
/// 40-point steady-state map of the 14 L Series 60 sibling (`epa-420-r-08-005 p.470`).
#[test]
fn s60_part_load_map_tracks_swri_epa_40_point_shape() {
    let m = EngineModel::load(&variant_dir(S60).unwrap(), S60).unwrap();
    // Representative SwRI map slices (rpm, load fraction of 2195 N m peak, published normalized BSFC,
    // allowed band): ratio is relative to the high-load point at the same speed.
    // At 1867 and 1407 rpm the 12.7 L model stays within 10 % of the 14 L SwRI map; at 1179 rpm /
    // 25 % load the assumed negative Chen-Flynn intercept D6 = -130 kPa drives FMEP near the 0 Pa
    // floor (v_p = 6.29 m/s), under-predicting the light-load BSFC rise by ~13 % (documented in
    // docs/validation.md as a known part-load limitation pending motoring/J1939 friction data).
    let slices: &[(f64, f64, f64, f64, f64, &str)] = &[
        (1867.0, 0.85, 0.49, 84.0 / 81.0, 0.10, "1867 rpm 49% vs 85%"),
        (1867.0, 0.85, 0.25, 95.0 / 81.0, 0.10, "1867 rpm 25% vs 85%"),
        (1407.0, 0.86, 0.49, 77.0 / 76.0, 0.10, "1407 rpm 49% vs 86%"),
        (1407.0, 0.86, 0.25, 85.0 / 76.0, 0.10, "1407 rpm 25% vs 86%"),
        (1179.0, 0.94, 0.49, 78.0 / 77.0, 0.10, "1179 rpm 49% vs 94%"),
        (1179.0, 0.94, 0.25, 86.0 / 77.0, 0.15, "1179 rpm 25% vs 94%"),
    ];
    let peak_tq_127 = 1965.9;
    let q_hi = 2.6e-4;
    for &(rpm, f_hi, f_lo, pub_ratio, tol, label) in slices {
        let b_hi = solve_bsfc_at_torque(&m, rpm, f_hi * peak_tq_127, q_hi);
        let b_lo = solve_bsfc_at_torque(&m, rpm, f_lo * peak_tq_127, q_hi);
        let model_ratio = b_lo / b_hi;
        let err = (model_ratio / pub_ratio - 1.0).abs();
        println!(
            "S60 SwRI {label}: model ratio {model_ratio:.3} vs pub {pub_ratio:.3} ({:+.1}%)",
            100.0 * (model_ratio / pub_ratio - 1.0)
        );
        assert!(
            err < tol,
            "S60 SwRI {label}: model {model_ratio:.3} vs pub {pub_ratio:.3} (tol {:.0}%)",
            100.0 * tol
        );
    }
}

/// Deere 4045HF285 part-load BSFC rise at rated speed tracks the Nebraska/OECD Test 2417
/// varying-power sweep of the 4045 tractor sibling (`nttl-s629-john-deere-6330-2007 p.2`).
#[test]
fn deere_part_load_bsfc_tracks_oecd_2417_varying_power_sweep() {
    let m = EngineModel::load(&variant_dir(DEERE).unwrap(), DEERE).unwrap();
    let tq_rated = 373.0;
    let q_rated = 7.576e-5;
    let bsfc_100 = solve_bsfc_at_torque(&m, 2200.0, tq_rated, 1.05 * q_rated);

    // OECD Test 2417 varying PTO power (kW, kg/kWh): 65.4 kW -> 0.265, 57.0 (87%) -> 0.282,
    // 43.4 (66%) -> 0.314, 29.4 (45%) -> 0.381, 14.9 (23%) -> 0.574.
    // OECD measures PTO output (carrying fixed tractor driveline/hydraulic parasitic losses
    // that inflate PTO BSFC faster than flywheel BSFC as load falls), so each load point gets
    // a progressively wider lower bound rather than a single 0.65 floor everywhere:
    //   87 % load: observed -4.1 %  -> [0.90, 1.05]
    //   66 % load: observed -9.2 %  -> [0.85, 1.05]
    //   45 % load: observed -17.1 % -> [0.78, 1.05]
    //   23 % load: observed -27.8 % -> [0.65, 1.05] (fixed PTO loss dominates)
    let cases = [
        (57.0 / 65.4, 0.282 / 0.265, 0.90, 1.05),
        (43.4 / 65.4, 0.314 / 0.265, 0.85, 1.05),
        (29.4 / 65.4, 0.381 / 0.265, 0.78, 1.05),
        (14.9 / 65.4, 0.574 / 0.265, 0.65, 1.05),
    ];
    let mut prev = bsfc_100;
    for (frac, pub_ratio, lo, hi) in cases {
        let bsfc = solve_bsfc_at_torque(&m, 2200.0, frac * tq_rated, 1.05 * q_rated);
        assert!(bsfc > prev, "BSFC must rise monotonically as load drops");
        prev = bsfc;
        let model_ratio = bsfc / bsfc_100;
        println!(
            "Deere 2200 rpm {:>3.0}% load: bsfc={bsfc:.1} g/kWh, ratio={model_ratio:.3} vs OECD 6330 PTO={pub_ratio:.3} ({:+.1}%)",
            100.0 * frac,
            100.0 * (model_ratio / pub_ratio - 1.0),
        );
        assert!(
            model_ratio <= pub_ratio * hi && model_ratio >= pub_ratio * lo,
            "Deere {:>3.0}% load ratio {model_ratio:.3} vs OECD PTO {pub_ratio:.3} (expected [{lo:.2}, {hi:.2}]x)",
            100.0 * frac
        );
    }
}
