//! M8 exit check on engine 1: the multi-rate scheme against brute force on a short
//! horizon, the manufacturer's oil interval recovered under its assumptions, and the
//! plant coupling the fleet runs rely on.

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, deere_dir};
use esim_maint::calibrate::{HOUR_S, calibrate};
use esim_maint::optimise::DutyModel;
use esim_maint::plant::{ModeSolver, PlantStress};
use esim_maint::report::{FAST, SLOW, change_errors, multirate_check, oem_recovery};
use esim_maint::{wear_base, wear_params, wear_set};
use esim_wear::fleet::{Policy, simulate_unit};
use esim_wear::model::{WearState, hooks};
use esim_wear::{Stress, StressModel, UnitFactors};

fn model() -> EngineModel {
    EngineModel::deere().unwrap()
}

/// Running the wear calibration again reproduces the committed overlay: the overlay is
/// current for the committed wear set and plant, and the calibration is deterministic.
#[test]
fn wear_calibration_reproduces_the_committed_overlay() {
    let dir = deere_dir();
    let cal = calibrate(&model(), &wear_base(&dir, DEERE).unwrap()).unwrap();
    let committed = wear_set(&dir, DEERE).unwrap();
    let p = &cal.params;
    for (g, k, v) in [
        ("oil", "k_soot", p.oil.k_soot),
        ("oil", "k_dilution", p.oil.k_dilution),
        ("oil", "k_acid", p.oil.k_acid),
        ("oil", "k_acid_sulfur", p.oil.k_acid_sulfur),
        ("bearing", "k_m_per_s", p.bearing.k_m_per_s),
        ("valve", "k_m_per_s", p.valve.k_m_per_s),
        ("coolant", "k_calendar_per_s", p.coolant.k_calendar_per_s),
        ("coolant", "k_operating_per_s", p.coolant.k_operating_per_s),
        (
            "reference",
            "mdot_fuel_kg_per_s",
            p.reference.mdot_fuel_kg_per_s,
        ),
        ("reference", "p_max_pa", p.reference.p_max_pa),
        ("reference", "cac_ua_w_per_k", p.reference.cac_ua_w_per_k),
    ] {
        let c = committed.scalar(g, k).unwrap();
        assert!(
            (v - c).abs() <= 1e-9 * c.abs(),
            "{g}.{k}: calibrated {v}, committed {c}"
        );
    }
    // The acid fit stays within 12 % of every fitted cell of the manufacturer's grid.
    for c in &cal.fit {
        assert!((c.model_s / c.printed_s - 1.0).abs() < 0.12, "{c:?}");
    }
}

/// The manufacturer's interval is recovered under the manufacturer's assumptions
/// (design, Section 9): on engine 1's smallest pan with Plus-50 II at rated continuous
/// duty, the optimiser returns the printed 500 h for fuel below 1000 mg/kg (the
/// recommended fuel) and below 2000 mg/kg; on the grid's 0.14 L/kW column, held out of
/// the fit, the recommended-fuel cell too; and the age-replacement optimum equals the
/// manufacturer's rule in every case.
#[test]
fn manufacturer_oil_interval_is_recovered() {
    let p = wear_params(&deere_dir(), DEERE).unwrap();
    let rows = oem_recovery(&model(), &p).unwrap();
    let engine1: Vec<_> = rows
        .iter()
        .filter(|r| r.label.starts_with("engine 1"))
        .collect();
    assert_eq!(engine1.len(), 4);
    for r in &engine1[..2] {
        assert_eq!(r.recovered_s, r.printed_s, "{r:?}");
        assert_eq!(r.printed_s, 500.0 * HOUR_S);
    }
    let held = rows
        .iter()
        .find(|r| r.band == 0 && r.label.starts_with("0.14"))
        .unwrap();
    assert_eq!(held.recovered_s, held.printed_s);
    for r in &rows {
        assert_eq!(r.age_optimum_s, r.recovered_s, "{r:?}");
    }
}

/// Under the manufacturer's duty and schedule the nominal engine keeps its oil inside the
/// condemning limits while its blow-by is that of a run-in engine (the first 1000 h), and
/// its liner, bearings and valves do not fail before the liner's wear life. Later in life
/// rising blow-by takes the oil past its TBN limit before 500 h (M8 report).
#[test]
fn oem_schedule_keeps_the_oem_duty_inside_its_limits() {
    let p = wear_params(&deere_dir(), DEERE).unwrap();
    let duty = DutyModel::new(&model(), &p, "oem").unwrap();
    let run = |h: f64| {
        simulate_unit(
            &p,
            &duty.fleet(),
            &UnitFactors::NOMINAL,
            &Policy::oem(&p),
            h * HOUR_S,
        )
        .unwrap()
    };
    assert_eq!(run(1000.0).oil_over_limit_s, 0.0);
    let led = run(5000.0);
    assert_eq!(led.n_failures, 0.0);
    assert!((led.n_oil - 10.0).abs() < 0.5, "{} oil changes", led.n_oil);
}

/// Shared multi-rate vs brute-force check on short horizons (design, Section 4) for one
/// engine variant: with full-fidelity segments and one cycle per slow step, every slow
/// state's change over 1000 h, and every fast oil state's over 40 h, lies within 2 % of
/// brute force; the steady-mode abstraction within 5 % on every state but soot, which on
/// a transient duty comes from segments (design decision: bin means lose the transients of
/// `phi^3`); and the coupling back to performance, the last cycle's fuel flow at each
/// torque level, within 0.2 %. The audited oil (shear time constant 50 h on engine 1)
/// relaxes within one slow step of 167 h; the sub-steps of the slow step resolve it.
fn assert_multirate_matches_brute_force(vid: &str) {
    use esim_bench::model::variant_dir;

    let dir = variant_dir(vid).unwrap();
    let m = EngineModel::load(&dir, vid).unwrap();
    let p = wear_params(&dir, vid).unwrap();
    let x0 = WearState::new(&p);
    for (horizon_h, states) in [(1000.0, &SLOW[..]), (40.0, &FAST[..])] {
        let c = multirate_check(&m, &p, horizon_h, 6, &[1], &[1]).unwrap();
        for (name, x, run) in &c.runs {
            let segments = name.starts_with("segments");
            let tol = if segments { 0.02 } else { 0.05 };
            for (i, e) in change_errors(x, &c.brute.x, &x0, states) {
                if !segments && i == 0 {
                    continue;
                }
                assert!(
                    e <= tol,
                    "{vid}, {horizon_h} h, {name}, state {i}: {:.2} %",
                    100.0 * e
                );
            }
            if let Some(r) = run {
                for (a, b) in r.last_levels.iter().zip(&c.brute.last_levels) {
                    let e = (a.mdot_fuel_kg_per_s / b.mdot_fuel_kg_per_s - 1.0).abs();
                    assert!(e < 2e-3, "{vid}, {name}: fuel {e}");
                }
            }
        }
    }
}

#[test]
fn multi_rate_matches_brute_force_deere() {
    assert_multirate_matches_brute_force(DEERE);
}

#[test]
fn multi_rate_matches_brute_force_s60() {
    assert_multirate_matches_brute_force("ddc-s60-12.7-ddec4");
}

#[test]
fn multi_rate_matches_brute_force_dt466_210hp() {
    assert_multirate_matches_brute_force("navistar-dt466-epa04");
}

#[test]
fn multi_rate_matches_brute_force_dt466_245hp() {
    assert_multirate_matches_brute_force("navistar-dt466-epa04-245hp");
}

/// The fleet's linear stress model tracks plant re-solves at the end-of-life hook state
/// (air cleaner at its limit, cooler, turbocharger and injectors fully fouled, oil at its
/// shear asymptote with 1 % fuel, liner at its wear limit): every mode's fuel flow within
/// 1 %, and the duty's mean within 0.5 %.
#[test]
fn linear_stress_model_tracks_plant_re_solves() {
    let m = model();
    let p = wear_params(&deere_dir(), DEERE).unwrap();
    let mut x = WearState::new(&p);
    x.dust_kg = p.filter.dust_capacity_kg;
    x.cac = 1.0;
    x.comp = 1.0;
    x.turb = 1.0;
    x.inj = 1.0;
    x.liner_m = p.liner.limit_m;
    x.shear = p.oil.shear_inf;
    x.fuel = 0.01;
    let h = hooks(&x, &p);
    for name in ["c1", "d2"] {
        let duty = p.duty(name).unwrap().clone();
        let mut solver = ModeSolver::new(&m, &duty).unwrap();
        let lin = solver.linearise().unwrap();
        let full = PlantStress::new(solver);
        let n = duty.weight.len();
        let (mut a, mut b) = (vec![Stress::default(); n], vec![Stress::default(); n]);
        lin.stress(&h, &mut a).unwrap();
        full.stress(&h, &mut b).unwrap();
        let (mut fa, mut fb) = (0.0, 0.0);
        for k in 0..n {
            let e = (a[k].mdot_fuel_kg_per_s / b[k].mdot_fuel_kg_per_s - 1.0).abs();
            assert!(e < 0.01, "{name} mode {k}: {e}");
            fa += duty.weight[k] * a[k].mdot_fuel_kg_per_s;
            fb += duty.weight[k] * b[k].mdot_fuel_kg_per_s;
        }
        assert!((fa / fb - 1.0).abs() < 0.005, "{name}: {fa} {fb}");
    }
}

/// Engines 2 (Series 60 12.7 L) and 3 (Navistar DT 466 EPA04 210 hp & 245 hp) calibrate
/// deterministically against their committed wear overlays, recover their OEM oil
/// intervals, stay inside oil/failure limits on their OEM schedule, and match full plant
/// re-solves with their linearised C1 duty stress models at end-of-life wear hooks.
#[test]
fn engines_2_and_3_wear_calibration_and_coupling_pass() {
    use esim_bench::model::variant_dir;

    for vid in [
        "ddc-s60-12.7-ddec4",
        "navistar-dt466-epa04",
        "navistar-dt466-epa04-245hp",
    ] {
        let dir = variant_dir(vid).unwrap();
        let m = EngineModel::load(&dir, vid).unwrap();
        let cal = calibrate(&m, &wear_base(&dir, vid).unwrap()).unwrap();
        let committed = wear_set(&dir, vid).unwrap();
        let p = &cal.params;
        for (g, k, v) in [
            ("oil", "k_soot", p.oil.k_soot),
            ("oil", "k_dilution", p.oil.k_dilution),
            ("oil", "k_acid", p.oil.k_acid),
            ("oil", "k_acid_sulfur", p.oil.k_acid_sulfur),
            ("bearing", "k_m_per_s", p.bearing.k_m_per_s),
            ("valve", "k_m_per_s", p.valve.k_m_per_s),
        ] {
            let c = committed.scalar(g, k).unwrap();
            assert!(
                (v - c).abs() <= 1e-9 * c.abs(),
                "{vid} {g}.{k}: calibrated {v}, committed {c}"
            );
        }
        let rows = oem_recovery(&m, p).unwrap();
        assert!(!rows.is_empty(), "{vid}: empty OEM recovery");
        let own = rows
            .iter()
            .find(|r| r.band == 0 && r.label.starts_with(vid))
            .expect("own pan row");
        assert!(
            (own.recovered_s - own.printed_s).abs() < 1.0,
            "{vid}: {own:?}"
        );

        // OEM schedule keeps oil inside limits throughout the first 1000 h on OEM duty
        // (up to one/two discrete slow steps at the calibrated drain boundary or Series 60's
        // -15 % viscosity-drop shear floor, < 3 % of 1000 h).
        let duty_oem = DutyModel::new(&m, p, "oem").unwrap();
        let run_1k = simulate_unit(
            p,
            &duty_oem.fleet(),
            &UnitFactors::NOMINAL,
            &Policy::oem(p),
            1000.0 * HOUR_S,
        )
        .unwrap();
        assert!(
            run_1k.oil_over_limit_s < 0.03 * 1000.0 * HOUR_S,
            "{vid}: oil over limit {} s in 1000 h",
            run_1k.oil_over_limit_s
        );
        // Under C1 mixed vocational/highway duty, OEM maintenance schedule produces zero
        // failures over 5000 h across all three variants.
        let duty_c1 = DutyModel::new(&m, p, "c1").unwrap();
        let run_5k = simulate_unit(
            p,
            &duty_c1.fleet(),
            &UnitFactors::NOMINAL,
            &Policy::oem(p),
            5000.0 * HOUR_S,
        )
        .unwrap();
        assert_eq!(
            run_5k.n_failures, 0.0,
            "{vid}: failure under OEM schedule on C1 duty in 5000 h ({run_5k:?})"
        );

        // Linearised C1 stress model tracks full plant re-solves even at end-of-life wear hooks.
        let mut x_eol = WearState::new(p);
        x_eol.dust_kg = p.filter.dust_capacity_kg;
        x_eol.cac = 1.0;
        x_eol.comp = 1.0;
        x_eol.turb = 1.0;
        x_eol.inj = 1.0;
        x_eol.liner_m = p.liner.limit_m;
        x_eol.shear = p.oil.shear_inf;
        x_eol.fuel = 0.01;
        let h_eol = hooks(&x_eol, p);
        let c1 = p.duty("c1").unwrap().clone();
        let mut solver = ModeSolver::new(&m, &c1).unwrap();
        let lin = solver.linearise().unwrap();
        let full = PlantStress::new(solver);
        let n = c1.weight.len();
        let (mut a, mut b) = (vec![Stress::default(); n], vec![Stress::default(); n]);
        lin.stress(&h_eol, &mut a).unwrap();
        full.stress(&h_eol, &mut b).unwrap();
        let (mut fa, mut fb) = (0.0, 0.0);
        for k in 0..n {
            let e = (a[k].mdot_fuel_kg_per_s / b[k].mdot_fuel_kg_per_s - 1.0).abs();
            assert!(
                e < 0.015,
                "{vid} C1 mode {k}: linear vs full fuel err {e:.4}"
            );
            fa += c1.weight[k] * a[k].mdot_fuel_kg_per_s;
            fb += c1.weight[k] * b[k].mdot_fuel_kg_per_s;
        }
        assert!(
            (fa / fb - 1.0).abs() < 0.008,
            "{vid} C1 mean fuel err: {fa} vs {fb}"
        );
    }
}
