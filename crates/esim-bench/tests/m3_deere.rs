//! M3 exit check for Engine 1, the Deere 4045HF285 Tier 3: calibration reproduces the
//! committed overlay, the validation table meets the thresholds of `docs/validation.md`
//! with calibration and held-out points kept apart, the sensitivity study's structural
//! claims hold, and the duty cycles run with every invariant monitored.

use std::f64::consts::PI;

use esim_bench::calibrate::{CalibrationOptions, calibrate};
use esim_bench::controller::controller_params;
use esim_bench::duty::{Cycle, CycleRun, rpm_to_omega, run_cycle};
use esim_bench::model::{DEERE, deere_dir};
use esim_bench::sensitivity::{Variation, run_variation, variations};
use esim_bench::validate::{Role, validate};
use esim_bench::{EngineModel, RunSummary};
use esim_ecu::control::{Controller, Demand, Limit};

fn n_rpm(omega: f64) -> f64 {
    omega * 30.0 / PI
}

/// The steady full-load brake torque at table speed `n` (rpm) with the fan on the crank,
/// as on the bench: the gross validation point less the fan torque.
fn installed_full_load_torque(model: &EngineModel, n: f64) -> f64 {
    let v = validate(model).unwrap();
    let p = v
        .full_load
        .iter()
        .find(|p| (n_rpm(p.spec.omega_rad_per_s) - n).abs() < 0.5)
        .unwrap();
    p.torque_n_m - p.p_fan_w / p.spec.omega_rad_per_s
}

fn assert_clean(run: &CycleRun) {
    let s: &RunSummary = &run.summary;
    assert!(
        s.violation.is_none(),
        "{:?}: invariant violation {:?} after {} ticks",
        run.cycle,
        s.violation,
        s.ticks
    );
    let m = s.margins;
    for (name, x) in [
        ("mass", m.mass),
        ("burned mass", m.burned_mass),
        ("energy", m.energy),
        ("cumulative", m.cumulative),
        ("shaft energy", m.shaft_energy),
        ("crank energy", m.crank_energy),
        ("thermal energy", m.thermal_energy),
    ] {
        assert!(x < 1.0, "{:?}: {name} margin {x}", run.cycle);
    }
}

/// Calibrating the base parameter set again reproduces the committed calibration overlay:
/// the overlay is current for the committed parameters, and the calibration loop is
/// deterministic.
#[test]
fn calibration_reproduces_the_committed_overlay() {
    let dir = deere_dir();
    let base = EngineModel::load_base(&dir, DEERE).unwrap();
    let cal = calibrate(&base, &CalibrationOptions::default()).unwrap();
    let committed = EngineModel::load(&dir, DEERE).unwrap();
    for l in &cal.overlay.leaves {
        let v = committed.s(&l.group, &l.key).unwrap();
        assert!(
            (l.value - v).abs() <= 1e-9 * v.abs().max(1e-12),
            "{}.{}: calibrated {} committed {v}",
            l.group,
            l.key,
            l.value
        );
    }
    assert!(cal.max_change < 1e-6);
}

/// The validation verdicts after resolving the friction slope and fan-blast convection.
/// Every thresholded row passes. Clean held-out checks (6): torque at 2000, 1600, 1400 and
/// 1000 rpm, coolant heat rejection (from crank-angle Woschni), and exhaust temperature,
/// plus unthresholded exhaust volume flow. Post-hoc model-selected friction at 2200 rpm
/// (`f2989ca`), the coarse ±12 kW energy residual, thermostat coolant temperature,
/// prescribed-fuel BSFC, and the smoke hypothesis E16 are `Role::Reported`.
#[test]
fn validation_verdicts_after_the_audit() {
    let model = EngineModel::deere().unwrap();
    let v = validate(&model).unwrap();
    let friction = "friction power (motored, water pump, no fan, oil at A41)";
    for r in &v.rows {
        assert!(
            r.passes(),
            "{}: published {} model {} deviation {} threshold {:?}",
            r.quantity,
            r.published,
            r.model,
            r.deviation(),
            r.threshold
        );
    }
    let role = |q: &str| {
        v.rows
            .iter()
            .find(|r| r.quantity.starts_with(q))
            .unwrap()
            .role
    };
    for n in [2200, 1800, 1500, 1200] {
        assert_eq!(role(&format!("torque {n} rpm")), Role::Calibration);
    }
    for n in [2000, 1600, 1400, 1000] {
        assert_eq!(role(&format!("torque {n} rpm")), Role::HeldOut);
        assert_eq!(role(&format!("BSFC {n} rpm")), Role::Reported);
    }
    let held_thresholded = v
        .rows
        .iter()
        .filter(|r| r.role == Role::HeldOut && r.threshold.is_some())
        .count();
    assert_eq!(
        held_thresholded, 6,
        "expected 6 clean thresholded held-out checks (4 speeds + heat rejection + exhaust temp)"
    );
    for q in [
        "heat rejection to coolant",
        "exhaust temperature",
        "exhaust volume flow",
    ] {
        assert_eq!(role(q), Role::HeldOut);
    }
    for q in [
        friction,
        "energy residual",
        "coolant temperature",
        "smoke-limited fuel",
    ] {
        assert_eq!(role(q), Role::Reported);
    }
    // Rated boost inside the published band for the calibration (122–150 kPa gauge).
    let rated = &v.full_load[0];
    let (lo, hi) = (
        model.s("rated", "p_im_min_pa").unwrap(),
        model.s("rated", "p_im_max_pa").unwrap(),
    );
    assert!(
        (lo..=hi).contains(&rated.p_im_pa),
        "{} not in [{lo}, {hi}]",
        rated.p_im_pa
    );
}

/// Manifold volumes and engine inertia leave every steady held-out result unchanged (the
/// steady state does not depend on storage); the engine inertia changes the governor's
/// speed dip after a load step, a lighter engine dipping further.
#[test]
fn volumes_and_inertia_change_transients_only() {
    let base = EngineModel::load_base(&deere_dir(), DEERE).unwrap();
    let all = variations();
    let pick = |label: &str| -> &Variation { all.iter().find(|v| v.label == label).unwrap() };
    let nominal = run_variation(&base, pick("as calibrated")).unwrap();
    let light = run_variation(
        &base,
        pick("engine inertia 0.64 kg m2 (lightest listed flywheel and pulley)"),
    )
    .unwrap();
    let heavy = run_variation(
        &base,
        pick("engine inertia 1.44 kg m2 (heaviest listed flywheel and pulley)"),
    )
    .unwrap();
    let big = run_variation(&base, pick("volumes x2")).unwrap();
    for other in [&light, &heavy, &big] {
        for (a, b) in nominal.torque_held_out.iter().zip(&other.torque_held_out) {
            assert!((a - b).abs() < 1e-6, "held-out torque moved: {a} vs {b}");
        }
        assert!((nominal.t_exh_k - other.t_exh_k).abs() < 1e-3);
        assert!((nominal.friction - other.friction).abs() < 1e-6);
    }
    let dip = |r: &esim_bench::sensitivity::SensitivityRow| r.load_step_min_rpm.unwrap();
    assert!(dip(&light) < dip(&nominal) && dip(&nominal) < dip(&heavy));
}

/// The governor holds 1800 rpm through load steps of 45, 90, 25 and 0 % of the published
/// 1800 rpm full-load torque: after each 6 s plateau the speed is back within 2 rpm, the
/// air-fuel ratio stays at least 1.2 times stoichiometric, and no invariant is violated.
#[test]
fn load_steps_at_1800_rpm() {
    let model = EngineModel::deere().unwrap();
    let run = run_cycle(&model, Cycle::LoadSteps, Cycle::LoadSteps.duration_s()).unwrap();
    assert_clean(&run);
    let s = &run.summary.samples;
    for t_end in [8.9, 14.9, 20.9, 29.9] {
        let x = s.iter().find(|x| x.t_s >= t_end).unwrap();
        assert!(
            (n_rpm(x.omega) - 1800.0).abs() < 2.0,
            "t {t_end}: {} rpm",
            n_rpm(x.omega)
        );
        assert!((x.torque_brake - x.torque_load).abs() < 0.02 * x.torque_load.abs().max(10.0));
    }
    // The smoke limit estimates the air by speed density with the plant's η_n(n);
    // the cylinder's actual volumetric efficiency is lower, so the air-fuel ratio it holds
    // comes out a few percent below the set λ: at least 1.2 for λ_smoke 1.3.
    let phi_max = s.iter().map(|x| x.phi).fold(0.0, f64::max);
    assert!(phi_max < 1.0 / 1.2, "phi {phi_max}");
}

/// At full pedal while the speed-controlled dynamometer ramps 2200 → 1000 rpm, the brake
/// torque follows the installed full-load curve within the torque threshold at every table
/// speed from 2000 down to 1200 rpm. Held at 1000 rpm, the controller's smoke limit cuts
/// the fuel: the fixed turbocharger, sized on the rated boost, does not deliver the air
/// for the published 1000 rpm fuel at the smoke-limited air-fuel ratio (the hypothesis E16
/// is not met), so the governed engine falls short of the installed torque there. Every
/// invariant is satisfied.
#[test]
fn full_load_speed_ramp() {
    let model = EngineModel::deere().unwrap();
    let run = run_cycle(&model, Cycle::SpeedRamp, Cycle::SpeedRamp.duration_s()).unwrap();
    assert_clean(&run);
    let s = &run.summary.samples;
    let at = |n: f64| {
        s.iter()
            .find(|x| n_rpm(x.omega) <= n)
            .unwrap_or_else(|| panic!("ramp did not reach {n} rpm"))
    };
    for n in [2000.0, 1800.0, 1600.0, 1400.0, 1200.0] {
        let tq = installed_full_load_torque(&model, n);
        assert!(
            (at(n).torque_brake / tq - 1.0).abs() < 0.03,
            "{n} rpm: {} vs {tq}",
            at(n).torque_brake
        );
    }
    // The dynamometer's soft torque saturation leaves the speed some rpm above its set
    // point under full-load torque (as at 1500 rpm in the pedal steps).
    let last = s.last().unwrap();
    assert!((n_rpm(last.omega) - 1000.0).abs() < 15.0);
    let tq = installed_full_load_torque(&model, 1000.0);
    assert_eq!(last.limit, Limit::Smoke);
    assert!(
        (0.95..1.03).contains(&(last.torque_brake / tq)),
        "1000 rpm: {} vs {tq}",
        last.torque_brake
    );
}

/// The low-speed air path against the smoke hypothesis (E16): from 2200 down to 1200 rpm
/// the published fuel is below the controller's smoke-limited fuel and the mixture is lean
/// (λ above 1.2). At 1000 rpm it is not: the published fuel exceeds the smoke-limited fuel
/// by several percent, which the validation reports. The indicated-efficiency factor
/// `η_cal` stays inside (0, 1] at every speed: the engine cannot beat the fuel-air Otto
/// cycle it scales.
#[test]
fn full_load_against_the_smoke_limit() {
    let model = EngineModel::deere().unwrap();
    let v = validate(&model).unwrap();
    let ctrl = Controller::new(controller_params(&model, 1e-3).unwrap(), 0.0);
    let c = [
        model.s("cyl", "c_0").unwrap(),
        model.s("cyl", "c_n1").unwrap(),
        model.s("cyl", "c_n2").unwrap(),
    ];
    for p in &v.full_load {
        let n = n_rpm(p.spec.omega_rad_per_s);
        let ratio =
            ctrl.smoke_fuel(p.p_im_pa, p.t_cac_out_k, p.spec.omega_rad_per_s) / p.spec.q_fuel_kg;
        if n > 1100.0 {
            assert!(ratio > 1.0, "{n} rpm: smoke/full-load fuel {ratio}");
            assert!(p.phi < 1.0 / 1.2, "{n} rpm: phi {}", p.phi);
        } else {
            assert!(
                (0.90..1.00).contains(&ratio),
                "{n} rpm: smoke/full-load fuel {ratio}"
            );
            assert!(p.phi < 1.0 / 1.1, "{n} rpm: phi {}", p.phi);
        }
        let x = n / 1000.0;
        let eta_cal = c[0] + c[1] * x + c[2] * x * x;
        assert!(
            eta_cal > 0.0 && eta_cal <= 1.0,
            "{n} rpm: eta_cal {eta_cal}"
        );
    }
}

/// Pedal steps at 1500 rpm: from 20 % to full pedal the fuel first rides the smoke limit
/// while the turbocharger spools up, then reaches the steady installed full-load torque
/// (the dynamometer's soft torque saturation leaves the speed a few rpm high), and the torque
/// returns to its starting value after the step back.
#[test]
fn pedal_steps_at_1500_rpm() {
    let model = EngineModel::deere().unwrap();
    let run = run_cycle(&model, Cycle::PedalSteps, Cycle::PedalSteps.duration_s()).unwrap();
    assert_clean(&run);
    let s = &run.summary.samples;
    assert!(
        s.iter()
            .any(|x| x.t_s > 1.0 && x.t_s < 3.0 && x.limit == Limit::Smoke)
    );
    let full = s.iter().find(|x| x.t_s >= 7.9).unwrap();
    let tq = installed_full_load_torque(&model, 1500.0);
    assert!(
        (full.torque_brake / tq - 1.0).abs() < 0.03,
        "{} vs {tq}",
        full.torque_brake
    );
    let (first, last) = (s.first().unwrap(), s.last().unwrap());
    assert!((last.torque_brake - first.torque_brake).abs() < 0.01 * first.torque_brake);
}

/// Cold start: every thermal node starts at the 25 degC ambient; the governor takes the
/// engine to low idle, then holds 1800 rpm at 300 N m. The coolant and oil warm, and the
/// fuel needed for the same torque falls as the oil thins, with no invariant violated.
#[test]
fn cold_start_warms_up() {
    let model = EngineModel::deere().unwrap();
    let run = run_cycle(&model, Cycle::ColdStart, 60.0).unwrap();
    assert_clean(&run);
    let s = &run.summary.samples;
    let at = |t: f64| s.iter().find(|x| x.t_s >= t).unwrap();
    let (a, b) = (at(35.0), at(59.9));
    assert!(s[0].t_coolant < 300.0);
    assert!(b.t_coolant > a.t_coolant && b.t_oil > a.t_oil);
    assert!((n_rpm(b.omega) - 1800.0).abs() < 2.0);
    assert!(b.q_fuel < a.q_fuel, "fuel {} -> {}", a.q_fuel, b.q_fuel);
    let idle = at(19.9);
    let low_idle = controller_params(&model, 1e-3).unwrap().omega_low_idle;
    assert!((idle.omega - low_idle).abs() < rpm_to_omega(5.0));
}

/// The controller's limits: full-load fuel interpolates the published curve's fuel and
/// is held at its ends; the smoke limit gives the fuel at the smoke air-fuel ratio; a
/// pedal command above high idle gives no fuel.
#[test]
fn controller_limits() {
    let model = EngineModel::deere().unwrap();
    let p = controller_params(&model, 1e-3).unwrap();
    let mut c = Controller::new(p.clone(), 0.0);
    let (w0, q0) = p.full_load[0];
    let (w1, q1) = p.full_load[1];
    assert_eq!(c.full_load_fuel(w0 - 10.0), q0);
    assert!((c.full_load_fuel(0.5 * (w0 + w1)) - 0.5 * (q0 + q1)).abs() < 1e-15);
    let w = rpm_to_omega(1500.0);
    let q_s = c.smoke_fuel(150.0e3, 320.0, w);
    let eta = p.c_v[0] + 1.5 * p.c_v[1] + 2.25 * p.c_v[2];
    let air = eta * 150.0e3 * p.v_d_m3 / (p.r_air * 320.0 * p.n_cyl);
    assert!((air / q_s - p.afr_s * p.lambda_smoke).abs() < 1e-9);
    assert_eq!(
        c.update(p.omega_high_idle + 1.0, 200.0e3, 320.0, Demand::Pedal(1.0)),
        0.0
    );
    assert_eq!(c.limit, Limit::Zero);
    let q = c.update(rpm_to_omega(1500.0), 101.0e3, 300.0, Demand::Pedal(1.0));
    assert_eq!(c.limit, Limit::Smoke);
    assert!((q - c.smoke_fuel(101.0e3, 300.0, rpm_to_omega(1500.0))).abs() < 1e-18);
}
