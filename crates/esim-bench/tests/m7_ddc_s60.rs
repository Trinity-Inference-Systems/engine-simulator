//! M7 exit check for engine 2, the Detroit Diesel Series 60 12.7 L DDEC IV: calibration
//! reproduces the committed overlay, every published rating point of the variant's
//! hardware meets the thresholds of `docs/validation.md` with calibration and held-out
//! points kept apart, the fitted efficiency factor stays within its physical bound
//! `(0, 1]`, the smoke constraint holds as an inequality, the turbocharger maps reproduce
//! the maker's chart points, and two duty cycles run with every invariant monitored.

use std::f64::consts::PI;

use esim_bench::bench::{DynoMode, Setpoints};
use esim_bench::calibrate::{CalibrationOptions, calibrate};
use esim_bench::controller::controller_params;
use esim_bench::duty::{bench_at, rpm_to_omega};
use esim_bench::model::variant_dir;
use esim_bench::ratings::{BSFC_THRESHOLD, Kind, TORQUE_THRESHOLD, validate_ratings};
use esim_bench::validate::Role;
use esim_bench::{EngineModel, RunSummary};
use esim_ecu::control::{Controller, Demand};

const S60: &str = "ddc-s60-12.7-ddec4";

fn model() -> EngineModel {
    EngineModel::load(&variant_dir(S60).unwrap(), S60).unwrap()
}

fn assert_clean(name: &str, s: &RunSummary) {
    assert!(
        s.violation.is_none(),
        "{name}: invariant violation {:?} after {} ticks",
        s.violation,
        s.ticks
    );
    let m = s.margins;
    for (what, x) in [
        ("mass", m.mass),
        ("burned mass", m.burned_mass),
        ("energy", m.energy),
        ("cumulative", m.cumulative),
        ("shaft energy", m.shaft_energy),
        ("crank energy", m.crank_energy),
        ("thermal energy", m.thermal_energy),
    ] {
        assert!(x < 1.0, "{name}: {what} margin {x}");
    }
}

/// Calibrating the base parameter set again reproduces the committed overlay: the overlay
/// is current for the committed parameters and the loop is deterministic.
#[test]
fn calibration_reproduces_the_committed_overlay() {
    let dir = variant_dir(S60).unwrap();
    let base = EngineModel::load_base(&dir, S60).unwrap();
    let cal = calibrate(&base, &CalibrationOptions::default()).unwrap();
    let committed = std::fs::read_to_string(dir.join(format!("{S60}.calibration.toml"))).unwrap();
    assert_eq!(cal.overlay.to_toml(&base.params).unwrap(), committed);
}

/// Every standard-power point (the variant's hardware) is compared at the thresholds;
/// calibration points reproduce; held-out points pass; low-power points (another injection
/// calibration) and the premium codes (other certified injector and turbochargers) are
/// only reported.
#[test]
fn rating_points_meet_the_thresholds() {
    let rows = validate_ratings(&model()).unwrap();
    assert_eq!(rows.len(), 56, "28 codes, two points each");
    let mut held = 0;
    for r in &rows {
        match r.role {
            Role::Calibration => {
                assert!(
                    r.torque_dev().abs() < 1e-4,
                    "{} calibration {:?}",
                    r.code,
                    r
                );
            }
            Role::HeldOut => {
                held += 1;
                // BSFC passes everywhere held out.
                assert!(r.bsfc_dev().abs() <= BSFC_THRESHOLD, "{} {:?}", r.code, r);
                assert!(
                    r.torque_dev().abs() <= TORQUE_THRESHOLD,
                    "{} {:?}",
                    r.code,
                    r
                );
                if r.group == 1 {
                    assert!(r.passes(), "standard-power {} {:?}", r.code, r);
                }
            }
            Role::Reported => assert_ne!(r.group, 1, "standard power is never only reported"),
        }
    }
    assert_eq!(held, 25, "held-out points");
}

/// The calibrated efficiency factor stays strictly within its physical bound `(0, 1]` at
/// every speed across the operating range (radial-turbine Form Z E9 paired with the
/// Garrett GT4294 map and the 16.5:1 compression ratio D3 of the M915A3 kit), and the
/// smoke constraint (E16) holds as an inequality at 1200 rpm with comfortable air margin:
/// the published fuel at peak torque is below the controller's smoke-limited fuel at the
/// plant's own manifold state.
#[test]
fn fitted_efficiency_is_within_physical_bound_and_peak_torque_clears_the_smoke_limit() {
    let m = model();
    let c = [
        m.s("cyl", "c_0").unwrap(),
        m.s("cyl", "c_n1").unwrap(),
        m.s("cyl", "c_n2").unwrap(),
    ];
    for n in [1200.0_f64, 1500.0, 1800.0, 2100.0] {
        let x = n / 1000.0;
        let eta = c[0] + c[1] * x + c[2] * x * x;
        assert!(
            eta > 0.90 && eta < 1.0,
            "eta_cal {eta} at {n} rpm outside physical bound (0.90, 1.0)"
        );
    }
    let rows = validate_ratings(&m).unwrap();
    let pk = rows
        .iter()
        .find(|r| r.code == 1167 && r.kind == Kind::PeakTorque)
        .unwrap();
    let ctrl = Controller::new(controller_params(&m, 1e-3).unwrap(), 0.0);
    let q_pub = ctrl.full_load_fuel(pk.omega_rad_per_s);
    let q_smoke = ctrl.smoke_fuel(pk.p_im_pa, pk.state.t_cac_out_k, pk.omega_rad_per_s);
    assert!(
        q_smoke > 1.15 * q_pub,
        "smoke margin {} too narrow (smoke {q_smoke}, published {q_pub})",
        q_smoke / q_pub
    );
}

/// The compressor and turbine of the parameter set reproduce the stored chart points of
/// the maker's map within the fit errors the report states, evaluated with the plant's
/// own components: speed lines to 1 % rms of the map's span, efficiency to 2 points rms,
/// turbine flow to 1.5 % rms.
#[test]
fn turbocharger_maps_reproduce_the_stored_chart_points() {
    use esim_bench::turbo_map::{load_points, map_fit};
    let dir = variant_dir(S60).unwrap();
    let fit = map_fit(&model(), &load_points(&dir, S60).unwrap()).unwrap();
    assert_eq!(fit.speed_lines.n, 219);
    assert!(
        fit.speed_lines.rms < 0.01 && fit.speed_lines.max < 0.035,
        "{:?}",
        fit.speed_lines
    );
    assert!(
        fit.efficiency.rms < 0.02 && fit.efficiency.max < 0.09,
        "{:?}",
        fit.efficiency
    );
    // Inside the islands of 72 % and above, where the engine runs, the error is smaller.
    for (eta, s) in &fit.per_contour {
        if *eta >= 0.72 {
            assert!(s.rms < 0.0125 && s.max < 0.035, "{eta} {s:?}");
        }
    }
    assert!(
        fit.turbine.rms < 0.015 && fit.turbine.max < 0.03,
        "{:?}",
        fit.turbine
    );
}

/// The rated boost is a prediction of the maker's map, the turbine curve and the wastegate
/// setting, not a calibration target: the wastegate stays shut at the reference rated
/// point and the compressor runs inside the map, below its highest speed line.
#[test]
fn rated_point_lies_inside_the_compressor_map_with_the_wastegate_shut() {
    use esim_bench::turbo_map::position;
    let m = model();
    let rows = validate_ratings(&m).unwrap();
    let r = rows
        .iter()
        .find(|r| r.code == 1167 && r.kind == Kind::PeakPower)
        .unwrap();
    let pos = position(&m, &r.state).unwrap();
    assert!(pos.n > 0.8 && pos.n < 0.95, "{pos:?}");
    assert!(r.state.x_wg < 0.01, "wastegate {}", r.state.x_wg);
    assert!(
        r.state.p_co_pa < m.s("rated", "p_im_pa").unwrap(),
        "boost above the design point"
    );
}

/// Governor load steps at 1800 rpm on the torque dynamometer, 0 → 45 → 90 → 25 → 0 % of
/// the model's installed full-load torque, run with every invariant monitored; the
/// governor recovers the speed before each next step.
#[test]
fn load_steps_at_1800_rpm() {
    let m = model();
    let ctrl = Controller::new(controller_params(&m, 1e-3).unwrap(), 0.0);
    let w0 = rpm_to_omega(1800.0);
    let (mut bench, tq0) = bench_at(&m, w0, 0.15 * ctrl.full_load_fuel(w0), false, 20.0).unwrap();
    // 1701 N m is code 1164's published 1800 rpm torque; the reference rating's curve sits
    // lower there, and 90 % of 1500 N m stays inside it.
    let t_fl = 1500.0;
    let s = bench
        .run(
            &|t: f64| {
                let f = match t {
                    t if t < 2.0 => 0.0,
                    t if t < 6.0 => 0.45,
                    t if t < 11.0 => 0.9,
                    t if t < 16.0 => 0.25,
                    _ => 0.0,
                };
                Setpoints {
                    dyno: DynoMode::Torque(tq0 + f * (t_fl - tq0)),
                    demand: Demand::Speed(w0),
                }
            },
            20.0,
        )
        .unwrap();
    assert_clean("load steps", &s);
    let last = s.samples.last().unwrap();
    assert!(
        (last.omega - w0).abs() * 30.0 / PI < 5.0,
        "speed {} rpm at the end",
        last.omega * 30.0 / PI
    );
}

/// Full pedal with the speed dynamometer ramping 2100 → 1200 rpm: every invariant holds
/// and at the end the brake torque is near the reference rating's peak torque less the
/// fan.
#[test]
fn full_load_speed_ramp() {
    let m = model();
    let ctrl = Controller::new(controller_params(&m, 1e-3).unwrap(), 0.0);
    let w0 = rpm_to_omega(2100.0);
    let (mut bench, _) = bench_at(&m, w0, ctrl.full_load_fuel(w0), false, 20.0).unwrap();
    let s = bench
        .run(
            &|t: f64| Setpoints {
                dyno: DynoMode::Speed(rpm_to_omega(
                    (2100.0 - 60.0 * (t - 1.0).max(0.0)).max(1200.0),
                )),
                demand: Demand::Pedal(1.0),
            },
            20.0,
        )
        .unwrap();
    assert_clean("speed ramp", &s);
    let last = s.samples.last().unwrap();
    assert!(
        last.torque_brake > 0.9 * 1965.9 && last.torque_brake < 1965.9,
        "torque {} N m at {} rpm",
        last.torque_brake,
        last.omega * 30.0 / PI
    );
}

/// Scaling design air flow (`D9 x0.9`) must scale `rated.q_cac_w` proportionally so the
/// charge-air cooler derivation remains thermodynamically valid (does not violate the
/// second law).
#[test]
fn d9_airflow_sensitivity_scales_cac_heat_consistently() {
    use esim_bench::Overlay;
    use esim_bench::derive::static_leaves;
    use esim_bench::ratings::rating_variations;

    let mut base = EngineModel::load_base(&variant_dir(S60).unwrap(), S60).unwrap();
    let d9 = rating_variations()
        .into_iter()
        .find(|v| v.0 == "D9")
        .expect("D9 variation");
    (d9.2)(&mut base.params).unwrap();
    let mut ov = Overlay::default();
    static_leaves(&base, &mut ov).expect("D9 x0.9 derivation must satisfy CAC second law");
    let eps = ov.get("cac_hx", "eps").expect("cac_hx.eps");
    assert!(eps > 0.0 && eps < 1.0, "cac_hx.eps out of (0, 1): {eps}");
}
