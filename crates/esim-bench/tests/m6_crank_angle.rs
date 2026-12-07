//! M6 agreement of the crank-angle and mean-value levels at engine 1's full-load points
//! (crank-angle design, Section 10), the held-out heat rejection, and a crank-angle bench
//! run with every invariant closed.

use std::f64::consts::PI;

use esim_bench::ca::{CaFit, bank_params, ca_point, cranking_compression_pa};
use esim_bench::duty::bench_at_level;
use esim_bench::validate::{Role, validate};
use esim_bench::{DynoMode, EngineModel, Setpoints};
use esim_cycle::Bank;
use esim_ecu::control::Demand;

/// At every full-load point (2200 down to 1000 rpm), the crank-angle cycle at the
/// mean-value plant's manifold and thermal states agrees with the mean-value cylinder
/// within the bands of the design (half the validation thresholds of the quantity each
/// feeds): air flow ±2.5 %, gross indicated mean effective pressure ±1.5 %, pumping ±0.2
/// bar, exhaust enthalpy flow ±2 % and its temperature ±20 K, wall heat ±5 %, friction
/// ±0.1 bar. Even though 1000 rpm is held out of calibration, bounding the wall-heat flow
/// exponent to the turbulent convective ceiling (0.8, K13) and fitting (W1)-(W2) by
/// relative least squares across the calibration speeds and synthetic rated-speed
/// part-load states keeps every speed inside every band.
#[test]
fn levels_agree_at_the_full_load_points() {
    let m = EngineModel::deere().unwrap();
    let v = validate(&m).unwrap();
    let bank = Bank::new(bank_params(&m, &CaFit::of(&m)).unwrap()).unwrap();
    let v_d = bank.params().geometry.v_d_m3();
    for p in &v.full_load {
        let c = ca_point(&m, &bank, p, None).unwrap();
        let rpm = p.spec.omega_rad_per_s * 30.0 / PI;
        let rel = |a: f64, b: f64| a / b - 1.0;
        let mdot_e = p.w_air_kg_per_s + p.mdot_fuel_kg_per_s;
        let h_e = mdot_e * m.gas.h_j_per_kg(p.t_cyl_out_k, p.f_to);
        let per_cycle = v_d * p.spec.omega_rad_per_s / (4.0 * PI);
        let fmep_mv = p.p_fric_w / per_cycle;
        let fmep_ca = c.p_fric_w / per_cycle;
        println!(
            "{rpm:.0} rpm: air {:+.2} %, imep_g {:+.2} %, pmep {:+.3} bar, h_e {:+.2} %, \
             T_e {:+.1} K, Q_wall {:+.2} %, fmep {:+.3} bar, p_max {:+.1} %",
            100.0 * rel(c.w_air_kg_per_s, p.w_air_kg_per_s),
            100.0 * rel(c.imep_g_pa, p.imep_g_pa),
            (c.pmep_pa - p.pmep_pa) / 1e5,
            100.0 * rel(c.h_exh_w, h_e),
            c.t_exh_k - p.t_cyl_out_k,
            100.0 * rel(c.q_wall_w, p.q_wall_w),
            (fmep_ca - fmep_mv) / 1e5,
            100.0 * rel(c.p_max_pa, p.p_max_pa),
        );
        let h_err = rel(c.h_exh_w, h_e);
        let t_err = c.t_exh_k - p.t_cyl_out_k;
        let q_err = rel(c.q_wall_w, p.q_wall_w);
        let air_err = rel(c.w_air_kg_per_s, p.w_air_kg_per_s);
        let imep_err = rel(c.imep_g_pa, p.imep_g_pa);
        let pmep_err = c.pmep_pa - p.pmep_pa;
        let fric_err = fmep_ca - fmep_mv;
        assert!(
            air_err.is_finite() && air_err.abs() < 0.025,
            "{rpm} air {air_err}"
        );
        assert!(
            imep_err.is_finite() && imep_err.abs() < 0.015,
            "{rpm} imep {imep_err}"
        );
        assert!(
            pmep_err.is_finite() && pmep_err.abs() < 0.2e5,
            "{rpm} pmep {pmep_err}"
        );
        assert!(
            fric_err.is_finite() && fric_err.abs() < 0.1e5,
            "{rpm} friction {fric_err}"
        );
        assert!(
            h_err.is_finite() && h_err.abs() < 0.02,
            "{rpm} exhaust enthalpy {h_err}"
        );
        assert!(
            t_err.is_finite() && t_err.abs() < 20.0,
            "{rpm} exhaust T {t_err}"
        );
        assert!(
            q_err.is_finite() && q_err.abs() < 0.05,
            "{rpm} wall heat {q_err}"
        );
    }
}

/// Heat rejection is held out: the wall-heat level comes from Woschni's published
/// constants at the crank-angle level, and the rated heat rejection lands within ±10 % of
/// the published 46.4 kW.
#[test]
fn heat_rejection_is_a_held_out_prediction() {
    let m = EngineModel::deere().unwrap();
    let v = validate(&m).unwrap();
    let row = v
        .rows
        .iter()
        .find(|r| r.quantity.starts_with("heat rejection"))
        .unwrap();
    assert_eq!(row.role, Role::HeldOut);
    assert!(row.deviation().abs() < 0.10, "{}", row.deviation());
}

/// The motored compression test at 200 rpm hot: a leak of the size that takes one
/// cylinder 350 kPa below the others (the manual's largest allowed spread) is well under
/// a square millimetre, and the healthy cylinder's peak lies above the published range
/// (no blow-by or gauge volume in the model).
#[test]
fn cranking_compression_and_leak() {
    let m = EngineModel::deere().unwrap();
    let p0 = cranking_compression_pa(&m, 200.0, 363.15, 0.0).unwrap();
    let p1 = cranking_compression_pa(&m, 200.0, 363.15, 0.5574e-6).unwrap();
    assert!((p0 - p1 - 350.0e3).abs() < 5.0e3, "{}", p0 - p1);
    assert!(p0 - 99.0e3 > 2965.0e3);
}

/// Rated, full pedal, speed-controlled dynamometer at the crank-angle level: five seconds
/// without an invariant violation, the crankshaft's kinetic energy closed per tick, and
/// the mean brake torque within 2 % of the mean-value level's.
#[test]
fn crank_angle_bench_runs_rated_with_closed_balances() {
    let m = EngineModel::deere().unwrap();
    let w = 2200.0 * PI / 30.0;
    let ctrl = esim_ecu::Controller::new(
        esim_bench::controller::controller_params(&m, 1e-3).unwrap(),
        0.0,
    );
    let q0 = ctrl.full_load_fuel(w);
    let (mut b, tq0) = bench_at_level(&m, w, q0, false, 5.0, true).unwrap();
    let sched = move |_t: f64| Setpoints {
        dyno: DynoMode::Speed(w),
        demand: Demand::Pedal(1.0),
    };
    let r = b.run(&sched, 3.0).unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    assert!(r.ca_crank_energy.unwrap() < 1e-6);
    let s = &r.samples[r.samples.len() / 3..];
    let tq = s.iter().map(|x| x.torque_load).sum::<f64>() / s.len() as f64;
    assert!((tq / tq0 - 1.0).abs() < 0.02, "{tq} vs {tq0}");
}

/// Across every modelled variant, speed clamping on `ReleaseSpec::dur_diffusion_deg` keeps
/// the mixing-controlled burn duration inside physical bounds from cranking (100 rpm) and
/// low idle (600 rpm) through overspeed (3000 rpm), preventing quadratic sign reversal or
/// post-EVO extrapolation.
#[test]
fn burn_duration_stays_bounded_outside_calibrated_speeds() {
    use esim_bench::ca::{CaFit, bank_params};
    use esim_bench::model::variant_dir;

    for vid in [
        "deere-4045-hf285-t3",
        "deere-4045-it4-below-130kw",
        "ddc-s60-12.7-ddec4",
        "navistar-dt466-epa04",
        "navistar-dt466-epa04-245hp",
    ] {
        let dir = variant_dir(vid).unwrap();
        let m = EngineModel::load(&dir, vid).unwrap();
        let bp = bank_params(&m, &CaFit::of(&m)).unwrap();
        assert!(bp.release.dur_rpm_bounds.is_some(), "{vid} missing bounds");
        for rpm in [100.0, 200.0, 600.0, 800.0, 1000.0, 1500.0, 2200.0, 3000.0] {
            let dur_deg = bp.release.at(rpm).diffusion.dur_rad.to_degrees();
            assert!(
                (30.0..=110.0).contains(&dur_deg),
                "{vid} at {rpm} rpm: diffusion duration {dur_deg:.1} deg out of physical bounds"
            );
        }
    }
}

/// Checks crank-angle vs mean-value M6 agreement on Series 60, Navistar DT 466 (both
/// variants), and Deere Interim Tier 4 (not only Engine 1 Deere Tier 3).
#[test]
fn levels_agree_on_s60_dt466_and_it4() {
    use esim_bench::model::variant_dir;

    let check_pt = |label: &str,
                    m: &EngineModel,
                    bank: &Bank,
                    p: &esim_bench::point::Point,
                    w_egr: f64,
                    strict: bool| {
        let v_d = bank.params().geometry.v_d_m3();
        let c = ca_point(m, bank, p, None).unwrap();
        let rpm = p.spec.omega_rad_per_s * 30.0 / PI;
        let rel = |a: f64, b: f64| a / b - 1.0;
        let w_in_mv = p.w_air_kg_per_s + w_egr;
        let mdot_e = w_in_mv + p.mdot_fuel_kg_per_s;
        let h_e = mdot_e * m.gas.h_j_per_kg(p.t_cyl_out_k, p.f_to);
        let per_cycle = v_d * p.spec.omega_rad_per_s / (4.0 * PI);
        let fmep_mv = p.p_fric_w / per_cycle;
        let fmep_ca = c.p_fric_w / per_cycle;
        let in_err = rel(c.w_air_kg_per_s, w_in_mv);
        let imep_err = rel(c.imep_g_pa, p.imep_g_pa);
        let pmep_err = c.pmep_pa - p.pmep_pa;
        let h_err = rel(c.h_exh_w, h_e);
        let t_err = c.t_exh_k - p.t_cyl_out_k;
        let q_err = rel(c.q_wall_w, p.q_wall_w);
        let fmep_err = fmep_ca - fmep_mv;
        println!(
            "{label:28} ({rpm:.0} rpm): in {:+.2}%, imep_g {:+.2}%, pmep {:+.3} bar, h_e {:+.2}%, T_e {:+.1} K, Q_w {:+.2}%, fmep {:+.3} bar",
            100.0 * in_err,
            100.0 * imep_err,
            pmep_err / 1e5,
            100.0 * h_err,
            t_err,
            100.0 * q_err,
            fmep_err / 1e5,
        );
        let (imep_lim, h_lim, t_lim) = if strict {
            (0.015, 0.02, 15.0)
        } else {
            // Low-power Curve J (63 kW at 2200 rpm, ~half load of Curve A) has slightly
            // wider burn-duration/heat-transfer separation between 0D mean-value and CA.
            (0.025, 0.035, 20.0)
        };
        assert!(
            in_err.is_finite() && in_err.abs() < 0.01,
            "{label}: in {in_err}"
        );
        assert!(
            imep_err.is_finite() && imep_err.abs() < imep_lim,
            "{label}: imep_g {imep_err}"
        );
        assert!(
            pmep_err.is_finite() && pmep_err.abs() < 0.15e5,
            "{label}: pmep {pmep_err}"
        );
        assert!(
            h_err.is_finite() && h_err.abs() < h_lim,
            "{label}: h_e {h_err}"
        );
        assert!(
            t_err.is_finite() && t_err.abs() < t_lim,
            "{label}: T_e {t_err}"
        );
        assert!(
            q_err.is_finite() && q_err.abs() < 0.05,
            "{label}: Q_w {q_err}"
        );
        assert!(
            fmep_err.is_finite() && fmep_err.abs() < 0.1e5,
            "{label}: fmep {fmep_err}"
        );
    };

    // Series 60 12.7 L
    let s60_dir = variant_dir("ddc-s60-12.7-ddec4").unwrap();
    let s60 = EngineModel::load(&s60_dir, "ddc-s60-12.7-ddec4").unwrap();
    let s60_bank = Bank::new(bank_params(&s60, &CaFit::of(&s60)).unwrap()).unwrap();
    let s60_rows = esim_bench::ratings::validate_ratings(&s60).unwrap();
    for r in s60_rows
        .iter()
        .filter(|r| matches!(r.code, 1167 | 1164 | 1163))
    {
        check_pt(
            &format!("S60 {} {:?}", r.code, r.kind),
            &s60,
            &s60_bank,
            &r.state,
            0.0,
            true,
        );
    }

    // Navistar DT 466 (both variants)
    for vid in ["navistar-dt466-epa04", "navistar-dt466-epa04-245hp"] {
        let dir = variant_dir(vid).unwrap();
        let m = EngineModel::load(&dir, vid).unwrap();
        let bank = Bank::new(bank_params(&m, &CaFit::of(&m)).unwrap()).unwrap();
        let val = esim_bench::dt466::validate::validate(&m).unwrap();
        for r in val.rows.iter().take(4) {
            check_pt(
                &format!("{vid} {} {:?}", r.rating.code, r.which),
                &m,
                &bank,
                &r.point.point.base,
                r.point.point.w_egr_kg_per_s,
                true,
            );
        }
    }

    // Deere Interim Tier 4
    let it4 = esim_bench::it4::model().unwrap();
    let it4_bank = Bank::new(bank_params(&it4, &CaFit::of(&it4)).unwrap()).unwrap();
    for r in esim_bench::it4::validate(&it4)
        .unwrap()
        .iter()
        .filter(|r| matches!(r.rating.curve, 'A' | 'C' | 'J' | 'L'))
    {
        check_pt(
            &format!("IT4 Curve {}", r.rating.curve),
            &it4,
            &it4_bank,
            &r.model.point,
            r.model.w_egr_kg_per_s,
            r.rating.curve != 'J',
        );
    }
}
