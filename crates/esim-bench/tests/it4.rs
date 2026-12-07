//! The Interim Tier 4 PWX variant on the bench: the calibrated plant at its calibration
//! curve, the held-out clean filter drops, and the direction of the EGR and exhaust
//! throttle effects the facts describe.

use esim_bench::it4::{self, Row};

fn rows(scale: f64) -> Vec<Row> {
    let m = it4::model().expect("IT4 model");
    it4::validate_with(&m, scale).expect("rated points")
}

/// The calibrated plant reproduces the calibration curve's rated boost, air flow, torque,
/// exhaust temperature and coolant heat rejection at the published fuel, with split-range
/// EGR valve and exhaust throttle (CTM114619 p.504) holding the rated EGR fraction of I6
/// (0.20), and all 11 held-out curves (55 of 55 checks) pass every threshold at the dyno
/// test-cell charge air cooler outlet temperature (`56 °C`, Curve C Sheet 3).
#[test]
fn calibration_curve_is_reproduced_with_rated_egr() {
    let rs = rows(1.0);
    let c = rs.iter().find(|r| r.rating.calibration).expect("curve C");
    assert!(c.boost_dev().abs() < 0.005, "boost {}", c.boost_dev());
    assert!(c.air_dev().abs() < 0.005, "air {}", c.air_dev());
    assert!(c.torque_dev().abs() < 0.01, "torque {}", c.torque_dev());
    assert!(
        c.passes(&it4::THRESHOLDS),
        "curve C failed held-out checks: T_exh {:+.1} K, Q_rej {:+.1} %",
        c.t_exh_dev_k(),
        100.0 * c.q_rej_dev(),
    );
    assert!(
        (c.model.egr_fraction - 0.20).abs() < 1e-4,
        "EGR {}",
        c.model.egr_fraction
    );
    assert!(
        (0.0..=1.0).contains(&c.model.commands[0]) && (0.0..=1.0).contains(&c.model.commands[1]),
        "commands {:?}",
        c.model.commands
    );
    let held: Vec<&Row> = rs.iter().filter(|r| !r.rating.calibration).collect();
    let passed_curves = held.iter().filter(|r| r.passes(&it4::THRESHOLDS)).count();
    assert_eq!(
        passed_curves, 11,
        "held-out curves passing all thresholds: {passed_curves}/11"
    );
    let mean_q = held.iter().map(|r| r.q_rej_dev()).sum::<f64>() / held.len() as f64;
    let max_boost = held.iter().map(|r| r.boost_dev().abs()).fold(0.0, f64::max);
    let max_air = held.iter().map(|r| r.air_dev().abs()).fold(0.0, f64::max);
    let max_torque = held
        .iter()
        .map(|r| r.torque_dev().abs())
        .fold(0.0, f64::max);
    assert!(
        mean_q.abs() < 0.02,
        "held-out mean Q_rej {:+.1} %",
        100.0 * mean_q
    );
    assert!(
        max_boost < 0.03,
        "held-out max boost {:.1} %",
        100.0 * max_boost
    );
    assert!(max_air < 0.035, "held-out max air {:.1} %", 100.0 * max_air);
    assert!(
        max_torque < 0.03,
        "held-out max torque {:.1} %",
        100.0 * max_torque
    );
}

/// The air-path plant's quadratic filter orifice (`dp ~ m_dot^2`), fitted on curve C,
/// stays within 16 % at the other size 2 curves. At Curve J's published airflow (394 kg/h,
/// reproduced to +0.1 % at the 56 °C test-cell CAC outlet), a quadratic orifice drops
/// ~15 % below a laminar wall-flow filter (`dp ~ mu * V_dot`); the laminar Darcy model in
/// `esim-wear::dpf` matches the same curves within 3 % (`crates/esim-maint/tests/dpf.rs`).
#[test]
fn clean_filter_drop_holds_at_held_out_size_2_curves() {
    for r in rows(1.0)
        .iter()
        .filter(|r| !r.rating.calibration && r.rating.filter_size < 2.5)
    {
        assert!(
            r.dp_filter_dev().abs() < 0.16,
            "curve {}: {:+.1} %",
            r.rating.curve,
            100.0 * r.dp_filter_dev()
        );
    }
}

/// Cooled EGR displaces fresh intake air and moves heat from the exhaust stream to the
/// coolant: at the held-out curves the nominal EGR rejects more heat to coolant, carries
/// less enthalpy out of the tailpipe, and draws less fresh air than none.
#[test]
fn egr_moves_heat_from_exhaust_to_coolant() {
    let m = it4::model().expect("IT4 model");
    let t_amb = m.conditions().expect("conditions").t_amb_k;
    let with = rows(1.0);
    let without = rows(0.0);
    let mean = |rs: &[Row], f: &dyn Fn(&Row) -> f64| {
        let held: Vec<&Row> = rs.iter().filter(|r| !r.rating.calibration).collect();
        held.iter().map(|r| f(r)).sum::<f64>() / held.len() as f64
    };
    let h_exh = |r: &Row| {
        let p = &r.model.point;
        p.w_exh_kg_per_s * (m.gas.h_j_per_kg(p.t_to_k, p.f_to) - m.gas.h_j_per_kg(t_amb, p.f_to))
    };
    assert!(
        mean(&with, &|r| r.model.point.q_rej_w)
            > mean(&without, &|r| r.model.point.q_rej_w) + 8.0e3
    );
    assert!(mean(&with, &h_exh) < mean(&without, &h_exh) - 8.0e3);
    assert!(
        mean(&with, &|r| r.model.point.w_air_kg_per_s)
            < 0.85 * mean(&without, &|r| r.model.point.w_air_kg_per_s)
    );
}

/// Closing the exhaust throttle raises the back pressure behind the turbine and the
/// exhaust temperature (regeneration heat management, CTM114619 p.504).
#[test]
fn closing_the_exhaust_throttle_raises_back_pressure_and_temperature() {
    let m = it4::model().expect("IT4 model");
    let r = it4::ratings(&m).expect("ratings");
    let c = r.iter().find(|r| r.calibration).expect("curve C");
    let q = 0.5 * esim_bench::derive::fuel_per_cycle_kg(c.bsfc_kg_per_j, c.torque_n_m, 4.0);
    let pts = it4::throttle_sweep(
        &m,
        1600.0 * std::f64::consts::PI / 30.0,
        q,
        0.0,
        &[0.0, 0.9, 1.0],
    )
    .expect("sweep");
    for w in pts.windows(2) {
        assert!(w[1].point.p_tt_pa < w[1].point.point.p_to_pa);
        assert!(w[1].point.point.p_to_pa > w[0].point.point.p_to_pa);
        assert!(w[1].point.point.t_to_k >= w[0].point.point.t_to_k - 0.5);
    }
}
