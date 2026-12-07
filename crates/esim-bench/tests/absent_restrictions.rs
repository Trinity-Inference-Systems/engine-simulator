//! A zero test intake restriction and a zero test back pressure make those elements absent
//! (the Series 60 D2 lower end): the plant has neither the air filter with the compressor
//! inlet volume nor the exhaust restriction with the turbine outlet volume, and a rated
//! point solves with the compressor drawing from, and the turbine stage discharging to, the
//! ambient.

use esim_bench::calibrate::rated_guess;
use esim_bench::derive::{AbsentRestrictions, exhaust_area, rated, topology_without_absent};
use esim_bench::model::variant_dir;
use esim_bench::point::solve_continued_or_relaxed;
use esim_bench::{EngineModel, Overlay, PointSpec};
use esim_engine::CrankMode;

const S60: &str = "ddc-s60-12.7-ddec4";

/// The calibrated Series 60 with both test restrictions set to zero.
fn s60_without_test_restrictions() -> EngineModel {
    let mut m = EngineModel::load(&variant_dir(S60).unwrap(), S60).unwrap();
    m.params
        .set_scalar("conditions", "dp_intake_pa", 0.0)
        .unwrap();
    m.params
        .set_scalar("conditions", "dp_exhaust_pa", 0.0)
        .unwrap();
    m
}

/// Both elements and the volumes behind them leave the plant; the exhaust restriction has
/// no area to derive; a rated point converges with the compressor inlet and the turbine
/// stage outlet at the ambient pressure, the exhaust temperature between ambient and the
/// exhaust manifold, and the exhaust flow equal to air plus fuel.
#[test]
fn absent_test_restrictions_leave_the_plant_and_a_rated_point_solves() {
    let m = s60_without_test_restrictions();
    assert_eq!(
        AbsentRestrictions::of(&m).unwrap(),
        AbsentRestrictions {
            intake: true,
            exhaust: true
        }
    );
    let topology = topology_without_absent(&m).unwrap();
    for gone in ["\"air_filter\"", "\"ci\"", "\"exhaust\"", "\"to\""] {
        assert!(!topology.contains(gone), "{gone} still in the topology");
    }
    assert_eq!(exhaust_area(&m, 0.6, 700.0, 0.5).unwrap(), None);

    let cond = m.conditions().unwrap();
    let mut plant = m.plant(CrankMode::Speed, &cond).unwrap();
    for gone in [
        "ci.p_pa",
        "to.p_pa",
        "air_filter.mdot_kg_per_s",
        "exhaust.mdot_kg_per_s",
    ] {
        assert!(
            plant.air.signal_index(gone).is_none(),
            "{gone} still a signal"
        );
    }

    let r = rated(&m).unwrap();
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", m.s("comp", "s_n").unwrap(), "derived", "");
    let guess = rated_guess(&m, &ov).unwrap();
    let spec = PointSpec {
        omega_rad_per_s: r.omega,
        q_fuel_kg: r.q_fuel,
        fan_on_crank: false,
    };
    let (p, _) = solve_continued_or_relaxed(&mut plant, &spec, Some(&guess), None).unwrap();
    assert_eq!(p.p_ci_pa, cond.p_amb_pa);
    assert_eq!(p.t_ci_k, cond.t_amb_k);
    assert_eq!(p.p_to_pa, cond.p_amb_pa);
    assert!(
        p.t_to_k > cond.t_amb_k && p.t_to_k < p.t_em_k,
        "turbine stage outlet {} K, exhaust manifold {} K",
        p.t_to_k,
        p.t_em_k
    );
    let w_in = p.w_air_kg_per_s + p.mdot_fuel_kg_per_s;
    assert!(
        (p.w_exh_kg_per_s / w_in - 1.0).abs() < 1.0e-6,
        "exhaust {} kg/s, air and fuel {w_in} kg/s",
        p.w_exh_kg_per_s
    );
    assert!(p.torque_n_m > 0.0);
}
