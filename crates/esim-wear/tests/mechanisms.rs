//! Degradation mechanisms against the published numbers they come from, the slow clock on
//! stiff states, the optimiser against Rausand's criterion, and the determinism of fleet
//! runs.

use std::path::Path;

use esim_engine::ParameterSet;
use esim_wear::WearParams;
use esim_wear::fleet::{FleetDuty, Policy, simulate_fleet};
use esim_wear::model::{
    Environment, N_HOOKS, N_STRESS, Stress, UnitFactors, WearState, blowby_ratio, dust_wear_factor,
    filter_dp_ref_pa, hooks, oil_index, rates,
};
use esim_wear::optimise::{age_replacement_cost, age_replacement_optimum};
use esim_wear::sim::{LinearStress, integrate};

const HOUR: f64 = 3600.0;

fn params() -> WearParams {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/engines/deere-4045/model");
    let read = |f: &str| std::fs::read_to_string(dir.join(f)).unwrap();
    let mut p = ParameterSet::from_toml(&read("deere-4045-hf285-t3.wear.toml")).unwrap();
    p.merge_overlay(&read("deere-4045-hf285-t3.wear-calibration.toml"))
        .unwrap();
    WearParams::from_params(&p).unwrap()
}

/// The reference point as a stress.
fn rated(p: &WearParams) -> Stress {
    let r = &p.reference;
    Stress {
        omega_rad_per_s: r.omega_rad_per_s,
        mdot_fuel_kg_per_s: r.mdot_fuel_kg_per_s,
        mdot_air_kg_per_s: r.mdot_air_kg_per_s,
        phi: r.phi,
        p_max_pa: r.p_max_pa,
        t_oil_k: r.t_oil_k,
        t_coolant_k: r.t_coolant_k,
        power_w: r.power_w,
        p_im_pa: 2.0e5,
        t_im_k: 320.0,
        lost_power_w: 0.0,
    }
}

fn clean_env(p: &WearParams) -> Environment {
    Environment {
        rho_amb_kg_per_m3: 1.157,
        dust_kg_per_m3: 0.0,
        fuel_sulfur: 1.5e-5,
        cold_starts_per_s: 0.0,
        utilisation: p.duty("oem").unwrap().utilisation,
    }
}

/// A constant stress model.
fn constant(s: Stress) -> LinearStress {
    LinearStress {
        weights: vec![1.0],
        base: vec![s.to_array()],
        jacobian: vec![[[0.0; N_HOOKS]; N_STRESS]],
    }
}

/// Blow-by rises with post-run-in liner wear at the rate Koszałka's measurements give:
/// full-load blow-by 27.0343 + 9.6303e-5 x dm3/min with mileage x in km
/// [koszalka-2010 p.5], over the post-run-in wear intensity of 1.1 and 1.6 um per
/// 10,000 km [koszalka-2007 p.3], relative to the blow-by after the 50,000 km run-in.
#[test]
fn blowby_slope_matches_the_koszalka_regression() {
    let p = params();
    let runin = 27.0343 + 9.6303e-5 * 50_000.0;
    let per_um_measured = 9.6303e-5 / runin / (0.5 * (1.1 + 1.6) / 1.0e4);
    let mut x = WearState::new(&p);
    x.liner_m = p.liner.runin_wear_m + 10.0e-6;
    let per_um_model = (blowby_ratio(&x, &p) - 1.0) / 10.0;
    assert!(
        (per_um_model / per_um_measured - 1.0).abs() < 0.02,
        "model {per_um_model}, measured {per_um_measured} per um"
    );
    x.liner_m = p.liner.limit_m;
    assert!((blowby_ratio(&x, &p) - 2.5).abs() < 1e-12);
}

/// The liner of the reference truck duty reaches its wear limit (0.1 mm) between 500,000
/// and 800,000 km, the lives observed for engines of the Koszałka type
/// [koszalka-2011 p.5]: oil at the mean condition of a normal drain interval, no dust.
#[test]
fn reference_duty_liner_life_lies_in_the_observed_range() {
    let p = params();
    let env = clean_env(&p);
    let mut s = rated(&p);
    // Ring load of the truck duty (peak pressure times speed at `ref_load` of rated) on
    // the truck engine (piston speed ratio divided out).
    s.p_max_pa *= p.liner.ref_load / p.liner.piston_speed_ratio;
    let mut x = WearState::new(&p);
    // Oil held at index 1/2.
    x.tbn = p.oil.tbn_new - 0.5 * (p.oil.tbn_new - p.oil.limit_tbn);
    assert!((oil_index(&x, &p) - 0.5).abs() < 1e-12);
    let dt = 10.0 * HOUR;
    let mut t = 0.0;
    while x.liner_m < p.liner.limit_m {
        let r = rates(&x, &s, &env, &p, &UnitFactors::NOMINAL);
        x.liner_m += r.source.liner_m * dt;
        x.engine_s += dt;
        t += dt;
    }
    let km = t * 13.89 / 1000.0;
    assert!((500_000.0..800_000.0).contains(&km), "life {km:.0} km");
}

/// Abrasive wear from dust: at dust-dominated concentrations three times the dust gives
/// 7000 h / 2000 h = 3.5 times the wear [dziubak-2022 p.20].
#[test]
fn dust_wear_follows_the_dziubak_lives() {
    let p = params();
    let mut env = clean_env(&p);
    let c_cyl = 100.0 * p.liner.dust_ref_kg_per_m3;
    env.dust_kg_per_m3 = c_cyl / (1.0 - p.filter.efficiency);
    let a = dust_wear_factor(&env, &UnitFactors::NOMINAL, &p);
    env.dust_kg_per_m3 *= 3.0;
    let b = dust_wear_factor(&env, &UnitFactors::NOMINAL, &p);
    assert!(((b - 1.0) / (a - 1.0) / 3.5 - 1.0).abs() < 1e-9);
    env.dust_kg_per_m3 = 0.0;
    assert_eq!(dust_wear_factor(&env, &UnitFactors::NOMINAL, &p), 1.0);
}

/// Soot accumulates linearly at constant fuel flow without top-up, as on Agocs' engine
/// dynamometer [agocs-2024 p.10]: with oil consumption off, 100 h of rated duty give
/// twice the soot of 50 h; with it on, 500 h give the calibration target of 1 %.
#[test]
fn soot_accumulates_linearly_at_constant_duty() {
    let p = params();
    let env = clean_env(&p);
    let m = constant(rated(&p));
    let u = UnitFactors::NOMINAL;
    let mut q = p.clone();
    q.oil.consumption_per_fuel = 0.0;
    let x0 = WearState::new(&q);
    let a = integrate(&x0, 50.0 * HOUR, q.slow_step_s, &m, &env, &q, &u).unwrap();
    let b = integrate(&x0, 100.0 * HOUR, q.slow_step_s, &m, &env, &q, &u).unwrap();
    assert!((b.soot / a.soot / 2.0 - 1.0).abs() < 1e-9);
    let c = integrate(&x0, 500.0 * HOUR, p.slow_step_s, &m, &env, &p, &u).unwrap();
    assert!(
        (c.soot / p.oil.soot_at_500h_rated - 1.0).abs() < 1e-3,
        "{}",
        c.soot
    );
}

/// The restriction indicator trips at the dust capacity: 6.25 kPa, the dirty-cleaner
/// limit, from 3 kPa clean, which is the air cleaner area factor 0.69 of the fault
/// catalogue.
#[test]
fn restriction_reaches_the_limit_at_the_dust_capacity() {
    let p = params();
    let mut x = WearState::new(&p);
    assert!((filter_dp_ref_pa(&x, &p) - 3000.0).abs() < 1e-9);
    x.dust_kg = p.filter.dust_capacity_kg;
    assert!((filter_dp_ref_pa(&x, &p) - 6250.0).abs() < 1e-9);
    assert!((hooks(&x, &p).filter_area_factor() - 0.6928).abs() < 1e-4);
}

/// Fuel dilution relaxes in tens of hours; steps of 500 h must still give the
/// equilibrium of (G3), not an oscillation or a clamp at zero.
#[test]
fn long_slow_steps_keep_the_stiff_oil_states_at_equilibrium() {
    let p = params();
    let env = clean_env(&p);
    let s = rated(&p);
    let m = constant(s);
    let u = UnitFactors::NOMINAL;
    let x0 = WearState::new(&p);
    let fine = integrate(&x0, 1000.0 * HOUR, HOUR, &m, &env, &p, &u).unwrap();
    let coarse = integrate(&x0, 1000.0 * HOUR, 500.0 * HOUR, &m, &env, &p, &u).unwrap();
    assert!(
        (coarse.fuel / fine.fuel - 1.0).abs() < 0.02,
        "{} {}",
        coarse.fuel,
        fine.fuel
    );
    assert!((fine.fuel / p.oil.dilution_eq_rated - 1.0).abs() < 0.05);
    assert!((coarse.shear / fine.shear - 1.0).abs() < 0.02);
}

/// The age-replacement optimum on a Weibull life sample (shape 2, scale 1000 h, failure
/// 10 times the preventive cost) is where the derivative of
/// `C_A(t0) = (c + k F(t0)) / int_0^t0 (1 - F)` [rausand p.7] vanishes, solved here on the
/// analytic distribution.
#[test]
fn age_replacement_optimum_meets_the_rausand_criterion() {
    let (shape, scale, c, k) = (2.0_f64, 1000.0_f64, 1.0, 10.0);
    let n = 20_000;
    let lives: Vec<f64> = (0..n)
        .map(|i| {
            let q = (i as f64 + 0.5) / n as f64;
            scale * (-(1.0 - q).ln()).powf(1.0 / shape)
        })
        .collect();
    let t0s: Vec<f64> = (100..1500).map(|t| t as f64).collect();
    let (t_opt, _) = age_replacement_optimum(&lives, c, k, &t0s).unwrap();
    // Analytic stationarity: k f(t) int_0^t R - (c + k F(t)) R(t) = 0.
    let g = |t: f64| {
        let r = (-(t / scale).powf(shape)).exp();
        let f = shape / scale * (t / scale).powf(shape - 1.0) * r;
        let steps = 2000;
        let integral: f64 = (0..steps)
            .map(|i| {
                let u = (i as f64 + 0.5) * t / steps as f64;
                (-(u / scale).powf(shape)).exp() * t / steps as f64
            })
            .sum();
        k * f * integral - (c + k * (1.0 - r)) * r
    };
    let (mut lo, mut hi) = (100.0, 1500.0);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if g(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    assert!(
        (t_opt / lo - 1.0).abs() < 0.01,
        "sample {t_opt}, analytic {lo}"
    );
    // And the criterion falls toward the optimum from both sides.
    assert!(age_replacement_cost(&lives, c, k, 0.5 * lo) > age_replacement_cost(&lives, c, k, lo));
    assert!(age_replacement_cost(&lives, c, k, 2.0 * lo) > age_replacement_cost(&lives, c, k, lo));
}

/// A fleet run is bit-identical when repeated and on any number of threads: units draw
/// from a counter-based generator keyed by seed and index and are summed in index order.
#[test]
fn fleet_runs_are_deterministic_across_threads() {
    let p = params();
    let mut env = clean_env(&p);
    env.dust_kg_per_m3 = 5.0e-6;
    let m = constant(rated(&p));
    let duties = [FleetDuty {
        model: &m,
        env,
        fuel_new_kg_per_s: p.reference.mdot_fuel_kg_per_s,
        share: 1.0,
    }];
    let pol = Policy::oem(&p);
    let a = simulate_fleet(&p, &duties, &pol, 24, 7, 8000.0 * HOUR, 1).unwrap();
    let b = simulate_fleet(&p, &duties, &pol, 24, 7, 8000.0 * HOUR, 4).unwrap();
    let c = simulate_fleet(&p, &duties, &pol, 24, 7, 8000.0 * HOUR, 3).unwrap();
    assert_eq!(a, b);
    assert_eq!(a, c);
    let d = simulate_fleet(&p, &duties, &pol, 24, 8, 8000.0 * HOUR, 4).unwrap();
    assert_ne!(a, d, "another seed is another fleet");
}
