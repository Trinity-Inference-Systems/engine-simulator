//! The DOC/DPF model of the IT4 variant: regeneration and passive oxidation against the
//! manufacturer's temperatures, the NO2 supply limit, ash raising the drop, and the
//! cleaning policies' bookkeeping.

use esim_engine::ParameterSet;
use esim_wear::dpf::{
    AftertreatmentParams, CleanPolicy, ExhaustMode, Flow, simulate_fleet, simulate_unit,
};

fn params() -> AftertreatmentParams {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../data/engines/deere-4045/model/deere-4045-it4-below-130kw.aftertreatment.toml"
    );
    let set = ParameterSet::from_toml(&std::fs::read_to_string(path).expect("set")).expect("parse");
    let mut p = AftertreatmentParams::from_set(&set, 1.8).expect("params");
    // Curve C's rated point (fact values): 466 kg/h air, 19.5 kg/h fuel, 427 degC, 5.8 kPa.
    p.fit_wall(&rated_flow(700.15), 5800.0).expect("wall");
    p
}

fn rated_flow(t_k: f64) -> Flow {
    Flow {
        mdot_kg_per_s: (466.0 + 19.5) / 3600.0,
        t_k,
        p_pa: 106_500.0,
        r_j_per_kg_k: 287.0,
    }
}

fn mode(t_k: f64, w_fuel: f64) -> ExhaustMode {
    let w_air = 0.1294 * w_fuel / 0.005_42;
    ExhaustMode {
        share: 1.0,
        w_fuel_kg_per_s: w_fuel,
        w_air_kg_per_s: w_air,
        flow: Flow {
            mdot_kg_per_s: w_air + w_fuel,
            t_k,
            p_pa: 106_500.0,
            r_j_per_kg_k: 287.0,
        },
        cp_j_per_kg_k: 1150.0,
        lhv_j_per_kg: 42.64e6,
        fuel_per_pa: 1.0e-8,
    }
}

/// At the regeneration temperature the manufacturer states (500-650 degC), the thermal
/// oxidation clears a trigger load within the 30 min cap; at 350 degC it is negligible.
#[test]
fn thermal_oxidation_regenerates_only_at_regeneration_temperatures() {
    let p = params();
    let f = rated_flow(873.15);
    let (k600, _) = p.rate_constants(873.15, f.rho_kg_per_m3(), 0.1, 0.0);
    let (k350, _) = p.rate_constants(623.15, rated_flow(623.15).rho_kg_per_m3(), 0.1, 0.0);
    // 4 g/L to 0.5 g/L is ln 8 time constants.
    assert!(8.0_f64.ln() / k600 < p.regen.duration_max_s, "k600 {k600}");
    assert!(1.0 / k350 > 100.0 * 3600.0, "k350 {k350}");
}

/// Without dosing the filter regenerates passively at moderate exhaust temperature (NO2
/// from the DOC), and a cold duty loads it until active regenerations run.
#[test]
fn warm_duties_regenerate_passively_and_cold_duties_need_active_regeneration() {
    let p = params();
    let warm = simulate_unit(
        &p,
        &[mode(673.15, 0.0054)],
        1.0,
        CleanPolicy::Never,
        500.0 * 3600.0,
    );
    let cold = simulate_unit(
        &p,
        &[mode(523.15, 0.0025)],
        1.0,
        CleanPolicy::Never,
        500.0 * 3600.0,
    );
    assert!(
        warm.regens < cold.regens,
        "warm {} cold {}",
        warm.regens,
        cold.regens
    );
    assert!(cold.regens > 0 && cold.dosing_fuel_kg > 0.0);
}

/// Ash raises the drop at every soot load; a deep-cleaned filter with enough ash is
/// found full, and a unit consuming twice the oil fills it in about half the time.
#[test]
fn ash_raises_the_drop_and_oil_consumption_sets_the_ash_life() {
    let p = params();
    let f = rated_flow(700.15);
    let v = p.filter.volume_m3();
    assert!(p.pressure_drop_pa(0.0, 20.0 * v, &f) > p.pressure_drop_pa(0.0, 0.0, &f));
    let modes = [mode(653.15, 0.0045)];
    let one = simulate_unit(&p, &modes, 1.0, CleanPolicy::Never, 40_000.0 * 3600.0);
    let two = simulate_unit(&p, &modes, 2.0, CleanPolicy::Never, 40_000.0 * 3600.0);
    assert!(one.forced > 0 && two.forced > 0);
    let ratio = one.first_clean_s / two.first_clean_s;
    assert!((1.6..2.4).contains(&ratio), "ratio {ratio}");
}

/// An age policy cleans as often as its interval says, and the fleet is deterministic.
#[test]
fn age_policy_cleans_at_its_interval_and_fleets_repeat() {
    let p = params();
    let modes = [mode(653.15, 0.0045)];
    let pol = CleanPolicy::Age {
        interval_s: 2000.0 * 3600.0,
    };
    let l = simulate_unit(&p, &modes, 1.0, pol, 10_000.0 * 3600.0);
    assert_eq!(l.cleanings + l.forced, 4);
    let a = simulate_fleet(&p, &modes, pol, 8, 4000.0 * 3600.0, 7);
    let b = simulate_fleet(&p, &modes, pol, 8, 4000.0 * 3600.0, 7);
    assert_eq!(a, b);
}

/// Invalid backstop intervals (`<= 0`) are rejected, and a hot passively-regenerating
/// duty whose soot stays below the regeneration end threshold does not count phantom
/// zero-second backstop regenerations.
#[test]
fn backstop_validates_interval_and_skips_phantom_zero_second_regens() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../data/engines/deere-4045/model/deere-4045-it4-below-130kw.aftertreatment.toml"
    );
    let mut set =
        ParameterSet::from_toml(&std::fs::read_to_string(path).expect("set")).expect("parse");
    set.set_scalar("regen", "interval_max_s", 0.0).expect("set");
    assert!(AftertreatmentParams::from_set(&set, 1.8).is_err());

    let p = params();
    // High-temperature exhaust (873 K) keeps equilibrium soot well below `end_kg_per_m3`,
    // so the 103 h backstop must not log phantom zero-second regenerations.
    let hot = simulate_unit(
        &p,
        &[mode(873.15, 0.0054)],
        1.0,
        CleanPolicy::Never,
        500.0 * 3600.0,
    );
    assert_eq!(hot.regens, 0, "phantom backstop regens: {}", hot.regens);
    assert_eq!(hot.dosing_fuel_kg, 0.0);
}
