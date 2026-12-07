//! The runs and tables of the M8 report (`esim-maint` subcommands).

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, variant_dir};
use esim_wear::model::{N_STATES, WearState, hooks, observe};
use esim_wear::optimise::{age_replacement_optimum, oem_interval};
use esim_wear::sim::environment;
use esim_wear::{Environment, Hooks, LinearStress, Stress, StressModel, WearParams};

use crate::calibrate::{HOUR_S, oil_life_s};
use crate::error::MaintError;
use crate::plant::{ModeSolver, PlantStress};
use crate::transient::{
    CYCLE_S, CoupledRun, CycleModes, brute_force, multirate_modes, multirate_segments,
};
use crate::wear_params;

/// Ambient air density of the model's test conditions (kg/m^3).
///
/// # Errors
///
/// [`MaintError`] for missing conditions.
pub fn rho_amb(model: &EngineModel) -> Result<f64, MaintError> {
    let c = model.conditions()?;
    Ok(c.p_amb_pa / (287.05 * c.t_amb_k))
}

/// Names of the states, in [`WearState`] order.
pub const STATE_NAMES: [&str; N_STATES] = [
    "soot",
    "fuel",
    "tbn",
    "shear",
    "oil_age_s",
    "dust_kg",
    "cac",
    "comp",
    "turb",
    "inj",
    "liner_m",
    "engine_s",
    "bearing_m",
    "rec_in_m",
    "rec_ex_m",
    "lash_in_m",
    "lash_ex_m",
    "inhibitor",
];

/// Slow states of the multi-rate check: everything but the clocks and the two states that
/// relax within tens of hours (fuel dilution, shear), compared at the strong acceleration.
pub const SLOW: [usize; 14] = [0, 2, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15, 16, 17];

/// Fast states, compared at the mild acceleration where a cycle is short against their
/// time constants.
pub const FAST: [usize; 4] = [0, 1, 2, 3];

/// Relative error of each listed state's change: `|x - x_ref| / |x_ref - x_0|`.
#[must_use]
pub fn change_errors(
    x: &WearState,
    x_ref: &WearState,
    x0: &WearState,
    states: &[usize],
) -> Vec<(usize, f64)> {
    let (a, b, c) = (x.to_array(), x_ref.to_array(), x0.to_array());
    states
        .iter()
        .map(|&i| {
            let d = (b[i] - c[i]).abs();
            let e = (a[i] - b[i]).abs();
            (i, if d > 0.0 { e / d } else { e })
        })
        .collect()
}

/// The environment and acceleration of the multi-rate check: the generator-set duty's
/// environment, `horizon_h` hours of degradation in `n_cycles` cycles.
///
/// # Errors
///
/// [`MaintError`] for a missing duty.
pub fn check_setup(
    model: &EngineModel,
    p: &WearParams,
    horizon_h: f64,
    n_cycles: usize,
) -> Result<(Environment, f64), MaintError> {
    let env = environment(p.duty("d2")?, rho_amb(model)?);
    Ok((env, horizon_h * HOUR_S / (CYCLE_S * n_cycles as f64)))
}

/// One configuration of the multi-rate check: brute force and the multi-rate runs.
pub struct CheckRun {
    /// Hours of degradation over the horizon.
    pub horizon_h: f64,
    /// Acceleration.
    pub accel: f64,
    /// Brute force.
    pub brute: CoupledRun,
    /// Multi-rate runs: name, final state, the bench run when there is one.
    pub runs: Vec<(String, WearState, Option<CoupledRun>)>,
}

/// Runs one configuration of the check: `n` cycles carrying `horizon_h` hours, the
/// segment scheme at `ks` cycles per slow step and the mode abstraction at `mode_ks`.
///
/// # Errors
///
/// [`MaintError`] for a bench or solve failure.
pub fn multirate_check(
    model: &EngineModel,
    p: &WearParams,
    horizon_h: f64,
    n: usize,
    ks: &[usize],
    mode_ks: &[usize],
) -> Result<CheckRun, MaintError> {
    let (env, accel) = check_setup(model, p, horizon_h, n)?;
    let brute = brute_force(model, p, env, accel, n)?;
    let mut runs = Vec::new();
    for &k in ks {
        let r = multirate_segments(model, p, env, accel, n, k)?;
        runs.push((format!("segments k={k}"), r.x, Some(r)));
    }
    if !mode_ks.is_empty() {
        let modes = CycleModes::new(model, p, env, n)?;
        for &k in mode_ks {
            let x = multirate_modes(&modes, p, env, accel, n, k)?;
            runs.push((format!("modes k={k}"), x, None));
        }
    }
    Ok(CheckRun {
        horizon_h,
        accel,
        brute,
        runs,
    })
}

fn print_check(c: &CheckRun, p: &WearParams, states: &[usize]) {
    let n = c.brute.cycles_run;
    println!(
        "### {n} cycles of {CYCLE_S} s, {} h of degradation (acceleration {:.0})\n",
        c.horizon_h, c.accel
    );
    let x0 = WearState::new(p);
    print!("| state | brute force |");
    for (name, _, _) in &c.runs {
        print!(" {name} |");
    }
    println!();
    print!("|---|---|");
    for _ in &c.runs {
        print!("---|");
    }
    println!();
    let b = c.brute.x.to_array();
    for &i in states {
        print!("| {} | {:.4e} |", STATE_NAMES[i], b[i]);
        for (_, x, _) in &c.runs {
            let e = change_errors(x, &c.brute.x, &x0, &[i])[0].1;
            print!(" {:+.2} % |", 100.0 * e * (x.to_array()[i] - b[i]).signum());
        }
        println!();
    }
    println!("\nLargest relative error of a state change:");
    for (name, x, _) in &c.runs {
        let worst = change_errors(x, &c.brute.x, &x0, states)
            .into_iter()
            .fold(0.0, |a: f64, (_, e)| a.max(e));
        println!("- {name}: {:.2} %", 100.0 * worst);
    }
    println!("\nLast cycle, mean fuel flow per torque level (kg/h):");
    print!("- brute force:");
    for l in &c.brute.last_levels {
        print!(" {:.4}", l.mdot_fuel_kg_per_s * HOUR_S);
    }
    println!();
    for (name, _, r) in &c.runs {
        if let Some(r) = r {
            print!("- {name}:");
            for l in &r.last_levels {
                print!(" {:.4}", l.mdot_fuel_kg_per_s * HOUR_S);
            }
            println!();
        }
    }
    println!("\nFinal hooks (brute force): {:?}\n", hooks(&c.brute.x, p));
}

/// The bearing-wear diagnosis of the mode abstraction: the per-bin transient means taken
/// from the first cycle only against the means over all `n` cycles of the run, their oil
/// temperature and the mean bearing-wear rate of a new engine they give, and the final
/// bearing error of the first-cycle base against brute force.
fn mode_base_diagnosis(
    model: &EngineModel,
    p: &WearParams,
    c: &CheckRun,
    n: usize,
) -> Result<(), MaintError> {
    let (env, accel) = check_setup(model, p, c.horizon_h, n)?;
    let first = CycleModes::new(model, p, env, 1)?;
    let all = CycleModes::new(model, p, env, n)?;
    let x0 = WearState::new(p);
    let summary = |m: &CycleModes| {
        let (mut t, mut b) = (0.0, 0.0);
        for (s, w) in m.base().iter().zip(m.weights()) {
            t += w * s.t_oil_k;
            b += w * esim_wear::model::rates(&x0, s, &env, p, &esim_wear::UnitFactors::NOMINAL)
                .source
                .bearing_m;
        }
        (t - 273.15, b)
    };
    let (t1, b1) = summary(&first);
    let (tn, bn) = summary(&all);
    let x_first = multirate_modes(&first, p, env, accel, n, 1)?;
    let e = change_errors(&x_first, &c.brute.x, &x0, &[12])[0].1;
    println!(
        "Mode base diagnosis: mean oil temperature {t1:.2} degC (first cycle) against {tn:.2} degC (all {n} cycles); new-engine bearing rate {:+.2} %; bearing error with the first-cycle base {:.2} %\n",
        100.0 * (b1 / bn - 1.0),
        100.0 * e
    );
    // Soot driver: time-weighted mean of phi^3 against the mean of the bins' (mean phi)^3.
    let (mut num, mut den) = (0.0, 0.0);
    for ((s, w), r) in all.base().iter().zip(all.weights()).zip(all.phi3_ratio()) {
        let c = s.mdot_fuel_kg_per_s * s.phi * s.phi * s.phi;
        num += w * c * r;
        den += w * c;
    }
    println!(
        "Soot driver: fuel-weighted mean of phi^3 over the ticks is {:+.2} % above that of the bin means\n",
        100.0 * (num / den - 1.0)
    );
    Ok(())
}

/// `check`: brute force against the multi-rate scheme with segments and with the duty
/// abstraction, at two accelerations.
///
/// # Errors
///
/// [`MaintError`] for a bench or solve failure.
pub fn check(model: &EngineModel) -> Result<(), MaintError> {
    let p = wear_params(&variant_dir(&model.variant)?, &model.variant)?;
    println!("## Multi-rate check\n");
    let slow = multirate_check(model, &p, 1000.0, 6, &[1, 2, 3, 6], &[1, 6])?;
    print_check(&slow, &p, &SLOW);
    mode_base_diagnosis(model, &p, &slow, 6)?;
    let fast = multirate_check(model, &p, 40.0, 6, &[1, 2, 3, 6], &[1, 6])?;
    print_check(&fast, &p, &FAST);
    Ok(())
}

/// One row of the OEM recovery: a sulfur band and an oil fill.
#[derive(Clone, Debug, PartialEq)]
pub struct OemRow {
    /// Sulfur band index.
    pub band: usize,
    /// Upper bound of the band (mass fraction).
    pub sulfur: f64,
    /// Oil fill (m^3).
    pub v_pan_m3: f64,
    /// What the row is: a grid column (`"0.10"`, `"0.12"`, `"0.14"` L/kW) or engine 1's
    /// own pan.
    pub label: String,
    /// Used in the acid fit.
    pub fitted: bool,
    /// Simulated time to the first condemning limit (s).
    pub t_limit_s: f64,
    /// The interval the manufacturer's rule returns (s).
    pub recovered_s: f64,
    /// The age-replacement optimum on the same life sample (s).
    pub age_optimum_s: f64,
    /// The printed interval (s).
    pub printed_s: f64,
}

/// The OEM recovery (design: OEM recovery) for every sulfur band, on the three pan
/// columns of the grid and on engine 1's smallest pan.
///
/// # Errors
///
/// [`MaintError`] for a plant or limit failure.
pub fn oem_recovery(model: &EngineModel, p: &WearParams) -> Result<Vec<OemRow>, MaintError> {
    let duty = p.duty("oem")?.clone();
    let stress = ModeSolver::new(model, &duty)?.linearise()?;
    let rho = rho_amb(model)?;
    let cap = p
        .oem
        .grid_plus50_s
        .iter()
        .flatten()
        .copied()
        .fold(0.0, f64::max);
    let grid: Vec<f64> = p
        .oem
        .interval_grid_s
        .iter()
        .copied()
        .filter(|g| *g <= cap)
        .collect();
    let c = p.costs.action(p.costs.oil_change);
    let mut rows = Vec::new();
    for (band, &s) in p.oem.grid_sulfur.iter().enumerate() {
        let mut cases: Vec<(String, f64, f64, bool)> = ["0.10", "0.12", "0.14"]
            .iter()
            .enumerate()
            .map(|(col, l)| {
                let printed = p.oem.grid_plus50_s[band][col];
                (
                    format!("{l} L/kW"),
                    p.oem.grid_pan_m3[col],
                    printed,
                    col < 2 && printed < cap,
                )
            })
            .collect();
        let pan_label = if model.variant == DEERE {
            "engine 1, 13.0 L".into()
        } else {
            format!("{}, {:.1} L", model.variant, p.oil.v_pan_m3 * 1e3)
        };
        cases.push((pan_label, p.oil.v_pan_m3, p.oem.row86_plus50_s[band], false));
        for (label, v, printed, fitted) in cases {
            let t = oil_life_s(p, &duty, &stress, rho, s, v)?;
            let recovered = oem_interval(t, cap, &grid)?;
            // Every engine alike (no variation), passing the limit 10^6 times the cost
            // of a change: the age-replacement optimum over the printed values.
            let lives = vec![t; 8];
            let (age, _) = age_replacement_optimum(&lives, c, 1.0e6 * c, &grid)?;
            rows.push(OemRow {
                band,
                sulfur: s,
                v_pan_m3: v,
                label,
                fitted,
                t_limit_s: t,
                recovered_s: recovered,
                age_optimum_s: age,
                printed_s: printed,
            });
        }
    }
    Ok(rows)
}

/// `oem`: the recovery table.
///
/// # Errors
///
/// As [`oem_recovery`].
pub fn oem(model: &EngineModel) -> Result<(), MaintError> {
    let p = wear_params(&variant_dir(&model.variant)?, &model.variant)?;
    let rows = oem_recovery(model, &p)?;
    if model.variant == DEERE {
        println!(
            "## OEM oil interval recovery (rated continuous duty, Plus-50 II, nominal engine)\n"
        );
    } else {
        println!(
            "## OEM oil interval recovery ({}, rated continuous duty, nominal engine)\n",
            model.variant
        );
    }
    println!(
        "| fuel sulfur up to | oil fill | role | time to limit (h) | recovered (h) | age-replacement optimum (h) | printed (h) |"
    );
    println!("|---|---|---|---|---|---|---|");
    for r in &rows {
        println!(
            "| {:.0} mg/kg | {} | {} | {:.0} | {:.0} | {:.0} | {:.0} |",
            r.sulfur * 1e6,
            r.label,
            if r.fitted { "fit" } else { "held out" },
            r.t_limit_s / HOUR_S,
            r.recovered_s / HOUR_S,
            r.age_optimum_s / HOUR_S,
            r.printed_s / HOUR_S
        );
    }
    Ok(())
}

/// `coupling`: the linear stress model against plant re-solves at an end-of-life hook
/// state, and the plant's response to each hook at rated full load.
///
/// # Errors
///
/// [`MaintError`] for a plant failure.
pub fn coupling(model: &EngineModel) -> Result<(), MaintError> {
    let p = wear_params(&variant_dir(&model.variant)?, &model.variant)?;
    // Hooks at the end of an OEM-schedule life: filter at its limit, cooler, turbocharger
    // and injectors at their asymptotes, oil at its limits, liner at its limit.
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
    println!("## Coupling\n\nEnd-of-life hooks: {h:?}\n");
    for name in ["oem", "c1", "d2"] {
        let duty = p.duty(name)?.clone();
        let mut solver = ModeSolver::new(model, &duty)?;
        let lin: LinearStress = solver.linearise()?;
        let full = PlantStress::new(solver);
        let n = duty.weight.len();
        let mut a = vec![Stress::default(); n];
        let mut b = vec![Stress::default(); n];
        lin.stress(&h, &mut a)?;
        full.stress(&h, &mut b)?;
        let mut new = vec![Stress::default(); n];
        full.stress(&Hooks::NEW, &mut new)?;
        println!(
            "Duty {name}: mode, fuel new / plant / linear (kg/h), p_max plant / linear (bar), lost power plant / linear (kW)"
        );
        for m in 0..n {
            println!(
                "- {m}: {:.3} / {:.3} / {:.3}; {:.1} / {:.1}; {:.2} / {:.2}",
                new[m].mdot_fuel_kg_per_s * HOUR_S,
                b[m].mdot_fuel_kg_per_s * HOUR_S,
                a[m].mdot_fuel_kg_per_s * HOUR_S,
                b[m].p_max_pa / 1e5,
                a[m].p_max_pa / 1e5,
                b[m].lost_power_w / 1e3,
                a[m].lost_power_w / 1e3
            );
        }
        println!();
    }
    // Plant response to the air cleaner restriction at full load, three speeds: the fuel is
    // the controller's full-load fuel limited by its smoke fuel (lambda 1.3 from speed
    // density); where the smoke limit acts, restriction cuts fuel as well as air.
    println!("Air cleaner restriction at full load (fuel at the controller's limit):");
    let rated_rpm = model.s("rated", "omega_rad_per_s")? * 30.0 / std::f64::consts::PI;
    for rpm in [rated_rpm, 1500.0, 1000.0] {
        let w = rpm * std::f64::consts::PI / 30.0;
        let probe = esim_wear::Duty {
            name: "probe".into(),
            speed_rad_per_s: vec![w],
            torque_fraction: vec![1.0],
            weight: vec![1.0],
            utilisation: 1.0,
            dust_kg_per_m3: 0.0,
            cold_starts_per_s: 0.0,
            fuel_sulfur: 0.0,
        };
        let mut solver = ModeSolver::new(model, &probe)?;
        let base = solver.mode(0, &Hooks::NEW)?;
        for dp_kpa in [3.0, 6.25, 12.0] {
            let h = Hooks {
                filter_dp_ratio: dp_kpa * 1e3 / p.filter.dp_new_pa,
                ..Hooks::NEW
            };
            let s = solver.mode(0, &h)?;
            println!(
                "- {rpm} rpm, {dp_kpa} kPa: power {:.2} kW ({:+.2} %, {:+.3} %/kPa from 3 kPa), fuel {:.3} kg/h ({:+.2} %), boost {:.1} kPa, lambda {:.2}",
                s.power_w / 1e3,
                100.0 * (s.power_w / base.power_w - 1.0),
                if dp_kpa > 3.0 {
                    100.0 * (s.power_w / base.power_w - 1.0) / (dp_kpa - 3.0)
                } else {
                    0.0
                },
                s.mdot_fuel_kg_per_s * HOUR_S,
                100.0 * (s.mdot_fuel_kg_per_s / base.mdot_fuel_kg_per_s - 1.0),
                s.p_im_pa / 1e3,
                1.0 / s.phi
            );
        }
    }
    let obs = observe(&x, &p);
    println!("\nEnd-of-life observation: {obs:?}");
    Ok(())
}

/// `optimise`.
///
/// # Errors
///
/// [`MaintError`] for a plant failure.
pub fn optimise(model: &EngineModel) -> Result<(), MaintError> {
    crate::optimise::run(model)
}

/// `sensitivity`.
///
/// # Errors
///
/// [`MaintError`] for a plant failure.
pub fn sensitivity(model: &EngineModel) -> Result<(), MaintError> {
    crate::optimise::sensitivity(model)
}
