//! Fleet optimisation runs of engine 1 (design: Fleet Monte Carlo, Policies, Optimiser):
//! per duty, each item's interval or threshold swept with the others at the
//! manufacturer's schedule, and the condition-based policies against the best fixed ones.

use esim_bench::EngineModel;
use esim_bench::model::variant_dir;
use esim_wear::fleet::{
    CoolantPolicy, FilterPolicy, FleetDuty, OilPolicy, OverhaulPolicy, Policy, simulate_fleet,
};
use esim_wear::optimise::{Sweep, sweep};
use esim_wear::sim::environment;
use esim_wear::{FleetResult, LinearStress, WearParams};

use crate::calibrate::HOUR_S;
use crate::error::MaintError;
use crate::plant::ModeSolver;
use crate::report::rho_amb;
use crate::wear_params;

/// Units per fleet run.
pub const UNITS: usize = 200;
/// Operating hours simulated per unit.
pub const HORIZON_H: f64 = 30_000.0;
/// Fleet seed.
pub const SEED: u64 = 2026;

/// A duty's linear stress model and its fleet entry data.
pub struct DutyModel {
    /// Duty name.
    pub name: String,
    /// Linear stress model.
    pub stress: LinearStress,
    /// Environment.
    pub env: esim_wear::Environment,
    /// New-engine mean fuel flow (kg/s).
    pub fuel_new_kg_per_s: f64,
}

impl DutyModel {
    /// Builds the model of duty `name` from steady solves.
    ///
    /// # Errors
    ///
    /// [`MaintError`] for a plant failure.
    pub fn new(model: &EngineModel, p: &WearParams, name: &str) -> Result<Self, MaintError> {
        let duty = p.duty(name)?.clone();
        let stress = ModeSolver::new(model, &duty)?.linearise()?;
        let fuel_new_kg_per_s = stress
            .base
            .iter()
            .zip(&stress.weights)
            .map(|(s, w)| w * s[1])
            .sum();
        Ok(Self {
            name: name.to_string(),
            stress,
            env: environment(&duty, rho_amb(model)?),
            fuel_new_kg_per_s,
        })
    }

    /// The fleet entry of this duty, the whole fleet.
    #[must_use]
    pub fn fleet(&self) -> FleetDuty<'_> {
        FleetDuty {
            model: &self.stress,
            env: self.env,
            fuel_new_kg_per_s: self.fuel_new_kg_per_s,
            share: 1.0,
        }
    }
}

fn threads() -> usize {
    std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)
}

/// One item's sweep: what is swept, the candidates, how each becomes a policy.
pub struct ItemSweep {
    /// Item and policy kind.
    pub label: &'static str,
    /// The manufacturer's value in the same unit as the candidates, if it has one.
    pub oem: Option<f64>,
    /// Unit of the candidates as printed.
    pub unit: &'static str,
    /// Candidates.
    pub values: Vec<f64>,
    /// Candidate to policy.
    pub make: Box<dyn Fn(f64) -> Policy>,
    /// Candidate as printed (hours from seconds, kPa from Pa, ...).
    pub show: fn(f64) -> f64,
}

fn hours(v: f64) -> f64 {
    v / HOUR_S
}
fn kpa(v: f64) -> f64 {
    v / 1e3
}
fn same(v: f64) -> f64 {
    v
}

/// The sweeps of every item (design: Policies).
#[must_use]
pub fn item_sweeps(p: &WearParams) -> Vec<ItemSweep> {
    let oem = Policy::oem(p);
    let h = |x: f64| x * HOUR_S;
    let oil_cal = p.oem.oil_calendar_s;
    // The coolant's calendar limit scales with its hour interval as the manufacturer's
    // does (6 years with 6000 h).
    let cool_cal = p.oem.coolant_calendar_s;
    let cool_h = p.oem.coolant_interval_s;
    vec![
        ItemSweep {
            label: "oil and filter, age",
            oem: Some(p.oem.oil_interval_s),
            unit: "h",
            values: [
                125.0, 187.0, 250.0, 300.0, 375.0, 500.0, 625.0, 750.0, 1000.0, 1500.0,
            ]
            .map(h)
            .to_vec(),
            make: Box::new(move |v| Policy {
                oil: OilPolicy::Hours {
                    interval_s: v,
                    calendar_s: oil_cal,
                },
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "oil, analysis every 50 h, index threshold",
            oem: None,
            unit: "1",
            values: vec![0.6, 0.7, 0.8, 0.9, 1.0, 1.2],
            make: Box::new(move |v| Policy {
                oil: OilPolicy::Analysis {
                    every_s: 50.0 * HOUR_S,
                    threshold: v,
                },
                ..oem
            }),
            show: same,
        },
        ItemSweep {
            label: "oil, analysis every 100 h, index threshold",
            oem: None,
            unit: "1",
            values: vec![0.6, 0.7, 0.8, 0.9, 1.0, 1.2],
            make: Box::new(move |v| Policy {
                oil: OilPolicy::Analysis {
                    every_s: 100.0 * HOUR_S,
                    threshold: v,
                },
                ..oem
            }),
            show: same,
        },
        ItemSweep {
            label: "air cleaner, age",
            oem: None,
            unit: "h",
            values: [
                250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 16000.0, 32000.0,
            ]
            .map(h)
            .to_vec(),
            make: Box::new(move |v| Policy {
                filter: FilterPolicy::Hours(v),
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "air cleaner, restriction indicator",
            oem: Some(p.filter.dp_limit_pa),
            unit: "kPa",
            values: {
                let mut v: Vec<f64> = vec![
                    3500.0, 4000.0, 4500.0, 5000.0, 5500.0, 6250.0, 7000.0, 8000.0, 10000.0,
                    12000.0, 16000.0,
                ]
                .into_iter()
                .filter(|&dp| dp > p.filter.dp_new_pa + 100.0)
                .collect();
                if v.is_empty() {
                    v.push(p.filter.dp_limit_pa);
                }
                v
            },
            make: Box::new(move |v| Policy {
                filter: FilterPolicy::Restriction(v),
                ..oem
            }),
            show: kpa,
        },
        ItemSweep {
            label: "charge air cooler cleaning, age",
            oem: None,
            unit: "h",
            values: vec![500.0, 1000.0, 2000.0, 4000.0, 8000.0, 1.0e9]
                .into_iter()
                .map(h)
                .collect(),
            make: Box::new(move |v| Policy {
                cac_clean_s: (v < 1.0e8 * HOUR_S).then_some(v),
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "coolant, age",
            oem: Some(p.oem.coolant_interval_s),
            unit: "h",
            values: [
                2000.0, 3000.0, 4000.0, 6000.0, 8000.0, 10000.0, 15000.0, 20000.0, 30000.0,
            ]
            .map(h)
            .to_vec(),
            make: Box::new(move |v| Policy {
                coolant: CoolantPolicy::Hours {
                    interval_s: v,
                    calendar_s: cool_cal * v / cool_h,
                },
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "coolant, test every 500 h, inhibitor threshold",
            oem: None,
            unit: "1",
            values: vec![0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8],
            make: Box::new(move |v| Policy {
                coolant: CoolantPolicy::Test {
                    every_s: 500.0 * HOUR_S,
                    threshold: v,
                },
                ..oem
            }),
            show: same,
        },
        ItemSweep {
            label: "valve clearance, age",
            oem: Some(p.oem.valve_interval_s),
            unit: "h",
            values: [
                1000.0, 2000.0, 3000.0, 4000.0, 6000.0, 8000.0, 12000.0, 16000.0, 24000.0, 1.0e9,
            ]
            .map(h)
            .to_vec(),
            make: Box::new(move |v| Policy {
                valve_s: Some(v),
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "overhaul, age",
            oem: None,
            unit: "h",
            values: [
                3000.0, 4000.0, 5000.0, 6000.0, 8000.0, 10000.0, 12000.0, 15000.0, 20000.0,
            ]
            .map(h)
            .to_vec(),
            make: Box::new(move |v| Policy {
                overhaul: OverhaulPolicy::Hours(v),
                ..oem
            }),
            show: hours,
        },
        ItemSweep {
            label: "overhaul, blow-by threshold (x run-in)",
            oem: None,
            unit: "1",
            values: vec![1.6, 1.8, 2.0, 2.2, 2.3, 2.4, 2.45],
            make: Box::new(move |v| Policy {
                overhaul: OverhaulPolicy::BlowBy(v),
                ..oem
            }),
            show: same,
        },
    ]
}

/// Runs every item sweep on `duty`.
///
/// # Errors
///
/// [`MaintError`] for a fleet failure.
pub fn optimise_duty(
    p: &WearParams,
    duty: &DutyModel,
    n_units: usize,
    horizon_h: f64,
) -> Result<(FleetResult, Vec<(ItemSweep, Sweep)>), MaintError> {
    let fd = [duty.fleet()];
    let base = simulate_fleet(
        p,
        &fd,
        &Policy::oem(p),
        n_units,
        SEED,
        horizon_h * HOUR_S,
        threads(),
    )?;
    let mut out = Vec::new();
    for s in item_sweeps(p) {
        let r = sweep(
            p,
            &fd,
            &s.values,
            &*s.make,
            n_units,
            SEED,
            horizon_h * HOUR_S,
            threads(),
        )?;
        out.push((s, r));
    }
    Ok((base, out))
}

fn print_duty(name: &str, base: &FleetResult, items: &[(ItemSweep, Sweep)]) {
    println!(
        "### Duty {name}: OEM schedule {:.3} ± {:.3} CU/h ({} units, {:.0} h each)\n",
        base.mean.per_hour(),
        base.se_per_hour,
        base.units,
        base.mean.operating_s / HOUR_S
    );
    println!(
        "| item, policy | OEM | optimum | plateau | cost at optimum (CU/h) | change against OEM schedule |"
    );
    println!("|---|---|---|---|---|---|");
    for (s, r) in items {
        let best = &r.results[r.best];
        let (lo, hi) = r.plateau();
        let oem = s.oem.map_or_else(
            || "—".to_string(),
            |v| format!("{:.4} {}", (s.show)(v), s.unit),
        );
        let v = (s.show)(r.values[r.best]);
        let show_v = if s.unit == "h" && v > 1.0e7 {
            "never".to_string()
        } else {
            format!("{v:.4} {}", s.unit)
        };
        println!(
            "| {} | {} | {} | {:.4}–{:.4} | {:.3} ± {:.3} | {:+.2} % |",
            s.label,
            oem,
            show_v,
            (s.show)(lo),
            (s.show)(hi),
            best.mean.per_hour(),
            best.se_per_hour,
            100.0 * (best.mean.per_hour() / base.mean.per_hour() - 1.0)
        );
    }
    println!();
    let m = &base.mean;
    let per = |x: f64| x / m.operating_s * HOUR_S;
    println!(
        "OEM schedule cost breakdown (CU/h): oil {:.3}, oil samples {:.3}, filter {:.3}, coolant {:.3}, cac {:.3}, valves {:.3}, overhaul {:.3}, forced overhaul {:.3}, valve failures {:.3}, cavitation {:.3}, fuel penalty {:.3}, lost output {:.3}; oil changes per 1000 h {:.2}, failures per 10,000 h {:.2}, overhauls per 10,000 h {:.2}\n",
        per(m.oil),
        per(m.oil_samples),
        per(m.filter),
        per(m.coolant),
        per(m.cac),
        per(m.valve),
        per(m.overhaul),
        per(m.forced_overhaul),
        per(m.valve_failure),
        per(m.cavitation),
        per(m.fuel_penalty),
        per(m.lost_output),
        m.n_oil / m.operating_s * 1000.0 * HOUR_S,
        m.n_failures / m.operating_s * 1.0e4 * HOUR_S,
        m.n_overhauls / m.operating_s * 1.0e4 * HOUR_S,
    );
}

/// Runs the optimisation tables for the C1 and D2 duties.
///
/// # Errors
///
/// [`MaintError`] for a plant or fleet failure.
pub fn run(model: &EngineModel) -> Result<(), MaintError> {
    let p = wear_params(&variant_dir(&model.variant)?, &model.variant)?;
    println!("## Fleet optimisation\n");
    for name in ["c1", "d2"] {
        let duty = DutyModel::new(model, &p, name)?;
        let (base, items) = optimise_duty(&p, &duty, UNITS, HORIZON_H)?;
        print_duty(name, &base, &items);
    }
    Ok(())
}

/// One assumption varied for the sensitivity table.
struct Variant {
    label: &'static str,
    apply: fn(&mut WearParams),
}

/// The optimum oil interval (age) and the best oil-analysis policy's gain against it,
/// for `p` on `duty`.
fn oil_summary(p: &WearParams, duty: &DutyModel) -> Result<(f64, f64, f64, f64), MaintError> {
    let fd = [duty.fleet()];
    let sweeps = item_sweeps(p);
    let age = &sweeps[0];
    let r = sweep(
        p,
        &fd,
        &age.values,
        &*age.make,
        UNITS,
        SEED,
        HORIZON_H * HOUR_S,
        threads(),
    )?;
    let cbm = &sweeps[2];
    let c = sweep(
        p,
        &fd,
        &cbm.values,
        &*cbm.make,
        UNITS,
        SEED,
        HORIZON_H * HOUR_S,
        threads(),
    )?;
    let best_age = r.results[r.best].mean.per_hour();
    let best_cbm = c.results[c.best].mean.per_hour();
    Ok((
        r.values[r.best] / HOUR_S,
        best_age,
        c.values[c.best],
        100.0 * (best_cbm / best_age - 1.0),
    ))
}

/// Runs the sensitivity table: the optimum oil interval and the oil-analysis gain on the
/// C1 duty, one assumption at a time at the ends of its range.
///
/// # Errors
///
/// [`MaintError`] for a plant or fleet failure.
pub fn sensitivity(model: &EngineModel) -> Result<(), MaintError> {
    let p = wear_params(&variant_dir(&model.variant)?, &model.variant)?;
    let variants = [
        Variant {
            label: "nominal",
            apply: |_| {},
        },
        Variant {
            label: "oil wear factor 0.3 (DG30)",
            apply: |p| p.liner.oil_factor = 0.3,
        },
        Variant {
            label: "oil wear factor 4.2 (DG30)",
            apply: |p| p.liner.oil_factor = 4.2,
        },
        Variant {
            label: "TBN limit 50 % of fresh (DG14)",
            apply: |p| p.oil.limit_tbn = 0.5 * p.oil.tbn_new,
        },
        Variant {
            label: "oil change parts 200 CU (MC3)",
            apply: |p| p.costs.oil_change.0 = 200.0,
        },
        Variant {
            label: "overhaul 20,000 CU (MC10)",
            apply: |p| p.costs.overhaul.0 = 20_000.0,
        },
        Variant {
            label: "downtime 500 CU/h (MC2)",
            apply: |p| p.costs.downtime_per_s = 500.0 / HOUR_S,
        },
        Variant {
            label: "no unit-to-unit variation (DG46)",
            apply: |p| p.cv = [0.0; esim_wear::params::N_FACTORS],
        },
        Variant {
            label: "oil rate CV 0.3 (DG46)",
            apply: |p| p.cv[0] = 0.3,
        },
    ];
    println!("## Sensitivity, duty c1\n");
    println!(
        "| assumption | optimal oil interval (h) | its cost (CU/h) | best analysis threshold | analysis gain |"
    );
    println!("|---|---|---|---|---|");
    let duty = DutyModel::new(model, &p, "c1")?;
    for v in &variants {
        let mut q = p.clone();
        (v.apply)(&mut q);
        let (t, c, thr, gain) = oil_summary(&q, &duty)?;
        println!(
            "| {} | {t:.0} | {c:.3} | {thr:.1} | {gain:+.2} % |",
            v.label
        );
    }
    // Fuel sulfur and dust change the duty's environment.
    for (label, sulfur_override, dust_mult) in [
        ("fuel sulfur 500 ppm (DG45)", Some(5.0e-4), 1.0),
        ("dust x 10 (DG43)", None, 10.0),
    ] {
        let mut d = DutyModel::new(model, &p, "c1")?;
        if let Some(s) = sulfur_override {
            d.env.fuel_sulfur = s;
        }
        d.env.dust_kg_per_m3 *= dust_mult;
        let (t, c, thr, gain) = oil_summary(&p, &d)?;
        println!("| {label} | {t:.0} | {c:.3} | {thr:.1} | {gain:+.2} % |");
    }
    Ok(())
}
