//! Maintenance actions, policies and the fleet Monte Carlo (design: Maintenance, Policies,
//! Fleet Monte Carlo).
//!
//! Each unit draws its rate multipliers and its duty from a counter-based generator keyed
//! by the fleet seed and the unit index, so a unit is the same engine under every policy
//! (common random numbers) and results do not depend on the number of threads: units are
//! simulated independently and summed in index order.

use esim_rng::{Philox4x32, normal_pair, stream_id};

use crate::error::WearError;
use crate::model::{
    Environment, UnitFactors, WearState, blowby_ratio, cavitation_rate, filter_dp_ref_pa, oil_index,
};
use crate::params::{N_FACTORS, WearParams};
use crate::sim::{StressModel, heun_scratch, heun_step};

/// How the oil and filter are changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OilPolicy {
    /// Every `interval_s` operating seconds or `calendar_s` calendar seconds, whichever
    /// comes first (age-based: the clock restarts at every change).
    Hours {
        /// Interval in operating time (s).
        interval_s: f64,
        /// Calendar limit (s).
        calendar_s: f64,
    },
    /// Oil analysis every `every_s`; the oil is changed when the condition index
    /// forecast for the next sample, by the linear trend of the last two samples,
    /// reaches `threshold` (1: a condemning limit).
    Analysis {
        /// Sampling interval in operating time (s).
        every_s: f64,
        /// Index threshold.
        threshold: f64,
    },
}

/// How the air cleaner element is replaced.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FilterPolicy {
    /// Every `0` operating seconds.
    Hours(f64),
    /// When the restriction indicator reaches `0` Pa at the reference flow.
    Restriction(f64),
}

/// How the coolant is changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CoolantPolicy {
    /// Every `interval_s` operating seconds or `calendar_s` calendar seconds.
    Hours {
        /// Interval in operating time (s).
        interval_s: f64,
        /// Calendar limit (s).
        calendar_s: f64,
    },
    /// Test every `every_s`; change when the inhibitor fraction is at or below
    /// `threshold`.
    Test {
        /// Test interval in operating time (s).
        every_s: f64,
        /// Inhibitor threshold (fraction of new).
        threshold: f64,
    },
}

/// When the engine is overhauled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OverhaulPolicy {
    /// Every `0` operating seconds (age-based).
    Hours(f64),
    /// When measured blow-by reaches `0` times the new engine's.
    BlowBy(f64),
    /// Only when a wear limit is reached in service (a forced overhaul).
    OnFailure,
}

/// A maintenance policy for every item.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Policy {
    /// Oil and filter.
    pub oil: OilPolicy,
    /// Air cleaner element.
    pub filter: FilterPolicy,
    /// Charge air cooler cleaning interval (s); `None`: never cleaned.
    pub cac_clean_s: Option<f64>,
    /// Coolant.
    pub coolant: CoolantPolicy,
    /// Valve clearance check and adjustment interval (s); `None`: never.
    pub valve_s: Option<f64>,
    /// Overhaul.
    pub overhaul: OverhaulPolicy,
}

impl Policy {
    /// The manufacturer's schedule: oil 500 h or 12 months, element at the restriction
    /// indicator, coolant 6000 h or 6 years, valve clearance every 2000 h, overhaul when a
    /// limit is reached (no published overhaul interval), charge air cooler not cleaned
    /// (no published interval).
    #[must_use]
    pub fn oem(p: &WearParams) -> Self {
        Self {
            oil: OilPolicy::Hours {
                interval_s: p.oem.oil_interval_s,
                calendar_s: p.oem.oil_calendar_s,
            },
            filter: FilterPolicy::Restriction(p.filter.dp_limit_pa),
            cac_clean_s: None,
            coolant: CoolantPolicy::Hours {
                interval_s: p.oem.coolant_interval_s,
                calendar_s: p.oem.coolant_calendar_s,
            },
            valve_s: Some(p.oem.valve_interval_s),
            overhaul: OverhaulPolicy::OnFailure,
        }
    }
}

/// Costs and events of one engine (or the fleet mean), CU and counts over the horizon.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ledger {
    /// Operating time simulated (s).
    pub operating_s: f64,
    /// Oil changes (CU).
    pub oil: f64,
    /// Oil analysis samples (CU).
    pub oil_samples: f64,
    /// Air cleaner elements (CU).
    pub filter: f64,
    /// Charge air cooler cleaning (CU).
    pub cac: f64,
    /// Coolant changes and tests (CU).
    pub coolant: f64,
    /// Valve adjustments (CU).
    pub valve: f64,
    /// Planned overhauls (CU).
    pub overhaul: f64,
    /// Forced overhauls (CU).
    pub forced_overhaul: f64,
    /// Valve failures (CU).
    pub valve_failure: f64,
    /// Cavitation failures (CU).
    pub cavitation: f64,
    /// Fuel burned beyond the new engine's for the same duty (CU).
    pub fuel_penalty: f64,
    /// Output not delivered (CU).
    pub lost_output: f64,
    /// Number of oil changes.
    pub n_oil: f64,
    /// Number of failures of any kind.
    pub n_failures: f64,
    /// Number of overhauls, planned or forced.
    pub n_overhauls: f64,
    /// Operating time with the oil past a condemning limit (s).
    pub oil_over_limit_s: f64,
}

impl Ledger {
    /// Total cost (CU).
    #[must_use]
    pub fn total(&self) -> f64 {
        self.oil
            + self.oil_samples
            + self.filter
            + self.cac
            + self.coolant
            + self.valve
            + self.overhaul
            + self.forced_overhaul
            + self.valve_failure
            + self.cavitation
            + self.fuel_penalty
            + self.lost_output
    }

    /// Cost per operating hour (CU/h).
    #[must_use]
    pub fn per_hour(&self) -> f64 {
        self.total() / self.operating_s * 3600.0
    }

    fn fields(&mut self) -> [&mut f64; 17] {
        [
            &mut self.operating_s,
            &mut self.oil,
            &mut self.oil_samples,
            &mut self.filter,
            &mut self.cac,
            &mut self.coolant,
            &mut self.valve,
            &mut self.overhaul,
            &mut self.forced_overhaul,
            &mut self.valve_failure,
            &mut self.cavitation,
            &mut self.fuel_penalty,
            &mut self.lost_output,
            &mut self.n_oil,
            &mut self.n_failures,
            &mut self.n_overhauls,
            &mut self.oil_over_limit_s,
        ]
    }

    fn add_scaled(&mut self, other: &Ledger, w: f64) {
        let mut o = *other;
        for (a, b) in self.fields().into_iter().zip(o.fields()) {
            *a += w * *b;
        }
    }
}

/// A duty with its stress model and environment, and its share of the fleet.
pub struct FleetDuty<'a> {
    /// Stress of the duty's modes.
    pub model: &'a dyn StressModel,
    /// Environment.
    pub env: Environment,
    /// Mean fuel flow of the new engine on this duty (kg/s), the fuel-penalty baseline.
    pub fuel_new_kg_per_s: f64,
    /// Share of the fleet.
    pub share: f64,
}

/// One unit: its rate multipliers and duty index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unit {
    /// Rate multipliers.
    pub factors: UnitFactors,
    /// Index of its duty in the fleet's duty list.
    pub duty: usize,
}

/// Unit `i` of the fleet with seed `seed`: lognormal multipliers of mean 1 and the
/// parameters' coefficients of variation, and a duty drawn by the shares.
#[must_use]
pub fn draw_unit(seed: u64, i: u64, cv: &[f64; N_FACTORS], shares: &[f64]) -> Unit {
    let rng = Philox4x32::new(seed);
    let stream = stream_id("esim-wear/unit");
    let mut f = [1.0; N_FACTORS];
    for (k, fk) in f.iter_mut().enumerate() {
        let z = normal_pair(rng.block(stream, i * 16 + k as u64)).0;
        let s2 = libm::log(1.0 + cv[k] * cv[k]);
        *fk = libm::exp(s2.sqrt() * z - 0.5 * s2);
    }
    let u = rng.uniform(stream_id("esim-wear/duty"), i);
    let total: f64 = shares.iter().sum();
    let mut acc = 0.0;
    let mut duty = shares.len() - 1;
    for (k, s) in shares.iter().enumerate() {
        acc += s / total;
        if u <= acc {
            duty = k;
            break;
        }
    }
    Unit {
        factors: UnitFactors(f),
        duty,
    }
}

/// Everything an overhaul renews: rings, liners, bearings, valves and seats, injectors,
/// turbocharger, oil, coolant and the air cleaner element; the charge air cooler stays.
fn overhauled(x: &WearState, p: &WearParams) -> WearState {
    WearState {
        cac: x.cac,
        ..WearState::new(p)
    }
}

/// Simulates one engine for `horizon_s` of operation under `policy` on duty `fd`.
///
/// # Errors
///
/// [`WearError::Invalid`] for non-positive or non-finite horizon, utilisation, or policy
/// intervals; otherwise the stress model's error.
pub fn simulate_unit(
    p: &WearParams,
    fd: &FleetDuty<'_>,
    factors: &UnitFactors,
    policy: &Policy,
    horizon_s: f64,
) -> Result<Ledger, WearError> {
    let check_pos = |name: &str, v: f64| -> Result<(), WearError> {
        if !(v.is_finite() && v > 0.0) {
            return Err(WearError::Invalid(format!(
                "{name} must be finite and positive (got {v})"
            )));
        }
        Ok(())
    };
    if !(horizon_s.is_finite() && horizon_s >= 0.0) {
        return Err(WearError::Invalid(format!(
            "horizon_s must be finite and non-negative (got {horizon_s})"
        )));
    }
    let c = &p.costs;
    let env = &fd.env;
    let util = env.utilisation;
    check_pos("utilisation", util)?;
    match policy.oil {
        OilPolicy::Hours {
            interval_s,
            calendar_s,
        } => {
            check_pos("oil.interval_s", interval_s)?;
            check_pos("oil.calendar_s", calendar_s)?;
        }
        OilPolicy::Analysis { every_s, threshold } => {
            check_pos("oil.every_s", every_s)?;
            check_pos("oil.threshold", threshold)?;
        }
    }
    match policy.coolant {
        CoolantPolicy::Hours {
            interval_s,
            calendar_s,
        } => {
            check_pos("coolant.interval_s", interval_s)?;
            check_pos("coolant.calendar_s", calendar_s)?;
        }
        CoolantPolicy::Test { every_s, threshold } => {
            check_pos("coolant.every_s", every_s)?;
            if !(threshold.is_finite() && (0.0..=1.0).contains(&threshold)) {
                return Err(WearError::Invalid(format!(
                    "coolant.threshold must be in [0, 1] (got {threshold})"
                )));
            }
        }
    }
    match policy.filter {
        FilterPolicy::Hours(h) => check_pos("filter.hours", h)?,
        FilterPolicy::Restriction(dp) => check_pos("filter.restriction", dp)?,
    }
    match policy.overhaul {
        OverhaulPolicy::Hours(h) => check_pos("overhaul.hours", h)?,
        OverhaulPolicy::BlowBy(r) => check_pos("overhaul.blowby", r)?,
        OverhaulPolicy::OnFailure => {}
    }
    if let Some(h) = policy.cac_clean_s {
        check_pos("cac_clean_s", h)?;
    }
    if let Some(h) = policy.valve_s {
        check_pos("valve_s", h)?;
    }
    let mut modes = heun_scratch(fd.model);
    let mut x = WearState::new(p);
    let mut led = Ledger::default();
    let mut cav = 0.0;
    let mut t = 0.0;
    let oil_due = |from: f64| match policy.oil {
        OilPolicy::Hours {
            interval_s,
            calendar_s,
        } => from + interval_s.min(calendar_s * util),
        OilPolicy::Analysis { every_s, .. } => from + every_s,
    };
    let coolant_due = |from: f64| match policy.coolant {
        CoolantPolicy::Hours {
            interval_s,
            calendar_s,
        } => from + interval_s.min(calendar_s * util),
        CoolantPolicy::Test { every_s, .. } => from + every_s,
    };
    let filter_due = |from: f64| match policy.filter {
        FilterPolicy::Hours(h) => from + h,
        FilterPolicy::Restriction(_) => f64::INFINITY,
    };
    let overhaul_due = |from: f64| match policy.overhaul {
        OverhaulPolicy::Hours(h) => from + h,
        _ => f64::INFINITY,
    };
    let valve_due = |from: f64| policy.valve_s.map_or(f64::INFINITY, |h| from + h);
    let mut t_oil = oil_due(0.0);
    let mut t_cool = coolant_due(0.0);
    let mut t_filter = filter_due(0.0);
    let mut t_cac = policy.cac_clean_s.unwrap_or(f64::INFINITY);
    let mut t_valve = valve_due(0.0);
    let mut t_oh = overhaul_due(0.0);
    let mut last_sample: Option<(f64, f64)> = None;
    let eps = 1e-6;
    while t < horizon_s - eps {
        let next = t_oil
            .min(t_cool)
            .min(t_filter)
            .min(t_cac)
            .min(t_valve)
            .min(t_oh)
            .min(horizon_s);
        let dt = (next - t).min(p.slow_step_s).max(eps);
        let i_before = oil_index(&x, p);
        let (nx, fuel, lost) = heun_step(&x, dt, fd.model, env, p, factors, &mut modes)?;
        cav += 0.5 * (cavitation_rate(x.inhibitor, p) + cavitation_rate(nx.inhibitor, p)) * dt;
        x = nx;
        t += dt;
        led.fuel_penalty += (fuel - fd.fuel_new_kg_per_s) * dt * c.fuel_price;
        led.lost_output += lost * dt * c.lost_output_per_joule;
        let i_after = oil_index(&x, p);
        if i_before >= 1.0 && i_after >= 1.0 {
            led.oil_over_limit_s += dt;
        } else if i_before < 1.0 && i_after >= 1.0 {
            let frac = ((i_after - 1.0) / (i_after - i_before)).clamp(0.0, 1.0);
            led.oil_over_limit_s += frac * dt;
        } else if i_before >= 1.0 && i_after < 1.0 {
            let frac = ((i_before - 1.0) / (i_before - i_after)).clamp(0.0, 1.0);
            led.oil_over_limit_s += frac * dt;
        }
        // Failures: limits reached in service.
        let bearing_lim = p.bearing.clearance_limit_m - p.bearing.clearance_new_m;
        if x.liner_m >= p.liner.limit_m || x.bearing_m >= bearing_lim {
            led.forced_overhaul += c.forced_overhaul();
            led.n_failures += 1.0;
            led.n_overhauls += 1.0;
            x = overhauled(&x, p);
            cav = 0.0;
            t_oil = oil_due(t);
            t_cool = coolant_due(t);
            t_filter = filter_due(t);
            t_valve = valve_due(t);
            t_oh = overhaul_due(t);
            last_sample = None;
        }
        if x.lash_in_m <= 0.0 || x.lash_ex_m <= 0.0 {
            led.valve_failure += c.repair(c.valve_failure);
            led.n_failures += 1.0;
            let fresh = WearState::new(p);
            if x.lash_in_m <= 0.0 {
                x.rec_in_m = 0.0;
                x.lash_in_m = fresh.lash_in_m;
            }
            if x.lash_ex_m <= 0.0 {
                x.rec_ex_m = 0.0;
                x.lash_ex_m = fresh.lash_ex_m;
            }
        }
        if cav >= 1.0 {
            led.cavitation += c.repair(c.cavitation_failure);
            led.n_failures += 1.0;
            cav = 0.0;
            x.inhibitor = 1.0;
            t_cool = coolant_due(t);
        }
        // Condition-based actions on continuous signals.
        if let FilterPolicy::Restriction(dp) = policy.filter
            && filter_dp_ref_pa(&x, p) >= dp
        {
            led.filter += c.action(c.air_filter);
            x.dust_kg = 0.0;
        }
        if let OverhaulPolicy::BlowBy(r) = policy.overhaul
            && blowby_ratio(&x, p) >= r
        {
            led.overhaul += c.action(c.overhaul);
            led.n_overhauls += 1.0;
            x = overhauled(&x, p);
            cav = 0.0;
            t_oil = oil_due(t);
            t_cool = coolant_due(t);
            t_filter = filter_due(t);
            t_valve = valve_due(t);
            last_sample = None;
        }
        // Scheduled actions due now.
        if t >= t_oh - eps {
            led.overhaul += c.action(c.overhaul);
            led.n_overhauls += 1.0;
            x = overhauled(&x, p);
            cav = 0.0;
            t_oil = oil_due(t);
            t_cool = coolant_due(t);
            t_filter = filter_due(t);
            t_valve = valve_due(t);
            t_oh = overhaul_due(t);
            last_sample = None;
        }
        if t >= t_oil - eps {
            let change = match policy.oil {
                OilPolicy::Hours { .. } => true,
                OilPolicy::Analysis { every_s, threshold } => {
                    led.oil_samples += c.oil_sample;
                    let i_now = oil_index(&x, p);
                    let forecast = match last_sample {
                        Some((t0, i0)) if t > t0 => i_now + (i_now - i0) / (t - t0) * every_s,
                        _ => i_now,
                    };
                    last_sample = Some((t, i_now));
                    i_now >= threshold || forecast >= threshold
                }
            };
            if change {
                led.oil += c.action(c.oil_change);
                led.n_oil += 1.0;
                let fresh = WearState::new(p);
                x.soot = 0.0;
                x.fuel = 0.0;
                x.tbn = fresh.tbn;
                x.shear = 0.0;
                x.oil_age_s = 0.0;
                last_sample = None;
            }
            t_oil = oil_due(t);
        }
        if t >= t_cool - eps {
            let change = match policy.coolant {
                CoolantPolicy::Hours { .. } => true,
                CoolantPolicy::Test { threshold, .. } => {
                    led.coolant += c.coolant_test;
                    x.inhibitor <= threshold
                }
            };
            if change {
                led.coolant += c.action(c.coolant_change);
                x.inhibitor = 1.0;
            }
            t_cool = coolant_due(t);
        }
        if t >= t_filter - eps {
            led.filter += c.action(c.air_filter);
            x.dust_kg = 0.0;
            t_filter = filter_due(t);
        }
        if t >= t_cac - eps {
            led.cac += c.action(c.cac_clean);
            x.cac = 0.0;
            t_cac = t + policy.cac_clean_s.unwrap_or(f64::INFINITY);
        }
        if t >= t_valve - eps {
            led.valve += c.action(c.valve_adjust);
            let fresh = WearState::new(p);
            x.lash_in_m = fresh.lash_in_m;
            x.lash_ex_m = fresh.lash_ex_m;
            t_valve = t + policy.valve_s.unwrap_or(f64::INFINITY);
        }
    }
    led.operating_s = t;
    Ok(led)
}

/// The fleet mean ledger and the standard error of the mean cost per hour.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FleetResult {
    /// Mean over units.
    pub mean: Ledger,
    /// Standard error of the mean cost per operating hour (CU/h).
    pub se_per_hour: f64,
    /// Units simulated.
    pub units: usize,
}

/// Simulates `n_units` engines of the fleet (duties drawn by their shares, multipliers by
/// the parameters' coefficients of variation, seed `seed`) on `threads` threads.
///
/// # Errors
///
/// The first stress-model error of any unit, in unit order.
pub fn simulate_fleet(
    p: &WearParams,
    duties: &[FleetDuty<'_>],
    policy: &Policy,
    n_units: usize,
    seed: u64,
    horizon_s: f64,
    threads: usize,
) -> Result<FleetResult, WearError> {
    if n_units == 0 {
        return Err(WearError::Invalid("n_units must be >= 1".into()));
    }
    if duties.is_empty() {
        return Err(WearError::Invalid("duties must not be empty".into()));
    }
    let shares: Vec<f64> = duties.iter().map(|d| d.share).collect();
    let total_share: f64 = shares.iter().sum();
    if !shares.iter().all(|s| s.is_finite() && *s >= 0.0)
        || !(total_share.is_finite() && total_share > 0.0)
    {
        return Err(WearError::Invalid(
            "duty shares must be finite, non-negative, and sum to > 0".into(),
        ));
    }
    let threads = threads.clamp(1, n_units.max(1));
    let chunk = n_units.div_ceil(threads);
    let mut per_unit: Vec<Result<Ledger, WearError>> = Vec::with_capacity(n_units);
    std::thread::scope(|s| {
        let handles: Vec<_> = (0..threads)
            .map(|k| {
                let shares = &shares;
                s.spawn(move || {
                    let lo = k * chunk;
                    let hi = ((k + 1) * chunk).min(n_units);
                    (lo..hi)
                        .map(|i| {
                            let u = draw_unit(seed, i as u64, &p.cv, shares);
                            simulate_unit(p, &duties[u.duty], &u.factors, policy, horizon_s)
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        for h in handles {
            per_unit.extend(h.join().unwrap_or_else(|_| {
                vec![Err(WearError::Stress("a fleet thread panicked".into()))]
            }));
        }
    });
    let mut mean = Ledger::default();
    let mut rates = Vec::with_capacity(n_units);
    let w = 1.0 / n_units as f64;
    for r in per_unit {
        let l = r?;
        rates.push(l.per_hour());
        mean.add_scaled(&l, w);
    }
    let m: f64 = rates.iter().sum::<f64>() / n_units as f64;
    let var = if n_units > 1 {
        rates.iter().map(|r| (r - m) * (r - m)).sum::<f64>() / (n_units as f64 - 1.0)
    } else {
        0.0
    };
    Ok(FleetResult {
        mean,
        se_per_hour: (var / n_units as f64).sqrt(),
        units: n_units,
    })
}
