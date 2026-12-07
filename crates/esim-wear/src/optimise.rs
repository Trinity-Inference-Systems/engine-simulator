//! The policy optimiser (design: Optimiser): interval sweeps by fleet Monte Carlo with
//! common random numbers, the age-replacement criterion on a life sample, and the
//! manufacturer's interval rule.

use crate::error::WearError;
use crate::fleet::{FleetDuty, FleetResult, Policy, simulate_fleet};
use crate::params::WearParams;

/// The fleet result of every candidate of a sweep, and the index of the cheapest.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// Candidate values, in the order given.
    pub values: Vec<f64>,
    /// Fleet result per candidate.
    pub results: Vec<FleetResult>,
    /// Index of the lowest mean cost per hour.
    pub best: usize,
}

impl Sweep {
    /// The candidates whose mean cost lies within one standard error (of the best and of
    /// their own, combined) of the best: the plateau the optimum cannot be told from.
    #[must_use]
    pub fn plateau(&self) -> (f64, f64) {
        let b = &self.results[self.best];
        let c_best = b.mean.per_hour();
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for (v, r) in self.values.iter().zip(&self.results) {
            let tol = (b.se_per_hour * b.se_per_hour + r.se_per_hour * r.se_per_hour).sqrt();
            if r.mean.per_hour() - c_best <= tol {
                lo = lo.min(*v);
                hi = hi.max(*v);
            }
        }
        (lo, hi)
    }
}

/// Simulates the fleet under `make(v)` for every `v` of `values` (same seed: common
/// random numbers) and picks the cheapest.
///
/// # Errors
///
/// [`WearError::NoSolution`] for an empty candidate list; the fleet's errors.
#[allow(clippy::too_many_arguments)]
pub fn sweep(
    p: &WearParams,
    duties: &[FleetDuty<'_>],
    values: &[f64],
    make: &dyn Fn(f64) -> Policy,
    n_units: usize,
    seed: u64,
    horizon_s: f64,
    threads: usize,
) -> Result<Sweep, WearError> {
    if values.is_empty() {
        return Err(WearError::NoSolution("empty sweep".into()));
    }
    let mut results = Vec::with_capacity(values.len());
    for v in values {
        results.push(simulate_fleet(
            p,
            duties,
            &make(*v),
            n_units,
            seed,
            horizon_s,
            threads,
        )?);
    }
    let best = results
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.mean.per_hour().total_cmp(&b.1.mean.per_hour()))
        .map_or(0, |(i, _)| i);
    Ok(Sweep {
        values: values.to_vec(),
        results,
        best,
    })
}

/// Age-replacement cost rate `C_A(t0) = (c + k F(t0)) / int_0^t0 (1 - F(t)) dt` with `F`
/// the empirical distribution of `lives` (s); `c` the preventive cost, `k` the extra
/// cost of a failure [rausand-ntnu-ch9-optimization-of-replacement-intervals p.7].
#[must_use]
pub fn age_replacement_cost(lives: &[f64], c: f64, k: f64, t0: f64) -> f64 {
    let n = lives.len() as f64;
    let mut failed = 0.0;
    let mut mtbr = 0.0;
    for &l in lives {
        if l < t0 {
            failed += 1.0;
            mtbr += l;
        } else {
            mtbr += t0;
        }
    }
    (c + k * failed / n) / (mtbr / n)
}

/// The age-replacement optimum over candidates `t0s` (s): `(t0, C_A(t0))`.
///
/// # Errors
///
/// [`WearError::NoSolution`] for an empty sample or candidate list.
pub fn age_replacement_optimum(
    lives: &[f64],
    c: f64,
    k: f64,
    t0s: &[f64],
) -> Result<(f64, f64), WearError> {
    if lives.is_empty() || t0s.is_empty() {
        return Err(WearError::NoSolution("no lives or no candidates".into()));
    }
    let mut best = (t0s[0], age_replacement_cost(lives, c, k, t0s[0]));
    for &t in &t0s[1..] {
        let v = age_replacement_cost(lives, c, k, t);
        if v < best.1 {
            best = (t, v);
        }
    }
    Ok(best)
}

/// The manufacturer's interval rule (design: OEM recovery): the largest printed interval
/// value at or below both the time to the condemning limit and the cap. It is the
/// age-replacement optimum when every engine reaches the limit at the same time (no
/// unit-to-unit variation, `F` a step at `t_limit`) and the cost of passing it is
/// unbounded, restricted to the printed values.
///
/// # Errors
///
/// [`WearError::NoSolution`] when no printed value is that short.
pub fn oem_interval(t_limit_s: f64, cap_s: f64, grid_s: &[f64]) -> Result<f64, WearError> {
    let bound = t_limit_s.min(cap_s);
    grid_s
        .iter()
        .copied()
        .filter(|g| *g <= bound * (1.0 + 1e-12))
        .fold(None, |a: Option<f64>, g| Some(a.map_or(g, |x| x.max(g))))
        .ok_or_else(|| {
            WearError::NoSolution(format!(
                "no printed interval at or below {:.0} h",
                bound / 3600.0
            ))
        })
}

/// Geometric candidates from `lo` to `hi` (inclusive), `n` of them.
#[must_use]
pub fn geometric(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    if n < 2 {
        return vec![lo];
    }
    let r = libm::pow(hi / lo, 1.0 / (n as f64 - 1.0));
    (0..n).map(|i| lo * libm::pow(r, i as f64)).collect()
}
