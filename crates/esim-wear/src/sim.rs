//! The slow clock (design: Multi-rate scheme): degradation states integrated with Heun's
//! method on mode-averaged rates, the operating stress of each mode from a stress model
//! evaluated at the current plant hooks.

use crate::error::WearError;
use crate::model::{
    Environment, Hooks, N_HOOKS, N_STATES, N_STRESS, Rates, StageRates, Stress, UnitFactors,
    WearState, advance, hooks, rates,
};
use crate::params::{Duty, WearParams};

/// The operating stress of a duty's modes as a function of the plant hooks.
pub trait StressModel: Sync {
    /// Time shares of the modes.
    fn weights(&self) -> &[f64];

    /// Writes the stress of every mode at hooks `h` into `out` (one per mode).
    ///
    /// # Errors
    ///
    /// [`WearError::Stress`] when the model cannot give it (a plant solve that fails).
    fn stress(&self, h: &Hooks, out: &mut [Stress]) -> Result<(), WearError>;
}

/// A stress model linear in the hooks around the new engine (design: Fleet coupling):
/// `s_m(h) = s_m(h_new) + J_m (h - h_new)`, the base and the Jacobian from plant solves.
#[derive(Clone, Debug, PartialEq)]
pub struct LinearStress {
    /// Time shares of the modes.
    pub weights: Vec<f64>,
    /// Stress of each mode with new-engine hooks.
    pub base: Vec<[f64; N_STRESS]>,
    /// `d stress / d hook` of each mode.
    pub jacobian: Vec<[[f64; N_HOOKS]; N_STRESS]>,
}

impl StressModel for LinearStress {
    fn weights(&self) -> &[f64] {
        &self.weights
    }

    fn stress(&self, h: &Hooks, out: &mut [Stress]) -> Result<(), WearError> {
        let dh = {
            let a = h.to_array();
            let b = Hooks::NEW.to_array();
            let mut d = [0.0; N_HOOKS];
            for i in 0..N_HOOKS {
                d[i] = a[i] - b[i];
            }
            d
        };
        for (m, o) in out.iter_mut().enumerate() {
            let mut s = self.base[m];
            for (i, si) in s.iter_mut().enumerate() {
                let row = &self.jacobian[m][i];
                let mut acc = 0.0;
                for j in 0..N_HOOKS {
                    acc += row[j] * dh[j];
                }
                *si += acc;
            }
            // A linear model does not make power out of nothing: lost power is never
            // negative.
            s[10] = s[10].max(0.0);
            *o = Stress::from_array(&s);
        }
        Ok(())
    }
}

/// The environment of `duty` at ambient density `rho_amb_kg_per_m3`.
#[must_use]
pub fn environment(duty: &Duty, rho_amb_kg_per_m3: f64) -> Environment {
    Environment {
        rho_amb_kg_per_m3,
        dust_kg_per_m3: duty.dust_kg_per_m3,
        fuel_sulfur: duty.fuel_sulfur,
        cold_starts_per_s: duty.cold_starts_per_s,
        utilisation: duty.utilisation,
    }
}

/// Mode-averaged quantities over one slow step: the source and decay of every state and
/// the fuel and lost power the cost model integrates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanRates {
    /// Weighted mean source and decay.
    pub r: Rates,
    /// Weighted mean fuel flow (kg/s).
    pub mdot_fuel_kg_per_s: f64,
    /// Weighted mean lost power (W).
    pub lost_power_w: f64,
}

/// `w_a a + w_b b`, term by term.
#[must_use]
pub fn blend(a: &Rates, w_a: f64, b: &Rates, w_b: f64) -> Rates {
    let mix = |x: &WearState, y: &WearState| {
        let (x, y) = (x.to_array(), y.to_array());
        let mut o = [0.0; N_STATES];
        for (i, oi) in o.iter_mut().enumerate() {
            *oi = w_a * x[i] + w_b * y[i];
        }
        WearState::from_array(&o)
    };
    Rates {
        source: mix(&a.source, &b.source),
        decay: mix(&a.decay, &b.decay),
    }
}

/// Mode-averaged rates at state `x` with the stress of every mode held at `modes`
/// (time shares `weights`), and the mean fuel flow and lost power of those modes.
#[must_use]
pub fn weighted_rates(
    x: &WearState,
    modes: &[Stress],
    weights: &[f64],
    env: &Environment,
    p: &WearParams,
    u: &UnitFactors,
) -> MeanRates {
    let stage = StageRates::new(modes, weights, env, p, u);
    if let Some(r) = stage.rates(x, p) {
        return MeanRates {
            r,
            mdot_fuel_kg_per_s: stage.mdot_fuel_kg_per_s,
            lost_power_w: stage.lost_power_w,
        };
    }
    let mut src = [0.0; N_STATES];
    let mut dec = [0.0; N_STATES];
    for (s, &w) in modes.iter().zip(weights) {
        let r = rates(x, s, env, p, u);
        let rs = r.source.to_array();
        let rd = r.decay.to_array();
        for i in 0..N_STATES {
            src[i] += w * rs[i];
            dec[i] += w * rd[i];
        }
    }
    MeanRates {
        r: Rates {
            source: WearState::from_array(&src),
            decay: WearState::from_array(&dec),
        },
        mdot_fuel_kg_per_s: stage.mdot_fuel_kg_per_s,
        lost_power_w: stage.lost_power_w,
    }
}

/// Largest decay rate times sub-step length the slow step allows on the oil states that
/// feed the slow states (design: Multi-rate scheme, sub-steps).
pub const MAX_COUPLED_DECAY_PER_SUBSTEP: f64 = 0.5;

/// The oil states whose relaxation feeds the rates of the slow states through the oil
/// condition and viscosity: soot, fuel dilution, TBN and shear.
const COUPLED: [usize; 4] = [0, 1, 2, 3];

/// Sub-steps of a slow step `h` (s) at rates `r`: enough that no coupled oil state decays
/// by more than [`MAX_COUPLED_DECAY_PER_SUBSTEP`] e-folds within one; 1 when the step is
/// short against their time constants.
#[must_use]
pub fn substeps(r: &Rates, h: f64) -> usize {
    let l = r.decay.to_array();
    let z = COUPLED.iter().fold(0.0_f64, |m, &i| m.max(l[i] * h));
    (libm::ceil(z / MAX_COUPLED_DECAY_PER_SUBSTEP) as usize).max(1)
}

/// Predictor of the slow step: `n` exponential-Euler sub-steps over `h` with the first
/// stage's stress held, its rates at each sub-step's state from `r1`; `k1` is `r1(x)`.
/// With `n` = 1 it is the single exponential-Euler step `advance(x, k1, h)`.
pub fn predict(
    x: &WearState,
    h: f64,
    n: usize,
    k1: &Rates,
    r1: &dyn Fn(&WearState) -> Rates,
) -> WearState {
    let dt = h / n as f64;
    let mut y = advance(x, k1, dt);
    for _ in 1..n {
        y = advance(&y, &r1(&y), dt);
    }
    y
}

/// Corrector of the slow step: `n` exponential Heun sub-steps over `h`, the rates at time
/// fraction `θ` of the step the blend `(1 − θ) r1 + θ r2` of the two stages' rates at the
/// sub-step's state. The plant (the stress) is sampled at the two stages only, as in
/// Heun's method; the coupling of the slow states to the fast oil states is resolved
/// within the step. With `n` = 1 it is Heun's corrector `advance(x, (k1 + r2(pred))/2, h)`.
pub fn correct(
    x: &WearState,
    h: f64,
    n: usize,
    k1: &Rates,
    r1: &dyn Fn(&WearState) -> Rates,
    r2: &dyn Fn(&WearState) -> Rates,
) -> WearState {
    let dt = h / n as f64;
    let at = |y: &WearState, j: usize| {
        if j == 0 {
            *k1
        } else if j == n {
            r2(y)
        } else {
            let th = j as f64 / n as f64;
            blend(&r1(y), 1.0 - th, &r2(y), th)
        }
    };
    let mut y = *x;
    for j in 0..n {
        let ra = if j == 0 { *k1 } else { at(&y, j) };
        let yp = advance(&y, &ra, dt);
        let rb = at(&yp, j + 1);
        y = advance(&y, &blend(&ra, 0.5, &rb, 0.5), dt);
    }
    y
}

/// Stress scratch for [`heun_step`] on `model`: two stages of its modes.
#[must_use]
pub fn heun_scratch(model: &dyn StressModel) -> Vec<Stress> {
    vec![Stress::default(); 2 * model.weights().len()]
}

/// One step of `dt_s` from `x` by Heun's method in exponential form: the stress of the
/// modes at the hooks of `x`, a predictor with that stress held ([`predict`]), the stress
/// at the predictor's hooks, and a corrector on the blend of the two stages' rates
/// ([`correct`]), each state's decay integrated exactly ([`advance`]); sub-steps
/// ([`substeps`]) resolve the oil states that relax within the step. Returns the new
/// state and the step means of fuel flow and lost power (trapezoidal). `modes` is scratch
/// from [`heun_scratch`].
///
/// # Errors
///
/// The stress model's.
pub fn heun_step(
    x: &WearState,
    dt_s: f64,
    model: &dyn StressModel,
    env: &Environment,
    p: &WearParams,
    u: &UnitFactors,
    modes: &mut [Stress],
) -> Result<(WearState, f64, f64), WearError> {
    let w = model.weights();
    if modes.len() < 2 * w.len() {
        return Err(WearError::Stress(format!(
            "heun_step scratch has {} slots, needs at least {}",
            modes.len(),
            2 * w.len()
        )));
    }
    let (s1, rest) = modes.split_at_mut(w.len());
    let s2 = &mut rest[..w.len()];
    model.stress(&hooks(x, p), s1)?;
    let stage1 = StageRates::new(s1, w, env, p, u);
    let r1 = |y: &WearState| {
        stage1
            .rates(y, p)
            .unwrap_or_else(|| weighted_rates(y, s1, w, env, p, u).r)
    };
    let k1 = r1(x);
    let n = substeps(&k1, dt_s);
    let pred = predict(x, dt_s, n, &k1, &r1);
    model.stress(&hooks(&pred, p), s2)?;
    let stage2 = StageRates::new(s2, w, env, p, u);
    let r2 = |y: &WearState| {
        stage2
            .rates(y, p)
            .unwrap_or_else(|| weighted_rates(y, s2, w, env, p, u).r)
    };
    let next = if n == 1 {
        let k2 = r2(&pred);
        advance(x, &blend(&k1, 0.5, &k2, 0.5), dt_s)
    } else {
        correct(x, dt_s, n, &k1, &r1, &r2)
    };
    Ok((
        next,
        0.5 * (stage1.mdot_fuel_kg_per_s + stage2.mdot_fuel_kg_per_s),
        0.5 * (stage1.lost_power_w + stage2.lost_power_w),
    ))
}

/// Integrates from `x` for `duration_s` in steps of at most `step_s`, without
/// maintenance; returns the final state.
///
/// # Errors
///
/// The stress model's.
pub fn integrate(
    x: &WearState,
    duration_s: f64,
    step_s: f64,
    model: &dyn StressModel,
    env: &Environment,
    p: &WearParams,
    u: &UnitFactors,
) -> Result<WearState, WearError> {
    let mut modes = heun_scratch(model);
    let n = (duration_s / step_s).ceil().max(1.0) as usize;
    let dt = duration_s / n as f64;
    let mut s = *x;
    for _ in 0..n {
        s = heun_step(&s, dt, model, env, p, u, &mut modes)?.0;
    }
    Ok(s)
}

/// Operating time from `x` until `limit(state) >= 1`, integrating in steps of at most
/// `step_s` and bisecting the crossing step to `tol_s`; `None` when it is not reached
/// within `max_s`.
///
/// # Errors
///
/// The stress model's.
#[allow(clippy::too_many_arguments)]
pub fn time_to_limit(
    x: &WearState,
    limit: &dyn Fn(&WearState) -> f64,
    max_s: f64,
    step_s: f64,
    tol_s: f64,
    model: &dyn StressModel,
    env: &Environment,
    p: &WearParams,
    u: &UnitFactors,
) -> Result<Option<f64>, WearError> {
    let mut modes = heun_scratch(model);
    let mut t = 0.0;
    let mut s = *x;
    if limit(&s) >= 1.0 {
        return Ok(Some(0.0));
    }
    while t < max_s {
        let dt = step_s.min(max_s - t);
        let (next, _, _) = heun_step(&s, dt, model, env, p, u, &mut modes)?;
        if limit(&next) >= 1.0 {
            let (mut lo, mut hi) = (0.0, dt);
            while hi - lo > tol_s {
                let mid = 0.5 * (lo + hi);
                let (m, _, _) = heun_step(&s, mid, model, env, p, u, &mut modes)?;
                if limit(&m) >= 1.0 {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            return Ok(Some(t + hi));
        }
        s = next;
        t += dt;
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{WearState, rates};
    use crate::params::WearParams;
    use esim_engine::ParameterSet;

    fn sample_params() -> WearParams {
        let base = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../data/engines/deere-4045/model/deere-4045-hf285-t3.wear.toml"
        );
        let cal = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../data/engines/deere-4045/model/deere-4045-hf285-t3.wear-calibration.toml"
        );
        let mut set =
            ParameterSet::from_toml(&std::fs::read_to_string(base).expect("base")).expect("parse");
        set.merge_overlay(&std::fs::read_to_string(cal).expect("cal"))
            .expect("merge");
        WearParams::from_params(&set).expect("params")
    }

    #[test]
    fn stage_rates_matches_direct_mode_sum_and_heun_rejects_short_scratch() {
        let p = sample_params();
        let env = environment(p.duty("c1").expect("c1"), 1.15);
        let modes = [
            Stress {
                omega_rad_per_s: 230.0,
                mdot_fuel_kg_per_s: 0.005,
                mdot_air_kg_per_s: 0.16,
                phi: 0.5,
                p_max_pa: 13.0e6,
                t_oil_k: 380.0,
                t_coolant_k: 365.0,
                power_w: 85_000.0,
                p_im_pa: 230_000.0,
                t_im_k: 335.0,
                lost_power_w: 0.0,
            },
            Stress {
                omega_rad_per_s: 150.0,
                mdot_fuel_kg_per_s: 0.002,
                mdot_air_kg_per_s: 0.08,
                phi: 0.35,
                p_max_pa: 8.0e6,
                t_oil_k: 360.0,
                t_coolant_k: 358.0,
                power_w: 35_000.0,
                p_im_pa: 150_000.0,
                t_im_k: 320.0,
                lost_power_w: 500.0,
            },
        ];
        let weights = [0.6, 0.4];
        let u = UnitFactors::NOMINAL;
        let stage = StageRates::new(&modes, &weights, &env, &p, &u);
        for tbn in [p.oil.tbn_new * 0.5, 0.0] {
            let mut x = WearState::new(&p);
            x.tbn = tbn;
            x.soot = 0.02;
            x.fuel = 0.01;
            x.shear = 0.08;
            x.engine_s = 1.0e6;
            x.rec_in_m = 5.0e-5;
            x.rec_ex_m = 8.0e-5;
            let fast = stage.rates(&x, &p).expect("above floor");
            let mut ref_src = [0.0; N_STATES];
            let mut ref_dec = [0.0; N_STATES];
            for (s, &w) in modes.iter().zip(&weights) {
                let r = rates(&x, s, &env, &p, &u);
                for i in 0..N_STATES {
                    ref_src[i] += w * r.source.to_array()[i];
                    ref_dec[i] += w * r.decay.to_array()[i];
                }
            }
            for i in 0..N_STATES {
                let a = fast.source.to_array()[i];
                let b = ref_src[i];
                assert!(
                    (a - b).abs() <= 1e-13 * b.abs().max(1.0),
                    "tbn={tbn} src[{i}]: {a} vs {b}"
                );
                let a = fast.decay.to_array()[i];
                let b = ref_dec[i];
                assert!(
                    (a - b).abs() <= 1e-13 * b.abs().max(1.0),
                    "tbn={tbn} dec[{i}]: {a} vs {b}"
                );
            }
        }
        let lin = LinearStress {
            weights: weights.to_vec(),
            base: modes.iter().map(Stress::to_array).collect(),
            jacobian: vec![[[0.0; N_HOOKS]; N_STRESS]; 2],
        };
        let mut short = vec![Stress::default(); 2];
        assert!(heun_step(&WearState::new(&p), 3600.0, &lin, &env, &p, &u, &mut short).is_err());
    }
}
