//! The crank-angle level on the bench (crank-angle design, Sections 8 and 10): its
//! parameters from the engine model, the crank-angle cycle at a mean-value steady point,
//! the calibration of its two fitted quantities, and the agreement of the two levels.

use std::f64::consts::PI;

use esim_cycle::{
    Bank, BankParams, CycleError, CylinderFaults, EngineParams, Env, GasModel, Ignition, LiftLaw,
    LiftShape, ReleaseSpec, Source, SteadyCycle, SteadySpec, ValveSpec, Woschni, steady_cycle,
};
use esim_engine::description::{crank_parts, cylinder_params};
use esim_plant::{Friction, FrictionWear};

use crate::error::BenchError;
use crate::model::{EngineModel, gas_point};
use crate::point::Point;

/// Intake discharge coefficient before calibration: the mean-value valve-loss value
/// (K12).
const CD_IV_START: f64 = 0.6;
/// Mixing-controlled duration before calibration (deg).
const DUR_D_START_DEG: [f64; 3] = [50.0, 0.0, 0.0];
/// Relative change between two cycles at which a steady cycle is periodic.
const CYCLE_TOL: f64 = 1.0e-9;
/// Cycle cap of a steady cycle.
const MAX_CYCLES: usize = 80;

impl From<CycleError> for BenchError {
    fn from(e: CycleError) -> Self {
        BenchError::Derivation(format!("crank-angle level: {e}"))
    }
}

/// The calibrated quantities of the crank-angle level: from the model's overlay when
/// calibrated, the starting values otherwise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CaFit {
    /// Intake valve discharge coefficient.
    pub cd_iv: f64,
    /// Mixing-controlled burn duration polynomial (deg) in `n/1000 rpm`.
    pub dur_d_deg: [f64; 3],
}

impl CaFit {
    /// The fit stored in `m` (`ca.cd_iv`, `ca.dur_d0_deg` to `ca.dur_d2_deg`), or the
    /// starting values.
    #[must_use]
    pub fn of(m: &EngineModel) -> Self {
        let cd_iv = m.s("ca", "cd_iv").unwrap_or(CD_IV_START);
        let d = |k: &str, i: usize| m.s("ca", k).unwrap_or(DUR_D_START_DEG[i]);
        Self {
            cd_iv,
            dur_d_deg: [d("dur_d0_deg", 0), d("dur_d1_deg", 1), d("dur_d2_deg", 2)],
        }
    }
}

/// The lift law of a valve: the tabulated shape `ca.<key>` (lift over peak lift at equal
/// fractions of the open duration) where the parameter set has one, else the analytic
/// `sin²` law (C2).
///
/// # Errors
///
/// [`BenchError::Description`] for a leaf that is not a vector, and the shape's own
/// checks.
fn lift_law(m: &EngineModel, key: &str) -> Result<LiftLaw, BenchError> {
    if m.params.leaf("ca", key).is_err() {
        return Ok(LiftLaw::Sin2);
    }
    Ok(LiftLaw::Table(LiftShape::new(m.params.vector("ca", key)?)?))
}

/// Calibrated speed band `[min_rpm, max_rpm]` for [`ReleaseSpec::dur_rpm_bounds`], so
/// speed-fitted burn-duration polynomials hold flat at cranking, low idle, and overspeed
/// instead of reversing slope outside the engine's fitted speed span.
fn dur_rpm_bounds(m: &EngineModel) -> Option<[f64; 2]> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for (g, k) in [
        ("cal_points", "omega_rad_per_s"),
        ("full_load", "omega_rad_per_s"),
        ("ratings", "omega_rad_per_s"),
        ("ratings", "omega_peak_rad_per_s"),
        ("ratings", "omega_rated_rad_per_s"),
    ] {
        if let Ok(vs) = m.v(g, k) {
            for w in vs {
                let rpm = w * 30.0 / PI;
                lo = lo.min(rpm);
                hi = hi.max(rpm);
            }
        }
    }
    if lo.is_finite() && hi.is_finite() && hi >= lo {
        let min_rpm = lo.max(1000.0);
        Some([min_rpm, hi.max(min_rpm)])
    } else {
        None
    }
}

/// The bank parameters of the crank-angle level of `m` with the fit `fit`.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn bank_params(m: &EngineModel, fit: &CaFit) -> Result<BankParams, BenchError> {
    let cyl = cylinder_params(&m.params, "cyl")?;
    let s = |k: &str| m.s("ca", k);
    Ok(BankParams {
        geometry: cyl.geometry,
        fuel: cyl.fuel,
        comb: cyl.comb,
        gas: GasModel::Thermo(m.gas),
        intake: ValveSpec {
            d_m: s("d_iv_m")?,
            l_max_m: s("l_iv_m")?,
            cd: fit.cd_iv,
            open_deg: s("ivo_deg")?,
            close_deg: s("ivc_deg")?,
            lift: lift_law(m, "iv_lift_shape")?,
        },
        exhaust: ValveSpec {
            d_m: s("d_ev_m")?,
            l_max_m: s("l_ev_m")?,
            cd: s("cd_ev")?,
            open_deg: s("evo_deg")?,
            close_deg: s("evc_deg")?,
            lift: lift_law(m, "ev_lift_shape")?,
        },
        valves: true,
        woschni: Woschni {
            c1: s("woschni_c1")?,
            c2_gas_exchange: s("woschni_c2_ge")?,
            c2_closed: s("woschni_c2_cv")?,
            c3_m_per_s_k: s("woschni_c3_m_per_s_k")?,
            n_motored: s("woschni_n")?,
            lift_blend_m: s("woschni_lift_blend_m")?,
            eps_p_pa: s("woschni_eps_pa")?,
            scale: s("woschni_scale")?,
        },
        crown_factor: s("crown_factor")?,
        release: ReleaseSpec {
            beta: s("wiebe_beta")?,
            m_premixed: s("wiebe_m_p")?,
            dur_premixed_deg: s("wiebe_dur_p_deg")?,
            m_diffusion: s("wiebe_m_d")?,
            dur_diffusion_deg: fit.dur_d_deg,
            dur_rpm_bounds: dur_rpm_bounds(m),
        },
        soi_deg: s("soi_deg")?,
        cetane: s("cetane")?,
        ignition: Ignition::HardenbergHase,
        n_c: cyl.peak.n_c,
        source: Source::Fuel,
    })
}

/// The friction model of the crank (shared by both levels).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn friction(m: &EngineModel) -> Result<Friction, BenchError> {
    let stroke = cylinder_params(&m.params, "cyl")?.geometry.stroke_m;
    Ok(crank_parts(&m.params, "crank", stroke)?.1)
}

/// The engine parameters of the crank-angle level of `m` (its calibrated fit).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn engine_params(m: &EngineModel) -> Result<EngineParams, BenchError> {
    Ok(EngineParams {
        bank: bank_params(m, &CaFit::of(m))?,
        tdc_deg: m.v("ca", "tdc_deg")?,
        j_engine_kg_m2: m.s("crank", "j_kg_m2")?,
        m_rec_kg: m.s("ca", "m_rec_kg")?,
        omega_eps_rad_per_s: m.s("crank", "omega_eps_rad_per_s")?,
        friction: friction(m)?,
        step_deg: m.s("ca", "step_deg")?,
    })
}

/// The cylinder environment at a mean-value steady point: manifold states (with the
/// intake's recirculated burned gas), crankcase air at ambient pressure and oil
/// temperature, metal and fuel temperatures.
///
/// # Errors
///
/// As [`EngineModel::conditions`].
pub fn env_at(m: &EngineModel, p: &Point) -> Result<Env, BenchError> {
    let c = m.conditions()?;
    Ok(Env {
        im: gas_point(&m.gas, p.p_im_pa, p.t_im_k, p.f_im),
        em: gas_point(&m.gas, p.p_em_pa, p.t_em_k, p.f_to),
        cc: gas_point(&m.gas, c.p_amb_pa, p.t_oil_k, 0.0),
        t_wall_k: p.t_metal_k,
        t_fuel_k: c.t_fuel_k,
        dtheta_soi_deg: 0.0,
        a_c_wear: 0.0,
    })
}

/// Cycle averages of the crank-angle level at a mean-value point, for the whole bank and
/// in the mean-value cylinder's terms.
#[derive(Clone, Debug, PartialEq)]
pub struct CaPoint {
    /// Air flow into the cylinders (kg/s).
    pub w_air_kg_per_s: f64,
    /// Exhaust flow out of the cylinders (kg/s).
    pub w_exh_kg_per_s: f64,
    /// Exhaust enthalpy flow (W).
    pub h_exh_w: f64,
    /// Mass-averaged exhaust temperature (K): the temperature of the mixed exhaust
    /// enthalpy.
    pub t_exh_k: f64,
    /// Gross indicated mean effective pressure (Pa).
    pub imep_g_pa: f64,
    /// Net indicated mean effective pressure (Pa).
    pub imep_net_pa: f64,
    /// Pumping mean effective pressure, gross minus net (Pa).
    pub pmep_pa: f64,
    /// Wall heat (W).
    pub q_wall_w: f64,
    /// Peak cylinder pressure (Pa).
    pub p_max_pa: f64,
    /// Friction mean effective pressure at that peak pressure (Pa).
    pub fmep_pa: f64,
    /// Friction power (W).
    pub p_fric_w: f64,
    /// Brake torque (N m): net indicated less friction and accessories.
    pub torque_n_m: f64,
    /// Volumetric efficiency on the intake manifold density.
    pub eta_vol: f64,
    /// Fuel energy into the gas (W).
    pub p_fuel_w: f64,
    /// The steady cycle of one cylinder.
    pub cycle: SteadyCycle,
}

/// The crank-angle cycle of `bank` at the state of the mean-value point `p` (speed, fuel,
/// manifold and thermal states), started from `warm` when given.
///
/// # Errors
///
/// [`BenchError`] for a cycle that does not become periodic or a failed evaluation.
pub fn ca_point(
    m: &EngineModel,
    bank: &Bank,
    p: &Point,
    warm: Option<&SteadyCycle>,
) -> Result<CaPoint, BenchError> {
    let env = env_at(m, p)?;
    let omega = p.spec.omega_rad_per_s;
    let spec = SteadySpec {
        omega_rad_per_s: omega,
        q: p.spec.q_fuel_kg,
        env,
        faults: CylinderFaults::default(),
        step_deg: m.s("ca", "step_deg")?,
        tol: CYCLE_TOL,
        max_cycles: MAX_CYCLES,
    };
    let cyc = steady_cycle(bank, &spec, warm, false)?;
    let st = cyc.stats;
    let geo = bank.params().geometry;
    let z = geo.n_cyl as f64;
    let rate = z * omega / (4.0 * PI);
    let v_d = geo.v_d_m3();
    let n_rpm = omega * 30.0 / PI;
    let fmep = friction(m)?.fmep_pa(
        n_rpm,
        st.p_max_pa,
        p.spec.q_fuel_kg,
        p.t_oil_k,
        &FrictionWear::default(),
    );
    let p_acc = p.p_wp_w + if p.spec.fan_on_crank { p.p_fan_w } else { 0.0 };
    let w_net = st.w_net_j * rate;
    let p_fric = fmep * v_d * rate / z;
    let f_e = st.mb_ev_kg / st.m_ev_kg;
    let h_e = st.h_ev_j / st.m_ev_kg;
    let t_exh = m
        .gas
        .temperature_from_h(h_e, f_e.clamp(0.0, 1.0), p.t_em_k)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let rho_im = p.p_im_pa / (m.gas.r_j_per_kg_k(p.f_im) * p.t_im_k);
    Ok(CaPoint {
        w_air_kg_per_s: st.m_iv_kg * rate,
        w_exh_kg_per_s: st.m_ev_kg * rate,
        h_exh_w: st.h_ev_j * rate,
        t_exh_k: t_exh,
        imep_g_pa: st.w_gross_j * z / v_d,
        imep_net_pa: st.w_net_j * z / v_d,
        pmep_pa: (st.w_gross_j - st.w_net_j) * z / v_d,
        q_wall_w: st.q_wall_j * rate,
        p_max_pa: st.p_max_pa,
        fmep_pa: fmep,
        p_fric_w: p_fric,
        torque_n_m: (w_net - p_fric - p_acc) / omega,
        eta_vol: st.m_iv_kg * rate / (rho_im * v_d * n_rpm / 120.0),
        p_fuel_w: st.fuel_e_j * rate,
        cycle: cyc,
    })
}

/// Secant iteration on `x` for `g(x) = target` inside the domain `lo < x ≤ hi` of `x`, from
/// `x0` and `x1`, to `tol` relative in `g`; at most 30 iterations.
///
/// Every evaluation stays in the domain, where `g` is defined. A start `x1` outside it is
/// mirrored about `x0`. A step that would cross `lo` goes halfway from `x1` to `lo`. A step
/// that would cross `hi` goes to `hi`; when the residual there keeps the sign it had at `x1`,
/// the root lies beyond the domain and `hi` is returned, the point of the domain nearest to
/// it (the constrained solution for a monotonic `g`). Inside the domain the iteration is the
/// plain secant.
fn secant(
    mut x0: f64,
    mut x1: f64,
    (lo, hi): (f64, f64),
    target: f64,
    tol: f64,
    mut g: impl FnMut(f64) -> Result<f64, BenchError>,
) -> Result<f64, BenchError> {
    if x1 <= lo || x1 > hi {
        x1 = x0 - (x1 - x0);
    }
    let mut g0 = g(x0)? - target;
    for _ in 0..30 {
        let g1 = g(x1)? - target;
        if (g1 / target).abs() < tol {
            return Ok(x1);
        }
        if g1 == g0 {
            break;
        }
        let mut x2 = x1 - g1 * (x1 - x0) / (g1 - g0);
        if x2 <= lo {
            x2 = 0.5 * (x1 + lo);
        } else if x2 > hi {
            if x1 == hi {
                return Ok(hi);
            }
            let g_hi = g(hi)? - target;
            if g_hi.signum() == g1.signum() && g_hi.abs() < g1.abs() {
                return Ok(hi);
            }
            x2 = if g_hi.signum() == g1.signum() {
                0.5 * (x1 + lo)
            } else {
                hi
            };
        }
        (x0, g0, x1) = (x1, g1, x2);
    }
    Err(BenchError::Calibration(format!(
        "crank-angle secant did not converge near {x1}"
    )))
}

/// Domain of the intake valve's discharge coefficient, `0 < C_d ≤ 1.2`, the range the
/// crank-angle valve model accepts (`esim_cycle` valve construction).
const CD_DOMAIN: (f64, f64) = (0.0, 1.2);

/// Bounds of the torque-maximising duration search (deg) of [`fit_duration`].
const DURATION_BOUNDS_DEG: (f64, f64) = (15.0, 120.0);

/// The intake discharge coefficient at which the crank-angle air flow at the state of
/// `p` equals `w_target` (kg/s), from `cd0`; the largest coefficient of the valve model's
/// domain when even that passes less than the target.
///
/// # Errors
///
/// [`BenchError::Calibration`] when the iteration does not converge.
pub fn fit_cd_iv(
    m: &EngineModel,
    fit: &CaFit,
    p: &Point,
    w_target: f64,
    cd0: f64,
) -> Result<f64, BenchError> {
    let mut warm: Option<SteadyCycle> = None;
    secant(cd0, cd0 * 1.02, CD_DOMAIN, w_target, 1.0e-8, |cd| {
        let bank = Bank::new(bank_params(m, &CaFit { cd_iv: cd, ..*fit })?)?;
        let c = ca_point(m, &bank, p, warm.as_ref())?;
        let w = c.w_air_kg_per_s;
        warm = Some(c.cycle);
        Ok(w)
    })
}

/// The constant mixing-controlled duration (deg) at which the crank-angle brake torque at
/// the state of `p` equals `tq_target` (N m), from `d0`.
///
/// # Errors
///
/// [`BenchError::Calibration`] when the iteration does not converge.
pub fn fit_duration(
    m: &EngineModel,
    fit: &CaFit,
    p: &Point,
    tq_target: f64,
    d0: f64,
) -> Result<f64, BenchError> {
    let mut warm: Option<SteadyCycle> = None;
    let mut torque = |d: f64| -> Result<f64, BenchError> {
        let f = CaFit {
            dur_d_deg: [d, 0.0, 0.0],
            ..*fit
        };
        let bank = Bank::new(bank_params(m, &f)?)?;
        let c = ca_point(m, &bank, p, warm.as_ref())?;
        warm = Some(c.cycle);
        Ok(c.torque_n_m)
    };
    match secant(
        d0,
        d0 * 1.05,
        (f64::NEG_INFINITY, f64::INFINITY),
        tq_target,
        1.0e-9,
        &mut torque,
    ) {
        Ok(d) => Ok(d),
        // The target torque is above the crank-angle cylinder's best at this state (the
        // torque has a maximum in the duration): the duration of the maximum, found by
        // golden section; the calibration's outer loop moves the state and reports the
        // remaining torque deficit.
        Err(_) => {
            let gr = (5.0_f64.sqrt() - 1.0) / 2.0;
            let (mut lo, mut hi) = DURATION_BOUNDS_DEG;
            let mut x1 = hi - gr * (hi - lo);
            let mut x2 = lo + gr * (hi - lo);
            let (mut f1, mut f2) = (torque(x1)?, torque(x2)?);
            while hi - lo > 1.0e-3 {
                if f1 > f2 {
                    hi = x2;
                    (x2, f2) = (x1, f1);
                    x1 = hi - gr * (hi - lo);
                    f1 = torque(x1)?;
                } else {
                    lo = x1;
                    (x1, f1) = (x2, f2);
                    x2 = lo + gr * (hi - lo);
                    f2 = torque(x2)?;
                }
            }
            Ok(0.5 * (lo + hi))
        }
    }
}

/// Peak cylinder pressure (Pa, absolute) of the motored crank-angle cylinder at cranking
/// speed `n_rpm` with intake and exhaust at the test barometer and `t_k` (K), walls at
/// `t_k`, and a leak area `leak_m2` (m^2) to the crankcase: the compression test of the
/// base engine manual, which a gauge with a check valve reads as the peak.
///
/// # Errors
///
/// [`BenchError`] for a cycle that does not become periodic.
pub fn cranking_compression_pa(
    m: &EngineModel,
    n_rpm: f64,
    t_k: f64,
    leak_m2: f64,
) -> Result<f64, BenchError> {
    let bank = Bank::new(bank_params(m, &CaFit::of(m))?)?;
    let p_amb = m.s("conditions", "p_amb_pa")?;
    let air = gas_point(&m.gas, p_amb, t_k, 0.0);
    let spec = SteadySpec {
        omega_rad_per_s: n_rpm * PI / 30.0,
        q: 0.0,
        env: Env {
            im: air,
            em: air,
            cc: air,
            t_wall_k: t_k,
            t_fuel_k: t_k,
            dtheta_soi_deg: 0.0,
            a_c_wear: 0.0,
        },
        faults: CylinderFaults {
            fuel_factor: 1.0,
            leak_area_m2: leak_m2,
        },
        step_deg: m.s("ca", "step_deg")?,
        // The motored cycle at cranking speed keeps a cycle-to-cycle change of about 1e-4
        // in its valve flows (the regularized flow near equal manifold pressures); the
        // peak pressure settles to well under 1 kPa.
        tol: 3.0e-4,
        max_cycles: 400,
    };
    Ok(steady_cycle(&bank, &spec, None, false)?.stats.p_max_pa)
}
