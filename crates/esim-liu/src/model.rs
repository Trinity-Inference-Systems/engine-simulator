//! The LiU Diesel 2 mean-value engine model itself, `liuDiesel2.m`.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson. This file
//! is part of LiU Diesel 2, free software under the GNU Lesser General Public
//! License, version 3 or later (LGPL-3.0-or-later).

use crate::compressor::{self, CompressorOutput};
use crate::cylinder;
use crate::params::Params;
use crate::turbine::{self, TurbineOutput};

/// Control inputs of the model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Inputs {
    /// Fuel injection `u_f` (mg/cycle).
    pub u_f_mg_per_cycle: f64,
    /// Throttle position `u_thr` in [0, 1].
    pub u_thr: f64,
    /// Wastegate position `u_wg` in [0, 1].
    pub u_wg: f64,
}

/// The 42 signals of the Matlab `signals` struct, in the struct's own order.
///
/// Field names follow the Matlab names, lower-cased (`W_cyl` becomes
/// `w_cyl`, `M_ice` becomes `m_ice`, `BMEP` becomes `bmep`, ...). Two Matlab
/// signal names collide once lower-cased; the collisions are resolved as
/// follows:
///
/// * Matlab `W_t`, the turbine mass flow (kg/s), becomes [`Signals::w_t`];
///   Matlab `w_t`, the turbocharger speed (equal to the state `w_tc`),
///   becomes [`Signals::w_tc`].
/// * Matlab `p_c`, the pressure after the compressor (Pa), keeps the name
///   [`Signals::p_c`]; Matlab `P_c`, the compressor power (W), becomes
///   [`Signals::pwr_c`].
#[derive(Debug, Clone, PartialEq)]
pub struct Signals {
    // Compressor and throttle.
    /// Pressure after the compressor `p_c` (Pa).
    pub p_c: f64,
    /// Throttle mass flow `W_thr` (kg/s).
    pub w_thr: f64,
    /// Throttle position input `u_thr` (-).
    pub u_thr: f64,
    /// Throttle pressure ratio `Pi_thr` = p_im / p_c (-).
    pub pi_thr: f64,
    // Intake manifold.
    /// Intake-manifold pressure `p_im` (Pa).
    pub p_im: f64,
    /// Trapped (cylinder) air mass flow `W_cyl` (kg/s).
    pub w_cyl: f64,
    // Cylinder.
    /// Engine speed `N_ice` (rpm).
    pub n_ice: f64,
    /// Engine torque `M_ice` (Nm).
    pub m_ice: f64,
    /// Engine power `P_ice` (W).
    pub p_ice: f64,
    /// Fuel injection input `u_f` (mg/cycle).
    pub u_f: f64,
    /// Fuel mass flow `W_f` (kg/s).
    pub w_f: f64,
    /// Excess-air ratio `Lambda` = 1 / phi (-).
    pub lambda: f64,
    /// Equivalence ratio `phi` (-).
    pub phi: f64,
    /// Friction torque `M_fric` (Nm).
    pub m_fric: f64,
    /// Pumping torque `M_pump` (Nm).
    pub m_pump: f64,
    /// Indicated torque `M_ig` (Nm).
    pub m_ig: f64,
    /// Brake mean effective pressure `BMEP` (Pa).
    pub bmep: f64,
    /// Indicated mean effective pressure `IMEP` (Pa).
    pub imep: f64,
    /// Pumping mean effective pressure `PMEP` (Pa).
    pub pmep: f64,
    /// Friction mean effective pressure `FMEP` (Pa).
    pub fmep: f64,
    /// In-cylinder isentropic exponent `gamma_cyl` (-).
    pub gamma_cyl: f64,
    /// Otto-cycle efficiency `eta_otto` (-).
    pub eta_otto: f64,
    /// Injection-calibration efficiency `eta_inj` (Matlab `eta_cal`) (-).
    pub eta_inj: f64,
    /// Indicated efficiency `eta_ig` (-).
    pub eta_ig: f64,
    // Exhaust manifold.
    /// Exhaust-manifold pressure `p_em` (Pa).
    pub p_em: f64,
    /// Exhaust-manifold gas temperature `T_em` (K).
    pub t_em: f64,
    /// Cylinder-out gas temperature `T_e` (K).
    pub t_e: f64,
    // Turbo.
    /// Turbocharger shaft speed `w_t` (the state `w_tc`) (rad/s).
    pub w_tc: f64,
    /// Turbocharger speed `N_t` (krpm).
    pub n_t: f64,
    /// Turbine efficiency `eta_tm` (-).
    pub eta_tm: f64,
    // Turbine.
    /// Wastegate mass flow `W_wg` (kg/s).
    pub w_wg: f64,
    /// Wastegate position input `u_wg` (-).
    pub u_wg: f64,
    /// Turbine mass flow `W_t` (kg/s).
    pub w_t: f64,
    /// Turbine outlet temperature `T_turb` (K).
    pub t_turb: f64,
    /// Temperature after mixing turbine and wastegate flows `T_exhaust` (K).
    pub t_exhaust: f64,
    /// Turbine power times efficiency `P_turb_eta_tm` (W).
    pub p_turb_eta_tm: f64,
    /// Turbocharger flow imbalance `W_delta` = W_t + W_wg - W_f (kg/s).
    pub w_delta: f64,
    // Compressor.
    /// Compressor pressure ratio `Pi_c` = p_c / p_amb (-).
    pub pi_c: f64,
    /// Compressor mass flow `W_c` (kg/s).
    pub w_c: f64,
    /// Compressor efficiency `eta_c` (-).
    pub eta_c: f64,
    /// Compressor outlet temperature `T_c` (K).
    pub t_c: f64,
    /// Compressor consumed power `P_c` (W).
    pub pwr_c: f64,
}

/// Everything [`evaluate`] returns: state derivatives, constraints and
/// signals. Entries are NaN where the state lies outside the model's domain
/// (see [`evaluate`]); a NaN in `dx` marks the whole point as invalid.
#[derive(Debug, Clone, PartialEq)]
pub struct Output {
    /// State derivatives `[dp_c, dp_im, dp_em, dw_tc]` (Pa/s, Pa/s, Pa/s,
    /// rad/s^2).
    pub dx: [f64; 4],
    /// The 13 model constraints (Nm, Nm, Nm, Nm, -, -, then the 7 compressor
    /// map constraints): torque limits over the speed bands, turbine minimum
    /// efficiency, smoke limiter, and the compressor surge/choke/efficiency
    /// margins.
    pub constraints: [f64; 13],
    /// The model signals, see [`Signals`].
    pub signals: Signals,
}

/// Evaluate the LiU Diesel 2 model at one operating point.
///
/// `x` is the state `[p_c, p_im, p_em, w_tc]` (Pa, Pa, Pa, rad/s), `u` the
/// control inputs, `n_ice_rpm` the engine speed (rpm) and `p` the engine
/// parameters.
///
/// # Domain
///
/// Outside the valid region of the compressor map (and of the turbine and
/// Ohata functions) the original Matlab code silently produces complex
/// numbers where a negative base meets a fractional power or a square root.
/// The fixtures contain only points where the original returns real, finite
/// values. In this port such cases produce NaN: `libm::pow` and [`libm::sqrt`]
/// return NaN for negative bases with fractional exponents / negative
/// arguments, and the NaN propagates through [`Output`]. Every state at which
/// the original goes complex gives NaN here. The converse has one exception,
/// at negative absolute pressures only: for a throttle or wastegate pressure
/// ratio below about -8.4 the original's Ohata function multiplies a complex
/// square root by a logistic weight that underflows to zero and returns a real
/// value, where this port returns NaN.
pub fn evaluate(x: &[f64; 4], u: &Inputs, n_ice_rpm: f64, p: &Params) -> Output {
    let [p_c, p_im, p_em, w_tc] = *x;
    let u_f = u.u_f_mg_per_cycle;
    let u_thr = u.u_thr;
    let u_wg = u.u_wg;

    // Compressor.
    let comp: CompressorOutput = compressor::compressor(p.p_amb, p_c, p.t_amb, w_tc, &p.comp);

    // Throttle.
    let (w_thr, pi_thr) = crate::throttle::throttle_massflow(p_c, p_im, p.t_cac, u_thr, p);

    // Intake manifold.
    let w_cyl = cylinder::cylinder_massflow(p_im, p.t_im, n_ice_rpm, p);

    // Cylinder.
    let w_f = cylinder::fuel_massflow(u_f, n_ice_rpm, p);
    let phi = cylinder::fuel_to_air_eq_ratio(w_f, w_cyl, p);
    let (m_ice, cyl_sig) = cylinder::engine_torque(n_ice_rpm, p_im, p_em, u_f, phi, p);
    let (t_em, t_e) = cylinder::exhaust_gas_temperature(p_im, p_em, p.t_im, w_f, w_cyl, p);

    // Turbine.
    let turb: TurbineOutput = turbine::turbine(w_tc, p_em, p.p_ats, t_em, p);

    // Wastegate.
    let w_wg = turbine::wastegate_massflow(p_em, p.p_ats, t_em, u_wg, p);

    // Temperature mix after turbine.
    let t_ats = turbine::wastegate_turbine_gas_temperature_mix(turb.t_t, t_em, turb.w_t, w_wg);

    // Dynamics.
    let dx = [
        p.r_a * comp.t_out * (comp.w_c - w_thr) / p.v_c,
        p.r_a * p.t_im * (w_thr - w_cyl) / p.v_im,
        p.r_e * t_em * (w_cyl + w_f - turb.w_t - w_wg) / p.v_em,
        (turb.p_t_eta_tm - comp.p_c) / (w_tc * p.j_tc),
    ];

    // Constraints.
    let constraints = [
        m_ice
            - 100.0
                * (p.constr.m_max1[0]
                    + p.constr.m_max1[1]
                        * libm::pow((n_ice_rpm - p.constr.m_max1[2]) / 1000.0, 2.0)),
        m_ice - 2400.0,
        m_ice - 100.0 * (p.constr.m_max2[0] + p.constr.m_max2[1] * n_ice_rpm / 1000.0),
        m_ice - 100.0 * (p.constr.m_max3[0] + p.constr.m_max3[1] * n_ice_rpm / 1000.0),
        p.constr.eta_tm_min - turb.eta_tm,
        phi - 1.0 / p.constr.lambda_min,
        comp.constraints[0],
        comp.constraints[1],
        comp.constraints[2],
        comp.constraints[3],
        comp.constraints[4],
        comp.constraints[5],
        comp.constraints[6],
    ];

    // Signals.
    let signals = Signals {
        p_c,
        w_thr,
        u_thr,
        pi_thr,
        p_im,
        w_cyl,
        n_ice: n_ice_rpm,
        m_ice,
        p_ice: m_ice * n_ice_rpm * std::f64::consts::PI / 30.0,
        u_f,
        w_f,
        lambda: 1.0 / phi,
        phi,
        m_fric: cyl_sig.m_fric,
        m_pump: cyl_sig.m_pump,
        m_ig: cyl_sig.m_ig,
        bmep: cyl_sig.bmep,
        imep: cyl_sig.imep,
        pmep: cyl_sig.pmep,
        fmep: cyl_sig.fmep,
        gamma_cyl: cyl_sig.gamma,
        eta_otto: cyl_sig.eta_otto,
        eta_inj: cyl_sig.eta_cal,
        eta_ig: cyl_sig.eta_ig,
        p_em,
        t_em,
        t_e,
        w_tc,
        n_t: w_tc * 30.0 / std::f64::consts::PI / 1.0e3,
        eta_tm: turb.eta_tm,
        w_wg,
        u_wg,
        w_t: turb.w_t,
        t_turb: turb.t_t,
        t_exhaust: t_ats,
        p_turb_eta_tm: turb.p_t_eta_tm,
        w_delta: turb.w_t + w_wg - w_f,
        pi_c: p_c / p.p_amb,
        w_c: comp.w_c,
        eta_c: comp.eta_c,
        t_c: comp.t_out,
        pwr_c: comp.p_c,
    };

    Output {
        dx,
        constraints,
        signals,
    }
}

/// The LiU Diesel 2 model as an [`esim_solve::OdeSystem`] of dimension 4.
///
/// The state is `[p_c, p_im, p_em, w_tc]` (Pa, Pa, Pa, rad/s); the right-hand
/// side is [`evaluate`]'s `dx`. The engine speed is held constant at
/// `n_ice_rpm` (rpm) (the model has no crank dynamics).
#[derive(Debug, Clone)]
pub struct LiuDiesel2 {
    /// Engine parameters.
    pub params: Params,
    /// Control inputs.
    pub inputs: Inputs,
    /// Engine speed (rpm).
    pub n_ice_rpm: f64,
}

impl esim_solve::OdeSystem for LiuDiesel2 {
    fn dim(&self) -> usize {
        4
    }

    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        debug_assert_eq!(y.len(), 4, "rhs called with a state of the wrong length");
        debug_assert_eq!(dydt.len(), 4, "rhs called with a dydt of the wrong length");
        let Some(x) = y.first_chunk::<4>() else {
            dydt.fill(f64::NAN);
            return;
        };
        let out = evaluate(x, &self.inputs, self.n_ice_rpm, &self.params);
        if let Some(dst) = dydt.first_chunk_mut::<4>() {
            *dst = out.dx;
        }
    }
}
