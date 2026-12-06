//! The periodic cycle of one cylinder at imposed speed and fixed boundaries (crank-angle
//! design, Section 8): the cycle averages the mean-value level is compared with, and the
//! level from which its cylinder maps are generated.
//!
//! With identical cylinders, fixed manifold states and imposed speed, the cylinders of a
//! bank run the same cycle shifted by their firing angles, so one cylinder gives the
//! bank's averages: multiply the per-cycle quantities by `z ω / (4π)`.

use std::f64::consts::PI;

use crate::cylinder::{Bank, CylinderFaults, Env, Latch, NS, ix};
use crate::error::CycleError;
use crate::rk4::Rk4;

/// The specification of a steady cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SteadySpec {
    /// Imposed crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Combustion quantity per cycle: fuel (kg) or heat (J).
    pub q: f64,
    /// Boundaries, walls and fuel.
    pub env: Env,
    /// Cylinder faults.
    pub faults: CylinderFaults,
    /// Step (crank degrees); the cycle has `round(720 / step)` steps.
    pub step_deg: f64,
    /// Relative change of the cycle averages between two cycles below which the cycle
    /// is periodic.
    pub tol: f64,
    /// Cycle cap.
    pub max_cycles: usize,
}

/// Integrals and extremes of one cycle of one cylinder, from firing top dead centre to
/// the next.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CycleStats {
    /// Intake-valve mass into the cylinder (kg).
    pub m_iv_kg: f64,
    /// Intake-valve burned mass (kg).
    pub mb_iv_kg: f64,
    /// Intake-valve enthalpy (J).
    pub h_iv_j: f64,
    /// Exhaust-valve mass out of the cylinder (kg).
    pub m_ev_kg: f64,
    /// Exhaust-valve burned mass out (kg).
    pub mb_ev_kg: f64,
    /// Exhaust-valve enthalpy out (J).
    pub h_ev_j: f64,
    /// Blow-by mass out (kg).
    pub m_bb_kg: f64,
    /// Blow-by enthalpy out (J).
    pub h_bb_j: f64,
    /// Wall heat out of the gas (J).
    pub q_wall_j: f64,
    /// Net indicated work `∮ p dV` (J).
    pub w_net_j: f64,
    /// Gross indicated work over compression and expansion (J).
    pub w_gross_j: f64,
    /// Burned fuel (kg).
    pub fuel_kg: f64,
    /// Fuel energy into the gas (J).
    pub fuel_e_j: f64,
    /// Change of the charge mass over the cycle (kg).
    pub dm_kg: f64,
    /// Change of the burned mass (kg).
    pub dmb_kg: f64,
    /// Change of the internal energy (J).
    pub du_j: f64,
    /// Peak pressure (Pa).
    pub p_max_pa: f64,
    /// Angle of the peak pressure (deg after firing top dead centre).
    pub theta_p_max_deg: f64,
    /// Peak temperature (K).
    pub t_max_k: f64,
}

impl CycleStats {
    /// Residual of the mass balance (kg): change minus integrated flows.
    #[must_use]
    pub fn mass_residual_kg(&self) -> f64 {
        self.dm_kg - (self.m_iv_kg - self.m_ev_kg - self.m_bb_kg + self.fuel_kg)
    }

    /// Residual of the energy balance (J).
    #[must_use]
    pub fn energy_residual_j(&self) -> f64 {
        self.du_j
            - (self.h_iv_j - self.h_ev_j - self.h_bb_j + self.fuel_e_j
                - self.q_wall_j
                - self.w_net_j)
    }
}

/// A periodic cycle.
#[derive(Clone, Debug, PartialEq)]
pub struct SteadyCycle {
    /// The last cycle.
    pub stats: CycleStats,
    /// The latch of the last combustion.
    pub latch: Latch,
    /// Cycles run.
    pub cycles: usize,
    /// Relative change of the last cycle against the one before.
    pub change: f64,
    /// Charge `(m, m_b, U)` at firing top dead centre at the end of the last cycle.
    pub state0: [f64; 3],
    /// Temperature at that state (K).
    pub t0_k: f64,
    /// Pressure trace of the last cycle when requested: `(θ deg, p Pa, T K, V m^3)` at
    /// every step start.
    pub trace: Vec<[f64; 4]>,
}

fn change(a: &CycleStats, b: &CycleStats) -> f64 {
    let rel = |x: f64, y: f64, s: f64| (x - y).abs() / s;
    let s_m = a.m_iv_kg.abs().max(a.m_ev_kg.abs()).max(1e-12);
    let s_e = a
        .fuel_e_j
        .abs()
        .max(a.h_ev_j.abs())
        .max(a.w_net_j.abs())
        .max(1e-9);
    rel(a.m_iv_kg, b.m_iv_kg, s_m)
        .max(rel(a.m_ev_kg, b.m_ev_kg, s_m))
        .max(rel(a.w_net_j, b.w_net_j, s_e))
        .max(rel(a.q_wall_j, b.q_wall_j, s_e))
        .max(rel(a.h_ev_j, b.h_ev_j, s_e))
}

/// Runs cycles of one cylinder of `bank` at `spec` until the cycle averages change by
/// less than `spec.tol` (relative) from one cycle to the next. A previous solution
/// `warm` starts the run from its state; otherwise the cylinder starts at firing top
/// dead centre with the intake gas compressed polytropically (exponent `n_c`) and burns
/// from its second cycle on.
/// `trace` records the last cycle's pressure trace.
///
/// # Errors
///
/// [`CycleError::NotPeriodic`] after `spec.max_cycles`; errors of the right-hand side.
pub fn steady_cycle(
    bank: &Bank,
    spec: &SteadySpec,
    warm: Option<&SteadyCycle>,
    trace: bool,
) -> Result<SteadyCycle, CycleError> {
    let omega = spec.omega_rad_per_s;
    if !(omega.is_finite() && omega > 0.0) {
        return Err(CycleError::InvalidInput {
            name: "omega_rad_per_s",
            value: omega,
        });
    }
    if !(spec.step_deg.is_finite() && spec.step_deg > 0.0) {
        return Err(CycleError::InvalidInput {
            name: "step_deg",
            value: spec.step_deg,
        });
    }
    let env = &spec.env;
    let mut y = [0.0; NS];
    let (mut latch, mut t_k) = match warm {
        Some(w) => {
            y[..3].copy_from_slice(&w.state0);
            (w.latch, w.t0_k)
        }
        None => {
            // Intake gas compressed polytropically to firing top dead centre.
            let r_c = bank.params().geometry.r_c;
            let n_c = bank.params().n_c;
            let mut top = env.im;
            top.p_pa *= libm::pow(r_c, n_c);
            top.t_k *= libm::pow(r_c, n_c - 1.0);
            bank.fill(&mut y, &top, 0.0);
            let l = bank.latch(0, &y, 0.0, omega, 0.0, env, top.t_k)?;
            (l, top.t_k)
        }
    };
    let ivc = bank.intake_valve().close_rad();
    let n_steps = (720.0 / spec.step_deg).round().max(1.0) as usize;
    let dth = 4.0 * PI / n_steps as f64;
    let h = dth / omega;
    let mut rk = Rk4::new(NS);
    let mut prev: Option<CycleStats> = None;
    let mut tr = Vec::new();
    let mut cycles = 0;
    let mut chg = f64::INFINITY;
    let q_cyl = spec.q * spec.faults.fuel_factor;
    loop {
        cycles += 1;
        let y0 = [y[ix::M], y[ix::MB], y[ix::U]];
        y[3..].fill(0.0);
        let mut st = CycleStats::default();
        tr.clear();
        for k in 0..n_steps {
            let th0 = k as f64 * dth;
            let (p, t, v, _) = bank.charge(0, &y, th0, t_k)?;
            t_k = t;
            if p > st.p_max_pa {
                st.p_max_pa = p;
                st.theta_p_max_deg = th0.to_degrees();
            }
            st.t_max_k = st.t_max_k.max(t);
            if trace {
                tr.push([th0.to_degrees(), p, t, v]);
            }
            let w0 = y[ix::W_P];
            let guess = t;
            let l = latch;
            rk.step(&mut y, h, |stage, ys, d| {
                let th = th0
                    + match stage {
                        0 => 0.0,
                        3 => dth,
                        _ => 0.5 * dth,
                    };
                bank.rates(0, ys, th, omega, &l, &spec.faults, env, guess, d)
                    .map(|_| ())
            })?;
            if Bank::in_gross_strokes(th0 + 0.5 * dth) {
                st.w_gross_j += y[ix::W_P] - w0;
            }
            if Bank::passes(th0, dth, ivc) {
                let th1 = (k + 1) as f64 * dth;
                latch = bank.latch(0, &y, th1, omega, q_cyl, env, t_k)?;
            }
        }
        st.m_iv_kg = y[ix::M_IV];
        st.mb_iv_kg = y[ix::MB_IV];
        st.h_iv_j = y[ix::H_IV];
        st.m_ev_kg = -y[ix::M_EV];
        st.mb_ev_kg = -y[ix::MB_EV];
        st.h_ev_j = -y[ix::H_EV];
        st.m_bb_kg = y[ix::M_BB];
        st.h_bb_j = y[ix::H_BB];
        st.q_wall_j = y[ix::Q_W];
        st.w_net_j = y[ix::W_P];
        st.fuel_kg = y[ix::M_F];
        st.fuel_e_j = y[ix::E_F];
        st.dm_kg = y[ix::M] - y0[0];
        st.dmb_kg = y[ix::MB] - y0[1];
        st.du_j = y[ix::U] - y0[2];
        if let Some(pv) = &prev {
            chg = change(&st, pv);
        }
        let done = chg < spec.tol && cycles >= 3;
        if done || cycles >= spec.max_cycles {
            if !done {
                return Err(CycleError::NotPeriodic {
                    cycles,
                    change: chg,
                });
            }
            let (_, t0, _, _) = bank.charge(0, &y, 0.0, t_k)?;
            return Ok(SteadyCycle {
                stats: st,
                latch,
                cycles,
                change: chg,
                state0: [y[ix::M], y[ix::MB], y[ix::U]],
                t0_k: t0,
                trace: tr,
            });
        }
        prev = Some(st);
    }
}
