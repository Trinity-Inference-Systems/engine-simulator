//! The multi-cylinder engine at the crank-angle level: the cylinders of a bank on one
//! crankshaft with its firing order, integrated in time over the controller's tick with
//! fixed substeps of at most a set crank angle (crank-angle design, Sections 6 and 7).
//!
//! The crankshaft carries a constant inertia `J_0` and the reciprocating masses `m_r`
//! of the pistons, so its inertia varies with crank angle:
//!
//! ```text
//! J(θ)      = J_0 + J_load + Σ m_r (ds_i/dθ)²
//! J(θ) dω/dt = Σ (p_i − p_cc) A_p ds_i/dθ − Tq_f − Tq_acc − Tq_load − ½ J'(θ) ω²
//! ```
//!
//! `J_0` is set so that the cycle mean of `J(θ)` equals the mean-value crank inertia
//! (K15): both levels share one inertia. The friction torque is the friction model's
//! mean effective pressure at the peak pressure of the last completed cycles, the
//! accessory and load torques those of the mean-value crankshaft (M1). The kinetic
//! energy `½ J(θ) ω²` closes with the integrated crank, friction, accessory and load
//! work.
//!
//! The manifold states, fuel command, temperatures and loads are held over the tick;
//! the tick returns the integrals of every flow across the bank's boundary, which the
//! mean-value air path books as held streams (plant assembly, cylinder edge).

use std::f64::consts::PI;

use esim_plant::{Friction, FrictionWear, GasPoint};
use libm::tanh;

use crate::cylinder::{Bank, BankParams, CylinderFaults, Env, Latch, NS, ix};
use crate::error::CycleError;
use crate::rk4::Rk4;
use crate::steady::SteadyCycle;
use crate::valve::{CYCLE_RAD, wrap_cycle};

/// Global entries after the cylinder blocks: crank angle, speed, and the integrated
/// crank-side gas work, friction, accessory and load work.
const G_TH: usize = 0;
const G_OM: usize = 1;
const G_WC: usize = 2;
const G_WF: usize = 3;
const G_WA: usize = 4;
const G_WL: usize = 5;
const NG: usize = 6;

/// Capacity of the substep knot record of one tick.
pub const KNOT_CAPACITY: usize = 1024;

/// Crank mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrankMode {
    /// Speed held at its value (rad/s): steady points and the speed-imposed bench.
    Imposed,
    /// Speed from the crank equation.
    Free,
}

/// Parameters of the engine.
#[derive(Clone, Debug, PartialEq)]
pub struct EngineParams {
    /// The cylinder bank.
    pub bank: BankParams,
    /// Firing top dead centre of each cylinder (crank degrees of the cycle), by cylinder
    /// number: cylinder 1 at 0.
    pub tdc_deg: Vec<f64>,
    /// Mean engine inertia (kg m^2), the mean-value crank's (K15).
    pub j_engine_kg_m2: f64,
    /// Reciprocating mass per cylinder (kg), (C10).
    pub m_rec_kg: f64,
    /// Standstill regularization speed `ω_ε` (rad/s), (K17).
    pub omega_eps_rad_per_s: f64,
    /// Friction model, the mean-value crank's.
    pub friction: Friction,
    /// Largest substep (crank degrees), (C11).
    pub step_deg: f64,
}

/// Inputs held over one tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TickInputs {
    /// Intake manifold state.
    pub im: GasPoint,
    /// Exhaust manifold state.
    pub em: GasPoint,
    /// Crankcase gas (fresh air at the crankcase pressure).
    pub cc: GasPoint,
    /// Delivered fuel per cylinder and cycle (kg), before the per-cylinder fault factors.
    pub q_fuel_kg: f64,
    /// Metal temperature for the wall heat (K).
    pub t_metal_k: f64,
    /// Oil temperature for friction (K).
    pub t_oil_k: f64,
    /// Fuel temperature (K).
    pub t_fuel_k: f64,
    /// Start-of-injection timing shift relative to nominal SOI (crank degrees, positive = retarded).
    pub dtheta_soi_deg: f64,
    /// Load torque (N m).
    pub load_torque_n_m: f64,
    /// Load inertia (kg m^2).
    pub j_load_kg_m2: f64,
    /// Accessory power (W).
    pub p_acc_w: f64,
    /// Friction degradation hooks.
    pub friction_wear: FrictionWear,
    /// Combustion degradation added to `a_c`.
    pub a_c_wear: f64,
}

/// Mass, burned mass and energy of a flow over a tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flux {
    /// Mass (kg).
    pub m_kg: f64,
    /// Burned-gas mass (kg).
    pub mb_kg: f64,
    /// Energy (J): enthalpy for streams, internal energy for storage.
    pub e_j: f64,
}

/// The integrals of one tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TickTotals {
    /// Tick length (s).
    pub dt_s: f64,
    /// From the intake manifold into the cylinders.
    pub intake: Flux,
    /// From the cylinders into the exhaust manifold.
    pub exhaust: Flux,
    /// From the cylinders to the crankcase.
    pub blowby: Flux,
    /// Change of the cylinder contents.
    pub storage: Flux,
    /// Burned fuel (kg).
    pub fuel_kg: f64,
    /// Fuel energy into the gas (J), (E3).
    pub fuel_e_j: f64,
    /// Wall heat out of the gas (J).
    pub q_wall_j: f64,
    /// Piston work `Σ ∫ p dV` (J).
    pub w_piston_j: f64,
    /// Crank-side gas work `Σ ∫ (p − p_cc) dV` (J).
    pub w_crank_j: f64,
    /// Friction work (J).
    pub w_fric_j: f64,
    /// Accessory work (J).
    pub w_acc_j: f64,
    /// Load work (J).
    pub w_load_j: f64,
    /// Kinetic energy `½ J(θ) ω²` at the start (J).
    pub ke_start_j: f64,
    /// Kinetic energy at the end (J).
    pub ke_end_j: f64,
    /// Crank angle at the start (rad, in [0, 4π)).
    pub theta_start_rad: f64,
    /// Crank angle advanced over the tick (rad).
    pub theta_advance_rad: f64,
    /// Speed at the start (rad/s).
    pub omega_start: f64,
    /// Speed at the end (rad/s).
    pub omega_end: f64,
    /// Highest cylinder pressure at a substep boundary (Pa).
    pub p_max_pa: f64,
}

/// Per-cylinder results of the last completed cycle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CylinderCycle {
    /// Net indicated work (J).
    pub w_net_j: f64,
    /// Gross indicated work (J).
    pub w_gross_j: f64,
    /// Wall heat (J).
    pub q_wall_j: f64,
    /// Burned fuel (kg).
    pub fuel_kg: f64,
    /// Net intake-valve mass into the cylinder (kg).
    pub m_in_kg: f64,
    /// Net intake-valve burned mass into the cylinder (kg).
    pub mb_in_kg: f64,
    /// Peak pressure (Pa).
    pub p_max_pa: f64,
    /// Whether a full cycle has completed.
    pub complete: bool,
}

/// One cylinder of the engine.
#[derive(Clone, Copy, Debug)]
struct Cyl {
    tdc_rad: f64,
    latch: Latch,
    faults: CylinderFaults,
    t_k: f64,
    acc: CylinderCycle,
    last: CylinderCycle,
}

/// The engine.
#[derive(Clone, Debug)]
pub struct CaEngine {
    bank: Bank,
    cyl: Vec<Cyl>,
    y: Vec<f64>,
    y_prev: Vec<f64>,
    rk: Rk4,
    j0: f64,
    m_rec: f64,
    omega_eps: f64,
    friction: Friction,
    v_d: f64,
    step_rad: f64,
    mode: CrankMode,
    t_s: f64,
    p_max_hold: f64,
    knots: Vec<[f64; 3]>,
    ivc_rad: f64,
}

impl CaEngine {
    /// The engine of `p`, at crank angle `theta` (rad) and speed `omega` (rad/s), with
    /// every cylinder at the steady cycle `start` shifted to its own phase (or, without
    /// one, full of the intake gas of `x` at its volume and no combustion latched).
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidParameter`] for invalid parameters; errors of the latch.
    pub fn new(
        p: &EngineParams,
        mode: CrankMode,
        theta: f64,
        omega: f64,
        x: &TickInputs,
        start: Option<&SteadyCycle>,
    ) -> Result<Self, CycleError> {
        let bank = Bank::new(p.bank)?;
        let n = p.tdc_deg.len();
        if n == 0 || n != p.bank.geometry.n_cyl as usize {
            return Err(CycleError::InvalidParameter {
                name: "tdc_deg",
                value: n as f64,
            });
        }
        for (name, v) in [
            ("j_engine_kg_m2", p.j_engine_kg_m2),
            ("m_rec_kg", p.m_rec_kg),
            ("step_deg", p.step_deg),
            ("omega_eps_rad_per_s", p.omega_eps_rad_per_s),
        ] {
            if !(v.is_finite() && v >= 0.0) {
                return Err(CycleError::InvalidParameter { name, value: v });
            }
        }
        if p.step_deg <= 0.0 {
            return Err(CycleError::InvalidParameter {
                name: "step_deg",
                value: p.step_deg,
            });
        }
        if !theta.is_finite() {
            return Err(CycleError::InvalidInput {
                name: "theta",
                value: theta,
            });
        }
        if !omega.is_finite() || (start.is_some() && omega <= 0.0) {
            return Err(CycleError::InvalidInput {
                name: "omega",
                value: omega,
            });
        }
        let kin = *bank.kinematics();
        let j0 = p.j_engine_kg_m2 - n as f64 * p.m_rec_kg * kin.mean_ds2_m2();
        if j0 <= 0.0 {
            return Err(CycleError::InvalidParameter {
                name: "j_engine_kg_m2",
                value: p.j_engine_kg_m2,
            });
        }
        let env = env_of(x);
        let mut y = vec![0.0; n * NS + NG];
        let mut cyl = Vec::with_capacity(n);
        for (i, &tdc) in p.tdc_deg.iter().enumerate() {
            let tdc_rad = wrap_cycle(tdc.to_radians());
            let local = wrap_cycle(theta - tdc_rad);
            let blk = &mut y[i * NS..(i + 1) * NS];
            let (latch, t_k) = match start {
                Some(s) => {
                    blk.fill(0.0);
                    // The steady state at firing top dead centre, advanced to `local` by
                    // a closed-form-free route: run the single cylinder to that angle.
                    let (st, t) = advance_single(&bank, s, local, omega, &env, x.q_fuel_kg)?;
                    blk[..3].copy_from_slice(&st.0);
                    (st.1, t)
                }
                None => {
                    bank.fill(blk, &env.im, local);
                    let l = bank.latch(i, blk, local, omega, 0.0, &env, env.im.t_k)?;
                    (l, env.im.t_k)
                }
            };
            cyl.push(Cyl {
                tdc_rad,
                latch,
                faults: CylinderFaults::default(),
                t_k,
                acc: CylinderCycle::default(),
                last: CylinderCycle::default(),
            });
        }
        let g = n * NS;
        y[g + G_TH] = wrap_cycle(theta);
        y[g + G_OM] = omega;
        let p_max_hold = start.map_or(
            x.im.p_pa * libm::pow(p.bank.geometry.r_c, p.bank.n_c),
            |s| s.stats.p_max_pa,
        );
        Ok(Self {
            ivc_rad: bank.intake_valve().close_rad(),
            bank,
            cyl,
            y_prev: y.clone(),
            rk: Rk4::new(y.len()),
            y,
            j0,
            m_rec: p.m_rec_kg,
            omega_eps: p.omega_eps_rad_per_s,
            friction: p.friction,
            v_d: p.bank.geometry.v_d_m3(),
            step_rad: p.step_deg.to_radians(),
            mode,
            t_s: 0.0,
            p_max_hold,
            knots: Vec::with_capacity(KNOT_CAPACITY),
        })
    }

    /// The bank.
    #[must_use]
    pub fn bank(&self) -> &Bank {
        &self.bank
    }

    /// Number of cylinders.
    #[must_use]
    pub fn n_cyl(&self) -> usize {
        self.cyl.len()
    }

    /// Crank angle (rad, in [0, 4π)): 0 at firing top dead centre of cylinder 1.
    #[must_use]
    pub fn theta(&self) -> f64 {
        self.y[self.cyl.len() * NS + G_TH]
    }

    /// Crank speed (rad/s).
    #[must_use]
    pub fn omega(&self) -> f64 {
        self.y[self.cyl.len() * NS + G_OM]
    }

    /// Crank mode.
    #[must_use]
    pub fn mode(&self) -> CrankMode {
        self.mode
    }

    /// Simulated time (s).
    #[must_use]
    pub fn t_s(&self) -> f64 {
        self.t_s
    }

    /// Faults of cylinder `i` (0-based).
    #[must_use]
    pub fn faults(&self, i: usize) -> CylinderFaults {
        self.cyl[i].faults
    }

    /// Sets the faults of cylinder `i` (0-based), effective from the next tick.
    pub fn set_faults(&mut self, i: usize, f: CylinderFaults) {
        self.cyl[i].faults = f;
    }

    /// Fuel-air equivalence ratio and fresh-air intake per cylinder and cycle (kg) over
    /// the cylinders' last completed cycles; `(0, 0)` before any cycle completes.
    #[must_use]
    pub fn last_phi_air(&self) -> (f64, f64) {
        let (mut fuel, mut air, mut n) = (0.0, 0.0, 0.0);
        for c in self.cyl.iter().filter(|c| c.last.complete) {
            fuel += c.last.fuel_kg;
            air += c.last.m_in_kg - c.last.mb_in_kg;
            n += 1.0;
        }
        if n == 0.0 || air <= 0.0 {
            return (0.0, 0.0);
        }
        (self.bank.params().gas.afr_stoich() * fuel / air, air / n)
    }

    /// Gross and net indicated mean effective pressure (Pa) averaged over the cylinders'
    /// last completed cycles; zero before any cycle completes.
    #[must_use]
    pub fn last_imep_pa(&self) -> (f64, f64) {
        let done: Vec<&CylinderCycle> = self
            .cyl
            .iter()
            .map(|c| &c.last)
            .filter(|l| l.complete)
            .collect();
        if done.is_empty() {
            return (0.0, 0.0);
        }
        let v_s = self.bank.kinematics().v_s_m3 * done.len() as f64;
        (
            done.iter().map(|l| l.w_gross_j).sum::<f64>() / v_s,
            done.iter().map(|l| l.w_net_j).sum::<f64>() / v_s,
        )
    }

    /// The latch of cylinder `i`.
    #[must_use]
    pub fn latch(&self, i: usize) -> Latch {
        self.cyl[i].latch
    }

    /// The substep knots `(t s, θ rad unwrapped from the tick start, ω rad/s)` of the
    /// last tick, its start included.
    #[must_use]
    pub fn knots(&self) -> &[[f64; 3]] {
        &self.knots
    }

    /// Crank inertia `J(θ)` and `dJ/dθ` at crank angle `theta`, load inertia excluded.
    #[must_use]
    pub fn inertia(&self, theta: f64) -> (f64, f64) {
        let kin = self.bank.kinematics();
        let mut j = self.j0;
        let mut dj = 0.0;
        for c in &self.cyl {
            let tr = kin.travel(wrap_cycle(theta - c.tdc_rad));
            j += self.m_rec * tr.ds_m * tr.ds_m;
            dj += 2.0 * self.m_rec * tr.ds_m * tr.d2s_m;
        }
        (j, dj)
    }

    /// Advances the engine over one tick of `dt` (s) with the inputs `x` held, in
    /// `ceil(ω dt / Δθ_max)` equal substeps, and returns the tick's integrals.
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidInput`] for a non-positive tick or invalid inputs; errors of
    /// the right-hand side and the latches. The state is that of the failed substep's
    /// start.
    pub fn step(&mut self, dt: f64, x: &TickInputs) -> Result<TickTotals, CycleError> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(CycleError::InvalidInput {
                name: "dt",
                value: dt,
            });
        }
        for (name, v) in [
            ("im.p_pa", x.im.p_pa),
            ("im.t_k", x.im.t_k),
            ("em.p_pa", x.em.p_pa),
            ("em.t_k", x.em.t_k),
            ("cc.p_pa", x.cc.p_pa),
            ("cc.t_k", x.cc.t_k),
            ("t_metal_k", x.t_metal_k),
            ("t_oil_k", x.t_oil_k),
            ("t_fuel_k", x.t_fuel_k),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(CycleError::InvalidInput { name, value: v });
            }
        }
        for (name, f) in [("im.f", x.im.f), ("em.f", x.em.f), ("cc.f", x.cc.f)] {
            if !(f.is_finite() && (0.0..=1.0).contains(&f)) {
                return Err(CycleError::InvalidInput { name, value: f });
            }
        }
        if !(x.j_load_kg_m2.is_finite() && self.j0 + x.j_load_kg_m2 > 0.0) {
            return Err(CycleError::InvalidInput {
                name: "j_load_kg_m2",
                value: x.j_load_kg_m2,
            });
        }
        for (name, v) in [
            ("load_torque_n_m", x.load_torque_n_m),
            ("p_acc_w", x.p_acc_w),
            ("dtheta_soi_deg", x.dtheta_soi_deg),
            ("a_c_wear", x.a_c_wear),
        ] {
            if !v.is_finite() {
                return Err(CycleError::InvalidInput { name, value: v });
            }
        }
        if !(x.q_fuel_kg.is_finite() && x.q_fuel_kg >= 0.0) {
            return Err(CycleError::InvalidInput {
                name: "q_fuel_kg",
                value: x.q_fuel_kg,
            });
        }
        let env = env_of(x);
        let n = self.cyl.len();
        let g = n * NS;
        // Integrals restart each tick.
        for i in 0..n {
            self.y[i * NS + 3..(i + 1) * NS].fill(0.0);
        }
        for k in [G_WC, G_WF, G_WA, G_WL] {
            self.y[g + k] = 0.0;
        }
        let theta_start = self.y[g + G_TH];
        let omega_start = self.y[g + G_OM];
        let mut tot = TickTotals {
            dt_s: dt,
            theta_start_rad: theta_start,
            omega_start,
            ke_start_j: self.kinetic_energy(x.j_load_kg_m2),
            ..TickTotals::default()
        };
        let mut store0 = Flux::default();
        for i in 0..n {
            store0.m_kg += self.y[i * NS + ix::M];
            store0.mb_kg += self.y[i * NS + ix::MB];
            store0.e_j += self.y[i * NS + ix::U];
        }
        // Ensure at least a 0.2 ms substep when accelerating from standstill in Free mode
        // so starter/compression dynamics never take a giant single-tick RK4 step.
        let min_free_sub = if self.mode == CrankMode::Free {
            (dt / 2.0e-4).ceil().max(1.0)
        } else {
            1.0
        };
        let n_sub = (omega_start.abs() * dt / self.step_rad)
            .ceil()
            .max(min_free_sub) as usize;
        let h = dt / n_sub as f64;
        self.knots.clear();
        self.knots.push([self.t_s, 0.0, omega_start]);
        let mut advance = 0.0;
        for _ in 0..n_sub {
            // Temperature guesses from the substep start.
            for i in 0..n {
                let c = self.cyl[i];
                let local = wrap_cycle(self.y[g + G_TH] - c.tdc_rad);
                let (p, t, _, _) =
                    self.bank
                        .charge(i, &self.y[i * NS..(i + 1) * NS], local, c.t_k)?;
                self.cyl[i].t_k = t;
                tot.p_max_pa = tot.p_max_pa.max(p);
                let a = &mut self.cyl[i].acc;
                a.p_max_pa = a.p_max_pa.max(p);
            }
            self.y_prev.copy_from_slice(&self.y);
            let omega_now = self.y[g + G_OM];
            let fmep = self.friction.fmep_pa(
                omega_now.abs() * 30.0 / PI,
                self.p_max_hold,
                x.q_fuel_kg,
                x.t_oil_k,
                &x.friction_wear,
            );
            let ctx = Ctx {
                bank: &self.bank,
                cyl: &self.cyl,
                env: &env,
                x,
                j0: self.j0 + x.j_load_kg_m2,
                m_rec: self.m_rec,
                omega_eps: self.omega_eps,
                tq_f_per_s: self.v_d / (4.0 * PI) * fmep,
                mode: self.mode,
            };
            if let Err(e) = self.rk.step(&mut self.y, h, |_, ys, d| ctx.rates(ys, d)) {
                self.y.copy_from_slice(&self.y_prev);
                return Err(e);
            }
            let d_th = self.y[g + G_TH] - self.y_prev[g + G_TH];
            // Validate all cylinder states and precompute any IVC latches before mutating
            // self.t_s or per-cylinder accumulators, preserving rollback-on-error.
            let mut new_latches: Vec<(usize, Latch)> = Vec::new();
            for i in 0..n {
                if let Err(e) = self.check(i) {
                    self.y.copy_from_slice(&self.y_prev);
                    return Err(e);
                }
                let local0 = wrap_cycle(self.y_prev[g + G_TH] - self.cyl[i].tdc_rad);
                if d_th > 0.0 && Bank::passes(local0, d_th, self.ivc_rad) {
                    let local1 = wrap_cycle(local0 + d_th);
                    let q = x.q_fuel_kg * self.cyl[i].faults.fuel_factor;
                    let blk = &self.y[i * NS..(i + 1) * NS];
                    let omega_end = self.y[g + G_OM];
                    let t_guess = self.cyl[i].t_k;
                    match self.bank.latch(i, blk, local1, omega_end, q, &env, t_guess) {
                        Ok(latch) => new_latches.push((i, latch)),
                        Err(e) => {
                            self.y.copy_from_slice(&self.y_prev);
                            return Err(e);
                        }
                    }
                }
            }
            self.t_s += h;
            advance += d_th;
            for (i, latch) in new_latches {
                self.cyl[i].latch = latch;
            }
            for i in 0..n {
                let local0 = wrap_cycle(self.y_prev[g + G_TH] - self.cyl[i].tdc_rad);
                let dw = self.y[i * NS + ix::W_P] - self.y_prev[i * NS + ix::W_P];
                let c = &mut self.cyl[i];
                c.acc.w_net_j += dw;
                if Bank::in_gross_strokes(local0 + 0.5 * d_th) {
                    c.acc.w_gross_j += dw;
                }
                c.acc.q_wall_j += self.y[i * NS + ix::Q_W] - self.y_prev[i * NS + ix::Q_W];
                c.acc.fuel_kg += self.y[i * NS + ix::M_F] - self.y_prev[i * NS + ix::M_F];
                c.acc.m_in_kg += self.y[i * NS + ix::M_IV] - self.y_prev[i * NS + ix::M_IV];
                c.acc.mb_in_kg += self.y[i * NS + ix::MB_IV] - self.y_prev[i * NS + ix::MB_IV];
                if d_th > 0.0 && Bank::passes(local0, d_th, 0.0) {
                    c.last = CylinderCycle {
                        complete: true,
                        ..c.acc
                    };
                    c.acc = CylinderCycle::default();
                }
            }
            if let Some(pm) = self
                .cyl
                .iter()
                .filter(|c| c.last.complete)
                .map(|c| c.last.p_max_pa)
                .reduce(f64::max)
            {
                self.p_max_hold = pm;
            }
            // Keep the angle in one cycle.
            if self.y[g + G_TH] >= CYCLE_RAD {
                self.y[g + G_TH] -= CYCLE_RAD;
            } else if self.y[g + G_TH] < 0.0 {
                self.y[g + G_TH] += CYCLE_RAD;
            }
            if self.knots.len() < KNOT_CAPACITY {
                self.knots.push([self.t_s, advance, self.y[g + G_OM]]);
            }
        }
        for i in 0..n {
            let b = i * NS;
            tot.intake.m_kg += self.y[b + ix::M_IV];
            tot.intake.mb_kg += self.y[b + ix::MB_IV];
            tot.intake.e_j += self.y[b + ix::H_IV];
            tot.exhaust.m_kg -= self.y[b + ix::M_EV];
            tot.exhaust.mb_kg -= self.y[b + ix::MB_EV];
            tot.exhaust.e_j -= self.y[b + ix::H_EV];
            tot.blowby.m_kg += self.y[b + ix::M_BB];
            tot.blowby.mb_kg += self.y[b + ix::MB_BB];
            tot.blowby.e_j += self.y[b + ix::H_BB];
            tot.storage.m_kg += self.y[b + ix::M];
            tot.storage.mb_kg += self.y[b + ix::MB];
            tot.storage.e_j += self.y[b + ix::U];
            tot.q_wall_j += self.y[b + ix::Q_W];
            tot.w_piston_j += self.y[b + ix::W_P];
            tot.fuel_kg += self.y[b + ix::M_F];
            tot.fuel_e_j += self.y[b + ix::E_F];
        }
        tot.storage.m_kg -= store0.m_kg;
        tot.storage.mb_kg -= store0.mb_kg;
        tot.storage.e_j -= store0.e_j;
        tot.w_crank_j = self.y[g + G_WC];
        tot.w_fric_j = self.y[g + G_WF];
        tot.w_acc_j = self.y[g + G_WA];
        tot.w_load_j = self.y[g + G_WL];
        tot.theta_advance_rad = advance;
        tot.omega_end = self.y[g + G_OM];
        tot.ke_end_j = self.kinetic_energy(x.j_load_kg_m2);
        Ok(tot)
    }

    /// Kinetic energy `½ J(θ) ω²` (J) with load inertia `j_load`.
    #[must_use]
    pub fn kinetic_energy(&self, j_load: f64) -> f64 {
        let (j, _) = self.inertia(self.theta());
        0.5 * (j + j_load) * self.omega() * self.omega()
    }

    fn check(&self, i: usize) -> Result<(), CycleError> {
        let b = i * NS;
        let m = self.y[b + ix::M];
        if !(m.is_finite() && m > 0.0) {
            return Err(CycleError::InvalidState {
                cylinder: i,
                quantity: "mass",
                value: m,
            });
        }
        let f = self.y[b + ix::MB] / m;
        if !(-1e-9..=1.0 + 1e-9).contains(&f) {
            return Err(CycleError::InvalidState {
                cylinder: i,
                quantity: "burned fraction",
                value: f,
            });
        }
        if !self.y[b + ix::U].is_finite() {
            return Err(CycleError::InvalidState {
                cylinder: i,
                quantity: "internal energy",
                value: self.y[b + ix::U],
            });
        }
        Ok(())
    }
}

/// The cylinder environment of the tick inputs.
fn env_of(x: &TickInputs) -> Env {
    Env {
        im: x.im,
        em: x.em,
        cc: x.cc,
        t_wall_k: x.t_metal_k,
        t_fuel_k: x.t_fuel_k,
        dtheta_soi_deg: x.dtheta_soi_deg,
        a_c_wear: x.a_c_wear,
    }
}

/// Runs the single cylinder of a steady cycle from firing top dead centre to local angle
/// `local` (rad) and returns its charge, latch and temperature there; the latch of an
/// intake valve closing passed on the way uses `q`.
fn advance_single(
    bank: &Bank,
    s: &SteadyCycle,
    local: f64,
    omega: f64,
    env: &Env,
    q: f64,
) -> Result<(([f64; 3], Latch), f64), CycleError> {
    let mut y = [0.0; NS];
    y[..3].copy_from_slice(&s.state0);
    let mut latch = s.latch;
    let mut t = s.t0_k;
    if local <= 0.0 {
        return Ok(((s.state0, latch), t));
    }
    let n = (local.to_degrees() / 0.25).ceil().max(1.0) as usize;
    let dth = local / n as f64;
    let h = dth / omega;
    let mut rk = Rk4::new(NS);
    let faults = CylinderFaults::default();
    let ivc = bank.intake_valve().close_rad();
    for k in 0..n {
        let th0 = k as f64 * dth;
        let (_, tk, _, _) = bank.charge(0, &y, th0, t)?;
        t = tk;
        let l = latch;
        rk.step(&mut y, h, |stage, ys, d| {
            let th = th0
                + match stage {
                    0 => 0.0,
                    3 => dth,
                    _ => 0.5 * dth,
                };
            bank.rates(0, ys, th, omega, &l, &faults, env, t, d)
                .map(|_| ())
        })?;
        if Bank::passes(th0, dth, ivc) {
            latch = bank.latch(0, &y, th0 + dth, omega, q, env, t)?;
        }
    }
    let (_, tk, _, _) = bank.charge(0, &y, local, t)?;
    Ok((([y[ix::M], y[ix::MB], y[ix::U]], latch), tk))
}

/// The right-hand side of the engine for one stage.
struct Ctx<'a> {
    bank: &'a Bank,
    cyl: &'a [Cyl],
    env: &'a Env,
    x: &'a TickInputs,
    j0: f64,
    m_rec: f64,
    omega_eps: f64,
    tq_f_per_s: f64,
    mode: CrankMode,
}

impl Ctx<'_> {
    fn rates(&self, y: &[f64], d: &mut [f64]) -> Result<(), CycleError> {
        let n = self.cyl.len();
        let g = n * NS;
        let theta = y[g + G_TH];
        let omega = y[g + G_OM];
        let a_p = self.bank.kinematics().a_p_m2;
        let mut tq_gas = 0.0;
        let mut j = self.j0;
        let mut dj = 0.0;
        for (i, c) in self.cyl.iter().enumerate() {
            let local = wrap_cycle(theta - c.tdc_rad);
            let pt = self.bank.rates(
                i,
                &y[i * NS..(i + 1) * NS],
                local,
                omega,
                &c.latch,
                &c.faults,
                self.env,
                c.t_k,
                &mut d[i * NS..(i + 1) * NS],
            )?;
            tq_gas += (pt.p_pa - self.env.cc.p_pa) * a_p * pt.ds_m;
            j += self.m_rec * pt.ds_m * pt.ds_m;
            dj += 2.0 * self.m_rec * pt.ds_m * pt.d2s_m;
        }
        let s = tanh(omega / self.omega_eps);
        let tq_f = self.tq_f_per_s * s;
        let tq_acc = self.x.p_acc_w * omega / (omega * omega + self.omega_eps * self.omega_eps);
        let tq_load = self.x.load_torque_n_m;
        d[g + G_TH] = omega;
        d[g + G_OM] = match self.mode {
            CrankMode::Imposed => 0.0,
            CrankMode::Free => (tq_gas - tq_f - tq_acc - tq_load - 0.5 * dj * omega * omega) / j,
        };
        d[g + G_WC] = tq_gas * omega;
        d[g + G_WF] = tq_f * omega;
        d[g + G_WA] = tq_acc * omega;
        d[g + G_WL] = tq_load * omega;
        Ok(())
    }
}
