//! Invariant monitoring (design document section 8): the per-tick balance, range and
//! finiteness checks, the cumulative compensated totals, and the violation report that
//! holds the state when a check fails.
//!
//! The mass (M), burned-gas mass (B) and energy (E) balances close to a forward
//! rounding bound because every term passes through the ledger (design document section
//! 6.4); the shaft (K) and crank (C) energy balances and the thermal (T) balance carry
//! integration-error bounds. A violation stops the run and is reported with the full
//! state vectors, the held inputs and the temperature guesses of the tick, so the
//! failing tick can be replayed bit for bit. The monitor performs no allocation except
//! when it builds a violation report.

use std::fmt;

use esim_plant::ThermalNetwork;

use crate::airpath::AirPath;
use crate::held::HeldInputs;
use crate::ledger::SlotRole;

/// The f64 unit roundoff.
const EPS: f64 = 2.220446049250313e-16;

/// The kind of a violation (design document section 8.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViolationKind {
    /// Gas mass balance M.
    Mass,
    /// Burned-gas mass balance B.
    BurnedMass,
    /// Gas energy balance E.
    Energy,
    /// Turbocharger shaft energy balance K.
    ShaftEnergy,
    /// Crankshaft energy balance C.
    CrankEnergy,
    /// Thermal network energy balance T.
    ThermalEnergy,
    /// Cumulative mass balance drift.
    CumulativeMass,
    /// Cumulative burned-gas mass balance drift.
    CumulativeBurnedMass,
    /// Cumulative energy balance drift.
    CumulativeEnergy,
    /// A state or signal left its range, or a component rejected the state at the
    /// tick boundary.
    Range,
    /// A state, signal or derivative was not finite.
    NonFinite,
    /// A Newton iteration survived all step halvings without converging.
    Solver,
}

impl fmt::Display for ViolationKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Mass => "mass",
            Self::BurnedMass => "burned_mass",
            Self::Energy => "energy",
            Self::ShaftEnergy => "shaft_energy",
            Self::CrankEnergy => "crank_energy",
            Self::ThermalEnergy => "thermal_energy",
            Self::CumulativeMass => "cumulative_mass",
            Self::CumulativeBurnedMass => "cumulative_burned_mass",
            Self::CumulativeEnergy => "cumulative_energy",
            Self::Range => "range",
            Self::NonFinite => "non_finite",
            Self::Solver => "solver",
        })
    }
}

/// A violation report (design document section 8.2): where and why the run stopped, the
/// residual against its bound, and the full state that produced it.
///
/// Together with the plant it was produced from, the report reproduces the failing
/// tick on its own ([`crate::Simulation::replay_tick`]).
#[derive(Clone, Debug)]
pub struct ViolationReport {
    /// Kind of the violation.
    pub kind: ViolationKind,
    /// Tick index at which the violation was found.
    pub tick: u64,
    /// Time at the tick boundary (s).
    pub t_s: f64,
    /// Substep index, for integrator-reported errors.
    pub substep: Option<usize>,
    /// Newton iteration, for integrator-reported errors.
    pub newton_iteration: Option<usize>,
    /// Topology id of the component, when the check is local.
    pub component: Option<String>,
    /// State or signal name, when the check is local.
    pub quantity: Option<String>,
    /// Residual or value.
    pub value: f64,
    /// The bound it exceeded.
    pub bound: f64,
    /// The scale `s` of the rounding bound.
    pub scale: f64,
    /// For balances: every addend with the state or ledger slot it comes from.
    pub terms: Vec<(String, f64)>,
    /// `y_f` at the tick start.
    pub y_f_start: Vec<f64>,
    /// `y_f` at the tick end.
    pub y_f_end: Vec<f64>,
    /// `y_s` at the tick start.
    pub y_s_start: Vec<f64>,
    /// `y_s` at the tick end.
    pub y_s_end: Vec<f64>,
    /// The held inputs of the tick.
    pub held_inputs: HeldInputs,
    /// `signals(t_k)`.
    pub signals_start: Vec<f64>,
    /// The volume temperature guesses (K) the tick started from; the temperature
    /// inversion's last bits depend on them, so replay restores them.
    pub t_guess_start: Vec<f64>,
    /// The cylinder-out temperature guess (K) the tick started from.
    pub t_e_guess_start: f64,
    /// The thermal network at the tick start (held inputs, wear and the committed
    /// thermostat play state), when the plant has one.
    pub thermal_start: Option<ThermalNetwork>,
    /// What the air-path integrator carried into the tick (the kept Jacobian and stage
    /// increments, `esim_solve::SdirkCarry`), when Jacobian reuse is on.
    pub solver_start: Option<esim_solve::SdirkCarry>,
    /// Plant hook values active at tick start, restored by [`crate::Simulation::replay_tick`].
    pub plant_hooks_start: Vec<(crate::PlantHook, f64)>,
}

impl fmt::Display for ViolationReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match (&self.component, &self.quantity) {
            (Some(c), Some(q)) => write!(
                f,
                "{} at tick {} ({}): {} = {}, bound {}",
                self.kind, self.tick, c, q, self.value, self.bound
            ),
            _ => write!(
                f,
                "{} at tick {}: {} vs bound {}",
                self.kind, self.tick, self.value, self.bound
            ),
        }
    }
}

/// The shaft energy check data (design document section 8.1, check K).
#[derive(Clone, Debug)]
pub struct ShaftCheck {
    /// `w_c` ledger slots of the compressors on the shaft.
    pub w_c: Vec<usize>,
    /// `w_t` ledger slots of the turbines on the shaft.
    pub w_t: Vec<usize>,
    /// `w_fric_tc` ledger slot of the shaft bearing friction.
    pub w_fric_tc: usize,
    /// Shaft inertia (kg m^2).
    pub inertia_j_kg_m2: f64,
    /// Maximum shaft speed (rad/s), for the range bound.
    pub omega_max: f64,
}

/// The crank energy check data (design document section 8.1, check C).
#[derive(Clone, Debug)]
pub struct CrankCheck {
    /// `w_ind` ledger slots of the cylinder banks.
    pub w_ind: Vec<usize>,
    /// `w_fric` ledger slot.
    pub w_fric: usize,
    /// `w_acc` ledger slot.
    pub w_acc: usize,
    /// `w_load` ledger slot.
    pub w_load: usize,
    /// Crankshaft inertia (kg m^2); the load inertia is added at check time.
    pub j_crank: f64,
    /// High-idle speed (rad/s), for the range bound.
    pub omega_high_idle: f64,
}

/// The thermal energy check data (design document section 8.1, check T).
#[derive(Clone, Debug)]
pub struct ThermalCheck {
    /// The thermal network, for the coolant temperature of the range check when the
    /// coolant state is its energy.
    pub network: ThermalNetwork,
    /// Metal capacity (J/K).
    pub c_metal: f64,
    /// Coolant capacity (J/K), used in the temperature state.
    pub c_coolant: f64,
    /// Oil capacity (J/K).
    pub c_oil: f64,
    /// Wall capacity (J/K).
    pub c_wall: f64,
    /// True when the coolant state is its energy (J).
    pub coolant_enthalpy_state: bool,
    /// True when the exhaust wall's sink is the coolant.
    pub manifold_to_coolant: bool,
    /// `q_wall` gas ledger slots of the cylinder banks (summed for the thermal input).
    pub q_wall: Vec<usize>,
    /// `w_fric` crank friction ledger slot; `None` when the plant has no crankshaft.
    pub w_fric: Option<usize>,
    /// Turbo shaft bearing friction ledger slots (`w_fric_tc`), routed to the oil node.
    pub shaft_fric: Vec<usize>,
    /// Coolant-duty cooler slots (`q_egr`).
    pub coolers_coolant: Vec<usize>,
    /// Gas-to-wall heat slots.
    pub q_gas_wall: Vec<usize>,
    /// Offset of the loss ledgers (radiator, surfaces, wall) in `y_s`.
    pub loss_ledger_off: usize,
}

/// The per-tick context the monitor checks (design document section 8.1).
pub struct TickContext<'a> {
    /// `y_f` at the tick start.
    pub y_f_start: &'a [f64],
    /// `y_f` at the tick end.
    pub y_f_end: &'a [f64],
    /// `y_s` at the tick start.
    pub y_s_start: &'a [f64],
    /// `y_s` at the tick end.
    pub y_s_end: &'a [f64],
    /// Ledger values `L_j` before re-basing.
    pub ledger: &'a [f64],
    /// `signals(t_k)`.
    pub signals: &'a [f64],
    /// Tick index.
    pub tick: u64,
    /// Time at the tick boundary (s).
    pub t_s: f64,
    /// Tick duration `Δt` (s).
    pub dt_s: f64,
    /// Air-path substeps `N_f` of the tick.
    pub n_substeps: usize,
    /// The held inputs of the tick.
    pub held: &'a HeldInputs,
    /// The volume temperature guesses the tick started from (K).
    pub t_guess: &'a [f64],
    /// The cylinder-out temperature guess the tick started from (K).
    pub t_e_guess: f64,
    /// The thermal network at the tick start, when present.
    pub thermal_start: Option<&'a ThermalNetwork>,
    /// The air path (for the layout, held inputs and signal names).
    pub air: &'a AirPath,
}

impl TickContext<'_> {
    /// A report of `kind` with the full state of the tick and no local component.
    #[must_use]
    pub fn report(
        &self,
        kind: ViolationKind,
        value: f64,
        bound: f64,
        scale: f64,
    ) -> ViolationReport {
        ViolationReport {
            kind,
            tick: self.tick,
            t_s: self.t_s,
            substep: None,
            newton_iteration: None,
            component: None,
            quantity: None,
            value,
            bound,
            scale,
            terms: Vec::new(),
            y_f_start: self.y_f_start.to_vec(),
            y_f_end: self.y_f_end.to_vec(),
            y_s_start: self.y_s_start.to_vec(),
            y_s_end: self.y_s_end.to_vec(),
            held_inputs: self.held.clone(),
            signals_start: self.signals.to_vec(),
            t_guess_start: self.t_guess.to_vec(),
            t_e_guess_start: self.t_e_guess,
            thermal_start: self.thermal_start.copied(),
            solver_start: None,
            plant_hooks_start: self.air.snapshot_plant_hooks(),
        }
    }
}

/// Splits a `"<component id>.<quantity>"` name into its two parts.
fn split_name(name: &str) -> (String, String) {
    match name.split_once('.') {
        Some((c, q)) => (c.to_string(), q.to_string()),
        None => (name.to_string(), String::new()),
    }
}

/// The names of the thermal state entries, in `y_s` order.
const THERMAL_NAMES: [&str; 8] = [
    "t_metal_k",
    "coolant",
    "t_oil_k",
    "t_wax_k",
    "t_wall_k",
    "loss_rad_j",
    "loss_surf_j",
    "loss_wall_j",
];

/// The largest ratio `|residual| / bound` each balance check has passed since the start
/// of the run: how close the run came to a violation (1 would be one). Range and
/// finiteness checks are pass/fail and have no ratio.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Margins {
    /// Per-tick gas mass balance M.
    pub mass: f64,
    /// Per-tick burned-gas mass balance B.
    pub burned_mass: f64,
    /// Per-tick gas energy balance E.
    pub energy: f64,
    /// Cumulative drift of M, B and E, the worst of the three.
    pub cumulative: f64,
    /// Turbocharger shaft energy balance K.
    pub shaft_energy: f64,
    /// Crankshaft energy balance C.
    pub crank_energy: f64,
    /// Thermal network energy balance T.
    pub thermal_energy: f64,
}

/// `|residual| / bound`, zero for a zero residual (also against a zero bound).
fn margin_ratio(residual: f64, bound: f64) -> f64 {
    if residual == 0.0 {
        0.0
    } else {
        residual.abs() / bound
    }
}

/// The integration-error term of the shaft and crank energy bounds K and C (J): the
/// integrator conserves the linear gas balances to rounding but `½ J ω²` only to its local
/// error, `≈ C J h³ ω̇ ω̈` per tick with `C < 1` for the air-path methods. With the tick's
/// speed change `dw` and the previous tick's `prev` (rad/s) this is
/// `J |Δω_k| |Δω_k − Δω_(k−1)|`; zero on the first tick and in steady running, and far
/// below a missing or mis-signed work term, which is of the size of the term itself.
fn rate_error_j(j_kg_m2: f64, dw: f64, prev: Option<f64>) -> f64 {
    j_kg_m2 * dw.abs() * (dw - prev.unwrap_or(dw)).abs()
}

/// The invariant monitor: bounds, per-shaft and crank check data, and the Neumaier
/// compensated cumulative totals (design document sections 6.4 and 8).
pub struct InvariantMonitor {
    n_ledger: usize,
    slot_roles: Vec<SlotRole>,
    slot_names: Vec<String>,
    n_volumes: usize,
    shaft_checks: Vec<ShaftCheck>,
    crank_check: Option<CrankCheck>,
    thermal_check: Option<ThermalCheck>,
    // Speed change of the previous tick per shaft and of the crank (rad/s), for the
    // integration-error term of the K and C bounds.
    shaft_prev_dw: Vec<Option<f64>>,
    crank_prev_dw: Option<f64>,
    // Range bounds.
    volume_p: (f64, f64),
    volume_t: (f64, f64),
    thermal_t: (f64, f64),
    wall_t: (f64, f64),
    actuator_bounds: Vec<(f64, f64)>,
    // Neumaier compensated cumulative totals: (sum, compensation) per balance.
    cum_m: (f64, f64),
    cum_b: (f64, f64),
    cum_e: (f64, f64),
    cum_s: [f64; 3],
    margins: Margins,
}

impl InvariantMonitor {
    /// The monitor from the compiled plant structure. `slot_names` names every ledger
    /// slot for the `terms` of a balance report.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn new(
        n_ledger: usize,
        n_volumes: usize,
        slot_roles: Vec<SlotRole>,
        slot_names: Vec<String>,
        shaft_checks: Vec<ShaftCheck>,
        crank_check: Option<CrankCheck>,
        thermal_check: Option<ThermalCheck>,
        actuator_bounds: Vec<(f64, f64)>,
    ) -> Self {
        Self {
            n_ledger,
            slot_roles,
            slot_names,
            n_volumes,
            shaft_prev_dw: vec![None; shaft_checks.len()],
            shaft_checks,
            crank_check,
            thermal_check,
            crank_prev_dw: None,
            volume_p: (1.0e3, 1.0e7),
            volume_t: (esim_thermo::T_MIN_K, esim_thermo::T_MAX_K),
            thermal_t: (200.0, 600.0),
            wall_t: (200.0, 1200.0),
            actuator_bounds,
            cum_m: (0.0, 0.0),
            cum_b: (0.0, 0.0),
            cum_e: (0.0, 0.0),
            cum_s: [0.0; 3],
            margins: Margins::default(),
        }
    }

    /// Overrides the volume pressure range (Pa).
    pub fn set_volume_p_range(&mut self, lo: f64, hi: f64) {
        self.volume_p = (lo, hi);
    }

    /// Overrides the volume temperature range (K).
    pub fn set_volume_t_range(&mut self, lo: f64, hi: f64) {
        self.volume_t = (lo, hi);
    }

    /// Overrides the thermal temperature range (K).
    pub fn set_thermal_t_range(&mut self, lo: f64, hi: f64) {
        self.thermal_t = (lo, hi);
    }

    /// Overrides the exhaust wall temperature range (K).
    pub fn set_wall_t_range(&mut self, lo: f64, hi: f64) {
        self.wall_t = (lo, hi);
    }

    /// Clears the cumulative totals and scales, for a replayed tick that stands on its
    /// own.
    pub(crate) fn reset_cumulative(&mut self) {
        self.cum_m = (0.0, 0.0);
        self.cum_b = (0.0, 0.0);
        self.cum_e = (0.0, 0.0);
        self.cum_s = [0.0; 3];
        // A replayed tick has no previous tick: its K and C bounds omit the rate term,
        // so they are at most the original ones.
        self.shaft_prev_dw.fill(None);
        self.crank_prev_dw = None;
    }
    /// The cumulative compensated total of a balance: (sum, compensation).
    #[must_use]
    pub fn cumulative(&self, kind: ViolationKind) -> (f64, f64) {
        match kind {
            ViolationKind::CumulativeMass => self.cum_m,
            ViolationKind::CumulativeBurnedMass => self.cum_b,
            ViolationKind::CumulativeEnergy => self.cum_e,
            _ => (0.0, 0.0),
        }
    }

    /// The accumulated rounding scales `Σ_k s_k` of the cumulative drift bounds, one
    /// per balance (M, B, E).
    #[must_use]
    pub fn cumulative_scales(&self) -> [f64; 3] {
        self.cum_s
    }

    /// The worst ratio of residual to bound each balance check has passed so far.
    #[must_use]
    pub fn margins(&self) -> Margins {
        self.margins
    }

    /// Checks one tick. Returns `Err(report)` on the first violation; the run stops.
    ///
    /// Finiteness comes first, so a non-finite state is reported as such and not as a
    /// balance. Each gas balance is checked per tick before its residual enters the
    /// cumulative total, so a missing ledger term is reported by the per-tick check
    /// with its terms, and only residuals that pass reach the drift detector.
    ///
    /// # Errors
    ///
    /// The [`ViolationReport`] of the first failed check.
    pub fn check_tick(&mut self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        self.check_finite(ctx)?;
        self.check_gas_balance(ctx, 0)?;
        self.check_gas_balance(ctx, 1)?;
        self.check_gas_balance(ctx, 2)?;
        self.check_shaft_energy(ctx)?;
        self.check_crank_energy(ctx)?;
        self.check_thermal_energy(ctx)?;
        self.check_ranges(ctx)?;
        Ok(())
    }

    /// The sign of slot `j` in balance `component` (0 mass, 1 burned mass, 2 energy).
    fn sign(&self, j: usize, component: usize) -> i32 {
        let role = self.slot_roles[j];
        match component {
            0 => role.m,
            1 => role.b,
            _ => role.e,
        }
    }

    /// The tick-start and tick-end values of volume `i`'s state in balance `component`.
    fn volume_pair(ctx: &TickContext, i: usize, component: usize) -> (usize, f64, f64) {
        let layout = ctx.air.layout();
        let k = match component {
            0 => layout.volume_m(i),
            1 => layout.volume_mb(i),
            _ => layout.volume_u(i),
        };
        (k, ctx.y_f_start[k], ctx.y_f_end[k])
    }

    /// One gas balance (M, B or E), per tick and then cumulative. `component`: 0 mass,
    /// 1 burned mass, 2 energy.
    fn check_gas_balance(
        &mut self,
        ctx: &TickContext,
        component: usize,
    ) -> Result<(), Box<ViolationReport>> {
        let mut residual = 0.0;
        let mut scale = 0.0;
        let mut n_terms = self.n_volumes;
        for i in 0..self.n_volumes {
            let (_, s0, s1) = Self::volume_pair(ctx, i, component);
            residual += s1 - s0;
            scale += s0.abs() + s1.abs();
        }
        for j in 0..self.n_ledger {
            let sign = self.sign(j, component);
            if sign != 0 {
                residual += sign as f64 * ctx.ledger[j];
                scale += ctx.ledger[j].abs();
                n_terms += 1;
            }
        }

        // Per-tick rounding bound (design document section 8.1).
        let bound = 8.0 * EPS * (ctx.n_substeps as f64 + 1.0) * (n_terms as f64) * scale;
        let ratio = margin_ratio(residual, bound);
        let worst = match component {
            0 => &mut self.margins.mass,
            1 => &mut self.margins.burned_mass,
            _ => &mut self.margins.energy,
        };
        *worst = worst.max(ratio);
        if !residual.is_finite() || residual.abs() > bound {
            let kind = match component {
                0 => ViolationKind::Mass,
                1 => ViolationKind::BurnedMass,
                _ => ViolationKind::Energy,
            };
            // The terms are collected only on the violation path (no per-tick alloc).
            let mut r = ctx.report(kind, residual, bound, scale);
            let names = &ctx.air.layout().names;
            for i in 0..self.n_volumes {
                let (k, s0, s1) = Self::volume_pair(ctx, i, component);
                r.terms.push((names[k].name.clone(), s1 - s0));
            }
            for j in 0..self.n_ledger {
                let sign = self.sign(j, component);
                if sign != 0 {
                    r.terms
                        .push((self.slot_names[j].clone(), sign as f64 * ctx.ledger[j]));
                }
            }
            return Err(Box::new(r));
        }

        // Cumulative drift detector: the compensated total of the passing residuals
        // stays within 1e-10 of the accumulated scale.
        let (cum, cum_kind) = match component {
            0 => (&mut self.cum_m, ViolationKind::CumulativeMass),
            1 => (&mut self.cum_b, ViolationKind::CumulativeBurnedMass),
            _ => (&mut self.cum_e, ViolationKind::CumulativeEnergy),
        };
        neumaier_add(cum, residual);
        let total = cum.0 + cum.1;
        self.cum_s[component] += scale;
        let drift_bound = 1.0e-10 * self.cum_s[component];
        self.margins.cumulative = self
            .margins
            .cumulative
            .max(margin_ratio(total, drift_bound));
        if !total.is_finite() || total.abs() > drift_bound {
            return Err(Box::new(ctx.report(
                cum_kind,
                total,
                drift_bound,
                self.cum_s[component],
            )));
        }
        Ok(())
    }

    /// The shaft energy balance K for every shaft.
    fn check_shaft_energy(&mut self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        let layout = ctx.air.layout();
        for (j, sc) in self.shaft_checks.iter().enumerate() {
            let k = layout.shaft_omega(j);
            let w0 = ctx.y_f_start[k];
            let w1 = ctx.y_f_end[k];
            let w_t: f64 = sc.w_t.iter().map(|&s| ctx.ledger[s]).sum();
            let w_c: f64 = sc.w_c.iter().map(|&s| ctx.ledger[s]).sum();
            let w_f = ctx.ledger[sc.w_fric_tc];
            let residual = 0.5 * sc.inertia_j_kg_m2 * (w1 * w1 - w0 * w0) - (w_t - w_c - w_f);
            let scale = w_t.abs() + w_c.abs() + w_f.abs();
            let dw = w1 - w0;
            let bound = 1.0e-6 * scale
                + rate_error_j(sc.inertia_j_kg_m2, dw, self.shaft_prev_dw[j])
                + 1.0e-9;
            self.shaft_prev_dw[j] = Some(dw);
            self.margins.shaft_energy =
                self.margins.shaft_energy.max(margin_ratio(residual, bound));
            if !residual.is_finite() || residual.abs() > bound {
                let mut r = ctx.report(ViolationKind::ShaftEnergy, residual, bound, scale);
                let (c, q) = split_name(&layout.names[k].name);
                r.component = Some(c);
                r.quantity = Some(q);
                return Err(Box::new(r));
            }
        }
        Ok(())
    }

    /// The crank energy balance C, in `mode = "free"`.
    fn check_crank_energy(&mut self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        if let (Some(cc), Some(off)) = (&self.crank_check, ctx.air.layout().crank_off) {
            let w0 = ctx.y_f_start[off];
            let w1 = ctx.y_f_end[off];
            let w_ind: f64 = cc.w_ind.iter().map(|&s| ctx.ledger[s]).sum();
            let w_f = ctx.ledger[cc.w_fric];
            let w_a = ctx.ledger[cc.w_acc];
            let w_l = ctx.ledger[cc.w_load];
            let j_tot = cc.j_crank + ctx.held.load.inertia_kg_m2();
            let residual = 0.5 * j_tot * (w1 * w1 - w0 * w0) - (w_ind - w_f - w_a - w_l);
            let scale = w_ind.abs() + w_f.abs() + w_a.abs() + w_l.abs();
            let dw = w1 - w0;
            let bound = 1.0e-6 * scale + rate_error_j(j_tot, dw, self.crank_prev_dw) + 1.0e-9;
            self.crank_prev_dw = Some(dw);
            self.margins.crank_energy =
                self.margins.crank_energy.max(margin_ratio(residual, bound));
            if !residual.is_finite() || residual.abs() > bound {
                let mut r = ctx.report(ViolationKind::CrankEnergy, residual, bound, scale);
                r.component = Some("crank".to_string());
                r.quantity = Some("omega_rad_per_s".to_string());
                return Err(Box::new(r));
            }
        }
        Ok(())
    }

    /// The thermal energy balance T.
    fn check_thermal_energy(&mut self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        if let Some(tc) = &self.thermal_check {
            let s0 = ctx.y_s_start;
            let s1 = ctx.y_s_end;
            let mut delta_e = tc.c_metal * (s1[0] - s0[0])
                + tc.c_oil * (s1[2] - s0[2])
                + tc.c_wall * (s1[4] - s0[4]);
            if tc.coolant_enthalpy_state {
                delta_e += s1[1] - s0[1];
            } else {
                delta_e += tc.c_coolant * (s1[1] - s0[1]);
            }
            let mut inputs: f64 = tc.q_wall.iter().map(|&s| ctx.ledger[s]).sum::<f64>()
                + tc.w_fric.map(|s| ctx.ledger[s]).unwrap_or(0.0)
                + tc.shaft_fric.iter().map(|&s| ctx.ledger[s]).sum::<f64>();
            for &s in &tc.coolers_coolant {
                inputs += ctx.ledger[s];
            }
            for &s in &tc.q_gas_wall {
                inputs += ctx.ledger[s];
            }
            inputs += ctx.held.p_water_pump_w * ctx.dt_s;
            let lo = tc.loss_ledger_off;
            let mut losses = (s1[lo] - s0[lo]) + (s1[lo + 1] - s0[lo + 1]);
            if !tc.manifold_to_coolant {
                losses += s1[lo + 2] - s0[lo + 2];
            }
            let residual = delta_e - inputs + losses;
            let scale = delta_e.abs() + inputs.abs() + losses.abs();
            // The change of stored energy is a difference of absolute node states, so it
            // carries the rounding of those states, `ε C |T|` per node, however small the
            // fluxes of the tick: a floor under the relative bound.
            let coolant_state = if tc.coolant_enthalpy_state {
                s1[1].abs()
            } else {
                tc.c_coolant * s1[1].abs()
            };
            let stored = tc.c_metal * s1[0].abs()
                + tc.c_oil * s1[2].abs()
                + tc.c_wall * s1[4].abs()
                + coolant_state;
            let bound = 1.0e-9 * scale + 8.0 * f64::EPSILON * stored;
            self.margins.thermal_energy = self
                .margins
                .thermal_energy
                .max(margin_ratio(residual, bound));
            if !residual.is_finite() || residual.abs() > bound {
                let mut r = ctx.report(ViolationKind::ThermalEnergy, residual, bound, scale);
                r.component = Some("thermal".to_string());
                return Err(Box::new(r));
            }
        }
        Ok(())
    }

    /// The range checks (design document section 8.1).
    fn check_ranges(&self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        let layout = ctx.air.layout();
        for i in 0..self.n_volumes {
            let pt = match ctx.air.volume_point_at(i, ctx.y_f_end, ctx.t_guess[i]) {
                Some(pt) => pt,
                None => {
                    let (c, _) = split_name(&layout.names[layout.volume_m(i)].name);
                    let m = ctx.y_f_end[layout.volume_m(i)];
                    let mb = ctx.y_f_end[layout.volume_mb(i)];
                    let u = ctx.y_f_end[layout.volume_u(i)];
                    let (q, v, b) = if !(m.is_finite() && m > 0.0) {
                        ("m_kg", m, (0.0, f64::INFINITY))
                    } else if !mb.is_finite() || mb / m < -1.0e-12 || mb / m > 1.0 + 1.0e-12 {
                        ("f", mb / m, (0.0, 1.0))
                    } else {
                        ("u_j", u, self.volume_t)
                    };
                    return Err(range_report(ctx, c, q, v, b));
                }
            };
            let checks = [
                ("p_pa", pt.p_pa, self.volume_p),
                ("t_k", pt.t_k, self.volume_t),
                ("f", pt.f, (0.0, 1.0)),
            ];
            for (q, v, b) in checks {
                if !(b.0..=b.1).contains(&v) {
                    let (c, _) = split_name(&layout.names[layout.volume_m(i)].name);
                    return Err(range_report(ctx, c, q, v, b));
                }
            }
        }
        for k in 0..layout.n_comp_flows {
            let idx = layout.comp_flow(k);
            let w = ctx.y_f_end[idx];
            if !(w.is_finite() && (-100.0..=100.0).contains(&w)) {
                let (c, q) = split_name(&layout.names[idx].name);
                return Err(range_report(ctx, c, &q, w, (-100.0, 100.0)));
            }
        }
        for (j, sc) in self.shaft_checks.iter().enumerate() {
            let k = layout.shaft_omega(j);
            let w = ctx.y_f_end[k];
            let b = (-0.01 * sc.omega_max, 1.5 * sc.omega_max);
            if !(b.0..=b.1).contains(&w) {
                let (c, q) = split_name(&layout.names[k].name);
                return Err(range_report(ctx, c, &q, w, b));
            }
        }
        if let (Some(cc), Some(off)) = (&self.crank_check, layout.crank_off) {
            let w = ctx.y_f_end[off];
            let b = (-1.0, 1.5 * cc.omega_high_idle);
            if !(b.0..=b.1).contains(&w) {
                return Err(range_report(
                    ctx,
                    "crank".to_string(),
                    "omega_rad_per_s",
                    w,
                    b,
                ));
            }
        }
        for (a, &(lo, hi)) in self.actuator_bounds.iter().enumerate() {
            let k = layout.actuators_off + a;
            let x = ctx.y_f_end[k];
            if !((lo - 1.0e-9)..=(hi + 1.0e-9)).contains(&x) {
                let (c, q) = split_name(&layout.names[k].name);
                return Err(range_report(ctx, c, &q, x, (lo, hi)));
            }
        }
        if let Some(tc) = &self.thermal_check {
            // The coolant entry may be its energy (J); the range applies to the
            // temperature the network derives from it.
            let st = tc.network.state_to(ctx.y_s_end);
            // The exhaust wall faces exhaust gas and runs far hotter than the coolant
            // circuit (about 690 K at rated, thermal design, Rated energy balance); it
            // has its own range.
            let temps = [
                ("t_metal_k", st.t_metal_k, self.thermal_t),
                ("t_coolant_k", st.t_coolant_k, self.thermal_t),
                ("t_oil_k", st.t_oil_k, self.thermal_t),
                ("t_wax_k", st.t_wax_k, self.thermal_t),
                ("t_wall_k", st.t_exhaust_wall_k, self.wall_t),
            ];
            for (q, t, range) in temps {
                if !(range.0..=range.1).contains(&t) {
                    return Err(range_report(ctx, "thermal".to_string(), q, t, range));
                }
            }
        }
        Ok(())
    }

    /// The finiteness check: every entry of `y_f`, `y_s` and `signals`, named by its
    /// component and quantity.
    fn check_finite(&self, ctx: &TickContext) -> Result<(), Box<ViolationReport>> {
        let names = &ctx.air.layout().names;
        for (i, &v) in ctx.y_f_end.iter().enumerate() {
            if !v.is_finite() {
                let (c, q) = split_name(&names[i].name);
                return Err(nonfinite_report(ctx, c, q, v));
            }
        }
        for (i, &v) in ctx.y_s_end.iter().enumerate() {
            if !v.is_finite() {
                let q = THERMAL_NAMES.get(i).copied().unwrap_or("state");
                return Err(nonfinite_report(
                    ctx,
                    "thermal".to_string(),
                    q.to_string(),
                    v,
                ));
            }
        }
        let signal_names = &ctx.air.signal_table().names;
        for (i, &v) in ctx.signals.iter().enumerate() {
            if !v.is_finite() {
                let (c, q) = split_name(&signal_names[i]);
                return Err(nonfinite_report(ctx, c, q, v));
            }
        }
        Ok(())
    }
}

/// A range report naming the component and quantity.
fn range_report(
    ctx: &TickContext,
    component: String,
    quantity: &str,
    value: f64,
    bounds: (f64, f64),
) -> Box<ViolationReport> {
    let bound = if value < bounds.0 { bounds.0 } else { bounds.1 };
    let mut r = ctx.report(ViolationKind::Range, value, bound, bounds.1 - bounds.0);
    r.component = Some(component);
    r.quantity = Some(quantity.to_string());
    Box::new(r)
}

/// A non-finite report naming the component and quantity.
fn nonfinite_report(
    ctx: &TickContext,
    component: String,
    quantity: String,
    value: f64,
) -> Box<ViolationReport> {
    let mut r = ctx.report(ViolationKind::NonFinite, value, f64::NAN, f64::NAN);
    r.component = Some(component);
    r.quantity = Some(quantity);
    Box::new(r)
}

/// Adds `x` to the Neumaier compensated pair `(sum, comp)`.
fn neumaier_add(pair: &mut (f64, f64), x: f64) {
    let (sum, comp) = pair;
    let t = *sum + x;
    if sum.abs() >= x.abs() {
        *comp += (*sum - t) + x;
    } else {
        *comp += (x - t) + *sum;
    }
    *sum = t;
}
