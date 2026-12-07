//! The transient coupling on the test bench (design: Multi-rate scheme, Check against
//! brute force): a representative cycle (governed 1800 rpm with torque steps on the
//! torque-controlled dynamometer), run either with the degradation states integrated every
//! tick and the hooks written every tick (brute force), or in segments with the hooks
//! frozen and the states advanced between segments on the slow clock (multi-rate).
//! Rates are accelerated by a factor so that a short horizon of real time carries
//! hundreds of hours of degradation.

use std::f64::consts::PI;

use esim_bench::dt466;
use esim_bench::duty::bench_at;
use esim_bench::{
    Bench, BenchError, ControlHook, DynoMode, EngineFamily, EngineModel, IdealMeasurement,
    Setpoints, TickTruth,
};
use esim_ecu::control::{Demand, Limit};
use esim_engine::Simulation;
use esim_wear::model::{Rates, advance, hooks, rates};
use esim_wear::sim::{blend, correct, predict, substeps, weighted_rates};
use esim_wear::{
    Duty, Environment, Hooks, Stress, StressModel, UnitFactors, WearError, WearParams, WearState,
};

use crate::error::MaintError;
use crate::plant::{ModeSolver, PlantStress, apply_hooks};

/// Length of the representative cycle (s).
pub const CYCLE_S: f64 = 12.0;
/// Governed speed of the representative cycle (rpm).
pub const CYCLE_RPM: f64 = 1800.0;
/// Published full-load torque at 1800 rpm (N m), the reference of the torque steps
/// (rating.full_load_curve, as in the M3 load steps).
pub const T_FL_1800_N_M: f64 = 453.0;
/// Torque steps of the cycle as fractions of [`T_FL_1800_N_M`], 3 s each.
pub const CYCLE_LEVELS: [f64; 4] = [0.25, 0.75, 0.5, 0.1];

/// The level index of the cycle at time `t` (s).
#[must_use]
pub fn level_at(t: f64) -> usize {
    let tc = t - CYCLE_S * libm::floor(t / CYCLE_S);
    ((tc / (CYCLE_S / 4.0)) as usize).min(3)
}

/// Stress bins of the cycle: each level split into its first second (the transient after
/// the step) and the remaining two (design: Duty-cycle abstraction).
pub const N_BINS: usize = 8;

/// Time shares of the bins.
pub const BIN_WEIGHTS: [f64; N_BINS] = [
    1.0 / 12.0,
    2.0 / 12.0,
    1.0 / 12.0,
    2.0 / 12.0,
    1.0 / 12.0,
    2.0 / 12.0,
    1.0 / 12.0,
    2.0 / 12.0,
];

/// The bin index of the cycle at time `t` (s).
#[must_use]
pub fn bin_at(t: f64) -> usize {
    let tc = t - CYCLE_S * libm::floor(t / CYCLE_S);
    let l = level_at(t);
    let in_level = tc - l as f64 * CYCLE_S / 4.0;
    2 * l + usize::from(in_level >= 1.0)
}

/// The setpoints of the representative cycle at `t` (s), periodic, scaled to full-load
/// torque `t_fl_n_m` (N m).
#[must_use]
pub fn cycle_setpoints_for(t_fl_n_m: f64, t: f64) -> Setpoints {
    Setpoints {
        dyno: DynoMode::Torque(CYCLE_LEVELS[level_at(t)] * t_fl_n_m),
        demand: Demand::Speed(CYCLE_RPM * PI / 30.0),
    }
}

/// The setpoints of the representative cycle at `t` (s) for Engine 1, periodic.
#[must_use]
pub fn cycle_setpoints(t: f64) -> Setpoints {
    cycle_setpoints_for(T_FL_1800_N_M, t)
}

/// Full-load torque reference at [`CYCLE_RPM`] (N m) for any `model`: solved directly
/// from `model`'s own full-load steady point at `CYCLE_RPM` so Engine 1's 453 N m never
/// leaks into higher-torque engines (such as Series 60 at ~1900 N m).
fn cycle_torque_ref(model: &EngineModel, env: Environment) -> Result<f64, MaintError> {
    let w = CYCLE_RPM * PI / 30.0;
    let probe = Duty {
        name: "cycle".into(),
        speed_rad_per_s: vec![w],
        torque_fraction: vec![1.0],
        weight: vec![1.0],
        utilisation: 1.0,
        dust_kg_per_m3: env.dust_kg_per_m3,
        cold_starts_per_s: 0.0,
        fuel_sulfur: env.fuel_sulfur,
    };
    Ok(ModeSolver::new(model, &probe)?.targets()[0])
}

/// Signal indices the coupling reads.
#[derive(Clone, Copy, Debug)]
struct Signals {
    fuel: usize,
    air: usize,
    phi: usize,
    p_max: usize,
    tq: usize,
    p_im: usize,
    t_im: usize,
}

impl Signals {
    fn of(sim: &Simulation) -> Result<Self, MaintError> {
        let i = |n: &str| {
            sim.air()
                .signal_index(n)
                .ok_or_else(|| MaintError::Bench(BenchError::Derivation(format!("no signal {n}"))))
        };
        Ok(Self {
            fuel: i("cyl.mdot_fuel_kg_per_s")?,
            air: i("comp.mdot_kg_per_s")?,
            phi: i("cyl.phi")?,
            p_max: i("cyl.p_max_pa")?,
            tq: i("crank.tq_brake_n_m")?,
            p_im: i("im.p_pa")?,
            t_im: i("im.t_k")?,
        })
    }
}

/// How the coupling advances the states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coupling {
    /// Every tick: states integrated with the tick's stress, hooks written every tick.
    BruteForce,
    /// Hooks frozen; the tick rates are averaged for the slow clock.
    Segment,
}

enum BenchCtrl {
    Ideal(IdealMeasurement),
    Dt466(Box<dt466::bench::Dt466Hook>),
}

/// The bench hook that couples the degradation states to the plant.
pub struct WearHook<'a> {
    inner: BenchCtrl,
    p: &'a WearParams,
    env: Environment,
    unit: UnitFactors,
    accel: f64,
    dt_s: f64,
    sig: Signals,
    /// How the states advance.
    pub coupling: Coupling,
    /// The current states.
    pub x: WearState,
    /// Sum of the tick rates (segment coupling).
    pub acc: Rates,
    /// Sum of the tick stresses per bin (segment coupling), for the duty abstraction and
    /// the performance comparison.
    pub bin_sum: [[f64; esim_wear::model::N_STRESS]; N_BINS],
    /// Ticks per bin in the sums.
    pub bin_n: [f64; N_BINS],
    /// Sum of `phi^3` per bin: the soot driver's nonlinearity, for the mode diagnosis.
    pub bin_phi3: [f64; N_BINS],
    /// Ticks in the sums.
    pub n: f64,
}

impl<'a> WearHook<'a> {
    /// A hook on `bench`'s controller.
    ///
    /// # Errors
    ///
    /// [`MaintError`] for a missing plant signal.
    pub fn new(
        bench: &Bench,
        p: &'a WearParams,
        env: Environment,
        accel: f64,
        coupling: Coupling,
    ) -> Result<Self, MaintError> {
        Self::with_ctrl(
            bench,
            BenchCtrl::Ideal(bench.ideal_measurement()),
            p,
            env,
            accel,
            coupling,
        )
    }

    fn with_ctrl(
        bench: &Bench,
        inner: BenchCtrl,
        p: &'a WearParams,
        env: Environment,
        accel: f64,
        coupling: Coupling,
    ) -> Result<Self, MaintError> {
        Ok(Self {
            inner,
            p,
            env,
            unit: UnitFactors::NOMINAL,
            accel,
            dt_s: bench.sim().settings().tick_s,
            sig: Signals::of(bench.sim())?,
            coupling,
            x: WearState::new(p),
            acc: Rates::ZERO,
            bin_sum: [[0.0; esim_wear::model::N_STRESS]; N_BINS],
            bin_n: [0.0; N_BINS],
            bin_phi3: [0.0; N_BINS],
            n: 0.0,
        })
    }

    /// Clears the segment sums.
    pub fn reset(&mut self) {
        self.acc = Rates::ZERO;
        self.bin_sum = [[0.0; esim_wear::model::N_STRESS]; N_BINS];
        self.bin_n = [0.0; N_BINS];
        self.bin_phi3 = [0.0; N_BINS];
        self.n = 0.0;
    }

    /// Mean rates over the segment (per accelerated operating second).
    #[must_use]
    pub fn mean_rates(&self) -> Rates {
        blend(&self.acc, 1.0 / self.n.max(1.0), &Rates::ZERO, 0.0)
    }

    /// Mean stress of each bin over the segment.
    #[must_use]
    pub fn bin_means(&self) -> [Stress; N_BINS] {
        let mut out = [Stress::default(); N_BINS];
        for (b, o) in out.iter_mut().enumerate() {
            let mut a = self.bin_sum[b];
            for v in &mut a {
                *v /= self.bin_n[b].max(1.0);
            }
            *o = Stress::from_array(&a);
        }
        out
    }

    /// Mean stress of each torque level over the segment.
    #[must_use]
    pub fn level_means(&self) -> [Stress; 4] {
        let mut out = [Stress::default(); 4];
        for (l, o) in out.iter_mut().enumerate() {
            let mut a = [0.0; esim_wear::model::N_STRESS];
            for b in [2 * l, 2 * l + 1] {
                for (s, v) in a.iter_mut().zip(self.bin_sum[b]) {
                    *s += v;
                }
            }
            let n = (self.bin_n[2 * l] + self.bin_n[2 * l + 1]).max(1.0);
            for v in &mut a {
                *v /= n;
            }
            *o = Stress::from_array(&a);
        }
        out
    }
}

impl ControlHook for WearHook<'_> {
    fn command(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), BenchError> {
        let s = t.signals;
        let th = t.thermal;
        let stress = Stress {
            omega_rad_per_s: t.omega,
            mdot_fuel_kg_per_s: s[self.sig.fuel],
            mdot_air_kg_per_s: s[self.sig.air],
            phi: s[self.sig.phi],
            p_max_pa: s[self.sig.p_max],
            t_oil_k: th.map_or(self.p.reference.t_oil_k, |x| x.t_oil_k),
            t_coolant_k: th.map_or(self.p.reference.t_coolant_k, |x| x.t_coolant_k),
            power_w: s[self.sig.tq] * t.omega,
            p_im_pa: s[self.sig.p_im],
            t_im_k: s[self.sig.t_im],
            lost_power_w: 0.0,
        };
        let d = rates(&self.x, &stress, &self.env, self.p, &self.unit);
        match self.coupling {
            Coupling::BruteForce => {
                self.x = advance(&self.x, &d, self.dt_s * self.accel);
            }
            Coupling::Segment => {
                self.acc = blend(&self.acc, 1.0, &d, 1.0);
            }
        }
        let b = bin_at(t.sim.t_s() - self.dt_s);
        for (s, v) in self.bin_sum[b].iter_mut().zip(stress.to_array()) {
            *s += v;
        }
        self.bin_n[b] += 1.0;
        self.bin_phi3[b] += stress.phi * stress.phi * stress.phi;
        self.n += 1.0;
        match &mut self.inner {
            BenchCtrl::Ideal(c) => c.command(t, sp),
            BenchCtrl::Dt466(c) => c.command(t, sp),
        }
    }

    fn after_inputs(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        match &mut self.inner {
            BenchCtrl::Ideal(c) => c.after_inputs(k, sim),
            BenchCtrl::Dt466(c) => c.after_inputs(k, sim),
        }
    }

    fn before_step(&mut self, _k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        apply_hooks(sim.air_mut(), &hooks(&self.x, self.p));
        Ok(())
    }
}

/// The bench at the steady start of the representative cycle (1800 rpm, the first
/// level's torque reached through the governor), sized for `duration_s`.
///
/// # Errors
///
/// [`MaintError`] for a start that does not converge.
pub fn cycle_bench(model: &EngineModel, duration_s: f64) -> Result<Bench, MaintError> {
    let ctrl = esim_ecu::control::Controller::new(
        esim_bench::controller::controller_params(model, 1.0e-3)?,
        0.0,
    );
    let w = CYCLE_RPM * PI / 30.0;
    let (bench, _) = bench_at(model, w, 0.3 * ctrl.full_load_fuel(w), false, duration_s)?;
    Ok(bench)
}

fn cycle_bench_with_ctrl(
    model: &EngineModel,
    t_fl: f64,
    duration_s: f64,
) -> Result<(Bench, BenchCtrl), MaintError> {
    if EngineFamily::parse_variant(&model.variant)? == EngineFamily::NavistarDt466 {
        let w = CYCLE_RPM * PI / 30.0;
        let b = dt466::bench::bench_at(model, 0, w, CYCLE_LEVELS[0] * t_fl, duration_s)?;
        return Ok((b.bench, BenchCtrl::Dt466(Box::new(b.hook))));
    }
    let bench = cycle_bench(model, duration_s)?;
    let ctrl = BenchCtrl::Ideal(bench.ideal_measurement());
    Ok((bench, ctrl))
}

/// The outcome of one coupled run.
#[derive(Clone, Debug, PartialEq)]
pub struct CoupledRun {
    /// Final states.
    pub x: WearState,
    /// Mean stress per torque level over the last cycle.
    pub last_levels: [Stress; 4],
    /// Cycles simulated on the bench.
    pub cycles_run: usize,
}

/// Brute force: `n_cycles` cycles with the states integrated every tick at acceleration
/// `accel`.
///
/// # Errors
///
/// [`MaintError`] for a bench failure or an invariant violation.
pub fn brute_force(
    model: &EngineModel,
    p: &WearParams,
    env: Environment,
    accel: f64,
    n_cycles: usize,
) -> Result<CoupledRun, MaintError> {
    let total = CYCLE_S * n_cycles as f64;
    let t_fl = cycle_torque_ref(model, env)?;
    let (mut bench, ctrl) = cycle_bench_with_ctrl(model, t_fl, total)?;
    let mut hook = WearHook::with_ctrl(&bench, ctrl, p, env, accel, Coupling::BruteForce)?;
    let sp = |t: f64| cycle_setpoints_for(t_fl, t);
    for c in 0..n_cycles {
        hook.reset();
        let r = bench.run_with(&sp, CYCLE_S, &mut hook)?;
        check(&r.violation, c)?;
    }
    Ok(CoupledRun {
        x: hook.x,
        last_levels: hook.level_means(),
        cycles_run: n_cycles,
    })
}

fn check(
    v: &Option<(esim_engine::ViolationKind, Option<String>, Option<String>)>,
    cycle: usize,
) -> Result<(), MaintError> {
    match v {
        None => Ok(()),
        Some(v) => Err(MaintError::Bench(BenchError::Derivation(format!(
            "invariant violation in cycle {cycle}: {v:?}"
        )))),
    }
}

/// Multi-rate with full-fidelity segments: slow steps of `k` cycles, Heun's method, the
/// rates of each stage the mean over one cycle run on the bench with the stage's hooks
/// frozen. The two stages of a step stand for the same span of operation, so each runs on
/// its own bench and the two benches advance in step: in step `j` both run their `j`-th
/// cycle, the bench time (and its slow thermal drift) brute force has in its `j`-th cycle
/// at one cycle per step. Within the step the oil states that relax on the step's scale
/// are resolved by sub-steps ([`esim_wear::sim::substeps`]): a stage's rates at a
/// sub-step's state `y` are its segment mean plus the change the stage's bin-mean
/// stresses give from the stage's state to `y`, so the plant is still run once per stage.
///
/// # Errors
///
/// As [`brute_force`].
pub fn multirate_segments(
    model: &EngineModel,
    p: &WearParams,
    env: Environment,
    accel: f64,
    n_cycles: usize,
    k: usize,
) -> Result<CoupledRun, MaintError> {
    if k == 0 {
        return Err(MaintError::Wear(WearError::Invalid(
            "step size k must be >= 1".into(),
        )));
    }
    let full_steps = n_cycles / k;
    let rem = n_cycles % k;
    let total_steps = full_steps + usize::from(rem > 0);
    let t_fl = cycle_torque_ref(model, env)?;
    let (mut bench1, ctrl1) =
        cycle_bench_with_ctrl(model, t_fl, CYCLE_S * (total_steps + 1) as f64)?;
    let (mut bench2, ctrl2) =
        cycle_bench_with_ctrl(model, t_fl, CYCLE_S * total_steps.max(1) as f64)?;
    let mut hook1 = WearHook::with_ctrl(&bench1, ctrl1, p, env, accel, Coupling::Segment)?;
    let mut hook2 = WearHook::with_ctrl(&bench2, ctrl2, p, env, accel, Coupling::Segment)?;
    let sp = |t: f64| cycle_setpoints_for(t_fl, t);
    let mut x = WearState::new(p);
    let mut runs = 0;
    for step_idx in 0..total_steps {
        let step_cycles = if step_idx < full_steps { k } else { rem };
        let h = CYCLE_S * step_cycles as f64 * accel;
        hook1.x = x;
        hook1.reset();
        let r = bench1.run_with(&sp, CYCLE_S, &mut hook1)?;
        check(&r.violation, runs)?;
        runs += 1;
        let k1 = hook1.mean_rates();
        let b1 = hook1.bin_means();
        let r1 = segment_rates(&k1, &x, &b1, &env, p);
        let n = substeps(&k1, h);
        let pred = predict(&x, h, n, &k1, &r1);
        hook2.x = pred;
        hook2.reset();
        let r = bench2.run_with(&sp, CYCLE_S, &mut hook2)?;
        check(&r.violation, runs)?;
        runs += 1;
        let k2 = hook2.mean_rates();
        let b2 = hook2.bin_means();
        let r2 = segment_rates(&k2, &pred, &b2, &env, p);
        x = correct(&x, h, n, &k1, &r1, &r2);
    }
    // The last cycle at the final state, for the performance comparison.
    hook1.x = x;
    hook1.reset();
    let r = bench1.run_with(&sp, CYCLE_S, &mut hook1)?;
    check(&r.violation, runs)?;
    Ok(CoupledRun {
        x,
        last_levels: hook1.level_means(),
        cycles_run: runs + 1,
    })
}

/// The rates of a segment stage at any state `y`: the segment's mean rates `k` at the
/// stage's state `x_stage`, plus the change of the bin-weighted rates under the segment's
/// bin-mean stresses `bins` from `x_stage` to `y`. Exact at `y = x_stage`.
fn segment_rates<'b>(
    k: &'b Rates,
    x_stage: &WearState,
    bins: &'b [Stress; N_BINS],
    env: &'b Environment,
    p: &'b WearParams,
) -> impl Fn(&WearState) -> Rates + 'b {
    let u = &UnitFactors::NOMINAL;
    let at = move |y: &WearState| weighted_rates(y, bins, &BIN_WEIGHTS, env, p, u).r;
    let base = at(x_stage);
    move |y: &WearState| blend(&blend(k, 1.0, &at(y), 1.0), 1.0, &base, -1.0)
}

/// The stress model of the duty abstraction for the representative cycle: each bin's mean
/// transient stress of the new engine, plus the change the steady plant gives for the
/// hooks at the bin's torque level (design: Duty-cycle abstraction).
pub struct CycleModes {
    weights: Vec<f64>,
    base: [Stress; N_BINS],
    steady: PlantStress,
    steady_new: [Stress; 4],
    phi3_ratio: [f64; N_BINS],
}

impl CycleModes {
    /// Builds the model: `record_cycles` new-engine cycles on the bench for the transient
    /// means per bin (the span of the run the model stands for, so that the slow thermal
    /// drift of the bench is in the means), and the steady solver at the four levels.
    ///
    /// # Errors
    ///
    /// [`MaintError`] for a bench or solve failure.
    pub fn new(
        model: &EngineModel,
        p: &WearParams,
        env: Environment,
        record_cycles: usize,
    ) -> Result<Self, MaintError> {
        let n = record_cycles.max(1);
        let t_fl = cycle_torque_ref(model, env)?;
        let (mut bench, ctrl) = cycle_bench_with_ctrl(model, t_fl, (n + 1) as f64 * CYCLE_S)?;
        let mut hook = WearHook::with_ctrl(&bench, ctrl, p, env, 0.0, Coupling::Segment)?;
        let sp = |t: f64| cycle_setpoints_for(t_fl, t);
        for c in 0..n {
            let r = bench.run_with(&sp, CYCLE_S, &mut hook)?;
            check(&r.violation, c)?;
        }
        let base = hook.bin_means();
        let mut phi3_ratio = [1.0; N_BINS];
        for (i, r) in phi3_ratio.iter_mut().enumerate() {
            let m = base[i].phi;
            *r = hook.bin_phi3[i] / hook.bin_n[i].max(1.0) / (m * m * m);
        }
        let w = CYCLE_RPM * PI / 30.0;
        let probe = Duty {
            name: "cycle".into(),
            speed_rad_per_s: vec![w],
            torque_fraction: vec![1.0],
            weight: vec![1.0],
            utilisation: 1.0,
            dust_kg_per_m3: env.dust_kg_per_m3,
            cold_starts_per_s: 0.0,
            fuel_sulfur: env.fuel_sulfur,
        };
        let t_max = ModeSolver::new(model, &probe)?.targets()[0];
        let duty = Duty {
            name: "cycle".into(),
            speed_rad_per_s: vec![w; 4],
            torque_fraction: CYCLE_LEVELS.iter().map(|l| l * t_fl / t_max).collect(),
            weight: vec![0.25; 4],
            ..probe
        };
        let steady = PlantStress::new(ModeSolver::new(model, &duty)?);
        let mut steady_new = [Stress::default(); 4];
        steady.stress(&Hooks::NEW, &mut steady_new)?;
        Ok(Self {
            weights: BIN_WEIGHTS.to_vec(),
            base,
            steady,
            steady_new,
            phi3_ratio,
        })
    }

    /// The per-bin transient means of the new engine.
    #[must_use]
    pub fn base(&self) -> &[Stress; N_BINS] {
        &self.base
    }

    /// Per bin, the mean of `phi^3` over the cube of the mean `phi`: what a bin mean loses
    /// of the soot driver (G2) with exponent 3.
    #[must_use]
    pub fn phi3_ratio(&self) -> &[f64; N_BINS] {
        &self.phi3_ratio
    }
}

impl StressModel for CycleModes {
    fn weights(&self) -> &[f64] {
        &self.weights
    }

    fn stress(&self, h: &Hooks, out: &mut [Stress]) -> Result<(), WearError> {
        let mut levels = [Stress::default(); 4];
        self.steady.stress(h, &mut levels)?;
        for (m, o) in out.iter_mut().enumerate() {
            let a = levels[m / 2].to_array();
            let n = self.steady_new[m / 2].to_array();
            let mut s = self.base[m].to_array();
            for (i, si) in s.iter_mut().enumerate() {
                *si += a[i] - n[i];
            }
            *o = Stress::from_array(&s);
        }
        Ok(())
    }
}

/// Multi-rate with the duty abstraction: the representative cycle's levels as modes
/// ([`CycleModes`]), slow steps of `k` cycles with Heun's method; no bench run beyond the
/// model's construction.
///
/// # Errors
///
/// The stress model's.
pub fn multirate_modes(
    modes: &CycleModes,
    p: &WearParams,
    env: Environment,
    accel: f64,
    n_cycles: usize,
    k: usize,
) -> Result<WearState, MaintError> {
    if k == 0 {
        return Err(MaintError::Wear(WearError::Invalid(
            "step size k must be >= 1".into(),
        )));
    }
    let steps = n_cycles / k;
    let rem = n_cycles % k;
    let h = CYCLE_S * k as f64 * accel;
    let mut x = WearState::new(p);
    let mut scratch = esim_wear::sim::heun_scratch(modes);
    for _ in 0..steps {
        x = esim_wear::sim::heun_step(&x, h, modes, &env, p, &UnitFactors::NOMINAL, &mut scratch)?
            .0;
    }
    if rem > 0 {
        let h_rem = CYCLE_S * rem as f64 * accel;
        x = esim_wear::sim::heun_step(
            &x,
            h_rem,
            modes,
            &env,
            p,
            &UnitFactors::NOMINAL,
            &mut scratch,
        )?
        .0;
    }
    Ok(x)
}
