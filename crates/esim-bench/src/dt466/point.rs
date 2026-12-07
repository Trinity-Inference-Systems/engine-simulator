//! Steady operating points of engine 3 at an imposed speed: fuel, VGT and EGR valve
//! positions and the injection control pressure held, the high-pressure oil pump on the
//! crank, the EGR cooler on the coolant; and the solve for the VGT position that gives an
//! exhaust back pressure (the VGT loop at steady state) at a held fuel, or with the fuel
//! that gives a brake torque.

use std::f64::consts::PI;

use esim_engine::{Plant, SteadyGuess, steady_state};
use esim_plant::{IcpParams, ThermalInputs};

use crate::error::BenchError;
use crate::model::{EngineModel, hold_speed_inputs};
use crate::point::{Point, PointSpec};

use super::icp_params;

/// Iteration cap of one steady solve.
const MAX_ITER: u32 = 1500;
/// Newton iterations of the torque and back-pressure solve.
const MAX_TARGET_ITER: usize = 30;
/// Relative tolerance of the torque and back-pressure solve.
const TARGET_TOL: f64 = 1.0e-8;
/// Smallest EGR valve start opening the fraction solve halves to after failed solves.
const START_OPENING_MIN: f64 = 1.0e-3;
/// Absolute tolerance of the EGR fraction solve.
const EGR_TOL: f64 = 1.0e-7;
/// Iterations of the EGR pressure-difference fixed point.
const MAX_CHECK_ITER: usize = 40;
/// Tolerance of the EGR pressure-difference fixed point on the valve's map fraction.
const CHECK_TOL: f64 = 1.0e-7;
/// Largest step of the VGT position along the loop's path in [`solve_vgt_loop`].
const LOOP_STEP: f64 = 0.05;
/// Smallest step of the VGT position along the loop's path, after halvings on failed
/// solves.
const LOOP_STEP_MIN: f64 = 1.0 / 1024.0;

/// What the bench holds at a steady point besides the plant's own parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Context {
    /// The ICP system.
    pub icp: IcpParams,
    /// EGR cooler coolant flow as a fraction of the pump flow (A10).
    pub egr_coolant_fraction: f64,
    /// Fuel density (kg/m^3).
    pub rho_fuel_kg_per_m3: f64,
    /// Cylinders.
    pub n_cyl: f64,
}

impl Context {
    /// The context of `m`.
    ///
    /// # Errors
    ///
    /// As [`icp_params`].
    pub fn of(m: &EngineModel) -> Result<Self, BenchError> {
        Ok(Self {
            icp: icp_params(m)?,
            egr_coolant_fraction: m.s("egr_design", "coolant_fraction")?,
            rho_fuel_kg_per_m3: m.s("cyl", "rho_ref_kg_per_m3")?,
            n_cyl: m.s("cyl", "n_cyl")?,
        })
    }

    /// Injector oil draw (m^3/s) at fuel `q` (kg per cylinder and cycle) and speed
    /// `omega` (rad/s).
    #[must_use]
    pub fn oil_draw(&self, q: f64, omega: f64) -> f64 {
        let mdot_f = q * self.n_cyl * omega / (4.0 * PI);
        self.icp.oil_draw_m3_per_s(mdot_f, self.rho_fuel_kg_per_m3)
    }
}

/// An operating point of engine 3.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DtSpec {
    /// Crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Fuel per cylinder and cycle (kg).
    pub q_fuel_kg: f64,
    /// VGT position (0 closed, 1 open).
    pub x_vgt: f64,
    /// EGR valve position (0 closed, 1 open).
    pub x_egr: f64,
    /// Injection control pressure held by the regulator (Pa gauge).
    pub p_icp_pa: f64,
    /// Fan on the crank (false for the gross rating, N29).
    pub fan_on_crank: bool,
}

/// The steady state at a point: the shared point quantities and engine 3's own.
#[derive(Clone, Debug, PartialEq)]
pub struct DtPoint {
    /// The point.
    pub spec: DtSpec,
    /// The quantities every engine has (wastegate entries zero).
    pub base: Point,
    /// EGR flow (kg/s).
    pub w_egr_kg_per_s: f64,
    /// EGR rate: EGR flow over the cylinders' intake flow.
    pub egr_rate: f64,
    /// Exhaust manifold burned fraction.
    pub f_em: f64,
    /// EGR cooler outlet temperature (K).
    pub t_egr_out_k: f64,
    /// EGR cooler duty to the coolant (W).
    pub q_egr_w: f64,
    /// Oxidation catalyst outlet pressure (Pa).
    pub p_dco_pa: f64,
    /// Turbine flow (kg/s).
    pub w_turb_kg_per_s: f64,
    /// High-pressure oil pump drive power (W).
    pub p_hpop_w: f64,
    /// The regulator duty that holds the ICP (outside [0, 1]: the ICP cannot be held).
    pub ipr_duty: f64,
    /// Fresh-air excess ratio: air flow over the stoichiometric air of the fuel.
    pub lambda_fresh: f64,
    /// Turbine blade speed ratio.
    pub bsr: f64,
}

fn sig(plant: &Plant, name: &str) -> Result<f64, BenchError> {
    plant
        .air
        .signal_index(name)
        .map(|i| plant.air.signals()[i])
        .ok_or_else(|| BenchError::Derivation(format!("no signal {name}")))
}

fn slot(plant: &Plant, name: &str) -> Result<f64, BenchError> {
    plant
        .slot_defs
        .iter()
        .position(|s| s.name == name)
        .map(|j| plant.air.slot_rates()[j])
        .ok_or_else(|| BenchError::Derivation(format!("no ledger slot {name}")))
}

fn guess_from(plant: &Plant, y_f: &[f64], y_s: &[f64]) -> SteadyGuess {
    let lay = plant.air.layout();
    let pts = plant.air.volume_points();
    let th = plant.thermal.as_ref().map(|n| {
        let s = n.state_to(y_s);
        [
            s.t_metal_k,
            s.t_coolant_k,
            s.t_oil_k,
            s.t_wax_k,
            s.t_exhaust_wall_k,
        ]
    });
    SteadyGuess {
        volumes: Some(pts.iter().map(|p| (p.p_pa, p.t_k, p.f)).collect()),
        comp_flows: Some(
            (0..lay.n_comp_flows)
                .map(|k| y_f[lay.comp_flow(k)])
                .collect(),
        ),
        shaft_omegas: Some((0..lay.n_shafts).map(|j| y_f[lay.shaft_omega(j)]).collect()),
        crank_omega: None,
        thermal: th,
    }
}

/// Holds the inputs of engine 3 at speed `omega` (rad/s) with fuel `q` (kg), VGT and EGR
/// positions `x_vgt`, `x_egr`, ICP `p_icp` (Pa gauge) held by the regulator: the shared
/// speed inputs, the EGR cooler's coolant flow and the oil pump's drive power on the
/// crank. Returns the pump drive power (W).
pub fn hold_inputs(plant: &mut Plant, ctx: &Context, spec: &DtSpec) -> Result<f64, BenchError> {
    let thermal = plant
        .thermal_params
        .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
    let omega = spec.omega_rad_per_s;
    {
        let held = plant.air.held_mut();
        held.omega_e_rad_per_s = omega;
        held.q_fuel_kg = spec.q_fuel_kg;
        held.commands.copy_from_slice(&[spec.x_vgt, spec.x_egr]);
    }
    hold_speed_inputs(&mut plant.air, &thermal, omega, spec.fan_on_crank);
    let n_rpm = omega.max(0.0) * 30.0 / PI;
    let mdot_c = ctx.egr_coolant_fraction * thermal.pump.mdot_kg_per_s(n_rpm);
    let cp_c = thermal.coolant.cp_j_per_kg_k(thermal.thermostat.t_full_k);
    for i in 0..plant.air.coolant_cooler_holds().len() {
        let h = plant.air.coolant_cooler_holds()[i];
        let c = &mut plant.air.held_mut().coolers[h];
        c.mdot_kg_per_s = mdot_c;
        c.cp_j_per_kg_k = cp_c;
    }
    let p_drive = ctx.icp.flows(spec.p_icp_pa, omega, 0.0, 0.0).p_drive_w;
    plant.air.held_mut().p_acc_w += p_drive;
    Ok(p_drive)
}

/// Solves the steady state of `plant` (speed mode) at `spec` from `guess`.
///
/// # Errors
///
/// [`BenchError::NotConverged`] when the solve does not converge; [`BenchError::Engine`]
/// for a rejected guess.
pub fn solve(
    plant: &mut Plant,
    ctx: &Context,
    spec: &DtSpec,
    guess: Option<&SteadyGuess>,
) -> Result<(DtPoint, SteadyGuess), BenchError> {
    let p_hpop = hold_inputs(plant, ctx, spec)?;
    let res = steady_state(plant, guess, MAX_ITER)?;
    if !res.converged {
        return Err(BenchError::NotConverged(format!(
            "{:.1} rpm, {:.3} mg, VGT {:.4}, EGR {:.4}: residual {:.3e}, physical {:.3e} after {} \
             iterations",
            spec.omega_rad_per_s * 30.0 / PI,
            spec.q_fuel_kg * 1e6,
            spec.x_vgt,
            spec.x_egr,
            res.residual,
            res.physical_residual,
            res.iterations
        )));
    }
    plant.air.evaluate_boundary(&res.y_f)?;
    let powers = plant.air.ledger_powers_from_slots(plant.air.slot_rates());
    let held = plant.air.held().clone();
    let thermal = plant
        .thermal_params
        .ok_or_else(|| BenchError::Derivation("no thermal network".into()))?;
    let omega = spec.omega_rad_per_s;
    let n_rpm = omega * 30.0 / PI;
    let net = plant
        .thermal
        .as_mut()
        .ok_or_else(|| BenchError::Derivation("no thermal network".into()))?;
    net.set_inputs(&ThermalInputs {
        n_rpm,
        t_amb_k: held.t_amb_k,
        rho_amb_kg_per_m3: held.rho_amb_kg_per_m3,
        s_fan: held.s_fan,
        ram_air_m3_per_s: held.ram_air_m3_per_s,
        ledger: powers,
    });
    let flows = net.heat_flows_w(&res.y_s);
    let q_rej = net.heat_rejection_w(&res.y_s);
    let ts = net.state_to(&res.y_s);
    let lay = plant.air.layout();
    let omega_tc = res.y_f[lay.shaft_omega(0)];
    let torque = sig(plant, "crank.tq_brake_n_m")?;
    let mdot_f = sig(plant, "cyl.mdot_fuel_kg_per_s")?;
    let w_air = sig(plant, "comp.mdot_kg_per_s")?;
    let w_egr = sig(plant, "egr.mdot_kg_per_s")?;
    let w_in = sig(plant, "cyl.mdot_in_kg_per_s")?;
    let base = Point {
        spec: PointSpec {
            omega_rad_per_s: omega,
            q_fuel_kg: spec.q_fuel_kg,
            fan_on_crank: spec.fan_on_crank,
        },
        torque_n_m: torque,
        power_w: torque * omega,
        mdot_fuel_kg_per_s: mdot_f,
        bsfc_kg_per_j: if torque > 0.0 {
            mdot_f / (torque * omega)
        } else {
            f64::INFINITY
        },
        w_air_kg_per_s: w_air,
        w_exh_kg_per_s: sig(plant, "exhaust.mdot_kg_per_s")?,
        w_wg_kg_per_s: 0.0,
        x_wg: 0.0,
        p_ci_pa: sig(plant, "ci.p_pa")?,
        t_ci_k: sig(plant, "ci.t_k")?,
        p_co_pa: sig(plant, "co.p_pa")?,
        t_co_k: sig(plant, "co.t_k")?,
        p_im_pa: sig(plant, "im.p_pa")?,
        t_im_k: sig(plant, "im.t_k")?,
        f_im: sig(plant, "im.f")?,
        t_cac_out_k: sig(plant, "cac.t_out_k")?,
        q_cac_w: sig(plant, "cac.q_w")?,
        p_em_pa: sig(plant, "em.p_pa")?,
        t_em_k: sig(plant, "em.t_k")?,
        p_to_pa: sig(plant, "to.p_pa")?,
        t_to_k: sig(plant, "to.t_k")?,
        f_to: sig(plant, "to.f")?,
        t_cyl_out_k: sig(plant, "cyl.t_exh_k")?,
        omega_tc_rad_per_s: omega_tc,
        eta_comp: sig(plant, "comp.eta_is")?,
        eta_turb: sig(plant, "turb.eta")?,
        imep_g_pa: sig(plant, "cyl.imep_g_pa")?,
        pmep_pa: sig(plant, "cyl.pmep_pa")?,
        p_max_pa: sig(plant, "cyl.p_max_pa")?,
        phi: sig(plant, "cyl.phi")?,
        eta_vol: sig(plant, "cyl.eta_vol")?,
        q_wall_w: sig(plant, "cyl.q_wall_w")?,
        p_fric_w: slot(plant, "ledger.w_fric_j")?,
        p_wp_w: held.p_water_pump_w,
        p_fan_w: thermal
            .fan
            .power_w(n_rpm, held.s_fan, held.rho_amb_kg_per_m3),
        p_bearing_w: powers.p_bearing_friction_w,
        q_rej_w: q_rej,
        q_surf_w: flows.q_surf_w,
        q_wa_w: flows.q_wa_w,
        t_metal_k: ts.t_metal_k,
        t_coolant_k: ts.t_coolant_k,
        t_oil_k: ts.t_oil_k,
        t_wall_k: ts.t_exhaust_wall_k,
        iterations: res.iterations,
        physical_residual: res.physical_residual,
    };
    let afr = plant.air.gas().afr_stoich();
    let point = DtPoint {
        spec: *spec,
        base,
        w_egr_kg_per_s: w_egr,
        egr_rate: if w_in > 0.0 { w_egr / w_in } else { 0.0 },
        f_em: sig(plant, "em.f")?,
        t_egr_out_k: sig(plant, "egr.t_out_k")?,
        q_egr_w: sig(plant, "egr.q_w")?,
        p_dco_pa: sig(plant, "dco.p_pa")?,
        w_turb_kg_per_s: sig(plant, "turb.mdot_kg_per_s")?,
        p_hpop_w: p_hpop,
        ipr_duty: ctx
            .icp
            .steady_duty(spec.p_icp_pa, omega, ctx.oil_draw(spec.q_fuel_kg, omega)),
        bsr: sig(plant, "turb.bsr")?,
        lambda_fresh: if mdot_f > 0.0 {
            w_air / (afr * mdot_f)
        } else {
            f64::INFINITY
        },
    };
    let next = guess_from(plant, &res.y_f, &res.y_s);
    Ok((point, next))
}

/// The targets of a point: the load, and exhaust back pressure and ICP as functions of
/// the fuel (the controller's maps), with the EGR valve position as a function of the
/// fuel. The load is the fuel `fuel_kg` when given (a full-load point at its published
/// fuel: the brake torque is then a result), else the brake torque `torque_n_m`.
pub struct Targets<'a> {
    /// Brake torque (N m): the load when `fuel_kg` is `None`, else only the scale of a
    /// cold start's part-load steps.
    pub torque_n_m: f64,
    /// Fuel per cylinder and cycle (kg) held at the point.
    pub fuel_kg: Option<f64>,
    /// Exhaust manifold pressure (Pa, absolute) at fuel `q` (kg).
    pub p_em: &'a dyn Fn(f64) -> f64,
    /// ICP (Pa gauge) at fuel `q` (kg).
    pub p_icp: &'a dyn Fn(f64) -> f64,
    /// EGR valve position (0 closed, 1 open) at fuel `q` (kg).
    pub x_egr: &'a dyn Fn(f64) -> f64,
}

/// The result of a target solve: the point and whether the VGT ran out of travel (then
/// the back pressure is the one the bound gives, not the target).
#[derive(Clone, Debug)]
pub struct Solved {
    /// The point.
    pub point: DtPoint,
    /// The guess for the next solve.
    pub guess: SteadyGuess,
    /// The VGT sat at a bound.
    pub vgt_saturated: bool,
}

/// Solves for the fuel and VGT position that give `targets` at speed `omega` (rad/s)
/// with the EGR valve where `targets` puts it, from fuel `q0` (kg) and position `x0`, the steady
/// solves warm-started from `guess`. The VGT position is held in [0, 1]; when the
/// back-pressure target needs a position outside, the position stays at the bound and
/// only the torque is solved.
///
/// # Errors
///
/// [`BenchError::NotConverged`] when the Newton iteration or a steady solve fails.
#[allow(clippy::too_many_arguments)]
pub fn solve_targets(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q0: f64,
    x0: f64,
    guess: Option<&SteadyGuess>,
) -> Result<Solved, BenchError> {
    let mut q = targets.fuel_kg.unwrap_or(q0);
    let mut x = x0.clamp(0.0, 1.0);
    let mut g = guess.cloned();
    let mut saturated = false;
    let eval = |plant: &mut Plant, q: f64, x: f64, g: Option<&SteadyGuess>| {
        eval_targets(plant, ctx, omega, targets, q, x, g)
    };
    let mut last_err = f64::INFINITY;
    for _ in 0..MAX_TARGET_ITER {
        let (p, next, r1, r2) = eval(plant, q, x, g.as_ref())?;
        g = Some(next.clone());
        // Leave a VGT bound before checking convergence when back pressure now pushes back
        // into the interior (prevents false early return as saturated after overshoot).
        if saturated && ((x == 0.0 && r2 > 0.0) || (x == 1.0 && r2 < 0.0)) {
            saturated = false;
        }
        let r2_eff = if saturated { 0.0 } else { r2 };
        last_err = r1.abs().max(r2_eff.abs());
        if last_err < TARGET_TOL {
            return Ok(Solved {
                point: p,
                guess: next,
                vgt_saturated: saturated,
            });
        }
        // Finite-difference Jacobian; when fuel is held (`r1 == 0`), skip the redundant
        // fuel-perturbation steady solve and take a 1-D Newton step on VGT position.
        let dx = if x + 1.0e-4 <= 1.0 { 1.0e-4 } else { -1.0e-4 };
        let (step_q, step_x) = if targets.fuel_kg.is_some() {
            if saturated {
                (0.0, 0.0)
            } else {
                let (_, _, _, r2x) = eval(plant, q, x + dx, Some(&next))?;
                let a22 = (r2x - r2) / dx;
                if a22 == 0.0 || !a22.is_finite() {
                    return Err(BenchError::NotConverged(format!(
                        "{:.1} rpm: singular back-pressure derivative",
                        omega * 30.0 / PI
                    )));
                }
                (0.0, -r2 / a22)
            }
        } else {
            let dq = 1.0e-4 * q.max(1.0e-6);
            let (_, _, r1q, r2q) = eval(plant, q + dq, x, Some(&next))?;
            if saturated {
                let a11 = (r1q - r1) / dq;
                if a11 == 0.0 || !a11.is_finite() {
                    return Err(BenchError::NotConverged(format!(
                        "{:.1} rpm: singular torque derivative under VGT saturation",
                        omega * 30.0 / PI
                    )));
                }
                (-r1 / a11, 0.0)
            } else {
                let (_, _, r1x, r2x) = eval(plant, q, x + dx, Some(&next))?;
                let (a11, a12, a21, a22) = (
                    (r1q - r1) / dq,
                    (r1x - r1) / dx,
                    (r2q - r2) / dq,
                    (r2x - r2) / dx,
                );
                let det = a11 * a22 - a12 * a21;
                if det == 0.0 || !det.is_finite() {
                    return Err(BenchError::NotConverged(format!(
                        "{:.1} rpm: singular torque/back-pressure Jacobian",
                        omega * 30.0 / PI
                    )));
                }
                ((-r1 * a22 + r2 * a12) / det, (-r2 * a11 + r1 * a21) / det)
            }
        };
        // Limited steps keep the steady solves within Newton's reach.
        let max_dq = (0.15 * q.abs()).max(1.0e-7);
        q = (q + step_q.clamp(-max_dq, max_dq)).max(0.0);
        let x_new = x + step_x.clamp(-0.1, 0.1);
        if !(0.0..=1.0).contains(&x_new) && !saturated {
            saturated = true;
            x = x_new.clamp(0.0, 1.0);
        } else {
            x = x_new.clamp(0.0, 1.0);
        }
    }
    Err(BenchError::NotConverged(format!(
        "{:.1} rpm: torque/back-pressure solve left at relative error {last_err:.3e}",
        omega * 30.0 / PI
    )))
}

/// The steady point at fuel `q` (kg) and VGT position `x` with the EGR valve, ICP and
/// back-pressure target of `targets`, and its relative load (fuel when held, else torque)
/// and back-pressure errors.
fn eval_targets(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q: f64,
    x: f64,
    g: Option<&SteadyGuess>,
) -> Result<(DtPoint, SteadyGuess, f64, f64), BenchError> {
    let spec = DtSpec {
        omega_rad_per_s: omega,
        q_fuel_kg: q,
        x_vgt: x,
        x_egr: (targets.x_egr)(q).clamp(0.0, 1.0),
        p_icp_pa: (targets.p_icp)(q),
        fan_on_crank: false,
    };
    let (p, next) = solve(plant, ctx, &spec, g)?;
    let r1 = match targets.fuel_kg {
        Some(q_held) => (q - q_held) / q_held,
        None => (p.base.torque_n_m - targets.torque_n_m) / targets.torque_n_m,
    };
    let pt = (targets.p_em)(q);
    let r2 = (p.base.p_em_pa - pt) / pt;
    Ok((p, next, r1, r2))
}

/// The fuel that gives the torque of `targets` with the VGT held at `x`, from fuel `q0`
/// (kg); the point and its relative back-pressure error.
fn solve_torque_at(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q0: f64,
    x: f64,
    guess: Option<&SteadyGuess>,
) -> Result<(Solved, f64), BenchError> {
    let mut q = q0;
    let mut g = guess.cloned();
    let mut r1 = f64::INFINITY;
    for _ in 0..MAX_TARGET_ITER {
        let (p, next, r1_now, r2) = eval_targets(plant, ctx, omega, targets, q, x, g.as_ref())?;
        r1 = r1_now;
        if r1.abs() < TARGET_TOL {
            let s = Solved {
                point: p,
                guess: next,
                vgt_saturated: false,
            };
            return Ok((s, r2));
        }
        let dq = 1.0e-4 * q.max(1.0e-6);
        let (_, _, r1q, _) = eval_targets(plant, ctx, omega, targets, q + dq, x, Some(&next))?;
        q += (-r1 / ((r1q - r1) / dq)).clamp(-0.15 * q, 0.15 * q);
        g = Some(next);
    }
    Err(BenchError::NotConverged(format!(
        "{:.1} rpm: torque solve at VGT {x:.4} left at relative error {r1:.3e}",
        omega * 30.0 / PI
    )))
}

/// The steady state of the VGT loop (VGT, EGR and ICP design, Section 5) at `targets`:
/// the controller's integral moves the vanes toward closed while the back pressure is
/// below its target and toward open while it is above, and holds them at a travel bound.
/// [`solve_targets`] gives the point where the back pressure meets the target; when it
/// finds none from fuel `q0` (kg) and position `x0`, this follows the loop's
/// quasi-steady path instead: from `x0` the vanes move in the loop's direction (fuel
/// holding the torque) in steps of 0.05 of vane travel until the back-pressure error changes
/// sign, where regula falsi (Illinois) finds the crossing, or until the bound, where the
/// vanes stay (`vgt_saturated`). A back-pressure target above the largest back pressure
/// the vanes can give with the EGR valve where `targets` puts it is such a case: closing
/// the vanes then raises the EGR flow more than the turbine pressure.
///
/// # Errors
///
/// [`BenchError::NotConverged`] when a steady or torque solve on the path fails.
pub fn solve_vgt_loop(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q0: f64,
    x0: f64,
    guess: Option<&SteadyGuess>,
) -> Result<Solved, BenchError> {
    let newton = match solve_targets(plant, ctx, omega, targets, q0, x0, guess) {
        Ok(s) => return Ok(s),
        Err(e) => e,
    };
    follow_vgt_loop(plant, ctx, omega, targets, q0, x0, guess)
        .map_err(|e| BenchError::NotConverged(format!("{newton}; along the VGT loop's path: {e}")))
}

fn follow_vgt_loop(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q0: f64,
    x0: f64,
    guess: Option<&SteadyGuess>,
) -> Result<Solved, BenchError> {
    let mut x = x0.clamp(0.0, 1.0);
    let (mut cur, mut r2) = solve_torque_at(plant, ctx, omega, targets, q0, x, guess)?;
    // Back pressure below its target: the loop closes the vanes.
    let (dir, bound): (f64, f64) = if r2 < 0.0 { (-1.0, 0.0) } else { (1.0, 1.0) };
    let mut step = LOOP_STEP;
    while r2.abs() >= TARGET_TOL {
        if x == bound {
            cur.vgt_saturated = true;
            return Ok(cur);
        }
        let xn = dir.mul_add(step, x).clamp(0.0, 1.0);
        let q = cur.point.spec.q_fuel_kg;
        match solve_torque_at(plant, ctx, omega, targets, q, xn, Some(&cur.guess)) {
            Ok((n, r2n)) if r2n * r2 <= 0.0 => {
                return loop_crossing(plant, ctx, omega, targets, (x, r2, cur), (xn, r2n, n));
            }
            Ok((n, r2n)) => {
                (x, r2, cur) = (xn, r2n, n);
                step = (2.0 * step).min(LOOP_STEP);
            }
            Err(_) if step > LOOP_STEP_MIN => step *= 0.5,
            Err(e) => return Err(e),
        }
    }
    Ok(cur)
}

/// The VGT position in the bracket `a`, `b` (position, back-pressure error, point) where
/// the back pressure meets its target, by regula falsi (Illinois) with the torque held.
fn loop_crossing(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    a: (f64, f64, Solved),
    b: (f64, f64, Solved),
) -> Result<Solved, BenchError> {
    let (mut xa, mut fa, _) = a;
    let (mut xb, mut fb, mut last) = b;
    let mut side = 0i8;
    for _ in 0..MAX_TARGET_ITER {
        if fb.abs() < TARGET_TOL {
            return Ok(last);
        }
        let x = (xa * fb - xb * fa) / (fb - fa);
        let q = last.point.spec.q_fuel_kg;
        let (n, f) = solve_torque_at(plant, ctx, omega, targets, q, x, Some(&last.guess))?;
        last = n;
        if f.abs() < TARGET_TOL || (xb - xa).abs() < CHECK_TOL {
            return Ok(last);
        }
        if f * fa > 0.0 {
            (xa, fa) = (x, f);
            if side == -1 {
                fb *= 0.5;
            }
            side = -1;
        } else {
            (xb, fb) = (x, f);
            if side == 1 {
                fa *= 0.5;
            }
            side = 1;
        }
    }
    Err(BenchError::NotConverged(format!(
        "{:.1} rpm: VGT loop crossing left in [{xa:.6}, {xb:.6}]",
        omega * 30.0 / PI
    )))
}

/// Solves for fuel, VGT position and EGR valve position that give `targets` (whose valve
/// position is replaced) and the EGR mass fraction `fraction` (EGR flow over the
/// cylinders' intake flow) at speed `omega` (rad/s), from fuel, vane and valve `start`:
/// a secant on the valve position in [0, 1], bracketed once the fraction error changes
/// sign, around [`solve_targets`] for fuel and vane. A zero fraction closes the valve;
/// when the open valve gives less than `fraction`, the open-valve point.
///
/// # Errors
///
/// [`BenchError::NotConverged`] when an inner solve fails or the secant does not converge.
pub fn solve_egr_fraction(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    fraction: f64,
    start: [f64; 3],
    guess: Option<&SteadyGuess>,
) -> Result<Solved, BenchError> {
    let rpm = omega * 30.0 / PI;
    let at = |plant: &mut Plant, e: f64, q: f64, x: f64, g: Option<&SteadyGuess>| {
        let valve = move |_: f64| e;
        solve_targets(
            plant,
            ctx,
            omega,
            &Targets {
                torque_n_m: targets.torque_n_m,
                fuel_kg: targets.fuel_kg,
                p_em: targets.p_em,
                p_icp: targets.p_icp,
                x_egr: &valve,
            },
            q,
            x,
            g,
        )
    };
    let mut e = if fraction > 0.0 {
        start[2].clamp(1.0e-3, 1.0)
    } else {
        0.0
    };
    let mut hi: Option<f64> = None;
    // A start past the fold (the previous solution's opening, with other parameters) is
    // halved toward the closed valve.
    let mut s = loop {
        match at(plant, e, start[0], start[1], guess) {
            Ok(s) => break s,
            Err(_) if e > START_OPENING_MIN => {
                hi = Some(e);
                e *= 0.5;
            }
            Err(err) => return Err(err),
        }
    };
    if fraction <= 0.0 {
        return Ok(s);
    }
    let mut f = s.point.egr_rate - fraction;
    let mut lo: Option<f64> = None;
    let mut prev: Option<(f64, f64)> = None;
    for _ in 0..MAX_TARGET_ITER {
        if f.abs() < EGR_TOL {
            return Ok(s);
        }
        // The fraction rises with the valve opening while the exhaust manifold pressure
        // is above the intake manifold's; reversed flow (the intake manifold above) is the
        // other branch the open valve can reach, and counts as too far open.
        if f < 0.0 && s.point.egr_rate >= 0.0 {
            lo = Some(e);
        } else {
            hi = Some(e);
        }
        if f < 0.0 && s.point.egr_rate >= 0.0 && e >= 1.0 {
            // The open valve gives less: the open-valve point (the caller compares its
            // fraction).
            return Ok(s);
        }
        let mut next = match prev {
            Some((ep, fp)) if (f - fp).abs() > 0.0 && (e - ep).abs() > 0.0 => {
                e - f * (e - ep) / (f - fp)
            }
            // First step: proportional to the fraction, at most doubling the opening.
            _ => e * (fraction / s.point.egr_rate.max(1.0e-3)).min(2.0),
        };
        // Limited steps keep the steady solves within Newton's reach and on the branch
        // where the fraction rises with the opening.
        next = next.clamp(e - 0.1, e + 0.1);
        if s.point.egr_rate < 0.0 {
            next = 0.5 * (lo.unwrap_or(0.0) + e);
        }
        match (lo, hi) {
            (Some(a), Some(b)) if !(next > a && next < b) => next = 0.5 * (a + b),
            (Some(a), None) if next <= a => next = (2.0 * a).min(1.0),
            (None, Some(b)) if next >= b => next = 0.5 * b,
            _ => {}
        }
        next = next.clamp(1.0e-4, 1.0);
        let (q, x, g) = (s.point.spec.q_fuel_kg, s.point.spec.x_vgt, s.guess.clone());
        match at(plant, next, q, x, Some(&g)) {
            Ok(n) => {
                prev = Some((e, f));
                e = next;
                s = n;
                f = s.point.egr_rate - fraction;
            }
            // Past the fold where the opening stops giving a steady state with the back
            // pressure held: too far open.
            Err(err) if next > e => {
                hi = Some(next);
                if next - e < 1.0e-6 {
                    return Err(err);
                }
            }
            Err(err) => return Err(err),
        }
    }
    Err(BenchError::NotConverged(format!(
        "{rpm:.1} rpm: EGR valve for fraction {fraction:.3} left at error {f:.3e} \
         (p_im={:.0} Pa, p_em={:.0} Pa, e={e:.4})",
        s.point.base.p_im_pa, s.point.base.p_em_pa
    )))
}

/// The steady point of `targets` with the EGR valve where the controller commands it
/// (VGT, EGR and ICP design, Section 5): the map's position `targets.x_egr` times
/// [`esim_ecu::egr_vgt::egr_dp_factor`] of the point's own exhaust-minus-intake manifold
/// pressure with band `band_pa` (Pa, assumption N35). `mapped` is the solution with the
/// valve at the full map position; when its forward difference reaches the band it is
/// the answer. Otherwise the map fraction `s` solves `s = factor(Δp(s))` by
/// regula falsi (Illinois) on `[0, 1]`: `s − factor` is not positive with the valve
/// closed and positive at the map.
///
/// # Errors
///
/// [`BenchError::NotConverged`] when an inner solve fails or the iteration does not
/// converge.
pub fn solve_with_dp_check(
    plant: &mut Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    band_pa: f64,
    mapped: Solved,
) -> Result<Solved, BenchError> {
    let factor = |s: &Solved| {
        esim_ecu::egr_vgt::egr_dp_factor(s.point.base.p_em_pa - s.point.base.p_im_pa, band_pa)
    };
    let h_hi = 1.0 - factor(&mapped);
    if h_hi <= 0.0 {
        return Ok(mapped);
    }
    let at = |plant: &mut Plant, s: f64, from: &Solved| {
        let valve = move |q: f64| s * (targets.x_egr)(q);
        solve_vgt_loop(
            plant,
            ctx,
            omega,
            &Targets {
                torque_n_m: targets.torque_n_m,
                fuel_kg: targets.fuel_kg,
                p_em: targets.p_em,
                p_icp: targets.p_icp,
                x_egr: &valve,
            },
            from.point.spec.q_fuel_kg,
            from.point.spec.x_vgt,
            Some(&from.guess),
        )
    };
    let closed = at(plant, 0.0, &mapped)?;
    let h_lo = -factor(&closed);
    if h_lo >= 0.0 {
        return Ok(closed);
    }
    let (mut a, mut fa, mut b, mut fb) = (0.0, h_lo, 1.0, h_hi);
    let mut last = closed;
    let mut side = 0i8;
    for _ in 0..MAX_CHECK_ITER {
        let s = (a * fb - b * fa) / (fb - fa);
        let n = at(plant, s, &last)?;
        let f = s - factor(&n);
        last = n;
        if f.abs() < CHECK_TOL || b - a < CHECK_TOL {
            return Ok(last);
        }
        if f < 0.0 {
            (a, fa) = (s, f);
            if side == -1 {
                fb *= 0.5;
            }
            side = -1;
        } else {
            (b, fb) = (s, f);
            if side == 1 {
                fa *= 0.5;
            }
            side = 1;
        }
    }
    Err(BenchError::NotConverged(format!(
        "{:.1} rpm: EGR pressure-difference check left at map fraction in [{a:.6}, {b:.6}]",
        omega * 30.0 / PI
    )))
}
