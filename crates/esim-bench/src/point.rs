//! Steady operating points at an imposed crank speed and fuel quantity (plant assembly
//! design, section 11), with the quantities the calibration and the validation compare.

use std::f64::consts::PI;

use esim_engine::{Plant, SteadyGuess, steady_state};
use esim_plant::ThermalInputs;

use crate::error::BenchError;
use crate::model::hold_speed_inputs;

/// Iteration cap of one steady solve.
const MAX_ITER: u32 = 400;

/// An operating point: crank speed, fuel per cylinder and cycle, and whether the fan is
/// driven by the crank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointSpec {
    /// Crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Fuel per cylinder and cycle (kg).
    pub q_fuel_kg: f64,
    /// Fan power taken from the crank (false for the gross rating, E7).
    pub fan_on_crank: bool,
}

/// The steady state at a point and the quantities derived from it.
#[derive(Clone, Debug, PartialEq)]
pub struct Point {
    /// The point.
    pub spec: PointSpec,
    /// Brake torque (N m).
    pub torque_n_m: f64,
    /// Brake power (W).
    pub power_w: f64,
    /// Fuel flow (kg/s).
    pub mdot_fuel_kg_per_s: f64,
    /// Brake specific fuel consumption (kg/J); infinite without brake power.
    pub bsfc_kg_per_j: f64,
    /// Engine air flow through the compressor (kg/s).
    pub w_air_kg_per_s: f64,
    /// Exhaust flow leaving the engine through the exhaust restriction (kg/s): turbine plus
    /// wastegate.
    pub w_exh_kg_per_s: f64,
    /// Wastegate flow (kg/s).
    pub w_wg_kg_per_s: f64,
    /// Wastegate position, 0 closed to 1 fully open.
    pub x_wg: f64,
    /// Compressor inlet pressure (Pa) and temperature (K).
    pub p_ci_pa: f64,
    /// Compressor inlet temperature (K).
    pub t_ci_k: f64,
    /// Compressor outlet pressure (Pa).
    pub p_co_pa: f64,
    /// Compressor outlet temperature (K).
    pub t_co_k: f64,
    /// Intake manifold pressure (Pa).
    pub p_im_pa: f64,
    /// Intake manifold temperature (K).
    pub t_im_k: f64,
    /// Intake manifold burned fraction (recirculated exhaust; 0 without EGR).
    pub f_im: f64,
    /// Charge air cooler outlet temperature (K).
    pub t_cac_out_k: f64,
    /// Charge air cooler duty (W).
    pub q_cac_w: f64,
    /// Exhaust manifold pressure (Pa).
    pub p_em_pa: f64,
    /// Exhaust manifold temperature (K).
    pub t_em_k: f64,
    /// Turbine outlet pressure (Pa).
    pub p_to_pa: f64,
    /// Turbine outlet temperature (K).
    pub t_to_k: f64,
    /// Turbine outlet burned fraction.
    pub f_to: f64,
    /// Cylinder-out temperature (K).
    pub t_cyl_out_k: f64,
    /// Turbocharger speed (rad/s).
    pub omega_tc_rad_per_s: f64,
    /// Compressor isentropic efficiency.
    pub eta_comp: f64,
    /// Turbine efficiency.
    pub eta_turb: f64,
    /// Gross indicated mean effective pressure (Pa).
    pub imep_g_pa: f64,
    /// Pumping mean effective pressure (Pa).
    pub pmep_pa: f64,
    /// Peak cylinder pressure (Pa).
    pub p_max_pa: f64,
    /// Fuel-air equivalence ratio φ = 1/λ.
    pub phi: f64,
    /// Volumetric efficiency.
    pub eta_vol: f64,
    /// Cylinder wall heat (W).
    pub q_wall_w: f64,
    /// Friction power (W).
    pub p_fric_w: f64,
    /// Water pump power (W).
    pub p_wp_w: f64,
    /// Fan power at this speed (W), whether or not the crank drives it.
    pub p_fan_w: f64,
    /// Turbocharger bearing friction (W).
    pub p_bearing_w: f64,
    /// Heat rejection to coolant (W).
    pub q_rej_w: f64,
    /// Engine surface loss (W).
    pub q_surf_w: f64,
    /// Exhaust wall loss to ambient (W).
    pub q_wa_w: f64,
    /// Metal, coolant and oil temperatures (K).
    pub t_metal_k: f64,
    /// Coolant temperature (K).
    pub t_coolant_k: f64,
    /// Oil temperature (K).
    pub t_oil_k: f64,
    /// Exhaust manifold wall temperature (K).
    pub t_wall_k: f64,
    /// Iterations of the steady solve.
    pub iterations: u32,
    /// The largest relative physical residual.
    pub physical_residual: f64,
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

/// Pressure (Pa) and temperature (K) at the compressor inlet: the inlet volume `ci`, or the
/// ambient where an absent test intake restriction leaves the compressor drawing from it
/// (every ambient boundary holds the ambient state).
fn inlet_state(plant: &Plant, held: &esim_engine::HeldInputs) -> Result<(f64, f64), BenchError> {
    if plant.air.signal_index("ci.p_pa").is_some() {
        return Ok((sig(plant, "ci.p_pa")?, sig(plant, "ci.t_k")?));
    }
    let amb = held
        .boundaries
        .first()
        .ok_or_else(|| BenchError::Derivation("no ambient boundary".into()))?;
    Ok((amb.p_pa, amb.t_k))
}

/// The exhaust leaving the turbine stage: flow (kg/s) through the exhaust restriction and
/// the state of the turbine outlet volume `to`; or, where an absent test back pressure
/// leaves the turbine and its bypass discharging to the ambient, their summed flow, the
/// ambient pressure and the mixed enthalpy and burned fraction of the two streams, read
/// from the boundary ledger rates of the two edges.
struct Outlet {
    w_kg_per_s: f64,
    p_pa: f64,
    t_k: f64,
    f: f64,
}

fn outlet_state(plant: &Plant, held: &esim_engine::HeldInputs) -> Result<Outlet, BenchError> {
    if plant.air.signal_index("to.p_pa").is_some() {
        return Ok(Outlet {
            w_kg_per_s: sig(plant, "exhaust.mdot_kg_per_s")?,
            p_pa: sig(plant, "to.p_pa")?,
            t_k: sig(plant, "to.t_k")?,
            f: sig(plant, "to.f")?,
        });
    }
    let (mut m, mut mb, mut h) = (0.0, 0.0, 0.0);
    for edge in ["turb", "wg"] {
        if let Ok(rate) = slot(plant, &format!("ledger.m_bnd_{edge}_kg")) {
            m += rate;
            mb += slot(plant, &format!("ledger.mb_bnd_{edge}_kg"))?;
            h += slot(plant, &format!("ledger.h_bnd_{edge}_j"))?;
        }
    }
    let amb = held
        .boundaries
        .first()
        .ok_or_else(|| BenchError::Derivation("no ambient boundary".into()))?;
    if m.abs() <= 1.0e-18 {
        return Ok(Outlet {
            w_kg_per_s: 0.0,
            p_pa: amb.p_pa,
            t_k: sig(plant, "em.t_k")?,
            f: sig(plant, "em.f")?,
        });
    }
    let f = mb / m;
    let gas = plant.air.gas();
    let t_k = gas
        .temperature_from_h(h / m, f, sig(plant, "em.t_k")?)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    Ok(Outlet {
        w_kg_per_s: m.abs(),
        p_pa: amb.p_pa,
        t_k,
        f,
    })
}

/// The guess for the next solve from a steady result: volume states, compressor flow,
/// shaft speed and thermal temperatures.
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

/// Solves the steady state of `plant` (speed mode) at `spec` from `guess`, and returns the
/// point with the guess for the next solve.
///
/// The held inputs are the ambient of the plant's build, the fuel and speed of `spec`,
/// and the speed-dependent accessories ([`hold_speed_inputs`]).
///
/// # Errors
///
/// [`BenchError::NotConverged`] when the solve does not reach both convergence criteria;
/// [`BenchError::Engine`] for a rejected guess.
pub fn solve_point(
    plant: &mut Plant,
    spec: &PointSpec,
    guess: Option<&SteadyGuess>,
) -> Result<(Point, SteadyGuess), BenchError> {
    let thermal = plant
        .thermal_params
        .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
    {
        let held = plant.air.held_mut();
        held.omega_e_rad_per_s = spec.omega_rad_per_s;
        held.q_fuel_kg = spec.q_fuel_kg;
    }
    hold_speed_inputs(
        &mut plant.air,
        &thermal,
        spec.omega_rad_per_s,
        spec.fan_on_crank,
    );
    let res = steady_state(plant, guess, MAX_ITER)?;
    if !res.converged {
        return Err(BenchError::NotConverged(format!(
            "{:.1} rpm, {:.3} mg: residual {:.3e}, physical {:.3e} after {} iterations",
            spec.omega_rad_per_s * 30.0 / PI,
            spec.q_fuel_kg * 1e6,
            res.residual,
            res.physical_residual,
            res.iterations
        )));
    }
    // Refresh signals and ledger rates at the solution (the solve's last evaluation may be
    // a perturbed state); the air path holds the solution's thermal temperatures.
    plant.air.evaluate_boundary(&res.y_f)?;
    let powers = plant.air.ledger_powers_from_slots(plant.air.slot_rates());
    let held = plant.air.held().clone();
    let n_rpm = spec.omega_rad_per_s * 30.0 / PI;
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
    let power = torque * spec.omega_rad_per_s;
    let mdot_f = sig(plant, "cyl.mdot_fuel_kg_per_s")?;
    let (inlet, outlet) = (inlet_state(plant, &held)?, outlet_state(plant, &held)?);
    let point = Point {
        spec: *spec,
        torque_n_m: torque,
        power_w: power,
        mdot_fuel_kg_per_s: mdot_f,
        bsfc_kg_per_j: if power > 0.0 {
            mdot_f / power
        } else {
            f64::INFINITY
        },
        w_air_kg_per_s: sig(plant, "comp.mdot_kg_per_s")?,
        w_exh_kg_per_s: outlet.w_kg_per_s,
        // A fixed turbocharger has no wastegate: no flow, position 0.
        w_wg_kg_per_s: sig(plant, "wg.mdot_kg_per_s").unwrap_or(0.0),
        x_wg: sig(plant, "wg.x").unwrap_or(0.0),
        p_ci_pa: inlet.0,
        t_ci_k: inlet.1,
        p_co_pa: sig(plant, "co.p_pa")?,
        t_co_k: sig(plant, "co.t_k")?,
        p_im_pa: sig(plant, "im.p_pa")?,
        t_im_k: sig(plant, "im.t_k")?,
        f_im: sig(plant, "im.f")?,
        t_cac_out_k: sig(plant, "cac.t_out_k")?,
        q_cac_w: sig(plant, "cac.q_w")?,
        p_em_pa: sig(plant, "em.p_pa")?,
        t_em_k: sig(plant, "em.t_k")?,
        p_to_pa: outlet.p_pa,
        t_to_k: outlet.t_k,
        f_to: outlet.f,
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
    let next = guess_from(plant, &res.y_f, &res.y_s);
    Ok((point, next))
}

/// Largest number of continuation steps [`solve_continued`] tries.
const MAX_CONTINUATION_STEPS: u32 = 16;

/// Solves `to` from `guess` and, when that fails, walks there from the solved point
/// `from` (its spec and solution) in 2, 4, 8 and 16 equal steps of speed and fuel, each
/// step starting from the previous step's solution. A parameter change between
/// calibration iterations, or a speed or fuel jump between points, can leave the previous
/// solution outside Newton's reach; a short path back to it does not. Without `from`, the
/// path starts at the same speed with half, then a quarter, of the fuel, solved from
/// `guess`.
///
/// # Errors
///
/// The direct solve's error when every continuation fails too.
pub fn solve_continued(
    plant: &mut Plant,
    to: &PointSpec,
    guess: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
) -> Result<(Point, SteadyGuess), BenchError> {
    let direct = solve_point(plant, to, guess);
    if direct.is_ok() {
        return direct;
    }
    if guess.is_some()
        && let Ok(amb) = solve_point(plant, to, None)
    {
        return Ok(amb);
    }
    let Some((from_spec, from_guess)) = from else {
        for frac in [0.5, 0.25] {
            let start = PointSpec {
                q_fuel_kg: frac * to.q_fuel_kg,
                ..*to
            };
            if let Ok((_, g)) = solve_point(plant, &start, guess) {
                return solve_continued(plant, to, Some(&g), Some((&start, &g))).or(direct);
            }
        }
        return direct;
    };
    let mut steps = 2;
    while steps <= MAX_CONTINUATION_STEPS {
        let mut g = from_guess.clone();
        let mut last = None;
        for k in 1..=steps {
            let s = f64::from(k) / f64::from(steps);
            let spec = PointSpec {
                omega_rad_per_s: from_spec.omega_rad_per_s
                    + s * (to.omega_rad_per_s - from_spec.omega_rad_per_s),
                q_fuel_kg: from_spec.q_fuel_kg + s * (to.q_fuel_kg - from_spec.q_fuel_kg),
                fan_on_crank: to.fan_on_crank,
            };
            match solve_point(plant, &spec, Some(&g)) {
                Ok((p, next)) => {
                    g = next.clone();
                    last = Some((p, next));
                }
                Err(_) => {
                    last = None;
                    break;
                }
            }
        }
        if let Some((mut p, next)) = last {
            // The last step lands on `to` up to rounding of the interpolation.
            p.spec = *to;
            return Ok((p, next));
        }
        steps *= 2;
    }
    direct
}

/// [`solve_continued`], and when that fails, the same point from `guess` pulled towards the
/// ambient: the last resort of a caller. A caller with a
/// fallback of its own (the calibration's step halving) calls [`solve_continued`] first and
/// this only where it would otherwise give up, since its fallback reacts to a failed solve.
///
/// # Errors
///
/// As [`solve_continued`].
pub fn solve_continued_or_relaxed(
    plant: &mut Plant,
    to: &PointSpec,
    guess: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
) -> Result<(Point, SteadyGuess), BenchError> {
    solve_continued(plant, to, guess, from)
        .or_else(|e| solve_from_relaxed_guess(plant, to, guess).ok_or(e))
}

/// Last resort of [`solve_continued_or_relaxed`], tried only when every other path has
/// failed: the same point from `guess` pulled towards the ambient, first in the air path (gauge
/// pressures of the volumes, compressor flows and shaft speeds scaled by 0.85, 0.7, 0.55
/// and 0.4), then in the thermal network (metal, coolant, oil and thermostat wax
/// temperatures above ambient scaled the same way). A compressor map with steep speed
/// lines near choke can leave a guess at the design boost outside the solver's reach, and
/// a guess with the thermostat open one whose solution has the thermostat shut (low idle),
/// while a guess nearer the ambient converges to the same point.
fn solve_from_relaxed_guess(
    plant: &mut Plant,
    to: &PointSpec,
    guess: Option<&SteadyGuess>,
) -> Option<(Point, SteadyGuess)> {
    let guess = guess?;
    // The ambient boundary's pressure (every ambient boundary holds the ambient state),
    // not the first volume's: that is the compressor inlet after the filter drop, or the
    // compressor outlet where the test intake restriction is absent.
    let p_amb = plant.air.held().boundaries.first()?.p_pa;
    let t_amb = plant.air.held().t_amb_k;
    for s in [0.85, 0.7, 0.55, 0.4] {
        let mut g = guess.clone();
        if let Some(volumes) = g.volumes.as_mut() {
            for v in volumes.iter_mut() {
                v.0 = p_amb + s * (v.0 - p_amb);
            }
        }
        if let Some(flows) = g.comp_flows.as_mut() {
            flows.iter_mut().for_each(|w| *w *= s);
        }
        if let Some(omegas) = g.shaft_omegas.as_mut() {
            omegas.iter_mut().for_each(|w| *w *= s.sqrt());
        }
        if let Ok(solved) = solve_point(plant, to, Some(&g)) {
            return Some(solved);
        }
    }
    if guess.thermal.is_some() {
        for s in [0.85, 0.7, 0.55, 0.4] {
            let mut g = guess.clone();
            if let Some(th) = g.thermal.as_mut() {
                // Metal, coolant, oil, wax; the exhaust wall follows the gas.
                for t in th.iter_mut().take(4) {
                    *t = t_amb + s * (*t - t_amb);
                }
            }
            if let Ok(solved) = solve_point(plant, to, Some(&g)) {
                return Some(solved);
            }
        }
    }
    None
}
