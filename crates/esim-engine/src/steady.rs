//! Steady operating points by pseudo-transient continuation (design document section
//! 11), with time marching as the verification cross-check.
//!
//! A steady point is a state with `f(y) = 0` for given held inputs. The unknowns are the
//! dynamic states of `y_f` without the ledger, the crank phase or the actuator states
//! (actuators sit at their commands), plus the thermal states. Air path and thermal
//! network are solved as one coupled system: every residual evaluation holds the
//! thermal temperatures of its own iterate (metal, oil, exhaust wall, and the coolant
//! as the cold side of the coolant coolers) before it evaluates the air path, and the
//! thermal network receives the air path's instantaneous ledger rates instead of tick
//! averages, which is the same at steady state. The method is pseudo-transient
//! continuation with switched evolution relaxation: for small `δ` it is implicit Euler
//! time marching, for large `δ` Newton's method, and the SER rule moves from one to the
//! other as the residual falls.

use esim_plant::{ThermalInputs, ThermalNetwork, ThermalState};
use esim_solve::{OdeSystem, linalg::LuFactors};

use crate::airpath::AirPath;
use crate::error::EngineError;
use crate::spec::Plant;

/// The f64 unit roundoff.
const EPS: f64 = 2.220446049250313e-16;

/// Relative tolerance of the steady solve.
const RTOL: f64 = 1.0e-10;

/// Relative bound of the physical residuals (design document section 11).
const PHYSICAL_RTOL: f64 = 1.0e-9;

/// Initial pseudo-time step `δ_0` (s).
const DELTA_0: f64 = 1.0e-3;

/// Upper bound on the pseudo-time step `δ` (s). At `δ = DELTA_MAX` the `1/δ` term is
/// negligible against the Jacobian, so the iteration is in the Newton regime.
const DELTA_MAX: f64 = 1.0e12;

/// Exhaust temperature of the cold guess (K), design document section 11.
const T_EXHAUST_GUESS_K: f64 = 600.0;

/// Turbocharger speed of the cold guess as a fraction of its maximum.
const OMEGA_TC_GUESS_FRACTION: f64 = 0.2;

/// Crank speed of the cold guess in free mode as a fraction of high-idle speed.
const OMEGA_CRANK_GUESS_FRACTION: f64 = 0.5;

/// Fallback crank speed of the cold guess in free mode when no positive finite
/// high-idle speed is available (rad/s).
const OMEGA_CRANK_GUESS_FALLBACK: f64 = 100.0;

/// Absolute tolerance and time scale of one state kind in the weighted residual norm
/// and the update criterion (design document section 11).
#[derive(Clone, Copy)]
struct KindTol {
    atol: f64,
    tau: f64,
}

const KIND_MASS: KindTol = KindTol {
    atol: 1.0e-12,
    tau: 1.0e-3,
};
const KIND_ENERGY: KindTol = KindTol {
    atol: 1.0e-6,
    tau: 1.0e-3,
};
const KIND_FLOW: KindTol = KindTol {
    atol: 1.0e-12,
    tau: 1.0e-3,
};
const KIND_SPEED: KindTol = KindTol {
    atol: 1.0e-6,
    tau: 1.0e-3,
};
const KIND_TEMP: KindTol = KindTol {
    atol: 1.0e-9,
    tau: 1.0,
};
/// The coolant entry in the coolant-enthalpy state: an energy (J) on the thermal
/// time scale.
const KIND_THERMAL_ENERGY: KindTol = KindTol {
    atol: 1.0e-6,
    tau: 1.0,
};

/// The initial guess of a steady solve (design document section 11). Every field left
/// `None` takes its cold-guess value.
#[derive(Clone, Debug, Default)]
pub struct SteadyGuess {
    /// Per volume: pressure (Pa), temperature (K), burned fraction.
    pub volumes: Option<Vec<(f64, f64, f64)>>,
    /// Per backward compressor: the flow state `W_c` (kg/s).
    pub comp_flows: Option<Vec<f64>>,
    /// Per shaft: the speed `ω` (rad/s).
    pub shaft_omegas: Option<Vec<f64>>,
    /// Crank speed `ω_e` (rad/s), in free mode.
    pub crank_omega: Option<f64>,
    /// The five thermal temperatures `[T_m, T_c, T_o, T_wax, T_w]` (K); the solver
    /// converts the coolant entry to its energy in the coolant-enthalpy state.
    pub thermal: Option<[f64; 5]>,
}

/// The result of a steady solve (design document section 10).
#[derive(Clone, Debug)]
pub struct SteadyResult {
    /// The full `y_f` at the steady point: ledger zero, crank phase zero, actuators at
    /// their clamped commands.
    pub y_f: Vec<f64>,
    /// The thermal state vector `[T_m, coolant, T_o, T_wax, T_w]`, whose coolant entry
    /// is the coolant energy (J) in the coolant-enthalpy state and the temperature (K)
    /// otherwise (the layout of the simulation's `y_s`); empty without a network.
    pub y_s: Vec<f64>,
    /// The signals at the steady point.
    pub signals: Vec<f64>,
    /// The weighted residual norm `‖F‖_w` at the end.
    pub residual: f64,
    /// The largest relative physical residual at the end (design document section 11:
    /// at most `1e-9` when converged).
    pub physical_residual: f64,
    /// Iterations performed.
    pub iterations: u32,
    /// True when both convergence criteria hold.
    pub converged: bool,
}

/// The pseudo-transient iteration over the reduced state, holding the air path, the
/// thermal network and all scratch buffers.
struct Solver<'a> {
    air: &'a mut AirPath,
    thermal: Option<&'a mut ThermalNetwork>,
    n_red: usize,
    n_red_air: usize,
    red_to_yf: Vec<usize>,
    kinds: Vec<KindTol>,
    y_f: Vec<f64>,
    dydt: Vec<f64>,
}

impl Solver<'_> {
    /// Assembles `y_f` from the reduced state `z`: air-path states at their mapped
    /// indices, actuators at their clamped commands, crank phase and ledger zero.
    fn assemble(&mut self, z: &[f64]) {
        self.y_f.fill(0.0);
        for (i, &k) in self.red_to_yf.iter().enumerate() {
            self.y_f[k] = z[i];
        }
        let layout = self.air.layout();
        for a in 0..layout.n_actuators {
            let (lo, hi) = self.air.actuator_bounds(a);
            self.y_f[layout.actuators_off + a] = self.air.held().commands[a].clamp(lo, hi);
        }
    }

    /// The residual `F(z)`: the air-path right-hand side at the thermal temperatures of
    /// `z`, reduced to the dynamic states, plus the thermal node rates fed the
    /// instantaneous ledger rates. Returns `false` when a component rejected the state.
    fn residual(&mut self, z: &[f64], f: &mut [f64]) -> bool {
        self.assemble(z);
        let th = self.n_red_air;
        if let Some(net) = self.thermal.as_deref() {
            let st = net.state_to(&z[th..th + 5]);
            self.air.hold_thermal(&st);
        }
        self.air.rhs(0.0, &self.y_f, &mut self.dydt);
        if self.air.rejection().is_some() {
            return false;
        }
        for (i, &k) in self.red_to_yf.iter().enumerate() {
            f[i] = self.dydt[k];
        }
        if let Some(net) = self.thermal.as_deref_mut() {
            let omega_e = match self.air.layout().crank_off {
                Some(off) => self.y_f[off],
                None => self.air.held().omega_e_rad_per_s,
            };
            let held = self.air.held();
            net.set_inputs(&ThermalInputs {
                n_rpm: omega_e * 60.0 / std::f64::consts::TAU,
                t_amb_k: held.t_amb_k,
                rho_amb_kg_per_m3: held.rho_amb_kg_per_m3,
                s_fan: held.s_fan,
                ram_air_m3_per_s: held.ram_air_m3_per_s,
                ledger: self.air.ledger_powers_from_slots(self.air.slot_rates()),
            });
            net.rhs(0.0, &z[th..th + 5], &mut f[th..th + 5]);
        }
        f[..self.n_red].iter().all(|v| v.is_finite())
    }

    /// The largest relative physical residual of the last [`Solver::residual`] call,
    /// at `z` (design document section 11).
    fn physical(&self, z: &[f64]) -> f64 {
        let mut worst = self.air.physical_residual(&self.y_f, &self.dydt);
        if let Some(net) = self.thermal.as_deref() {
            let th = self.n_red_air;
            for (bal, mag) in net.node_balances(&z[th..th + 5]) {
                let r = if !bal.is_finite() || !mag.is_finite() {
                    f64::INFINITY
                } else if bal == 0.0 {
                    0.0
                } else {
                    bal.abs() / mag
                };
                worst = if !worst.is_finite() || !r.is_finite() {
                    f64::INFINITY
                } else {
                    worst.max(r)
                };
            }
        }
        worst
    }

    /// The weighted residual norm `‖F‖_w = max_i |F_i| τ_i / (atol_i + rtol |z_i|)`.
    fn wnorm(&self, f: &[f64], z: &[f64]) -> f64 {
        let mut w = 0.0f64;
        for i in 0..self.n_red {
            let denom = self.kinds[i].atol + RTOL * z[i].abs();
            let term = f[i].abs() * self.kinds[i].tau / denom;
            if !term.is_finite() {
                return f64::INFINITY;
            }
            w = w.max(term);
        }
        w
    }

    /// The update criterion `|Δz_i| ≤ atol_i + rtol |z_i|` for every `i`.
    fn update_small(&self, dz: &[f64], z: &[f64]) -> bool {
        (0..self.n_red).all(|i| dz[i].abs() <= self.kinds[i].atol + RTOL * z[i].abs())
    }

    /// The component rejection of the last evaluation as an error.
    fn rejection_error(&self) -> EngineError {
        let (component, quantity, value) = self.air.rejection().unwrap_or(("?", "state", f64::NAN));
        EngineError::InvalidState {
            component: component.to_string(),
            quantity,
            value,
        }
    }
}

/// An `InvalidState` error for a wrong-length guess vector.
fn guess_length_error(quantity: &'static str, len: usize) -> EngineError {
    EngineError::InvalidState {
        component: "guess".to_string(),
        quantity,
        value: len as f64,
    }
}

/// Solves the steady operating point of `plant` for the held inputs already written
/// into its air path.
///
/// The held inputs — commands, boundary points, load, fuel and cooler cold sides — are
/// read from [`AirPath::held`]; write them before calling. The thermal temperatures are
/// unknowns of the solve, and the solve leaves the air path holding those of the
/// solution. `guess` seeds the iteration; missing fields take the cold guess (volumes
/// at the first boundary point, cylinder exhaust and turbine volumes at 600 K, shafts
/// at 20 % of their maximum speed, free crank at half its high-idle speed, thermal
/// nodes at the thermostat opening temperature). `max_iter` caps the SER iterations.
///
/// Converged when both criteria of design document section 11 hold: the Newton update
/// `|Δy_i| ≤ atol_i + rtol |y_i|` for every state, and every physical residual (volume
/// mass and energy, shaft and crank power, thermal node heat) at most `1e-9` of the
/// magnitudes it balances. The final update is applied to the result.
///
/// # Errors
///
/// [`EngineError::InvalidState`] for a guess of the wrong length, a non-physical guess,
/// or a guess a component rejects. A solve that does not converge within `max_iter`
/// returns its last iterate with `converged == false`.
pub fn steady_state(
    plant: &mut Plant,
    guess: Option<&SteadyGuess>,
    max_iter: u32,
) -> Result<SteadyResult, EngineError> {
    let air = &mut plant.air;
    let layout = air.layout();
    let n_vol = layout.n_volumes;
    let n_bw = layout.n_comp_flows;
    let n_shaft = layout.n_shafts;
    let crank_off = layout.crank_off;
    let dim = layout.dim;

    let enthalpy = plant
        .thermal
        .as_ref()
        .is_some_and(ThermalNetwork::coolant_enthalpy_state);
    let mut kinds: Vec<KindTol> = Vec::new();
    let mut red_to_yf: Vec<usize> = Vec::new();
    for i in 0..n_vol {
        kinds.extend_from_slice(&[KIND_MASS, KIND_MASS, KIND_ENERGY]);
        red_to_yf.extend_from_slice(&[layout.volume_m(i), layout.volume_mb(i), layout.volume_u(i)]);
    }
    for k in 0..n_bw {
        kinds.push(KIND_FLOW);
        red_to_yf.push(layout.comp_flow(k));
    }
    for j in 0..n_shaft {
        kinds.push(KIND_SPEED);
        red_to_yf.push(layout.shaft_omega(j));
    }
    if let Some(off) = crank_off {
        kinds.push(KIND_SPEED);
        red_to_yf.push(off);
    }
    let n_red_air = red_to_yf.len();
    if plant.thermal.is_some() {
        let coolant = if enthalpy {
            KIND_THERMAL_ENERGY
        } else {
            KIND_TEMP
        };
        kinds.extend_from_slice(&[KIND_TEMP, coolant, KIND_TEMP, KIND_TEMP, KIND_TEMP]);
    }
    let n_red = kinds.len();

    // ---- Initial guess ----
    let g = guess.cloned().unwrap_or_default();
    let mut z = vec![0.0; n_red];
    let ambient = air
        .held()
        .boundaries
        .first()
        .map_or((101_325.0, esim_thermo::T_REF_K), |b| (b.p_pa, b.t_k));
    let mut exhaust = vec![false; n_vol];
    for cy in &air.cylinders {
        if let Some(v) = cy.exhaust.volume_idx() {
            exhaust[v] = true;
        }
    }
    for t in &air.turbines {
        for node in [t.from, t.to] {
            if let Some(v) = node.volume_idx() {
                exhaust[v] = true;
            }
        }
    }
    let volumes: Vec<(f64, f64, f64)> = match g.volumes {
        Some(v) if v.len() != n_vol => return Err(guess_length_error("volumes", v.len())),
        Some(v) => v,
        None => (0..n_vol)
            .map(|i| {
                let t = if exhaust[i] {
                    T_EXHAUST_GUESS_K
                } else {
                    ambient.1
                };
                (ambient.0, t, 0.0)
            })
            .collect(),
    };
    for (i, &(p, t, f)) in volumes.iter().enumerate() {
        let st =
            air.volumes[i]
                .state(air.gas(), p, t, f)
                .map_err(|_| EngineError::InvalidState {
                    component: air.component_ids[i].clone(),
                    quantity: "guess",
                    value: p,
                })?;
        z[3 * i] = st.m_kg;
        z[3 * i + 1] = st.m_b_kg;
        z[3 * i + 2] = st.u_j;
    }
    if let Some(w) = g.comp_flows {
        if w.len() != n_bw {
            return Err(guess_length_error("comp_flows", w.len()));
        }
        z[3 * n_vol..3 * n_vol + n_bw].copy_from_slice(&w);
    }
    let shafts_at = 3 * n_vol + n_bw;
    match g.shaft_omegas {
        Some(w) if w.len() != n_shaft => return Err(guess_length_error("shaft_omegas", w.len())),
        Some(w) => z[shafts_at..shafts_at + n_shaft].copy_from_slice(&w),
        None => {
            for (j, sc) in plant.shaft_checks.iter().enumerate() {
                z[shafts_at + j] = OMEGA_TC_GUESS_FRACTION * sc.omega_max;
            }
        }
    }
    if crank_off.is_some() {
        let cold_omega = plant
            .crank_check
            .as_ref()
            .map(|cc| cc.omega_high_idle)
            .filter(|w| w.is_finite() && *w > 0.0)
            .map_or(OMEGA_CRANK_GUESS_FALLBACK, |w| {
                OMEGA_CRANK_GUESS_FRACTION * w
            });
        z[shafts_at + n_shaft] = g.crank_omega.unwrap_or(cold_omega);
    }
    if let (Some(net), Some(p)) = (plant.thermal.as_ref(), plant.thermal_params.as_ref()) {
        let t = g.thermal.unwrap_or([p.thermostat.t_open_k; 5]);
        let st = net.state_from(&ThermalState {
            t_metal_k: t[0],
            t_coolant_k: t[1],
            t_oil_k: t[2],
            t_wax_k: t[3],
            t_exhaust_wall_k: t[4],
        });
        z[n_red_air..].copy_from_slice(&st);
    }

    let mut solver = Solver {
        air,
        thermal: plant.thermal.as_mut(),
        n_red,
        n_red_air,
        red_to_yf,
        kinds,
        y_f: vec![0.0; dim],
        dydt: vec![0.0; dim],
    };

    let mut f = vec![0.0; n_red];
    let mut f_new = vec![0.0; n_red];
    let mut fp = vec![0.0; n_red];
    let mut z_new = vec![0.0; n_red];
    let mut jacob = vec![0.0; n_red * n_red];
    let mut mmat = vec![0.0; n_red * n_red];
    let mut dz = vec![0.0; n_red];
    let mut lu = LuFactors::new(n_red);

    if !solver.residual(&z, &mut f) {
        return Err(solver.rejection_error());
    }
    let mut w = solver.wnorm(&f, &z);
    let mut phys = solver.physical(&z);
    let mut delta = DELTA_0;
    let mut converged = false;
    let mut iterations = 0u32;

    while iterations < max_iter {
        iterations += 1;
        // Forward-difference Jacobian at z, perturbation sqrt(eps)·max(|z_j|, scale_j)
        // matching Sdirk. A rejected perturbed state leaves its column zero.
        // Skip algebraic diagnostic inversions (cooler/compressor t_out, compressor eta_is)
        // during inner Jacobian finite differences.
        solver.air.set_compute_signals(false);
        for col in 0..n_red {
            let scale = if col < n_red_air {
                solver.air.state_scale(solver.red_to_yf[col])
            } else {
                1.0
            };
            let h = EPS.sqrt() * z[col].abs().max(scale);
            let z_col = z[col];
            z[col] = z_col + h;
            let ok = solver.residual(&z, &mut fp);
            z[col] = z_col;
            for row in 0..n_red {
                jacob[row * n_red + col] = if ok { (fp[row] - f[row]) / h } else { 0.0 };
            }
        }
        solver.air.set_compute_signals(true);
        if delta < 1.0e-12 || !delta.is_finite() {
            break;
        }
        // M = I/δ − J; factor and solve M Δz = F.
        for row in 0..n_red {
            for col in 0..n_red {
                let diag = if row == col { 1.0 / delta } else { 0.0 };
                mmat[row * n_red + col] = diag - jacob[row * n_red + col];
            }
        }
        if lu.factor_in_place(&mmat, n_red).is_err() {
            delta /= 4.0;
            continue;
        }
        dz.copy_from_slice(&f);
        lu.solve(&mut dz);

        // Converged: the update and the physical residuals are small and the updated state
        // itself satisfies the physical residual criterion (avoiding tiny-delta false
        // convergence or post-update violations).
        if phys <= PHYSICAL_RTOL && solver.update_small(&dz, &z) {
            let mut ok = true;
            for i in 0..n_red {
                z_new[i] = z[i] + dz[i];
                ok &= z_new[i].is_finite();
            }
            for i in 0..n_vol {
                ok &= z_new[3 * i] > 0.0;
            }
            if ok && solver.residual(&z_new, &mut f_new) && solver.physical(&z_new) <= PHYSICAL_RTOL
            {
                z.copy_from_slice(&z_new);
                converged = true;
                break;
            }
        }

        // Candidate step: rejected (δ divided by 4) when non-finite, with a
        // non-positive volume mass, or rejected by a component.
        let mut bad = false;
        for i in 0..n_red {
            z_new[i] = z[i] + dz[i];
            bad |= !z_new[i].is_finite();
        }
        for i in 0..n_vol {
            bad |= z_new[3 * i] <= 0.0;
        }
        if bad || !solver.residual(&z_new, &mut f_new) {
            delta /= 4.0;
            continue;
        }
        let w_new = solver.wnorm(&f_new, &z_new);
        if !w_new.is_finite() {
            delta /= 4.0;
            continue;
        }
        // SER: δ_{n+1} = δ_n ‖F_n‖ / ‖F_{n+1}‖. Guard w_new == 0 (exact root) and clamp.
        delta = if w_new == 0.0 {
            DELTA_MAX
        } else {
            let ratio = w / w_new;
            if ratio > 1.0 {
                (delta * ratio.max(2.0)).min(DELTA_MAX)
            } else {
                (delta * ratio).max(1.0e-12)
            }
        };
        phys = solver.physical(&z_new);
        std::mem::swap(&mut z, &mut z_new);
        std::mem::swap(&mut f, &mut f_new);
        w = w_new;
    }

    // Final state: force diagnostic signals on so callers always receive populated signals,
    // then compute the residual and its norms at the result.
    solver.air.set_compute_signals(true);
    if !solver.residual(&z, &mut f) {
        return Err(solver.rejection_error());
    }
    let residual = solver.wnorm(&f, &z);
    let physical_residual = solver.physical(&z);
    Ok(SteadyResult {
        y_f: solver.y_f.clone(),
        y_s: if solver.thermal.is_some() {
            z[n_red_air..].to_vec()
        } else {
            Vec::new()
        },
        signals: solver.air.signals().to_vec(),
        residual,
        physical_residual,
        iterations,
        converged,
    })
}
