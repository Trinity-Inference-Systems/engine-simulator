//! Injection control pressure (ICP) system of electro-hydraulic unit injection (the
//! International generation 2 system of the DT 466 EPA04, design document
//! `docs/design/vgt-egr-icp.md`, Section 4).
//!
//! Lube oil is the hydraulic medium: a gear-driven high-pressure pump fills the oil rail,
//! the injection pressure regulator (IPR) spills to the sump, a relief valve caps the
//! pressure, and each injection draws the intensifier's oil volume, `r` times the fuel
//! volume it injects (area ratio `r` = 7.1). One state, the rail gauge pressure `p`:
//!
//! ```text
//! dp/dt  = β / V · (Q_pump − Q_ipr − Q_relief − Q_inj)
//! Q_pump = D · n_pump · max(0, 1 − p / p_0)                       volumetric loss to p_0
//! Q_ipr  = C_d · A_ipr (1 − u) · F(p),   F(p) = sqrt(2/ρ) · p / sqrt(p + p_lin)
//! Q_rel  = C_d · A_rel · x_rel(p) · F(p),   x_rel = clamp((p − p_rel)/Δp_rel, 0, 1)
//! Q_inj  = r · ṁ_f / ρ_f
//! P_drive = D · n_pump · p / η_m
//! ```
//!
//! `F` is the orifice law `sqrt(2 p/ρ)` with a finite slope at `p = 0` (`p_lin`), so the
//! spill and its derivative stay continuous through zero pressure. The step is
//! backward Euler: `Q` falls monotonically with `p`, so the residual
//! `p − p_k − Δt β/V Q(p)` rises monotonically and has one root, bracketed in
//! `[0, max(p_k, p_0)]` and found by safeguarded Newton. Backward Euler damps the
//! rail's stiff mode (`V / (β ∂Q/∂p)` is a few milliseconds) at any tick length.
//!
//! The injector driver computes each pulse width from the measured ICP; the delivered fuel
//! then scales with the square root of the true over the measured pressure, and no fuel
//! is injected while the true pressure times `r` is below the nozzle opening pressure
//! ([`delivered_fuel_kg`]).

use core::fmt;

/// An invalid ICP parameter or input, or a step that did not converge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IcpError {
    /// A parameter is not finite and positive; the name says which.
    InvalidParameter {
        /// Parameter name.
        name: &'static str,
        /// Its value.
        value: f64,
    },
    /// A step input is not finite.
    InvalidInput,
    /// The backward-Euler iteration did not converge; the last iterate (Pa).
    NotConverged(f64),
}

impl fmt::Display for IcpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter { name, value } => {
                write!(
                    f,
                    "ICP parameter {name} must be finite and positive, got {value}"
                )
            }
            Self::InvalidInput => write!(f, "ICP step input not finite"),
            Self::NotConverged(p) => write!(f, "ICP step did not converge (last {p} Pa)"),
        }
    }
}

impl std::error::Error for IcpError {}

/// Parameters of the ICP system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IcpParams {
    /// Oil volume at ICP: rail, pump outlet and passages (m^3).
    pub v_m3: f64,
    /// Effective bulk modulus of the oil (Pa).
    pub bulk_modulus_pa: f64,
    /// Geometric pump displacement per pump revolution (m^3).
    pub d_pump_m3: f64,
    /// Pump speed over crank speed (dimensionless).
    pub pump_ratio: f64,
    /// Pressure at which the pump's volumetric efficiency reaches zero (Pa).
    pub p_leak_zero_pa: f64,
    /// Pump mechanical-hydraulic efficiency (dimensionless, (0, 1]).
    pub eta_mech: f64,
    /// IPR spill area at zero duty (m^2).
    pub a_ipr_m2: f64,
    /// Discharge coefficient of the IPR and relief valves (dimensionless).
    pub cd: f64,
    /// Oil density (kg/m^3).
    pub rho_oil_kg_per_m3: f64,
    /// Laminar regularization pressure of the orifice law (Pa).
    pub p_lin_pa: f64,
    /// Relief valve opening pressure (Pa).
    pub p_relief_pa: f64,
    /// Relief valve pressure span from opening to full area (Pa).
    pub p_relief_span_pa: f64,
    /// Relief valve full area (m^2).
    pub a_relief_m2: f64,
    /// Oil volume drawn per injected fuel volume: the intensifier area ratio.
    pub intensification: f64,
    /// Nozzle valve opening pressure (Pa).
    pub vop_pa: f64,
}

/// The flows and drive power of one evaluation (m^3/s, W).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct IcpFlows {
    /// Rail gauge pressure (Pa).
    pub p_pa: f64,
    /// Pump delivery (m^3/s).
    pub q_pump_m3_per_s: f64,
    /// IPR spill (m^3/s).
    pub q_ipr_m3_per_s: f64,
    /// Relief spill (m^3/s).
    pub q_relief_m3_per_s: f64,
    /// Injector oil draw (m^3/s).
    pub q_inj_m3_per_s: f64,
    /// Pump drive power taken from the crank (W).
    pub p_drive_w: f64,
}

/// Newton iterations of one backward-Euler step before the step is declared failed.
const MAX_ITER: usize = 60;
/// Relative pressure tolerance of a step.
const TOL: f64 = 1.0e-12;

impl IcpParams {
    /// Validates the parameters.
    ///
    /// # Errors
    ///
    /// [`IcpError::InvalidParameter`] for a parameter that is not finite and positive, or
    /// a mechanical efficiency above 1.
    pub fn validated(self) -> Result<Self, IcpError> {
        let all = [
            ("v_m3", self.v_m3),
            ("bulk_modulus_pa", self.bulk_modulus_pa),
            ("d_pump_m3", self.d_pump_m3),
            ("pump_ratio", self.pump_ratio),
            ("p_leak_zero_pa", self.p_leak_zero_pa),
            ("eta_mech", self.eta_mech),
            ("a_ipr_m2", self.a_ipr_m2),
            ("cd", self.cd),
            ("rho_oil_kg_per_m3", self.rho_oil_kg_per_m3),
            ("p_lin_pa", self.p_lin_pa),
            ("p_relief_pa", self.p_relief_pa),
            ("p_relief_span_pa", self.p_relief_span_pa),
            ("a_relief_m2", self.a_relief_m2),
            ("intensification", self.intensification),
            ("vop_pa", self.vop_pa),
        ];
        for (name, value) in all {
            if !(value.is_finite() && value > 0.0) {
                return Err(IcpError::InvalidParameter { name, value });
            }
        }
        if self.eta_mech > 1.0 {
            return Err(IcpError::InvalidParameter {
                name: "eta_mech",
                value: self.eta_mech,
            });
        }
        Ok(self)
    }

    /// Pump revolutions per second at crank speed `omega` (rad/s).
    fn n_pump(&self, omega: f64) -> f64 {
        self.pump_ratio * omega.max(0.0) / (2.0 * core::f64::consts::PI)
    }

    /// Orifice flow per unit area at gauge pressure `p` (m^3/s per m^2).
    fn orifice(&self, p: f64) -> f64 {
        let p = p.max(0.0);
        self.cd * libm::sqrt(2.0 / self.rho_oil_kg_per_m3) * p / libm::sqrt(p + self.p_lin_pa)
    }

    /// Derivative of [`Self::orifice`] in `p`.
    fn d_orifice(&self, p: f64) -> f64 {
        let p = p.max(0.0);
        let s = libm::sqrt(p + self.p_lin_pa);
        self.cd * libm::sqrt(2.0 / self.rho_oil_kg_per_m3) * (p + 2.0 * self.p_lin_pa)
            / (2.0 * s * s * s)
    }

    /// Relief valve opening in [0, 1] at `p`, and its derivative.
    fn relief(&self, p: f64) -> (f64, f64) {
        let x = (p - self.p_relief_pa) / self.p_relief_span_pa;
        if x <= 0.0 {
            (0.0, 0.0)
        } else if x >= 1.0 {
            (1.0, 0.0)
        } else {
            (x, 1.0 / self.p_relief_span_pa)
        }
    }

    /// The flows at gauge pressure `p` (Pa), crank speed `omega` (rad/s), IPR duty `u`
    /// (clamped to [0, 1]) and injector oil draw `q_inj` (m^3/s).
    #[must_use]
    pub fn flows(&self, p: f64, omega: f64, u: f64, q_inj: f64) -> IcpFlows {
        let geo = self.d_pump_m3 * self.n_pump(omega);
        let q_pump = geo * (1.0 - p.max(0.0) / self.p_leak_zero_pa).max(0.0);
        let q_ipr = self.a_ipr_m2 * (1.0 - u.clamp(0.0, 1.0)) * self.orifice(p);
        let q_rel = self.a_relief_m2 * self.relief(p).0 * self.orifice(p);
        IcpFlows {
            p_pa: p,
            q_pump_m3_per_s: q_pump,
            q_ipr_m3_per_s: q_ipr,
            q_relief_m3_per_s: q_rel,
            q_inj_m3_per_s: q_inj,
            p_drive_w: geo * p.max(0.0) / self.eta_mech,
        }
    }

    /// Net inflow `Q(p)` and its derivative.
    fn net(&self, p: f64, omega: f64, u: f64, q_inj: f64) -> (f64, f64) {
        let f = self.flows(p, omega, u, q_inj);
        let geo = self.d_pump_m3 * self.n_pump(omega);
        let dq_pump = if p > 0.0 && p < self.p_leak_zero_pa {
            -geo / self.p_leak_zero_pa
        } else {
            0.0
        };
        let (x, dx) = self.relief(p);
        let d_or = self.d_orifice(p);
        let a_ipr = self.a_ipr_m2 * (1.0 - u.clamp(0.0, 1.0));
        let dq_out = a_ipr * d_or + self.a_relief_m2 * (x * d_or + dx * self.orifice(p));
        (
            f.q_pump_m3_per_s - f.q_ipr_m3_per_s - f.q_relief_m3_per_s - q_inj,
            dq_pump - dq_out,
        )
    }

    /// One backward-Euler step of length `dt` (s) from gauge pressure `p0` (Pa) at crank
    /// speed `omega` (rad/s), IPR duty `u` and injector oil draw `q_inj` (m^3/s), held
    /// over the step; returns the flows at the new pressure. The pressure stays at or
    /// above zero (gauge): the rail cannot fall below the sump.
    ///
    /// # Errors
    ///
    /// [`IcpError::InvalidInput`] for an input that is not finite,
    /// [`IcpError::NotConverged`] when the iteration does not converge.
    pub fn step(
        &self,
        p0: f64,
        dt: f64,
        omega: f64,
        u: f64,
        q_inj: f64,
    ) -> Result<IcpFlows, IcpError> {
        if !(p0.is_finite()
            && dt.is_finite()
            && dt >= 0.0
            && omega.is_finite()
            && u.is_finite()
            && q_inj.is_finite()
            && q_inj >= 0.0)
        {
            return Err(IcpError::InvalidInput);
        }
        let k = dt * self.bulk_modulus_pa / self.v_m3;
        let res = |p: f64| {
            let (q, dq) = self.net(p, omega, u, q_inj);
            (p - p0 - k * q, 1.0 - k * dq)
        };
        // Bracket: r(0) <= 0 unless the rail empties to the sump; r(p_hi) > 0 because the
        // pump delivers nothing above p_0.
        if res(0.0).0 >= 0.0 {
            return Ok(self.flows(0.0, omega, u, q_inj));
        }
        let hi_raw = p0.max(self.p_leak_zero_pa) + self.p_lin_pa;
        if !(hi_raw.is_finite() && hi_raw > 0.0) {
            return Err(IcpError::InvalidInput);
        }
        let (mut lo, mut hi) = (0.0, hi_raw);
        let mut p = p0.clamp(lo, hi);
        for _ in 0..MAX_ITER {
            let (r, dr) = res(p);
            if r == 0.0 {
                return Ok(self.flows(p, omega, u, q_inj));
            }
            if r > 0.0 {
                hi = p;
            } else {
                lo = p;
            }
            let mut next = p - r / dr;
            if !(next > lo && next < hi) {
                next = 0.5 * (lo + hi);
            }
            if (next - p).abs() <= TOL * next.abs().max(self.p_lin_pa) {
                return Ok(self.flows(next, omega, u, q_inj));
            }
            p = next;
        }
        Err(IcpError::NotConverged(p))
    }

    /// The IPR duty that holds gauge pressure `p` (Pa) steady at crank speed `omega`
    /// (rad/s) with injector oil draw `q_inj` (m^3/s); outside [0, 1] when the regulator
    /// cannot hold `p` (above 1: the pump cannot deliver enough; below 0: it delivers too
    /// much even with the spill fully open).
    #[must_use]
    pub fn steady_duty(&self, p: f64, omega: f64, q_inj: f64) -> f64 {
        let f = self.flows(p, omega, 0.0, q_inj);
        let spill = f.q_pump_m3_per_s - f.q_relief_m3_per_s - q_inj;
        let denom = self.a_ipr_m2 * self.orifice(p);
        if denom <= 0.0 {
            return if spill >= 0.0 { 0.0 } else { 1.0 };
        }
        1.0 - spill / denom
    }

    /// Injector oil draw (m^3/s) of fuel mass flow `mdot_f` (kg/s) at fuel density
    /// `rho_f` (kg/m^3).
    #[must_use]
    pub fn oil_draw_m3_per_s(&self, mdot_f: f64, rho_f: f64) -> f64 {
        self.intensification * mdot_f.max(0.0) / rho_f
    }
}

/// Fuel per cylinder and cycle (kg) the injectors deliver for the command `q_cmd` (kg)
/// computed by the injector driver from the measured ICP `p_meas` (Pa gauge) when the
/// true ICP is `p_true` (Pa gauge): the pulse width meters `q_cmd` at `sqrt(p_meas)`,
/// the nozzle flows at `sqrt(p_true)`, and nothing is injected while `r p_true` is below
/// the nozzle opening pressure or the driver reads no pressure.
#[must_use]
pub fn delivered_fuel_kg(params: &IcpParams, q_cmd: f64, p_true: f64, p_meas: f64) -> f64 {
    if q_cmd <= 0.0 || p_meas <= 0.0 || params.intensification * p_true < params.vop_pa {
        return 0.0;
    }
    q_cmd * libm::sqrt(p_true / p_meas)
}
