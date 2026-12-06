//! The mean-value cylinder bank: air charge with volumetric efficiency, residual-gas and
//! burned-fraction bookkeeping, fuel and combustion efficiency, indicated work, pumping,
//! peak pressure, the exhaust state from the cylinder energy balance, and the degradation
//! hooks ([design document](../../../docs/design/cylinder-and-crankshaft.md)).
//!
//! The bank is an algebraic edge between the intake and exhaust manifold volumes: it holds
//! no state and is evaluated inside every right-hand-side call of the air path. It returns
//! the intake stream, the exhaust stream, the net indicated torque, the pumping and peak
//! pressures for friction, and the energy terms for the ledger. The exhaust state is not
//! correlated: it is the enthalpy the cylinder's energy balance (X1) leaves after indicated
//! work and wall heat, so the balance closes to rounding by construction.

use libm::{exp, pow, tanh};
use std::f64::consts::PI;

use esim_thermo::{T_REF_K, ThermoError, WorkingGas};

use crate::volume::{GasPoint, Stream};

/// Errors of the cylinder bank: rejected parameters, rejected evaluation inputs, fuel
/// injected at zero or negative speed, and a property inversion that could not be
/// completed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CylinderError {
    /// A parameter of [`CylinderParams`] is outside its physical range; `name` says
    /// which.
    InvalidParameter {
        /// Name of the offending parameter.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// An evaluation input is outside its physical domain; `name` says which.
    InvalidInput {
        /// Name of the offending input.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// Fuel was injected at zero or negative engine speed: a controller error.
    FuelWithoutSpeed,
    /// A temperature inversion failed; the wrapped error says which property could not
    /// be reached.
    Thermo(ThermoError),
}

impl core::fmt::Display for CylinderError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidParameter { name, value } => {
                write!(f, "invalid parameter {name}, got {value}")
            }
            Self::InvalidInput { name, value } => {
                write!(f, "invalid input {name}, got {value}")
            }
            Self::FuelWithoutSpeed => write!(f, "fuel injected at zero or negative speed"),
            Self::Thermo(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for CylinderError {}

/// Rejects a non-finite parameter in an array of coefficients.
fn check_finite(name: &'static str, vals: &[f64]) -> Result<(), CylinderError> {
    for v in vals {
        if !v.is_finite() {
            return Err(CylinderError::InvalidParameter { name, value: *v });
        }
    }
    Ok(())
}

/// Bank geometry (facts or derived).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    /// Bore (m).
    pub bore_m: f64,
    /// Stroke (m).
    pub stroke_m: f64,
    /// Connecting-rod length (m). Reserved for the crank-angle level; the mean-value
    /// equations do not use it.
    pub rod_m: f64,
    /// Number of cylinders.
    pub n_cyl: u32,
    /// Compression ratio (dimensionless).
    pub r_c: f64,
}

impl Geometry {
    /// Total displacement (m^3).
    #[must_use]
    pub fn v_d_m3(&self) -> f64 {
        self.n_cyl as f64 * PI / 4.0 * self.bore_m * self.bore_m * self.stroke_m
    }

    /// Clearance volume per cylinder (m^3), `V_d / (z (r_c − 1))`.
    #[must_use]
    pub fn v_c_cyl_m3(&self) -> f64 {
        self.v_d_m3() / (self.n_cyl as f64 * (self.r_c - 1.0))
    }

    /// Mean piston speed `c_m = 2 S n / 60` (m/s) at speed `n_rpm` (rpm).
    #[must_use]
    pub fn mean_piston_speed(&self, n_rpm: f64) -> f64 {
        2.0 * self.stroke_m * n_rpm / 60.0
    }
}

/// Liquid fuel; the gaseous stoichiometry lives in the [`WorkingGas`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FuelData {
    /// Lower heating value (J/kg), defined with water as vapour.
    pub lhv_j_per_kg: f64,
    /// Liquid specific heat (J/(kg K)).
    pub cp_liquid_j_per_kg_k: f64,
    /// Density at the reference temperature (kg/m^3): specific gravity times 999.0.
    pub rho_ref_kg_per_m3: f64,
    /// Reference temperature of `rho_ref` (K), 288.71 K (15.56 °C).
    pub t_rho_ref_k: f64,
    /// Thermal expansion coefficient (1/K).
    pub beta_per_k: f64,
}

/// Volumetric-efficiency factors, (A2)–(A5):
///
/// ```text
/// η_n   = k_vol (c_v0 + c_v1 n̂ + c_v2 n̂²),   n̂ = n / 1000 rpm                 (A3)
/// η_p   = (r_c − Π_e^(1/γ_im)) / (r_c − 1),   Π_e = p_em / p_im              (A4)
/// η_T   = T_im / (T_im + ΔT_ch)                                              (A5)
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VolumetricEfficiency {
    /// Speed-polynomial coefficients `c_v0, c_v1, c_v2` of (A3) (dimensionless).
    pub c_v: [f64; 3],
    /// Apply the residual-gas factor (A4); false sets `η_p ≡ 1`.
    pub residual_correction: bool,
    /// Charge heating `ΔT_ch` (K), (A5); 0 disables (`η_T ≡ 1`).
    pub dt_charge_k: f64,
}

/// Combustion efficiency against λ, (C1)–(C2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CombustionEfficiency {
    /// Complete combustion, `η_c ≡ 1` (the LiU Diesel 2 M2 set; requires λ ≥ 1 so that
    /// `f_e ≤ 1`).
    Complete,
    /// Smoke-limited mixing model, (C1)–(C2): a smooth p-norm minimum of `L(λ)` and
    /// `λ`, so `η_c ≤ min(L, λ)`, positive, and exact in both limits.
    Smoke {
        /// Logistic depth `a_c` (dimensionless).
        a_c: f64,
        /// Logistic width `b_c` (dimensionless λ).
        b_c: f64,
        /// p-norm exponent (dimensionless).
        p: f64,
    },
}

impl CombustionEfficiency {
    /// η_c at the oxygen-based air-fuel equivalence ratio `lambda`, (C1)–(C2), with the
    /// wear hook `a_c_wear` added to `a_c`: 1 for complete combustion; 0 at λ = 0.
    #[must_use]
    pub fn eta_c(&self, lambda: f64, a_c_wear: f64) -> f64 {
        match *self {
            CombustionEfficiency::Complete => 1.0,
            CombustionEfficiency::Smoke { a_c, b_c, p } => {
                let a = a_c + a_c_wear;
                let l = (1.0 - 2.0 * a / (1.0 + exp((lambda - 1.0) / b_c))).max(0.0);
                if l == 0.0 || lambda <= 0.0 {
                    return 0.0;
                }
                let phi = 1.0 / lambda;
                l / pow(1.0 + pow(l * phi, p), 1.0 / p)
            }
        }
    }
}

/// Gross indicated efficiency, (I2)–(I5):
///
/// ```text
/// η_ig  = η_otto(γ_cyl(φ)) · η_cal(n, q̂) · η_soi(Δθ)                          (I2)
/// γ_cyl = c_γ0 + c_γ1 φ + c_γ2 φ²,   η_otto = 1 − r_c^(1 − γ_cyl)             (I3)
/// η_cal = c_0 + c_n1 n̂ + c_n2 n̂² + c_q2(n̂)(q̂ − c_q1(n̂))²,  q̂ = q_f / 100 mg (I4)
/// η_soi = 1 / (1 + k_θ Δθ²)                                                   (I5)
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IndicatedEfficiency {
    /// Specific-heat-ratio coefficients `c_γ0, c_γ1, c_γ2` of (I3) (dimensionless).
    pub c_gamma: [f64; 3],
    /// Speed polynomial `c_0, c_n1, c_n2` of (I4) (dimensionless).
    pub c_n: [f64; 3],
    /// Fuel-parabola centre `c_10, c_11` of (I4); `c_q1(n̂) = c_10 + c_11 n̂` (mg/100).
    pub c_q1: [f64; 2],
    /// Fuel-parabola curvature `c_20, c_21, c_22` of (I4); `c_q2(n̂) = c_20 + c_21 n̂ +
    /// c_22 n̂²` (dimensionless). Zeros disable the fuel dependence.
    pub c_q2: [f64; 3],
    /// Timing sensitivity `k_θ` (1/deg^2), (I5).
    pub k_theta_per_deg2: f64,
}

/// Pumping mean effective pressure, (P1):
///
/// ```text
/// PMEP = c_p0 + c_p1 (p_em − p_im) + c_m² (c_i ρ_im + c_e ρ_em),  c_m = 2 S n / 60
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pumping {
    /// Constant term (Pa).
    pub c_p0_pa: f64,
    /// Slope on the manifold pressure difference (dimensionless).
    pub c_p1: f64,
    /// Intake-valve loss coefficient `c_i = (π²/12)(A_p/(C_d Ā_iv))²` (dimensionless).
    pub c_i: f64,
    /// Exhaust-valve loss coefficient `c_e` (dimensionless).
    pub c_e: f64,
}

/// Peak pressure, (P2): a polytropic compression and the constant-volume part of a
/// limited-pressure (Seiliger) cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PeakPressure {
    /// Polytropic compression exponent `n_c` (dimensionless).
    pub n_c: f64,
    /// Fraction of the heat released at constant volume `x_cv` (dimensionless).
    pub x_cv: f64,
}

/// Wall-heat model, (W1)–(W2):
///
/// ```text
/// Q_wall  = (hA)_ref (ṁ_e / ṁ_e,ref)^0.8 (T_g,eff − T_m)                      (W1)
/// T_g,eff = T_im + θ_g ΔT_ad,   ΔT_ad = η_c ṁ_f LHV / (ṁ_e c_p(1000 K, f_e))  (W2)
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallHeat {
    /// Fitted heat-transfer level `(hA)_ref` (W/K).
    pub ha_ref_w_per_k: f64,
    /// Reference exhaust flow at which `(hA)_ref` is fitted (kg/s).
    pub mdot_ref_kg_per_s: f64,
    /// Flow-scaling exponent (0.8, K13).
    pub exponent: f64,
    /// Weight of the adiabatic temperature rise `θ_g` (dimensionless).
    pub theta_g: f64,
}

/// How the exhaust state (and with it the wall heat) is closed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExhaustClosure {
    /// (X1) with (W1): exhaust enthalpy predicted, wall heat modelled.
    EnergyBalance(WallHeat),
    /// LiU Diesel 2 Eq. 21: `T_e = η_sc Π_e^(1−1/γ_a) r_c^(1−γ_a) (q_in/c_pa +
    /// T_im r_c^(γ_a−1))` with `q_in = ṁ_f LHV / ṁ_e`; wall heat is the residual of
    /// (X2). The M2 parameter set of the LiU mapping.
    LiuIdealCycle {
        /// Scavening/exhaust efficiency factor `η_sc` (dimensionless).
        eta_sc: f64,
        /// Isentropic exponent of air `γ_a` (dimensionless).
        gamma_a: f64,
        /// Specific heat of air at constant pressure `c_pa` (J/(kg K)).
        cp_a_j_per_kg_k: f64,
    },
}

/// All parameters of one cylinder bank.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderParams {
    /// Bank geometry.
    pub geometry: Geometry,
    /// Liquid fuel.
    pub fuel: FuelData,
    /// Volumetric efficiency.
    pub vol: VolumetricEfficiency,
    /// Combustion efficiency.
    pub comb: CombustionEfficiency,
    /// Indicated efficiency.
    pub ind: IndicatedEfficiency,
    /// Pumping.
    pub pump: Pumping,
    /// Peak pressure.
    pub peak: PeakPressure,
    /// Exhaust closure.
    pub exhaust: ExhaustClosure,
    /// Smoke-limited λ (dimensionless): the lowest λ the controller allows at full
    /// fuel; the plant reports the margin `λ − λ_smoke`.
    pub lambda_smoke: f64,
    /// Standstill regularization speed `ω_ε` (rad/s), (M1)/(K17). The bank's pumping
    /// scaling `s(ω)` uses it so that (X2) closes at every speed; it is the same value
    /// the crankshaft carries.
    pub omega_eps_rad_per_s: f64,
    /// Enable the optional first-order injection lag ([`CylinderBank::fuel_rate`]).
    pub injection_lag: bool,
}

/// Cylinder degradation hooks; the new-engine values are the [`Default`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderWear {
    /// Injector flow factor on the fuel command (1 when new).
    pub k_inj: f64,
    /// Injector offset added to the fuel command (kg per cycle; 0 when new).
    pub dq_inj_kg: f64,
    /// Spray-quality factor on `η_cal` (1 when new).
    pub k_eta_inj: f64,
    /// Timing offset added to `Δθ` (deg; 0 when new).
    pub dtheta_soi_deg: f64,
    /// Combustion degradation added to `a_c` (dimensionless; 0 when new).
    pub a_c_wear: f64,
    /// Breathing factor on `η_n` (1 when new).
    pub k_vol: f64,
    /// Blow-by fraction of the trapped charge, [0, 1] (0 when new); a third stream at
    /// `(h_e, f_e)` to the crankcase boundary, with `ṁ_e` reduced by it.
    pub x_blowby: f64,
    /// Deposit factor on `(hA)_ref` (1 when new).
    pub k_wall: f64,
}

impl Default for CylinderWear {
    fn default() -> Self {
        Self {
            k_inj: 1.0,
            dq_inj_kg: 0.0,
            k_eta_inj: 1.0,
            dtheta_soi_deg: 0.0,
            a_c_wear: 0.0,
            k_vol: 1.0,
            x_blowby: 0.0,
            k_wall: 1.0,
        }
    }
}

/// Inputs of one evaluation; everything but the two points is held over the tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderInputs<'a> {
    /// Intake-manifold state. Its own gas constant gives the intake density (A1); the
    /// M2 LiU comparison forces `R_a` = 287 through it.
    pub im: &'a GasPoint,
    /// Exhaust-manifold state.
    pub em: &'a GasPoint,
    /// Engine speed (rpm).
    pub n_rpm: f64,
    /// Delivered fuel per cylinder and cycle (kg): `k_inj q_cmd + Δq_inj`, after the
    /// optional injection lag.
    pub q_fuel_kg: f64,
    /// Injection timing error `Δθ = θ_soi − θ_soi,cal(n, q_f)` (deg).
    pub dtheta_soi_deg: f64,
    /// Metal node temperature (K), held over the tick (K14).
    pub t_metal_k: f64,
    /// Fuel temperature (K).
    pub t_fuel_k: f64,
    /// Cylinder-out temperature cached at the tick start (K): the starting guess of
    /// the enthalpy inversion, never the previous evaluation's result.
    pub t_e_guess_k: f64,
    /// Degradation hooks.
    pub wear: &'a CylinderWear,
}

/// Outputs of one cylinder evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderOutput {
    /// Intake stream im → cylinder, carrying the intake point's `h` and `f`.
    pub intake: Stream,
    /// Exhaust stream cylinder → em, `(ṁ_e, h_e, f_e)`; reduced by the blow-by.
    pub exhaust: Stream,
    /// Blow-by stream cylinder → crankcase boundary at `(h_e, f_e)`; zero when new.
    pub blowby: Stream,
    /// Bank fuel flow `ṁ_f` (kg/s), (F1).
    pub mdot_fuel_kg_per_s: f64,
    /// Burned-gas creation `ṁ_f (1 + afr_s η_c)` (kg/s), for the ledger.
    pub mdot_b_created_kg_per_s: f64,
    /// Fuel energy entering the gas `P_fuel` (W), (E3); the assembly's `fuel_e` term.
    pub p_fuel_w: f64,
    /// Chemical energy leaving unreleased `P_unburned` (W), (E4); a signal.
    pub p_unburned_w: f64,
    /// Gross indicated mean effective pressure (Pa).
    pub imep_g_pa: f64,
    /// Pumping mean effective pressure (Pa), (P1).
    pub pmep_pa: f64,
    /// Peak cylinder pressure (Pa), (P2).
    pub p_max_pa: f64,
    /// Wall heat `Q_wall` (W): (W1), or the residual of (X2) under
    /// [`ExhaustClosure::LiuIdealCycle`].
    pub q_wall_w: f64,
    /// Oxygen-based air-fuel equivalence ratio λ, (B1); infinite at zero fuel flow.
    pub lambda: f64,
    /// Combustion efficiency (dimensionless), (C2).
    pub eta_c: f64,
    /// Gross indicated efficiency (dimensionless), (I2).
    pub eta_ig: f64,
    /// Volumetric efficiency (dimensionless), (A2).
    pub eta_vol: f64,
    /// Cylinder-out temperature (K).
    pub t_e_k: f64,
    /// Residual-gas mass fraction `x_r` (dimensionless), (A6).
    pub x_r: f64,
    /// Trapped temperature at intake valve closing `T_1` (K), (A7).
    pub t_ivc_k: f64,
    /// Trapped equivalence ratio `λ_1` (dimensionless), (A9); infinite at zero fuel.
    pub lambda_trapped: f64,
    /// Smoke margin `λ − λ_smoke` (dimensionless).
    pub smoke_margin: f64,
}

impl CylinderOutput {
    /// Net indicated torque `Tq_ind` (N·m) at crank speed `omega` (rad/s) with the
    /// standstill regularization `omega_eps` (rad/s), (M1):
    /// `V_d / (4π) [IMEP_g − PMEP s(ω)]`.
    #[must_use]
    pub fn indicated_torque_n_m(&self, v_d_m3: f64, omega: f64, omega_eps: f64) -> f64 {
        v_d_m3 / (4.0 * PI) * (self.imep_g_pa - self.pmep_pa * tanh(omega / omega_eps))
    }

    /// Net indicated power `P_i,net = Tq_ind ω` (W), the ledger term `w_ind`.
    #[must_use]
    pub fn p_ind_net_w(&self, v_d_m3: f64, omega: f64, omega_eps: f64) -> f64 {
        self.indicated_torque_n_m(v_d_m3, omega, omega_eps) * omega
    }
}

/// Relative flow `r_ε = ṁ/ṁ_ref` below which the wall-heat flow factor of (W1) turns
/// linear in the flow (cylinder design, numerical treatment): `1e-3`, three orders below
/// the idle flow, where it changes `Q_wall` by less than 1e-5.
pub const WALL_FLOW_EPS: f64 = 1.0e-3;

/// The flow factor of (W1) at relative flow `r = ṁ/ṁ_ref` (dimensionless) and exponent
/// `exponent`: `r (r² + r_ε²)^((a−1)/2)`, which is `r^a` above [`WALL_FLOW_EPS`] and
/// linear in `r` below it.
#[must_use]
pub fn wall_flow_factor(r: f64, exponent: f64) -> f64 {
    r * pow(
        r * r + WALL_FLOW_EPS * WALL_FLOW_EPS,
        (exponent - 1.0) / 2.0,
    )
}

/// The residual-gas volumetric-efficiency factor η_p, (A4): the residual left in the
/// clearance volume at exhaust pressure re-expands isentropically to intake pressure, so
/// it occupies `V_c Π_e^(1/γ)` of the swept-plus-clearance volume at intake valve
/// closing. `Π_e` is the exhaust-to-intake pressure ratio (dimensionless) and `gamma_im`
/// the intake specific-heat ratio.
#[must_use]
pub fn residual_eta_p(r_c: f64, pi_e: f64, gamma_im: f64) -> f64 {
    (r_c - pow(pi_e, 1.0 / gamma_im)) / (r_c - 1.0)
}

/// The charge-heating volumetric-efficiency factor η_T, (A5): the trapped charge is
/// `dt_charge_k` (K) above the manifold.
#[must_use]
pub fn charge_heating_eta_t(t_im_k: f64, dt_charge_k: f64) -> f64 {
    t_im_k / (t_im_k + dt_charge_k)
}

/// The cylinder bank: parameters, working gas and the derived constants they give.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderBank {
    params: CylinderParams,
    gas: WorkingGas,
    afr_stoich: f64,
    r_air: f64,
    r_prod: f64,
    v_d_m3: f64,
    v_c_cyl_m3: f64,
}

impl CylinderBank {
    /// The bank from `params` and the working gas (fresh air burning the fuel).
    ///
    /// # Errors
    ///
    /// [`CylinderError::InvalidParameter`] for a parameter outside its physical range.
    pub fn new(params: CylinderParams, gas: WorkingGas) -> Result<Self, CylinderError> {
        let g = &params.geometry;
        if !(g.bore_m.is_finite() && g.bore_m > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "geometry.bore_m",
                value: g.bore_m,
            });
        }
        if !(g.stroke_m.is_finite() && g.stroke_m > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "geometry.stroke_m",
                value: g.stroke_m,
            });
        }
        if !(g.rod_m.is_finite() && g.rod_m > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "geometry.rod_m",
                value: g.rod_m,
            });
        }
        if g.n_cyl == 0 {
            return Err(CylinderError::InvalidParameter {
                name: "geometry.n_cyl",
                value: g.n_cyl as f64,
            });
        }
        if !(g.r_c.is_finite() && g.r_c > 1.0) {
            return Err(CylinderError::InvalidParameter {
                name: "geometry.r_c",
                value: g.r_c,
            });
        }
        let fuel = &params.fuel;
        if !(fuel.lhv_j_per_kg.is_finite() && fuel.lhv_j_per_kg > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "fuel.lhv_j_per_kg",
                value: fuel.lhv_j_per_kg,
            });
        }
        if !(fuel.cp_liquid_j_per_kg_k.is_finite() && fuel.cp_liquid_j_per_kg_k > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "fuel.cp_liquid_j_per_kg_k",
                value: fuel.cp_liquid_j_per_kg_k,
            });
        }
        if !(fuel.rho_ref_kg_per_m3.is_finite() && fuel.rho_ref_kg_per_m3 > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "fuel.rho_ref_kg_per_m3",
                value: fuel.rho_ref_kg_per_m3,
            });
        }
        if !fuel.t_rho_ref_k.is_finite() {
            return Err(CylinderError::InvalidParameter {
                name: "fuel.t_rho_ref_k",
                value: fuel.t_rho_ref_k,
            });
        }
        if !fuel.beta_per_k.is_finite() {
            return Err(CylinderError::InvalidParameter {
                name: "fuel.beta_per_k",
                value: fuel.beta_per_k,
            });
        }
        let vol = &params.vol;
        check_finite("vol.c_v", &vol.c_v)?;
        if !(vol.dt_charge_k.is_finite() && vol.dt_charge_k >= 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "vol.dt_charge_k",
                value: vol.dt_charge_k,
            });
        }
        if let CombustionEfficiency::Smoke { a_c, b_c, p } = params.comb {
            if !(a_c.is_finite() && a_c >= 0.0) {
                return Err(CylinderError::InvalidParameter {
                    name: "comb.a_c",
                    value: a_c,
                });
            }
            if !(b_c.is_finite() && b_c > 0.0) {
                return Err(CylinderError::InvalidParameter {
                    name: "comb.b_c",
                    value: b_c,
                });
            }
            if !(p.is_finite() && p > 0.0) {
                return Err(CylinderError::InvalidParameter {
                    name: "comb.p",
                    value: p,
                });
            }
        }
        let ind = &params.ind;
        check_finite("ind.c_gamma", &ind.c_gamma)?;
        check_finite("ind.c_n", &ind.c_n)?;
        check_finite("ind.c_q1", &ind.c_q1)?;
        check_finite("ind.c_q2", &ind.c_q2)?;
        if !(ind.k_theta_per_deg2.is_finite() && ind.k_theta_per_deg2 >= 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "ind.k_theta_per_deg2",
                value: ind.k_theta_per_deg2,
            });
        }
        let pump = &params.pump;
        if !pump.c_p0_pa.is_finite() {
            return Err(CylinderError::InvalidParameter {
                name: "pump.c_p0_pa",
                value: pump.c_p0_pa,
            });
        }
        if !pump.c_p1.is_finite() {
            return Err(CylinderError::InvalidParameter {
                name: "pump.c_p1",
                value: pump.c_p1,
            });
        }
        if !(pump.c_i.is_finite() && pump.c_i >= 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "pump.c_i",
                value: pump.c_i,
            });
        }
        if !(pump.c_e.is_finite() && pump.c_e >= 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "pump.c_e",
                value: pump.c_e,
            });
        }
        let peak = &params.peak;
        if !(peak.n_c.is_finite() && peak.n_c > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "peak.n_c",
                value: peak.n_c,
            });
        }
        if !(peak.x_cv.is_finite() && (0.0..=1.0).contains(&peak.x_cv)) {
            return Err(CylinderError::InvalidParameter {
                name: "peak.x_cv",
                value: peak.x_cv,
            });
        }
        match params.exhaust {
            ExhaustClosure::EnergyBalance(w) => {
                if !(w.ha_ref_w_per_k.is_finite() && w.ha_ref_w_per_k >= 0.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.ha_ref_w_per_k",
                        value: w.ha_ref_w_per_k,
                    });
                }
                if !(w.mdot_ref_kg_per_s.is_finite() && w.mdot_ref_kg_per_s > 0.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.mdot_ref_kg_per_s",
                        value: w.mdot_ref_kg_per_s,
                    });
                }
                if !(w.exponent.is_finite() && w.exponent > 0.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.exponent",
                        value: w.exponent,
                    });
                }
                if !(w.theta_g.is_finite() && (0.0..=1.0).contains(&w.theta_g)) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.theta_g",
                        value: w.theta_g,
                    });
                }
            }
            ExhaustClosure::LiuIdealCycle {
                eta_sc,
                gamma_a,
                cp_a_j_per_kg_k,
            } => {
                if !(eta_sc.is_finite() && eta_sc > 0.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.eta_sc",
                        value: eta_sc,
                    });
                }
                if !(gamma_a.is_finite() && gamma_a > 1.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.gamma_a",
                        value: gamma_a,
                    });
                }
                if !(cp_a_j_per_kg_k.is_finite() && cp_a_j_per_kg_k > 0.0) {
                    return Err(CylinderError::InvalidParameter {
                        name: "exhaust.cp_a_j_per_kg_k",
                        value: cp_a_j_per_kg_k,
                    });
                }
            }
        }
        if !(params.lambda_smoke.is_finite() && params.lambda_smoke > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "lambda_smoke",
                value: params.lambda_smoke,
            });
        }
        if !(params.omega_eps_rad_per_s.is_finite() && params.omega_eps_rad_per_s > 0.0) {
            return Err(CylinderError::InvalidParameter {
                name: "omega_eps_rad_per_s",
                value: params.omega_eps_rad_per_s,
            });
        }
        Ok(Self {
            params,
            afr_stoich: gas.afr_stoich(),
            r_air: gas.r_j_per_kg_k(0.0),
            r_prod: gas.r_j_per_kg_k(1.0),
            v_d_m3: g.v_d_m3(),
            v_c_cyl_m3: g.v_c_cyl_m3(),
            gas,
        })
    }

    /// Bank displacement `V_d` (m^3), all cylinders.
    #[must_use]
    pub fn v_d_m3(&self) -> f64 {
        self.v_d_m3
    }

    /// Standstill regularization speed `ω_ε` (rad/s) of the indicated torque, (M1).
    #[must_use]
    pub fn omega_eps_rad_per_s(&self) -> f64 {
        self.params.omega_eps_rad_per_s
    }

    /// Mole-change term `e_mol(η_c)` (J per kg fuel), (E2): `R_u T_REF` times the moles
    /// of gas created per kilogram of fuel, the difference between the constant-volume
    /// and constant-pressure heating values. It does not depend on EGR or excess air.
    #[must_use]
    pub fn e_mol_j_per_kg(&self, eta_c: f64) -> f64 {
        T_REF_K
            * ((1.0 + self.afr_stoich * eta_c) * self.r_prod - self.afr_stoich * eta_c * self.r_air)
    }

    /// Optional injection lag: `d q_f / dt = (k_inj q_cmd − q_f)/τ_inj` with
    /// `τ_inj = 60/(n z)` (half a firing interval, K16). Returns 0 when
    /// [`CylinderParams::injection_lag`] is off.
    #[must_use]
    pub fn fuel_rate(&self, q_cmd_kg: f64, q_f_kg: f64, n_rpm: f64, wear: &CylinderWear) -> f64 {
        if !self.params.injection_lag || n_rpm <= 0.0 {
            return 0.0;
        }
        let z = self.params.geometry.n_cyl as f64;
        let q_target = (wear.k_inj * q_cmd_kg + wear.dq_inj_kg).max(0.0);
        (q_target - q_f_kg) * (n_rpm * z / 60.0)
    }

    /// One evaluation of the bank, in the design's fixed order: (A1)–(A5) → (F1) →
    /// (B1)–(B3), (C1)–(C2) → (I1)–(I5) → (P1) → (X0) → (W1)–(W2) → (X1) and `T_e` →
    /// (A6)–(A9) → (P2). No iteration: the trapped state uses the `T_e` of the same
    /// evaluation.
    ///
    /// At `n ≤ 0` or zero cylinder flow the bank returns zero streams (carrying the
    /// intake point's properties at zero mass flow, and no fuel, burned-gas creation or
    /// energy), `Q_wall = 0`, `IMEP_g = 0` and `p_max = p_im`; fuel with `n ≤ 0` is
    /// rejected as a controller error.
    ///
    /// # Errors
    ///
    /// [`CylinderError::InvalidInput`] for a negative or non-finite pressure,
    /// temperature, fuel quantity or timing offset, a non-finite gas constant,
    /// enthalpy or density in the points, or `f_im ∉ [0, 1]`;
    /// [`CylinderError::FuelWithoutSpeed`] for fuel with `n ≤ 0`;
    /// [`CylinderError::Thermo`] when the enthalpy inversion fails.
    pub fn evaluate(&self, x: &CylinderInputs) -> Result<CylinderOutput, CylinderError> {
        let im = x.im;
        let em = x.em;
        for (name, v) in [
            ("im.p_pa", im.p_pa),
            ("im.t_k", im.t_k),
            ("em.p_pa", em.p_pa),
            ("em.t_k", em.t_k),
            ("t_metal_k", x.t_metal_k),
            ("t_fuel_k", x.t_fuel_k),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(CylinderError::InvalidInput { name, value: v });
            }
        }
        for (name, v) in [
            ("im.r_j_per_kg_k", im.r_j_per_kg_k),
            ("im.h_j_per_kg", im.h_j_per_kg),
            ("em.rho_kg_per_m3", em.rho_kg_per_m3),
            ("q_fuel_kg", x.q_fuel_kg),
            ("dtheta_soi_deg", x.dtheta_soi_deg),
            ("n_rpm", x.n_rpm),
        ] {
            if !v.is_finite() {
                return Err(CylinderError::InvalidInput { name, value: v });
            }
        }
        if !(0.0..=1.0).contains(&im.f) {
            return Err(CylinderError::InvalidInput {
                name: "im.f",
                value: im.f,
            });
        }
        if x.q_fuel_kg < 0.0 {
            return Err(CylinderError::InvalidInput {
                name: "q_fuel_kg",
                value: x.q_fuel_kg,
            });
        }
        if x.q_fuel_kg > 0.0 && x.n_rpm <= 0.0 {
            return Err(CylinderError::FuelWithoutSpeed);
        }

        let p = &self.params;
        let z = p.geometry.n_cyl as f64;
        let r_c = p.geometry.r_c;
        let n = x.n_rpm;
        let wear = x.wear;

        // (A1)–(A5): volumetric efficiency and cylinder air flow.
        let rho_im = im.p_pa / (im.r_j_per_kg_k * im.t_k);
        let n_hat = n / 1000.0;
        let cv = p.vol.c_v;
        let eta_n = wear.k_vol * (cv[0] + cv[1] * n_hat + cv[2] * n_hat * n_hat);
        let pi_e = em.p_pa / im.p_pa;
        let eta_p = if p.vol.residual_correction {
            residual_eta_p(r_c, pi_e, self.gas.gamma(im.t_k, im.f)).max(0.0)
        } else {
            1.0
        };
        let eta_t = charge_heating_eta_t(im.t_k, p.vol.dt_charge_k);
        let eta_vol = (eta_n * eta_p * eta_t).max(0.0);
        let mdot_cyl = eta_vol * rho_im * self.v_d_m3 * n / 120.0;

        // Domain: n ≤ 0 or non-positive cylinder flow -> zero streams.
        if n <= 0.0 || mdot_cyl <= 0.0 {
            return Ok(self.zero_output(im, em, n, p));
        }

        // (F1): fuel flow. The delivered quantity carries the command-side hooks.
        let q_f = x.q_fuel_kg;
        let mdot_f = z * n * q_f / 120.0;
        let mdot_gas = mdot_cyl + mdot_f;

        // (B1)–(B3), (C1)–(C2): equivalence ratio, combustion efficiency, f_e.
        let afr = self.afr_stoich;
        let lambda = if mdot_f == 0.0 {
            f64::INFINITY
        } else {
            mdot_cyl * (1.0 - im.f) / (afr * mdot_f)
        };
        // Even with Complete combustion, at most the available fresh O2 (lambda) can burn
        // without exceeding stoichiometric burned-gas fraction f_e = 1.
        let eta_c = self.combustion_efficiency(lambda, mdot_f, wear).min(lambda);
        let phi = if lambda.is_finite() {
            1.0 / lambda
        } else {
            0.0
        };
        let f_e = ((mdot_cyl * im.f + mdot_f * (1.0 + afr * eta_c)) / mdot_gas).clamp(0.0, 1.0);

        // (I1)–(I5): gross indicated work. Guard the rich tail (phi >> 1) so tiny lambda
        // transients cannot drive gamma_cyl <= 1 while keeping lean/normal phi untouched.
        let ind = &p.ind;
        let phi_g = phi.min(2.0);
        let gamma_cyl =
            (ind.c_gamma[0] + ind.c_gamma[1] * phi_g + ind.c_gamma[2] * phi_g * phi_g).max(1.01);
        // At λ = 0 (no fresh air) φ → ∞ and γ_cyl has no finite limit; the mixture
        // releases no energy (η_c = 0) and η_otto takes its rich limit 1.
        let eta_otto = if lambda == 0.0 {
            1.0
        } else {
            1.0 - pow(r_c, 1.0 - gamma_cyl)
        };
        let q_hat = q_f * 1.0e4; // mg per cycle, over 100 mg
        let c_q1 = ind.c_q1[0] + ind.c_q1[1] * n_hat;
        let c_q2 = ind.c_q2[0] + ind.c_q2[1] * n_hat + ind.c_q2[2] * n_hat * n_hat;
        let eta_cal = wear.k_eta_inj
            * (ind.c_n[0]
                + ind.c_n[1] * n_hat
                + ind.c_n[2] * n_hat * n_hat
                + c_q2 * (q_hat - c_q1) * (q_hat - c_q1));
        let dtheta = x.dtheta_soi_deg + wear.dtheta_soi_deg;
        let eta_soi = 1.0 / (1.0 + ind.k_theta_per_deg2 * dtheta * dtheta);
        let eta_ig = eta_otto * eta_cal * eta_soi;
        let p_ig = eta_ig * eta_c * mdot_f * p.fuel.lhv_j_per_kg;
        let imep_g_pa = 120.0 * p_ig / (self.v_d_m3 * n);

        // (P1): pumping.
        let c_m = p.geometry.mean_piston_speed(n);
        let pmep_pa = p.pump.c_p0_pa
            + p.pump.c_p1 * (em.p_pa - im.p_pa)
            + c_m * c_m * (p.pump.c_i * rho_im + p.pump.c_e * em.rho_kg_per_m3);

        // (X0): net indicated power with the standstill factor s(ω).
        let omega = PI * n / 30.0;
        let s_omega = tanh(omega / p.omega_eps_rad_per_s);
        let p_pump = pmep_pa * self.v_d_m3 * n * s_omega / 120.0;
        let p_i_net = p_ig - p_pump;

        // (E3)–(E4): fuel energy terms.
        let e_mol = self.e_mol_j_per_kg(eta_c);
        let p_fuel = mdot_f
            * (eta_c * p.fuel.lhv_j_per_kg
                + p.fuel.cp_liquid_j_per_kg_k * (x.t_fuel_k - T_REF_K)
                + e_mol);
        let p_unburned = (1.0 - eta_c) * mdot_f * p.fuel.lhv_j_per_kg;
        let mdot_b_created = mdot_f * (1.0 + afr * eta_c);

        // (W1)–(W2) and (X1): wall heat, exhaust enthalpy and temperature.
        let (q_wall, h_e, t_e) = match p.exhaust {
            ExhaustClosure::EnergyBalance(w) => {
                let cp_1000 = self.gas.cp_j_per_kg_k(1000.0, f_e);
                let dt_ad = eta_c * mdot_f * p.fuel.lhv_j_per_kg / (mdot_gas * cp_1000);
                let t_g_eff = im.t_k + w.theta_g * dt_ad;
                // (W1) with the flow factor `r (r² + r_ε²)^((a−1)/2)`: `r^a` above `r_ε`,
                // linear in the flow below it, so that the specific wall heat
                // `Q_wall/ṁ` stays bounded as a coasting engine comes to rest.
                let flow = wall_flow_factor(mdot_gas / w.mdot_ref_kg_per_s, w.exponent);
                let q_wall = wear.k_wall * w.ha_ref_w_per_k * flow * (t_g_eff - x.t_metal_k);
                // (X1) written so that it reduces to h_e = h_im exactly at zero fuel.
                let sigma = p_fuel - p_i_net - q_wall;
                let h_e = im.h_j_per_kg * (mdot_cyl / mdot_gas) + sigma / mdot_gas;
                let t_e = self
                    .gas
                    .temperature_from_h(h_e, f_e, x.t_e_guess_k)
                    .map_err(CylinderError::Thermo)?;
                (q_wall, h_e, t_e)
            }
            ExhaustClosure::LiuIdealCycle {
                eta_sc,
                gamma_a,
                cp_a_j_per_kg_k,
            } => {
                let q_in = mdot_f * p.fuel.lhv_j_per_kg / mdot_gas;
                let t_e = eta_sc
                    * pow(em.p_pa / im.p_pa, 1.0 - 1.0 / gamma_a)
                    * pow(r_c, 1.0 - gamma_a)
                    * (q_in / cp_a_j_per_kg_k + im.t_k * pow(r_c, gamma_a - 1.0));
                let h_e = self.gas.h_j_per_kg(t_e, f_e);
                // Wall heat: the residual of (X2); `p_fuel` already multiplies by `eta_c`
                // and therefore excludes `p_unburned`.
                let q_wall = mdot_cyl * im.h_j_per_kg + p_fuel - p_i_net - mdot_gas * h_e;
                (q_wall, h_e, t_e)
            }
        };

        // (A6)–(A9): residual and trapped state, from the T_e of this evaluation.
        let m_a = 120.0 * mdot_cyl / (n * z);
        let m_r = em.p_pa * self.v_c_cyl_m3 / (self.gas.r_j_per_kg_k(f_e) * t_e);
        let x_r = m_r / (m_r + m_a);
        let t_1 = (1.0 - x_r) * (im.t_k + p.vol.dt_charge_k) + x_r * t_e;
        let f_1 = (m_a * im.f + m_r * f_e) / (m_a + m_r);
        let lambda_1 = if q_f == 0.0 {
            f64::INFINITY
        } else {
            (m_a * (1.0 - im.f) + m_r * (1.0 - f_e)) / (afr * q_f)
        };

        // (P2): peak pressure.
        let p_mot = im.p_pa * pow(r_c, p.peak.n_c);
        let t_2 = t_1 * pow(r_c, p.peak.n_c - 1.0);
        let q_c = eta_c * q_f * p.fuel.lhv_j_per_kg / (m_a + m_r + q_f);
        let c_v = self.gas.cv_j_per_kg_k(t_2, f_1);
        let p_max_pa = p_mot * (1.0 + p.peak.x_cv * q_c / (c_v * t_2));

        // Blow-by: a third stream at (h_e, f_e); ṁ_e reduced by it.
        let mdot_bb = wear.x_blowby * mdot_cyl;
        let mdot_e = mdot_gas - mdot_bb;

        Ok(CylinderOutput {
            intake: Stream::from_point(mdot_cyl, im),
            exhaust: Stream {
                mdot_kg_per_s: mdot_e,
                h_j_per_kg: h_e,
                f: f_e,
            },
            blowby: Stream {
                mdot_kg_per_s: mdot_bb,
                h_j_per_kg: h_e,
                f: f_e,
            },
            mdot_fuel_kg_per_s: mdot_f,
            mdot_b_created_kg_per_s: mdot_b_created,
            p_fuel_w: p_fuel,
            p_unburned_w: p_unburned,
            imep_g_pa,
            pmep_pa,
            p_max_pa,
            q_wall_w: q_wall,
            lambda,
            eta_c,
            eta_ig,
            eta_vol,
            t_e_k: t_e,
            x_r,
            t_ivc_k: t_1,
            lambda_trapped: lambda_1,
            smoke_margin: lambda - p.lambda_smoke,
        })
    }

    /// η_c from (C1)–(C2), or 1 at zero fuel flow (L(∞)), or 0 at λ = 0.
    fn combustion_efficiency(&self, lambda: f64, mdot_f: f64, wear: &CylinderWear) -> f64 {
        if mdot_f == 0.0 {
            return 1.0;
        }
        self.params.comb.eta_c(lambda, wear.a_c_wear)
    }

    /// The zero-flow output: zero streams carrying the intake point's properties, no
    /// fuel, `IMEP_g = 0`, `p_max = p_im`; the pumping mean effective pressure keeps its
    /// algebraic (P1) value at the held states. The crank still does the pumping work
    /// `P_pump` of (X0) on the gas (an integrator stage can reach `n < 0`, where
    /// `n s(ω) > 0`); with no stream to carry it, it leaves as wall heat, `Q_wall =
    /// P_pump`, so (X2) closes. At standstill both are zero.
    fn zero_output(
        &self,
        im: &GasPoint,
        em: &GasPoint,
        n_rpm: f64,
        p: &CylinderParams,
    ) -> CylinderOutput {
        let rho_im = im.p_pa / (im.r_j_per_kg_k * im.t_k);
        let c_m = p.geometry.mean_piston_speed(n_rpm);
        let pmep_pa = p.pump.c_p0_pa
            + p.pump.c_p1 * (em.p_pa - im.p_pa)
            + c_m * c_m * (p.pump.c_i * rho_im + p.pump.c_e * em.rho_kg_per_m3);
        let s_omega = tanh(PI * n_rpm / 30.0 / p.omega_eps_rad_per_s);
        let p_pump = pmep_pa * self.v_d_m3 * n_rpm * s_omega / 120.0;
        let zero = Stream {
            mdot_kg_per_s: 0.0,
            h_j_per_kg: im.h_j_per_kg,
            f: im.f,
        };
        CylinderOutput {
            intake: zero,
            exhaust: zero,
            blowby: zero,
            mdot_fuel_kg_per_s: 0.0,
            mdot_b_created_kg_per_s: 0.0,
            p_fuel_w: 0.0,
            p_unburned_w: 0.0,
            imep_g_pa: 0.0,
            pmep_pa,
            p_max_pa: im.p_pa,
            q_wall_w: p_pump,
            lambda: f64::INFINITY,
            eta_c: 1.0,
            eta_ig: 0.0,
            eta_vol: 0.0,
            t_e_k: im.t_k,
            x_r: 0.0,
            t_ivc_k: im.t_k + p.vol.dt_charge_k,
            lambda_trapped: f64::INFINITY,
            smoke_margin: f64::INFINITY,
        }
    }
}
