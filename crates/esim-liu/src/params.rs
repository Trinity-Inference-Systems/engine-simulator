//! Engine parameters of LiU Diesel 2, mirroring the structure of `ice_param.mat`.

use serde::Deserialize;

/// Engine and model parameters of LiU Diesel 2 (a Scania 13 L diesel).
///
/// The fields mirror the nested Matlab struct `ice_param` one to one; Matlab
/// 1-based indices map to Rust 0-based indices (`c(1)` is `c[0]`). Units are
/// SI as in the original: Pa, K, kg/s, rad/s, Nm, J.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Params {
    /// Number of crankshaft revolutions per power stroke `n_r` (-).
    pub n_r: f64,
    /// Ambient temperature `T_amb` (K).
    #[serde(rename = "T_amb")]
    pub t_amb: f64,
    /// Ambient pressure `p_amb` (Pa).
    pub p_amb: f64,
    /// Turbine outlet (aftertreatment system) pressure `p_ats` (Pa).
    pub p_ats: f64,
    /// Total displacement volume `V_D` (m^3).
    #[serde(rename = "V_D")]
    pub v_d: f64,
    /// Number of cylinders `n_cyl` (-).
    pub n_cyl: f64,
    /// Per-cylinder displacement volume `V_d` (m^3) (not used by the model).
    #[serde(rename = "V_d")]
    pub v_d_cyl: f64,
    /// Compression ratio `r_c` (-).
    pub r_c: f64,
    /// Charge-air (compressor outlet) volume `V_c` (m^3).
    #[serde(rename = "V_c")]
    pub v_c: f64,
    /// Intake-manifold volume `V_im` (m^3).
    #[serde(rename = "V_im")]
    pub v_im: f64,
    /// Exhaust-manifold volume `V_em` (m^3).
    #[serde(rename = "V_em")]
    pub v_em: f64,
    /// Specific gas constant of air `R_a` (J/(kg K)).
    #[serde(rename = "R_a")]
    pub r_a: f64,
    /// Specific gas constant of exhaust gas `R_e` (J/(kg K)).
    #[serde(rename = "R_e")]
    pub r_e: f64,
    /// Isentropic exponent of exhaust gas `gamma_e` (-).
    pub gamma_e: f64,
    /// Isentropic exponent of air `gamma_air` (-).
    pub gamma_air: f64,
    /// Specific heat of air at constant pressure `c_pa` (J/(kg K)).
    pub c_pa: f64,
    /// Specific heat of exhaust gas at constant pressure `c_pe` (J/(kg K)).
    pub c_pe: f64,
    /// Charge-air-cooler outlet temperature `T_cac` (K).
    #[serde(rename = "T_cac")]
    pub t_cac: f64,
    /// Intake-manifold temperature `T_im` (K).
    #[serde(rename = "T_im")]
    pub t_im: f64,
    /// Fuel lower heating value `q_HV` (J/kg).
    #[serde(rename = "q_HV")]
    pub q_hv: f64,
    /// Stoichiometric air-to-fuel ratio `AFs` (-).
    #[serde(rename = "AFs")]
    pub a_fs: f64,
    /// Scavenging/exhaust efficiency factor `eta_sc` (-).
    pub eta_sc: f64,
    /// Volumetric efficiency `eta_vol` (-).
    pub eta_vol: f64,
    /// Exhaust-manifold-to-ambient heat-transfer parameter `c_emh` (-).
    pub c_emh: f64,
    /// Turbocharger moment of inertia `J_tc` (kg m^2).
    #[serde(rename = "J_tc")]
    pub j_tc: f64,
    /// Injection-coefficient vector `d_inj` (not used by the model).
    pub d_inj: [f64; 6],
    /// Friction-mean-effective-pressure coefficients `c_fric` (Pa).
    pub c_fric: [f64; 4],
    /// Specific-heat-ratio coefficients `c_gamma` (-).
    pub c_gamma: [f64; 3],
    /// Indicated-efficiency calibration coefficients `c_inj` (-).
    pub c_inj: [f64; 6],
    /// Pumping-loss coefficients `c_pmep` (Pa).
    pub c_pmep: [f64; 2],
    /// Compressor map parameters `comp`.
    pub comp: Comp,
    /// Constraint limits `constr`.
    pub constr: Constr,
    /// Throttle parameters `throttle`.
    pub throttle: Throttle,
    /// Turbine parameters `turb`.
    pub turb: Turb,
    /// Wastegate parameters `wastegate`.
    pub wastegate: Wastegate,
}

/// Compressor map parameters, the `param.comp` struct of the original model.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Comp {
    /// Flattened coefficient vector (not used by the model).
    pub vector: Vec<f64>,
    /// Mass-flow correction vector (not used by the model).
    #[serde(rename = "delta_Wc")]
    pub delta_wc: Vec<f64>,
    /// Choke-line mass-flow coefficients `C_Wch` (-).
    #[serde(rename = "C_Wch")]
    pub c_wch: [f64; 4],
    /// Choke-line pressure-ratio coefficients `C_PIch` (-).
    #[serde(rename = "C_PIch")]
    pub c_pich: [f64; 3],
    /// Surge-line (zero-slope) mass-flow coefficients `C_Wzs` (kg/s).
    #[serde(rename = "C_Wzs")]
    pub c_wzs: [f64; 2],
    /// Surge-line (zero-slope) pressure-ratio coefficients `C_PIzs` (-).
    #[serde(rename = "C_PIzs")]
    pub c_pizs: [f64; 2],
    /// Ellipse-exponent coefficients `C_cur` (-).
    #[serde(rename = "C_cur")]
    pub c_cur: [f64; 3],
    /// Ellipse shape factor `Gamma_PIcs` (not used by the model).
    #[serde(rename = "Gamma_PIcs")]
    pub gamma_pi_cs: f64,
    /// Speed scaling `C_s` (not used by the model).
    #[serde(rename = "C_s")]
    pub c_s: f64,
    /// Enthalpy-rise model coefficients `C_b` (-).
    #[serde(rename = "C_b")]
    pub c_b: [f64; 2],
    /// Friction-loss model coefficients `C_a` (-).
    #[serde(rename = "C_a")]
    pub c_a: [f64; 3],
    /// Friction-loss scale `C_loss` (-).
    #[serde(rename = "C_loss")]
    pub c_loss: f64,
    /// Specific heat of air in the compressor model `Cp_air` (J/(kg K)).
    #[serde(rename = "Cp_air")]
    pub cp_air: f64,
    /// Impeller diameter `D_2` (m).
    #[serde(rename = "D_2")]
    pub d_2: f64,
    /// Maximum isentropic enthalpy rise `Delta_h_max` (J/kg).
    #[serde(rename = "Delta_h_max")]
    pub delta_h_max: f64,
    /// Radius of gyration `R_comp` (not used by the model).
    #[serde(rename = "R_comp")]
    pub r_comp: f64,
    /// Map reference temperature `T_ref` (K).
    #[serde(rename = "T_ref")]
    pub t_ref: f64,
    /// Map reference pressure `p_ref` (Pa).
    #[serde(rename = "p_ref")]
    pub p_ref: f64,
    /// Map reference air density `rho1` (kg/m^3).
    pub rho1: f64,
    /// Maximum map mass flow `Wc_max_map` (kg/s).
    #[serde(rename = "Wc_max_map")]
    pub wc_max_map: f64,
    /// Maximum map speed `Nc_max_map` (corrected rpm; the original's comment says rad/s,
    /// but its code divides a corrected speed in rpm by this value).
    #[serde(rename = "Nc_max_map")]
    pub nc_max_map: f64,
    /// Maximum map pressure ratio `PI_max_map` (-).
    #[serde(rename = "PI_max_map")]
    pub pi_max_map: f64,
    /// Pressure-ratio correction scale `alpha_kPiW0` (not used by the model).
    #[serde(rename = "alpha_kPiW0")]
    pub alpha_k_pi_w0: f64,
    /// Isentropic exponent used inside the compressor model `gamma_air` (-).
    pub gamma_air: f64,
}

/// Constraint limits, the `param.constr` struct of the original model.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Constr {
    /// Torque-limit coefficients below 1000 rpm `M_max1` (Nm, Nm/krpm^2).
    #[serde(rename = "M_max1")]
    pub m_max1: [f64; 3],
    /// Torque-limit coefficients 1000-1300 rpm `M_max2` (Nm, Nm/krpm).
    #[serde(rename = "M_max2")]
    pub m_max2: [f64; 2],
    /// Torque-limit coefficients 1300-1900 rpm `M_max3` (Nm, Nm/krpm).
    #[serde(rename = "M_max3")]
    pub m_max3: [f64; 2],
    /// Maximum engine speed `N_ice_max` (rpm) (not used by the model; constraint 2 uses a
    /// literal 2400 Nm torque limit).
    #[serde(rename = "N_ice_max")]
    pub n_ice_max: f64,
    /// Minimum engine speed `N_ice_min` (rpm) (not used by the model).
    #[serde(rename = "N_ice_min")]
    pub n_ice_min: f64,
    /// Minimum turbine efficiency `eta_tm_min` (-).
    pub eta_tm_min: f64,
    /// Minimum equivalence-ratio margin `lambda_min` (-).
    pub lambda_min: f64,
    /// Input upper bounds `u_max` (-) (not used by the model; [`crate::evaluate`] does
    /// not clamp inputs).
    pub u_max: [f64; 3],
    /// Input lower bounds `u_min` (-) (not used by the model).
    pub u_min: [f64; 3],
    /// State upper bounds `x_max` (Pa, Pa, Pa, rad/s) (not used by the model).
    pub x_max: [f64; 4],
    /// State lower bounds `x_min` (Pa, Pa, Pa, rad/s) (not used by the model).
    pub x_min: [f64; 4],
}

/// Throttle parameters, the `param.throttle` struct of the original model.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Throttle {
    /// Throttle effective area `A` (m^2).
    #[serde(rename = "A")]
    pub a: f64,
    /// Throttle discharge coefficient `Cd` (-).
    #[serde(rename = "Cd")]
    pub cd: f64,
    /// Throttle-position shaping coefficients `c_thr` (not used by the model).
    #[serde(rename = "c_thr")]
    pub c_thr: [f64; 2],
}

/// Turbine parameters, the `param.turb` struct of the original model.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Turb {
    /// Turbine radius `R_t` (m).
    #[serde(rename = "R_t")]
    pub r_t: f64,
    /// Turbine radius, duplicate field `R_turb` (not used by the model).
    #[serde(rename = "R_turb")]
    pub r_turb: f64,
    /// Optimal-BSR polynomial coefficients `c_BSR0..2` (-).
    #[serde(rename = "c_BSR0")]
    pub c_bsr0: f64,
    /// Optimal-BSR polynomial coefficient `c_BSR1` (-).
    #[serde(rename = "c_BSR1")]
    pub c_bsr1: f64,
    /// Optimal-BSR polynomial coefficient `c_BSR2` (-).
    #[serde(rename = "c_BSR2")]
    pub c_bsr2: f64,
    /// Peak-efficiency polynomial coefficients `c_eta0..2` (-).
    pub c_eta0: f64,
    /// Peak-efficiency polynomial coefficient `c_eta1` (-).
    #[serde(rename = "c_eta1")]
    pub c_eta1: f64,
    /// Peak-efficiency polynomial coefficient `c_eta2` (-).
    #[serde(rename = "c_eta2")]
    pub c_eta2: f64,
    /// Efficiency-curvature polynomial coefficients `c_max0..1` (-).
    pub c_max0: f64,
    /// Efficiency-curvature polynomial coefficient `c_max1` (-).
    #[serde(rename = "c_max1")]
    pub c_max1: f64,
    /// Corrected mass-flow polynomial `k0` (-).
    pub k0: [f64; 2],
    /// Corrected mass-flow polynomial `k1` (-).
    pub k1: [f64; 2],
    /// Corrected mass-flow polynomial `k2` (-).
    pub k2: [f64; 3],
}

/// Wastegate parameters, the `param.wastegate` struct of the original model.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct Wastegate {
    /// Wastegate effective area `A` (m^2).
    #[serde(rename = "A")]
    pub a: f64,
    /// Wastegate discharge coefficient `Cd` (-).
    #[serde(rename = "Cd")]
    pub cd: f64,
    /// Wastegate-position shaping coefficients `c_wg` (not used by the model).
    #[serde(rename = "c_wg")]
    pub c_wg: [f64; 2],
}

impl Params {
    /// Construct [`Params`] from the JSON content of `ice_param.mat`
    /// (the fixture `tests/fixtures/ice_param.json`).
    ///
    /// # Errors
    ///
    /// Returns the JSON deserialization error if `json` is not a valid serialization
    /// of the parameter struct.
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(json)
    }
}
