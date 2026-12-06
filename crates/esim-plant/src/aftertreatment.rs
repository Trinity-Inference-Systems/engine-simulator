//! Plant-coupled aftertreatment thermal, DOC, DPF, and SCR sub-model.
//!
//! Models a three-brick exhaust aftertreatment train (diesel oxidation catalyst, wall-flow
//! diesel particulate filter, and selective catalytic reduction catalyst) as a lumped
//! dynamic system coupled to the air path:
//!
//! - **Thermal energy balance**: gas passes sequentially through DOC -> DPF -> SCR via
//!   number-of-transfer-units effectiveness `eps = 1 - exp(-hA / C_g)`, with catalytic HC
//!   oxidation exotherm in the DOC, O2/NO2 soot oxidation exotherm in the DPF, and ambient
//!   losses on every brick. Integrating the power fluxes with the same RK4 weights closes
//!   the substrate thermal energy ledger to rounding error.
//! - **DPF soot & restriction**: passive NO2-assisted and active O2 thermal Arrhenius
//!   oxidation; soot and ash loading feed back an orifice `dpf_area_factor` in
//!   `(min_area_factor, 1]` to the plant's `dpf` restriction so backpressure rises live as
//!   soot accumulates and drops during active regeneration.
//! - **SCR NH3 storage & NOx reduction**: lumped ammonia surface coverage `theta_nh3`
//!   driven by DEF (32.5% aqueous urea) dosing, thermal desorption, and trend-level SCR
//!   reduction kinetics.

use esim_thermo::R_UNIVERSAL_J_PER_MOL_K;
use libm::{exp, expm1};

/// Stoichiometric O2 mass per kg of diesel HC (~C14H25, ~3.4 kg O2 / kg HC).
const O2_PER_HC_STOICH: f64 = 3.4;
/// Mass fraction of O2 in dry air.
pub const Y_O2_AIR: f64 = 0.2314;
/// Mass of NH3 liberated per unit mass of standard 32.5% aqueous urea (DEF):
/// `0.325 * (2 * 17.031 / 60.056)`.
pub const NH3_PER_DEF_KG: f64 = 0.184_332_1;

/// Diesel oxidation catalyst (DOC) parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DocParams {
    /// Substrate thermal capacity (J/K).
    pub c_j_per_k: f64,
    /// Gas-to-substrate convective conductance `hA` (W/K).
    pub ha_w_per_k: f64,
    /// Substrate-to-ambient heat loss conductance `UA` (W/K).
    pub ua_amb_w_per_k: f64,
    /// Hydrocarbon oxidation 50% light-off temperature (K).
    pub t_lightoff_k: f64,
    /// Light-off logistic transition scale (K).
    pub dt_lightoff_k: f64,
    /// Maximum hydrocarbon oxidation efficiency in `(0, 1]`.
    pub eta_hc_max: f64,
    /// Lower heating value of dosed hydrocarbons (J/kg).
    pub lhv_hc_j_per_kg: f64,
    /// Peak NO-to-NO2 conversion fraction across the DOC.
    pub f_no2_max: f64,
    /// Temperature of peak NO2 conversion (K).
    pub t_no2_peak_k: f64,
    /// Gaussian half-width of the NO2 conversion window (K).
    pub dt_no2_k: f64,
}

/// Wall-flow diesel particulate filter (DPF) parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DpfParams {
    /// Substrate thermal capacity (J/K).
    pub c_j_per_k: f64,
    /// Gas-to-substrate convective conductance `hA` (W/K).
    pub ha_w_per_k: f64,
    /// Substrate-to-ambient heat loss conductance `UA` (W/K).
    pub ua_amb_w_per_k: f64,
    /// Lower heating value of carbon soot oxidation (J/kg).
    pub lhv_soot_j_per_kg: f64,
    /// Thermal O2 oxidation pre-exponential factor (1/s).
    pub k_o2_per_s: f64,
    /// Thermal O2 oxidation activation energy (J/mol).
    pub e_o2_j_per_mol: f64,
    /// Passive NO2 oxidation pre-exponential factor (1/s).
    pub k_no2_per_s: f64,
    /// Passive NO2 oxidation activation energy (J/mol).
    pub e_no2_j_per_mol: f64,
    /// Pressure-drop multiplier sensitivity per kg of stored soot (`ΔP/ΔP_clean = 1 + k_s m_s + k_a m_a`).
    pub k_soot_per_kg: f64,
    /// Pressure-drop multiplier sensitivity per kg of stored ash.
    pub k_ash_per_kg: f64,
    /// Lower clamp on the returned orifice `dpf_area_factor`.
    pub min_area_factor: f64,
}

/// Selective catalytic reduction (SCR) catalyst parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScrParams {
    /// Substrate thermal capacity (J/K).
    pub c_j_per_k: f64,
    /// Gas-to-substrate convective conductance `hA` (W/K).
    pub ha_w_per_k: f64,
    /// Substrate-to-ambient heat loss conductance `UA` (W/K).
    pub ua_amb_w_per_k: f64,
    /// Total NH3 adsorption storage capacity at full coverage `theta = 1` (kg).
    pub m_nh3_cap_kg: f64,
    /// Adsorption sticking factor for injected NH3 in `(0, 1]`.
    pub eta_ads: f64,
    /// Thermal NH3 desorption pre-exponential rate (1/s).
    pub k_des_per_s: f64,
    /// Thermal NH3 desorption activation energy (J/mol).
    pub e_des_j_per_mol: f64,
    /// SCR NOx reduction pre-exponential rate (1/s).
    pub k_scr_per_s: f64,
    /// SCR NOx reduction activation energy (J/mol).
    pub e_scr_j_per_mol: f64,
    /// Stoichiometric NH3 mass consumed per kg of NOx reduced (kg/kg, ~17/38).
    pub nh3_per_nox_kg: f64,
}

/// Combined DOC + DPF + SCR aftertreatment parameter set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AftertreatmentParams {
    /// Diesel oxidation catalyst.
    pub doc: DocParams,
    /// Diesel particulate filter.
    pub dpf: DpfParams,
    /// Selective catalytic reduction catalyst.
    pub scr: ScrParams,
}

impl AftertreatmentParams {
    /// Representative parameters for a 4.5 L medium-duty diesel aftertreatment system
    /// (DOC + wall-flow cordierite DPF + Cu-zeolite SCR).
    #[must_use]
    pub fn medium_duty_default() -> Self {
        Self {
            doc: DocParams {
                c_j_per_k: 2_600.0,
                ha_w_per_k: 220.0,
                ua_amb_w_per_k: 4.0,
                t_lightoff_k: 493.15,
                dt_lightoff_k: 18.0,
                eta_hc_max: 0.92,
                lhv_hc_j_per_kg: 42.8e6,
                f_no2_max: 0.50,
                t_no2_peak_k: 603.15,
                dt_no2_k: 90.0,
            },
            dpf: DpfParams {
                c_j_per_k: 5_200.0,
                ha_w_per_k: 280.0,
                ua_amb_w_per_k: 5.5,
                lhv_soot_j_per_kg: 32.8e6,
                k_o2_per_s: 2.5e7,
                e_o2_j_per_mol: 145_000.0,
                k_no2_per_s: 6.0e3,
                e_no2_j_per_mol: 75_000.0,
                k_soot_per_kg: 120.0,
                k_ash_per_kg: 40.0,
                min_area_factor: 0.05,
            },
            scr: ScrParams {
                c_j_per_k: 4_500.0,
                ha_w_per_k: 240.0,
                ua_amb_w_per_k: 4.5,
                m_nh3_cap_kg: 0.015,
                eta_ads: 0.85,
                k_des_per_s: 1.5e4,
                e_des_j_per_mol: 82_000.0,
                k_scr_per_s: 1.2e5,
                e_scr_j_per_mol: 65_000.0,
                nh3_per_nox_kg: 0.45,
            },
        }
    }
}

impl Default for AftertreatmentParams {
    fn default() -> Self {
        Self::medium_duty_default()
    }
}

/// Dynamic state of the aftertreatment train.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AftertreatmentState {
    /// DOC substrate temperature (K).
    pub t_doc_k: f64,
    /// DPF substrate temperature (K).
    pub t_dpf_k: f64,
    /// Accumulated soot mass in the DPF (kg).
    pub m_soot_kg: f64,
    /// Accumulated non-combustible ash mass in the DPF (kg).
    pub m_ash_kg: f64,
    /// SCR substrate temperature (K).
    pub t_scr_k: f64,
    /// SCR normalized NH3 surface coverage in `[0, 1]`.
    pub theta_nh3: f64,
}

impl AftertreatmentState {
    /// Clean, isothermal state at temperature `t_k` (K) with zero soot, ash, and NH3.
    #[must_use]
    pub const fn clean_at(t_k: f64) -> Self {
        Self {
            t_doc_k: t_k,
            t_dpf_k: t_k,
            m_soot_kg: 0.0,
            m_ash_kg: 0.0,
            t_scr_k: t_k,
            theta_nh3: 0.0,
        }
    }

    /// Total stored thermal energy of the three bricks relative to 0 K (J).
    #[must_use]
    pub fn thermal_energy_j(&self, p: &AftertreatmentParams) -> f64 {
        p.doc.c_j_per_k * self.t_doc_k
            + p.dpf.c_j_per_k * self.t_dpf_k
            + p.scr.c_j_per_k * self.t_scr_k
    }

    /// Returns the state clamped to physical bounds (`T >= 200 K`, masses `>= 0`,
    /// `theta_nh3` in `[0, 1]`).
    #[must_use]
    pub fn clamped(self) -> Self {
        Self {
            t_doc_k: self.t_doc_k.max(200.0),
            t_dpf_k: self.t_dpf_k.max(200.0),
            m_soot_kg: self.m_soot_kg.max(0.0),
            m_ash_kg: self.m_ash_kg.max(0.0),
            t_scr_k: self.t_scr_k.max(200.0),
            theta_nh3: self.theta_nh3.clamp(0.0, 1.0),
        }
    }
}

/// Exhaust and dosing inputs held over one aftertreatment step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AftertreatmentInputs {
    /// Exhaust gas mass flow rate through the aftertreatment train (kg/s).
    pub mdot_exh_kg_per_s: f64,
    /// Exhaust gas temperature entering the DOC (K).
    pub t_in_k: f64,
    /// Exhaust gas specific heat at constant pressure (J/(kg K)).
    pub cp_exh_j_per_kg_k: f64,
    /// Exhaust gas O2 mass fraction in `[0, 0.25]`.
    pub y_o2: f64,
    /// Engine-out NOx mass flow rate entering the DOC (kg/s).
    pub mdot_nox_in_kg_per_s: f64,
    /// Engine-out soot mass flow rate entering the DPF (kg/s).
    pub mdot_soot_in_kg_per_s: f64,
    /// Dosed hydrocarbon fuel mass flow rate upstream of the DOC (kg/s).
    pub mdot_hc_dose_kg_per_s: f64,
    /// Dosed DEF (32.5% aqueous urea) mass flow rate upstream of the SCR (kg/s).
    pub mdot_urea_kg_per_s: f64,
    /// Ambient air temperature around the housings (K).
    pub t_amb_k: f64,
}

/// Instantaneous algebraic outputs and energy fluxes of the aftertreatment train.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AftertreatmentOutputs {
    /// Gas temperature leaving the DOC (K).
    pub t_doc_out_k: f64,
    /// Gas temperature leaving the DPF (K).
    pub t_dpf_out_k: f64,
    /// Tailpipe gas temperature leaving the SCR (K).
    pub t_scr_out_k: f64,
    /// Total convective heat transfer from exhaust gas into the three substrates (W).
    pub q_gas_to_at_w: f64,
    /// Chemical heat release from HC oxidation in the DOC (W).
    pub q_hc_w: f64,
    /// Chemical heat release from soot oxidation in the DPF (W).
    pub q_soot_w: f64,
    /// Total ambient heat loss from the three housings (W).
    pub q_amb_w: f64,
    /// Total soot oxidation rate in the DPF (kg/s).
    pub mdot_soot_ox_kg_per_s: f64,
    /// Fraction of engine-out NOx converted to NO2 across the DOC.
    pub f_no2: f64,
    /// Fractional NOx conversion efficiency across the SCR in `[0, 1]`.
    pub eta_nox: f64,
    /// Tailpipe NOx mass flow rate leaving the SCR (kg/s).
    pub mdot_nox_out_kg_per_s: f64,
    /// Orifice area factor in `(min_area_factor, 1]` to apply to the plant's `dpf`
    /// restriction so pressure drop scales with `(1 + k_s m_s + k_a m_a)`.
    pub dpf_area_factor: f64,
}

/// Integrated energy fluxes over one step (J), closing `ΔE_bricks = e_gas + e_hc + e_soot - e_amb`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AftertreatmentEnergy {
    /// Integrated gas-to-substrate convective heat transfer (J).
    pub e_gas_to_at_j: f64,
    /// Integrated DOC hydrocarbon oxidation heat release (J).
    pub e_hc_j: f64,
    /// Integrated DPF soot oxidation heat release (J).
    pub e_soot_j: f64,
    /// Integrated ambient heat loss (J).
    pub e_amb_j: f64,
}

fn brick_exchange(c_gas: f64, ha: f64, t_gas_in: f64, t_wall: f64) -> (f64, f64) {
    if c_gas <= 1e-12 {
        return (t_wall, 0.0);
    }
    let ntu = (ha / c_gas).min(50.0);
    let eps = -expm1(-ntu);
    let q = c_gas * eps * (t_gas_in - t_wall);
    let t_out = t_gas_in - eps * (t_gas_in - t_wall);
    (t_out, q)
}

/// Computes the orifice area factor of the DPF from stored soot and ash masses.
#[must_use]
pub fn dpf_area_factor(m_soot_kg: f64, m_ash_kg: f64, p: &DpfParams) -> f64 {
    let min_f = if p.min_area_factor.is_finite() {
        p.min_area_factor.clamp(1.0e-6, 1.0)
    } else {
        0.05
    };
    let mult = 1.0 + p.k_soot_per_kg * m_soot_kg.max(0.0) + p.k_ash_per_kg * m_ash_kg.max(0.0);
    (1.0 / mult.sqrt()).clamp(min_f, 1.0)
}

/// Evaluates the instantaneous ODE derivatives `[dT_doc, dT_dpf, dm_soot, dT_scr, dtheta]`
/// and algebraic outputs at `(state, inputs)`.
#[must_use]
pub fn eval(
    s: &AftertreatmentState,
    u: &AftertreatmentInputs,
    p: &AftertreatmentParams,
) -> ([f64; 5], AftertreatmentOutputs) {
    let mdot = u.mdot_exh_kg_per_s.max(0.0);
    let c_gas = mdot * u.cp_exh_j_per_kg_k.max(1.0);
    let t_doc = s.t_doc_k.max(200.0);
    let t_dpf = s.t_dpf_k.max(200.0);
    let t_scr = s.t_scr_k.max(200.0);
    let m_soot = s.m_soot_kg.max(0.0);
    let theta = s.theta_nh3.clamp(0.0, 1.0);

    // 1. DOC: convective exchange, O2-limited HC light-off exotherm, NO -> NO2 conversion.
    let (t_doc_out, q_gas_doc) = brick_exchange(c_gas, p.doc.ha_w_per_k, u.t_in_k, t_doc);
    let y_o2 = u.y_o2.clamp(0.0, 0.25);
    let z_lo = ((t_doc - p.doc.t_lightoff_k) / p.doc.dt_lightoff_k.max(1.0)).clamp(-40.0, 40.0);
    let eta_hc = p.doc.eta_hc_max / (1.0 + exp(-z_lo));
    let mdot_hc_o2_cap = (mdot * y_o2) / O2_PER_HC_STOICH;
    let mdot_hc_ox = (u.mdot_hc_dose_kg_per_s.max(0.0) * eta_hc).min(mdot_hc_o2_cap);
    let q_hc = mdot_hc_ox * p.doc.lhv_hc_j_per_kg;
    let q_amb_doc = p.doc.ua_amb_w_per_k * (t_doc - u.t_amb_k);
    let dt_doc = (q_gas_doc + q_hc - q_amb_doc) / p.doc.c_j_per_k;

    let d_no2 = (t_doc - p.doc.t_no2_peak_k) / p.doc.dt_no2_k.max(1.0);
    let f_no2 = p.doc.f_no2_max * exp(-0.5 * d_no2 * d_no2);

    // 2. DPF: convective exchange, O2 + NO2 soot oxidation, exotherm, restriction.
    let (t_dpf_out, q_gas_dpf) = brick_exchange(c_gas, p.dpf.ha_w_per_k, t_doc_out, t_dpf);
    let y_no2 = if mdot > 1e-9 {
        (f_no2 * u.mdot_nox_in_kg_per_s.max(0.0) / mdot).clamp(0.0, 0.05)
    } else {
        0.0
    };
    let k_o2 =
        p.dpf.k_o2_per_s * y_o2 * exp(-p.dpf.e_o2_j_per_mol / (R_UNIVERSAL_J_PER_MOL_K * t_dpf));
    let k_no2 =
        p.dpf.k_no2_per_s * y_no2 * exp(-p.dpf.e_no2_j_per_mol / (R_UNIVERSAL_J_PER_MOL_K * t_dpf));
    let mdot_ox = (k_o2 + k_no2) * m_soot;
    let dm_soot = u.mdot_soot_in_kg_per_s.max(0.0) - mdot_ox;
    let q_soot = mdot_ox * p.dpf.lhv_soot_j_per_kg;
    let q_amb_dpf = p.dpf.ua_amb_w_per_k * (t_dpf - u.t_amb_k);
    let dt_dpf = (q_gas_dpf + q_soot - q_amb_dpf) / p.dpf.c_j_per_k;

    // 3. SCR: convective exchange, NH3 adsorption/desorption, NOx reduction.
    let (t_scr_out, q_gas_scr) = brick_exchange(c_gas, p.scr.ha_w_per_k, t_dpf_out, t_scr);
    let q_amb_scr = p.scr.ua_amb_w_per_k * (t_scr - u.t_amb_k);
    let dt_scr = (q_gas_scr - q_amb_scr) / p.scr.c_j_per_k;

    let mdot_nox_in = u.mdot_nox_in_kg_per_s.max(0.0);
    let k_scr = p.scr.k_scr_per_s * exp(-p.scr.e_scr_j_per_mol / (R_UNIVERSAL_J_PER_MOL_K * t_scr));
    // First-order reaction Damkohler efficiency over the catalyst residence volume.
    let mdot_nox_cap = k_scr * theta * p.scr.m_nh3_cap_kg / p.scr.nh3_per_nox_kg.max(1e-6);
    let eta_nox = if mdot_nox_in > 1e-12 {
        -expm1(-(mdot_nox_cap / mdot_nox_in).min(50.0))
    } else {
        0.0
    };
    let mdot_nox_red = eta_nox * mdot_nox_in;
    let mdot_nh3_in = u.mdot_urea_kg_per_s.max(0.0) * NH3_PER_DEF_KG;
    let mdot_nh3_ads = p.scr.eta_ads * mdot_nh3_in * (1.0 - theta);
    let k_des = p.scr.k_des_per_s * exp(-p.scr.e_des_j_per_mol / (R_UNIVERSAL_J_PER_MOL_K * t_scr));
    let mdot_nh3_des = k_des * theta * p.scr.m_nh3_cap_kg;
    let mdot_nh3_scr = p.scr.nh3_per_nox_kg * mdot_nox_red;
    let dtheta = (mdot_nh3_ads - mdot_nh3_des - mdot_nh3_scr) / p.scr.m_nh3_cap_kg.max(1e-6);

    let area = dpf_area_factor(m_soot, s.m_ash_kg, &p.dpf);
    let out = AftertreatmentOutputs {
        t_doc_out_k: t_doc_out,
        t_dpf_out_k: t_dpf_out,
        t_scr_out_k: t_scr_out,
        q_gas_to_at_w: q_gas_doc + q_gas_dpf + q_gas_scr,
        q_hc_w: q_hc,
        q_soot_w: q_soot,
        q_amb_w: q_amb_doc + q_amb_dpf + q_amb_scr,
        mdot_soot_ox_kg_per_s: mdot_ox,
        f_no2,
        eta_nox,
        mdot_nox_out_kg_per_s: (mdot_nox_in - mdot_nox_red).max(0.0),
        dpf_area_factor: area,
    };
    ([dt_doc, dt_dpf, dm_soot, dt_scr, dtheta], out)
}

fn add_scaled(s: &AftertreatmentState, d: &[f64; 5], h: f64) -> AftertreatmentState {
    AftertreatmentState {
        t_doc_k: s.t_doc_k + h * d[0],
        t_dpf_k: s.t_dpf_k + h * d[1],
        m_soot_kg: (s.m_soot_kg + h * d[2]).max(0.0),
        m_ash_kg: s.m_ash_kg,
        t_scr_k: s.t_scr_k + h * d[3],
        theta_nh3: (s.theta_nh3 + h * d[4]).clamp(0.0, 1.0),
    }
}

/// Advances `state` by `dt` (s) using classic 4-stage Runge-Kutta with held `inputs`,
/// returning the end-of-step algebraic outputs and the RK4-integrated energy fluxes (whose
/// balance closes `ΔE_bricks = e_gas + e_hc + e_soot - e_amb` to machine precision).
pub fn step_rk4(
    state: &mut AftertreatmentState,
    inputs: &AftertreatmentInputs,
    params: &AftertreatmentParams,
    dt: f64,
) -> (AftertreatmentOutputs, AftertreatmentEnergy) {
    // Sub-step when soot oxidation is fast relative to dt so explicit RK4 never overshoots
    // zero soot and preserves exact ΔE_bricks = e_gas + e_hc + e_soot - e_amb.
    let (_, probe) = eval(state, inputs, params);
    let rate_s = if state.m_soot_kg > 1.0e-9 {
        probe.mdot_soot_ox_kg_per_s / state.m_soot_kg
    } else {
        0.0
    };
    let n_sub = if dt > 0.0 && rate_s * dt > 0.2 {
        (libm::ceil(rate_s * dt / 0.2) as usize).clamp(1, 64)
    } else {
        1
    };
    let h = dt / n_sub as f64;
    let mut energy = AftertreatmentEnergy {
        e_gas_to_at_j: 0.0,
        e_hc_j: 0.0,
        e_soot_j: 0.0,
        e_amb_j: 0.0,
    };
    for _ in 0..n_sub {
        let s0 = *state;
        let (k1, o1) = eval(&s0, inputs, params);
        let s1 = add_scaled(&s0, &k1, 0.5 * h);
        let (k2, o2) = eval(&s1, inputs, params);
        let s2 = add_scaled(&s0, &k2, 0.5 * h);
        let (k3, o3) = eval(&s2, inputs, params);
        let s3 = add_scaled(&s0, &k3, h);
        let (k4, o4) = eval(&s3, inputs, params);

        let w = h / 6.0;
        *state = AftertreatmentState {
            t_doc_k: s0.t_doc_k + w * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
            t_dpf_k: s0.t_dpf_k + w * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
            m_soot_kg: (s0.m_soot_kg + w * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])).max(0.0),
            m_ash_kg: s0.m_ash_kg,
            t_scr_k: s0.t_scr_k + w * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]),
            theta_nh3: (s0.theta_nh3 + w * (k1[4] + 2.0 * k2[4] + 2.0 * k3[4] + k4[4]))
                .clamp(0.0, 1.0),
        };
        energy.e_gas_to_at_j += w
            * (o1.q_gas_to_at_w
                + 2.0 * o2.q_gas_to_at_w
                + 2.0 * o3.q_gas_to_at_w
                + o4.q_gas_to_at_w);
        energy.e_hc_j += w * (o1.q_hc_w + 2.0 * o2.q_hc_w + 2.0 * o3.q_hc_w + o4.q_hc_w);
        energy.e_soot_j += w * (o1.q_soot_w + 2.0 * o2.q_soot_w + 2.0 * o3.q_soot_w + o4.q_soot_w);
        energy.e_amb_j += w * (o1.q_amb_w + 2.0 * o2.q_amb_w + 2.0 * o3.q_amb_w + o4.q_amb_w);
    }
    let (_, out_end) = eval(state, inputs, params);
    (out_end, energy)
}
