//! DOC and DPF of the Interim Tier 4 PWX variant (`<variant>.aftertreatment.toml`): a
//! lumped wall-flow filter with its pressure drop (clean wall, soot cake, ash layer and
//! end plugs, channel friction), soot loading and oxidation (thermal O2 and NO2-assisted,
//! the NO2 from the DOC), active regeneration with in-cylinder dosing and deep cleans, ash
//! from the oil the engine consumes, the controller's soot estimate, and the fleet cost of
//! an ash-cleaning policy.
//!
//! Pressure drop (Darcy flow through wall, cake and ash layer; laminar channel friction
//! of the axial momentum equations, lumped):
//!
//! ```text
//! v_w = Q / A_f,  A_f = 4 a L_e N_in
//! dP = mu v_w (w / k_w + w_a / k_a + w_s / k_s)
//!    + F mu Q L_e / (2 N_in) (1 / a_i^4 + 1 / a^4)
//! ```
//!
//! with `L_e` the channel length left by the ash plugs, `w_a` and `w_s` the ash and soot
//! layer thicknesses and `a_i = a - 2 (w_a + w_s)` the loaded inlet channel. Soot oxidation
//! (first order in soot and in the oxidant mass fraction):
//!
//! ```text
//! dm/dt = S - k_O2 m - min(k_NO2 m, NO2 supply),
//! k_j = s_p rho_g Y_j A_j T exp(-E_j / (R T)) W_C / (alpha_j W_j rho_s)
//! ```
//!
//! Everything here is plain arithmetic on fixed-size values; the fleet loop allocates
//! nothing per step.

use esim_engine::ParameterSet;
use esim_rng::{Philox4x32, normal_pair, stream_id};

use crate::error::WearError;

/// Universal gas constant (J/(mol K)).
const R_U_J_PER_MOL_K: f64 = 8.314_462_618;
/// Molar masses (kg/mol) of carbon, O2, NO2 and hydrogen.
const W_C: f64 = 12.011e-3;
const W_O2: f64 = 31.998e-3;
const W_NO2: f64 = 46.005e-3;
const W_H: f64 = 1.008e-3;
/// O2 mass fraction of dry air.
const Y_O2_AIR: f64 = 0.2314;

fn read(p: &ParameterSet, g: &str, k: &str) -> Result<f64, WearError> {
    Ok(p.scalar(g, k)?)
}

fn read_v(p: &ParameterSet, g: &str, k: &str) -> Result<Vec<f64>, WearError> {
    match &p.leaf(g, k)?.value {
        esim_engine::description::LeafValue::Vector(v) => Ok(v.clone()),
        _ => Err(WearError::Invalid(format!("{g}.{k} is not a vector"))),
    }
}

/// The filter: geometry, wall and gas viscosity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterParams {
    /// Substrate diameter (m).
    pub d_m: f64,
    /// Substrate length (m).
    pub l_m: f64,
    /// Cells per frontal area (1/m^2).
    pub cells_per_m2: f64,
    /// Wall thickness (m).
    pub wall_m: f64,
    /// Channel width (m).
    pub cell_m: f64,
    /// Laminar channel friction factor.
    pub friction_factor: f64,
    /// Wall permeability (m^2); calibrated on a published clean drop.
    pub k_wall_m2: f64,
    /// Gas viscosity at the reference temperature (Pa s).
    pub mu_ref_pa_s: f64,
    /// Reference temperature of the viscosity (K).
    pub t_mu_ref_k: f64,
    /// Viscosity temperature exponent.
    pub mu_exponent: f64,
}

impl FilterParams {
    /// Inlet channels.
    #[must_use]
    pub fn n_inlet(&self) -> f64 {
        0.5 * self.cells_per_m2 * core::f64::consts::FRAC_PI_4 * self.d_m * self.d_m
    }

    /// Substrate volume (m^3), the reference of loads in kg/m^3 (g/L).
    #[must_use]
    pub fn volume_m3(&self) -> f64 {
        core::f64::consts::FRAC_PI_4 * self.d_m * self.d_m * self.l_m
    }

    /// Gas viscosity at `t_k` (Pa s).
    #[must_use]
    pub fn mu_pa_s(&self, t_k: f64) -> f64 {
        self.mu_ref_pa_s * libm::pow(t_k / self.t_mu_ref_k, self.mu_exponent)
    }
}

/// Soot properties, kinetics and engine-out emissions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SootParams {
    /// Cake permeability (m^2).
    pub k_cake_m2: f64,
    /// Packing density (kg/m^3).
    pub rho_kg_per_m3: f64,
    /// Specific surface area (1/m).
    pub s_p_per_m: f64,
    /// Thermal (O2) pre-exponential (m/(s K)).
    pub a_o2: f64,
    /// Thermal activation energy (J/mol).
    pub e_o2: f64,
    /// NO2-assisted pre-exponential (m/(s K)).
    pub a_no2: f64,
    /// NO2-assisted activation energy (J/mol).
    pub e_no2: f64,
    /// O2 partial factor.
    pub alpha_o2: f64,
    /// NO2 partial factor.
    pub alpha_no2: f64,
    /// Engine-out soot per fuel mass.
    pub per_fuel: f64,
    /// Engine-out NOx (as NO2) per fuel mass.
    pub nox_per_fuel: f64,
}

/// DOC NO2 share of NOx: zero below `t_k[0]`, rising to `max` at `t_k[1]`, flat to
/// `t_k[2]`, falling to zero at `t_k[3]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DocParams {
    /// Plateau NO2 share.
    pub no2_max: f64,
    /// Corner temperatures (K).
    pub t_k: [f64; 4],
}

impl DocParams {
    /// NO2 share of NOx leaving the DOC at `t_k`.
    #[must_use]
    pub fn no2_share(&self, t_k: f64) -> f64 {
        let [a, b, c, d] = self.t_k;
        let s = if t_k <= a || t_k >= d {
            0.0
        } else if t_k < b {
            (t_k - a) / (b - a)
        } else if t_k <= c {
            1.0
        } else {
            (d - t_k) / (d - c)
        };
        self.no2_max * s
    }
}

/// Active regeneration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegenParams {
    /// Soot estimate that starts a regeneration (kg/m^3).
    pub trigger_kg_per_m3: f64,
    /// Soot at which a regeneration ends (kg/m^3).
    pub end_kg_per_m3: f64,
    /// Soot at which a deep clean ends (kg/m^3).
    pub end_deep_kg_per_m3: f64,
    /// DPF temperature held during regeneration (K).
    pub t_k: f64,
    /// Fraction of the dosed fuel's heat that reaches the gas.
    pub eta_dosing: f64,
    /// Longest regeneration (s).
    pub duration_max_s: f64,
    /// Time-based backstop (s of operation): a regeneration starts at the latest this
    /// long after the last one, whatever the soot estimate (fact
    /// `aftertreatment.regeneration.max_interval`).
    pub interval_max_s: f64,
    /// Regenerations per deep clean.
    pub deep_every: u32,
    /// Whether the controller's estimate includes the pressure-drop based soot load.
    pub dp_based: bool,
}

/// Ash input and deposit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AshParams {
    /// Sulfated ash mass fraction of the oil.
    pub sulfated: f64,
    /// Fraction of the consumed oil's ash retained in the filter.
    pub retained: f64,
    /// Fuel ash per fuel mass.
    pub fuel_ash_per_fuel: f64,
    /// Coefficient of variation of oil consumption between units.
    pub consumption_cv: f64,
    /// Oil consumption per fuel mass of a new engine.
    pub consumption_per_fuel: f64,
    /// Packing density (kg/m^3).
    pub rho_kg_per_m3: f64,
    /// Wall-layer permeability (m^2).
    pub k_layer_m2: f64,
    /// Share of ash in the end plugs.
    pub plug_share: f64,
}

/// Service costs (currency units, CU).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServiceParams {
    /// The manufacturer's minimum ash service interval (s of operation).
    pub oem_interval_s: f64,
    /// Planned cleaning: parts and service (CU).
    pub clean_parts: f64,
    /// Planned cleaning: labour and downtime (s).
    pub clean_time_s: f64,
    /// Cost factor of a filter found full in service.
    pub failure_factor: f64,
    /// Downtime of a filter found full (s).
    pub failure_time_s: f64,
    /// Labour (CU/s).
    pub labour_per_s: f64,
    /// Downtime (CU/s).
    pub downtime_per_s: f64,
    /// Fuel price (CU/kg).
    pub fuel_price: f64,
}

/// The aftertreatment parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AftertreatmentParams {
    /// Filter.
    pub filter: FilterParams,
    /// Soot.
    pub soot: SootParams,
    /// DOC.
    pub doc: DocParams,
    /// Regeneration.
    pub regen: RegenParams,
    /// Ash.
    pub ash: AshParams,
    /// Service.
    pub service: ServiceParams,
    /// Oxygen needed per fuel mass at stoichiometry (fuel C H_y).
    pub o2_per_fuel: f64,
}

impl AftertreatmentParams {
    /// The parameters of an aftertreatment set; the wall permeability is left at 1 m^2
    /// until [`AftertreatmentParams::fit_wall`]; `h_per_c` is the fuel's H/C ratio.
    ///
    /// # Errors
    ///
    /// [`WearError::Params`] for a missing leaf, [`WearError::Invalid`] for a bad shape.
    pub fn from_set(p: &ParameterSet, h_per_c: f64) -> Result<Self, WearError> {
        let f = |k: &str| read(p, "filter", k);
        let s = |k: &str| read(p, "soot", k);
        let r = |k: &str| read(p, "regen", k);
        let a = |k: &str| read(p, "ash", k);
        let c = |k: &str| read(p, "service", k);
        let t = read_v(p, "doc", "no2_t_k")?;
        if t.len() != 4 || !t.windows(2).all(|w| w[0] < w[1]) {
            return Err(WearError::Invalid("doc.no2_t_k: four rising values".into()));
        }
        Ok(Self {
            filter: FilterParams {
                d_m: f("d_m")?,
                l_m: f("l_m")?,
                cells_per_m2: f("cells_per_m2")?,
                wall_m: f("wall_m")?,
                cell_m: f("cell_m")?,
                friction_factor: f("friction_factor")?,
                k_wall_m2: 1.0,
                mu_ref_pa_s: f("mu_ref_pa_s")?,
                t_mu_ref_k: f("t_mu_ref_k")?,
                mu_exponent: f("mu_exponent")?,
            },
            soot: SootParams {
                k_cake_m2: s("k_cake_m2")?,
                rho_kg_per_m3: s("rho_kg_per_m3")?,
                s_p_per_m: s("s_p_per_m")?,
                a_o2: s("a_o2_m_per_s_k")?,
                e_o2: s("e_o2_j_per_mol")?,
                a_no2: s("a_no2_m_per_s_k")?,
                e_no2: s("e_no2_j_per_mol")?,
                alpha_o2: s("alpha_o2")?,
                alpha_no2: s("alpha_no2")?,
                per_fuel: s("soot_per_fuel")?,
                nox_per_fuel: s("nox_per_fuel")?,
            },
            doc: DocParams {
                no2_max: read(p, "doc", "no2_fraction_max")?,
                t_k: [t[0], t[1], t[2], t[3]],
            },
            regen: RegenParams {
                trigger_kg_per_m3: r("trigger_kg_per_m3")?,
                end_kg_per_m3: r("end_kg_per_m3")?,
                end_deep_kg_per_m3: r("end_deep_kg_per_m3")?,
                t_k: r("t_k")?,
                eta_dosing: r("eta_dosing")?,
                duration_max_s: r("duration_max_s")?,
                interval_max_s: {
                    let v = r("interval_max_s")?;
                    if !(v.is_finite() && v > 0.0) {
                        return Err(WearError::Invalid(format!(
                            "regen.interval_max_s must be positive and finite (got {v})"
                        )));
                    }
                    v
                },
                deep_every: r("deep_every")?.round().max(1.0) as u32,
                dp_based: r("estimator_dp_based")? > 0.5,
            },
            ash: AshParams {
                sulfated: a("sulfated_ash_fraction")?,
                retained: a("retained_fraction")?,
                fuel_ash_per_fuel: a("fuel_ash_per_fuel")?,
                consumption_cv: a("consumption_cv")?,
                consumption_per_fuel: a("consumption_per_fuel")?,
                rho_kg_per_m3: a("rho_kg_per_m3")?,
                k_layer_m2: a("k_layer_m2")?,
                plug_share: a("plug_share")?,
            },
            service: ServiceParams {
                oem_interval_s: c("oem_interval_s")?,
                clean_parts: c("clean_parts")?,
                clean_time_s: c("clean_time_s")?,
                failure_factor: c("failure_factor")?,
                failure_time_s: c("failure_time_s")?,
                labour_per_s: c("labour_per_s")?,
                downtime_per_s: c("downtime_per_s")?,
                fuel_price: c("fuel_price")?,
            },
            o2_per_fuel: (1.0 + h_per_c / 4.0) * W_O2 / (W_C + h_per_c * W_H),
        })
    }

    /// Sets the wall permeability so that the clean filter drops `dp_pa` at `flow`
    /// (the drop is linear in 1/k_wall).
    ///
    /// # Errors
    ///
    /// [`WearError::NoSolution`] when the channel friction alone exceeds `dp_pa`.
    pub fn fit_wall(&mut self, flow: &Flow, dp_pa: f64) -> Result<(), WearError> {
        let f = &self.filter;
        let n = f.n_inlet();
        let a = f.cell_m;
        let mu = f.mu_pa_s(flow.t_k);
        let q = flow.q_m3_per_s();
        let chan = f.friction_factor * mu * q * f.l_m / (2.0 * n) * 2.0 / (a * a * a * a);
        let wall = dp_pa - chan;
        if wall <= 0.0 {
            return Err(WearError::NoSolution(format!(
                "channel friction {chan:.0} Pa above the clean drop {dp_pa:.0} Pa"
            )));
        }
        let area = 4.0 * a * f.l_m * n;
        self.filter.k_wall_m2 = mu * (q / area) * f.wall_m / wall;
        Ok(())
    }

    /// Pressure drop (Pa) of the filter loaded with `soot_kg` and `ash_kg` at `flow`.
    #[must_use]
    pub fn pressure_drop_pa(&self, soot_kg: f64, ash_kg: f64, flow: &Flow) -> f64 {
        let f = &self.filter;
        let n = f.n_inlet();
        let a = f.cell_m;
        let mu = f.mu_pa_s(flow.t_k);
        let q = flow.q_m3_per_s();
        let plug = self.ash.plug_share * ash_kg / (self.ash.rho_kg_per_m3 * n * a * a);
        let l_e = (f.l_m - plug).max(0.05 * f.l_m);
        let area = 4.0 * a * l_e * n;
        let w_a = (1.0 - self.ash.plug_share) * ash_kg / (self.ash.rho_kg_per_m3 * area);
        let w_s = soot_kg / (self.soot.rho_kg_per_m3 * area);
        let a_i = (a - 2.0 * (w_a + w_s)).max(0.2 * a);
        let v_w = q / area;
        let darcy = mu
            * v_w
            * (f.wall_m / f.k_wall_m2 + w_a / self.ash.k_layer_m2 + w_s / self.soot.k_cake_m2);
        let chan = f.friction_factor * mu * q * l_e / (2.0 * n)
            * (1.0 / (a_i * a_i * a_i * a_i) + 1.0 / (a * a * a * a));
        darcy + chan
    }

    /// The soot load (kg) that a filter without ash would need to show `dp_pa` at `flow`
    /// (the controller's pressure-based estimate; bisection on [0, 20 x trigger]).
    #[must_use]
    pub fn soot_from_dp(&self, dp_pa: f64, flow: &Flow) -> f64 {
        let (mut lo, mut hi) = (
            0.0,
            20.0 * self.regen.trigger_kg_per_m3 * self.filter.volume_m3(),
        );
        if self.pressure_drop_pa(lo, 0.0, flow) >= dp_pa {
            return 0.0;
        }
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.pressure_drop_pa(mid, 0.0, flow) < dp_pa {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// First-order soot oxidation rate constants (1/s), thermal and NO2-assisted, at DPF
    /// temperature `t_k`, gas density `rho` (kg/m^3), O2 and NO2 mass fractions.
    #[must_use]
    pub fn rate_constants(&self, t_k: f64, rho: f64, y_o2: f64, y_no2: f64) -> (f64, f64) {
        let s = &self.soot;
        let arr = |a: f64, e: f64| a * t_k * libm::exp(-e / (R_U_J_PER_MOL_K * t_k));
        let base = s.s_p_per_m * rho * W_C / s.rho_kg_per_m3;
        (
            base * y_o2 * arr(s.a_o2, s.e_o2) / (s.alpha_o2 * W_O2),
            base * y_no2 * arr(s.a_no2, s.e_no2) / (s.alpha_no2 * W_NO2),
        )
    }
}

/// Exhaust flow at the filter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flow {
    /// Mass flow (kg/s).
    pub mdot_kg_per_s: f64,
    /// Temperature (K).
    pub t_k: f64,
    /// Pressure (Pa).
    pub p_pa: f64,
    /// Gas constant (J/(kg K)).
    pub r_j_per_kg_k: f64,
}

impl Flow {
    /// Volume flow (m^3/s).
    #[must_use]
    pub fn q_m3_per_s(&self) -> f64 {
        self.mdot_kg_per_s * self.r_j_per_kg_k * self.t_k / self.p_pa
    }

    /// Density (kg/m^3).
    #[must_use]
    pub fn rho_kg_per_m3(&self) -> f64 {
        self.p_pa / (self.r_j_per_kg_k * self.t_k)
    }
}

/// One steady mode of a duty at the filter, from the engine's steady solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExhaustMode {
    /// Time share.
    pub share: f64,
    /// Fuel flow (kg/s).
    pub w_fuel_kg_per_s: f64,
    /// Fresh air flow (kg/s).
    pub w_air_kg_per_s: f64,
    /// Exhaust flow at the filter.
    pub flow: Flow,
    /// Exhaust specific heat (J/(kg K)).
    pub cp_j_per_kg_k: f64,
    /// Fuel lower heating value (J/kg).
    pub lhv_j_per_kg: f64,
    /// Extra fuel per extra filter pressure drop at the mode's power (kg/s per Pa).
    pub fuel_per_pa: f64,
}

impl ExhaustMode {
    fn y_o2(&self, extra_fuel: f64, o2_per_fuel: f64) -> f64 {
        let o2 = Y_O2_AIR * self.w_air_kg_per_s - o2_per_fuel * (self.w_fuel_kg_per_s + extra_fuel);
        (o2 / (self.flow.mdot_kg_per_s + extra_fuel)).max(0.0)
    }
}

/// An ash-cleaning policy; a filter found full is always cleaned (forced).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CleanPolicy {
    /// Clean every `interval_s` of operation.
    Age {
        /// Interval (s).
        interval_s: f64,
    },
    /// Clean when the controller's estimate right after a deep clean reaches `threshold`
    /// times the regeneration trigger (the calculated ash level warning).
    AshLevel {
        /// Fraction of the trigger.
        threshold: f64,
    },
    /// Only when found full.
    Never,
}

/// What one unit's filter did and cost over a run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DpfLedger {
    /// Operating time (s).
    pub time_s: f64,
    /// Active regenerations.
    pub regens: u32,
    /// Dosed fuel (kg).
    pub dosing_fuel_kg: f64,
    /// Extra fuel from the loaded filter's back pressure (kg).
    pub backpressure_fuel_kg: f64,
    /// Planned cleanings.
    pub cleanings: u32,
    /// Filters found full.
    pub forced: u32,
    /// Ash removed at cleanings (kg).
    pub ash_removed_kg: f64,
    /// Operating time at the first cleaning of either kind (s); 0 when none.
    pub first_clean_s: f64,
    /// Operating time at the first forced cleaning (s); 0 when none.
    pub first_full_s: f64,
    /// Ash load at the first forced cleaning (kg/m^3); 0 when none.
    pub ash_at_first_full_kg_per_m3: f64,
    /// Total cost (CU).
    pub cost: f64,
}

/// Normal step of the slow clock (s).
const STEP_S: f64 = 3600.0;
/// Step during a regeneration (s).
const REGEN_STEP_S: f64 = 30.0;

/// Exact step of `dm/dt = src - k m` over `dt`, floored at zero.
fn first_order(m: f64, src: f64, k: f64, dt: f64) -> f64 {
    if k <= 0.0 {
        return (m + src * dt).max(0.0);
    }
    let eq = src / k;
    (eq + (m - eq) * libm::exp(-k * dt)).max(0.0)
}

/// The duty-averaged soot balance at load `m` (kg) and DPF temperature `t_reg` during a
/// regeneration (`None` otherwise): source (kg/s), linear rate (1/s), dosed fuel (kg/s).
fn balance(
    p: &AftertreatmentParams,
    modes: &[ExhaustMode],
    m: f64,
    t_reg: Option<f64>,
) -> (f64, f64, f64) {
    let (mut src, mut k, mut dose) = (0.0, 0.0, 0.0);
    for md in modes {
        let t = t_reg.map_or(md.flow.t_k, |t| t.max(md.flow.t_k));
        let extra = t_reg.map_or(0.0, |tr| {
            (md.flow.mdot_kg_per_s * md.cp_j_per_kg_k * (tr - md.flow.t_k)).max(0.0)
                / (p.regen.eta_dosing * md.lhv_j_per_kg)
        });
        let flow = Flow { t_k: t, ..md.flow };
        let y_o2 = md.y_o2(extra, p.o2_per_fuel);
        let no2 = p.soot.nox_per_fuel * md.w_fuel_kg_per_s * p.doc.no2_share(t);
        let y_no2 = no2 / md.flow.mdot_kg_per_s;
        let (k_o2, k_no2) = p.rate_constants(t, flow.rho_kg_per_m3(), y_o2, y_no2);
        let supply = no2 * W_C / (p.soot.alpha_no2 * W_NO2);
        src += md.share * p.soot.per_fuel * md.w_fuel_kg_per_s;
        k += md.share * k_o2;
        // The NO2 route takes at most what the NO2 supply oxidises.
        if k_no2 * m <= supply {
            k += md.share * k_no2;
        } else {
            src -= md.share * supply;
        }
        dose += md.share * extra;
    }
    (src, k, dose)
}

/// The controller's soot estimate (kg): the model's soot or, with the pressure-based
/// estimate, the larger of it and the soot a filter without ash would need for the
/// measured drop at the duty's mean flow.
fn estimate(p: &AftertreatmentParams, mean: &Flow, soot: f64, ash: f64) -> f64 {
    if !p.regen.dp_based {
        return soot;
    }
    let dp = p.pressure_drop_pa(soot, ash, mean);
    soot.max(p.soot_from_dp(dp, mean))
}

/// The time-share weighted flow of the duty.
fn mean_flow(modes: &[ExhaustMode]) -> Flow {
    let mut f = Flow {
        mdot_kg_per_s: 0.0,
        t_k: 0.0,
        p_pa: 0.0,
        r_j_per_kg_k: 0.0,
    };
    for m in modes {
        f.mdot_kg_per_s += m.share * m.flow.mdot_kg_per_s;
        f.t_k += m.share * m.flow.t_k;
        f.p_pa += m.share * m.flow.p_pa;
        f.r_j_per_kg_k += m.share * m.flow.r_j_per_kg_k;
    }
    f
}

/// One unit's filter over `horizon_s` of operation on the duty `modes`, with oil
/// consumption `oil_factor` times the new engine's, under `policy`.
#[must_use]
pub fn simulate_unit(
    p: &AftertreatmentParams,
    modes: &[ExhaustMode],
    oil_factor: f64,
    policy: CleanPolicy,
    horizon_s: f64,
) -> DpfLedger {
    if !(horizon_s.is_finite() && horizon_s > 0.0) || modes.is_empty() {
        return DpfLedger::default();
    }
    let deep_every = p.regen.deep_every.max(1);
    let v = p.filter.volume_m3();
    let mean = mean_flow(modes);
    let trigger = p.regen.trigger_kg_per_m3 * v;
    let ash_rate: f64 = modes
        .iter()
        .map(|m| {
            m.share
                * m.w_fuel_kg_per_s
                * (p.ash.consumption_per_fuel * oil_factor * p.ash.sulfated * p.ash.retained
                    + p.ash.fuel_ash_per_fuel)
        })
        .sum();
    let svc = &p.service;
    let planned = svc.clean_parts + (svc.labour_per_s + svc.downtime_per_s) * svc.clean_time_s;
    let forced = svc.failure_factor * svc.clean_parts
        + (svc.labour_per_s + svc.downtime_per_s) * svc.failure_time_s;
    let (mut soot, mut ash) = (0.0, 0.0);
    let mut since_clean = 0.0;
    let mut since_regen = 0.0;
    let mut led = DpfLedger::default();
    let clean = |led: &mut DpfLedger, ash: &mut f64, soot: &mut f64, is_forced: bool| {
        if led.first_clean_s == 0.0 {
            led.first_clean_s = led.time_s;
        }
        if is_forced {
            led.forced += 1;
            if led.first_full_s == 0.0 {
                led.first_full_s = led.time_s;
            }
            if led.ash_at_first_full_kg_per_m3 == 0.0 {
                led.ash_at_first_full_kg_per_m3 = *ash / v;
            }
            led.cost += forced;
        } else {
            led.cleanings += 1;
            led.cost += planned;
        }
        led.ash_removed_kg += *ash;
        *ash = 0.0;
        *soot = 0.0;
    };
    while led.time_s < horizon_s {
        // Planned cleaning by age.
        if let CleanPolicy::Age { interval_s } = policy
            && interval_s.is_finite()
            && interval_s > 0.0
            && since_clean >= interval_s
        {
            clean(&mut led, &mut ash, &mut soot, false);
            since_clean = 0.0;
            since_regen = 0.0;
        }
        let dt = STEP_S.min(horizon_s - led.time_s);
        let (src, k, _) = balance(p, modes, soot, None);
        let bp: f64 = modes
            .iter()
            .map(|m| {
                m.share
                    * m.fuel_per_pa
                    * (p.pressure_drop_pa(soot, ash, &m.flow)
                        - p.pressure_drop_pa(0.0, 0.0, &m.flow))
            })
            .sum();
        led.backpressure_fuel_kg += bp * dt;
        soot = first_order(soot, src, k, dt);
        ash += ash_rate * dt;
        led.time_s += dt;
        since_clean += dt;
        since_regen += dt;
        // A regeneration starts on the soot estimate or, failing that, on the time-based
        // backstop (I19, I20).
        let by_soot = estimate(p, &mean, soot, ash) >= trigger;
        if !by_soot && since_regen < p.regen.interval_max_s {
            continue;
        }
        let next_deep = (led.regens + 1) % deep_every == 0;
        let end = v * if next_deep {
            p.regen.end_deep_kg_per_m3
        } else {
            p.regen.end_kg_per_m3
        };
        if !by_soot && soot <= end {
            since_regen = 0.0;
            continue;
        }
        let max_regen = p
            .regen
            .duration_max_s
            .min((horizon_s - led.time_s).max(0.0));
        if max_regen <= 0.0 {
            break;
        }
        // Active regeneration (in operation, at the duty's modes).
        led.regens += 1;
        let deep = next_deep;
        let mut t = 0.0;
        while t < max_regen && soot > end {
            let step = REGEN_STEP_S.min(max_regen - t);
            if step <= 0.0 {
                break;
            }
            let (src, k, dose) = balance(p, modes, soot, Some(p.regen.t_k));
            let bp_reg: f64 = modes
                .iter()
                .map(|m| {
                    let flow = Flow {
                        t_k: p.regen.t_k.max(m.flow.t_k),
                        ..m.flow
                    };
                    m.share
                        * m.fuel_per_pa
                        * (p.pressure_drop_pa(soot, ash, &flow)
                            - p.pressure_drop_pa(0.0, 0.0, &flow))
                })
                .sum();
            led.backpressure_fuel_kg += bp_reg * step;
            soot = first_order(soot, src, k, step);
            ash += ash_rate * step;
            led.dosing_fuel_kg += dose * step;
            t += step;
        }
        led.time_s += t;
        since_clean += t;
        since_regen = 0.0;
        let est = estimate(p, &mean, soot, ash);
        if deep && est >= trigger {
            // Service only: a deep clean leaves the estimate at the trigger.
            clean(&mut led, &mut ash, &mut soot, true);
            since_clean = 0.0;
        } else if let CleanPolicy::AshLevel { threshold } = policy
            && deep
            && est >= threshold * trigger
        {
            clean(&mut led, &mut ash, &mut soot, false);
            since_clean = 0.0;
        }
    }
    led.cost += svc.fuel_price * (led.dosing_fuel_kg + led.backpressure_fuel_kg);
    led
}

/// A fleet's mean results under one policy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DpfFleet {
    /// Mean cost per operating second (CU/s).
    pub cost_per_s: f64,
    /// Standard error of the mean cost rate (CU/s).
    pub cost_se_per_s: f64,
    /// Planned cleanings per unit.
    pub cleanings: f64,
    /// Filters found full per unit.
    pub forced: f64,
    /// Regenerations per 100 h.
    pub regens_per_100h: f64,
    /// Dosed fuel per hour (kg/h).
    pub dosing_kg_per_h: f64,
    /// Back-pressure fuel per hour (kg/h).
    pub backpressure_kg_per_h: f64,
    /// Mean operating time to the first cleaning of the units that had one (s).
    pub first_clean_s: f64,
    /// Smallest operating time to a filter found full over the units (s); infinite when
    /// none.
    pub min_full_s: f64,
}

/// Oil consumption factor of unit `i`: lognormal with mean 1 and the stated CV.
#[must_use]
pub fn oil_factor(seed: u64, i: u64, cv: f64) -> f64 {
    let rng = Philox4x32::new(seed);
    let z = normal_pair(rng.block(stream_id("esim-wear/dpf-oil"), i)).0;
    let s2 = libm::log(1.0 + cv * cv);
    libm::exp(s2.sqrt() * z - 0.5 * s2)
}

/// `n` units of the duty `modes` under `policy` for `horizon_s` each.
#[must_use]
pub fn simulate_fleet(
    p: &AftertreatmentParams,
    modes: &[ExhaustMode],
    policy: CleanPolicy,
    n: u64,
    horizon_s: f64,
    seed: u64,
) -> DpfFleet {
    let mut out = DpfFleet {
        cost_per_s: 0.0,
        cost_se_per_s: 0.0,
        cleanings: 0.0,
        forced: 0.0,
        regens_per_100h: 0.0,
        dosing_kg_per_h: 0.0,
        backpressure_kg_per_h: 0.0,
        first_clean_s: 0.0,
        min_full_s: f64::INFINITY,
    };
    if n == 0 || !(horizon_s.is_finite() && horizon_s > 0.0) || modes.is_empty() {
        return out;
    }
    let mut rates = Vec::with_capacity(usize::try_from(n).unwrap_or(0));
    let mut n_first = 0.0;
    for i in 0..n {
        let l = simulate_unit(
            p,
            modes,
            oil_factor(seed, i, p.ash.consumption_cv),
            policy,
            horizon_s,
        );
        let rate = l.cost / l.time_s;
        rates.push(rate);
        out.cleanings += f64::from(l.cleanings);
        out.forced += f64::from(l.forced);
        out.regens_per_100h += f64::from(l.regens) / l.time_s * 360_000.0;
        out.dosing_kg_per_h += l.dosing_fuel_kg / l.time_s * 3600.0;
        out.backpressure_kg_per_h += l.backpressure_fuel_kg / l.time_s * 3600.0;
        if l.first_clean_s > 0.0 {
            out.first_clean_s += l.first_clean_s;
            n_first += 1.0;
        }
        if l.first_full_s > 0.0 {
            out.min_full_s = out.min_full_s.min(l.first_full_s);
        }
    }
    let nf = n as f64;
    let mean_rate = rates.iter().sum::<f64>() / nf;
    out.cost_per_s = mean_rate;
    let var = if n > 1 {
        rates
            .iter()
            .map(|r| (r - mean_rate) * (r - mean_rate))
            .sum::<f64>()
            / (nf - 1.0)
    } else {
        0.0
    };
    out.cost_se_per_s = (var / nf).sqrt();
    out.cleanings /= nf;
    out.forced /= nf;
    out.regens_per_100h /= nf;
    out.dosing_kg_per_h /= nf;
    out.backpressure_kg_per_h /= nf;
    out.first_clean_s = if n_first > 0.0 {
        out.first_clean_s / n_first
    } else {
        0.0
    };
    out
}
