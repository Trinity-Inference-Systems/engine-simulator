//! Heat exchanger core: effectiveness forms, conductance against flow, fouling and
//! the cooled gas stream.
//!
//! One core model serves the charge air cooler, the EGR cooler, the oil cooler and the
//! radiator ([design document](../../../docs/design/thermal-and-friction.md), "Heat
//! exchanger core"). The heat flow from hot to cold follows the effectiveness–NTU form
//!
//! ```text
//! Q = eps(NTU, R) * C_min * (T_h,in - T_c,in)                                   (H1)
//! ```
//!
//! with `R = C_min / C_max` and `NTU = UA / C_min`. For a gas stream the capacity rate
//! is evaluated through the secant specific heat ([`gas_capacity_rate_w_per_k`]), so
//! `eps = 1` removes exactly the gas enthalpy difference to the other fluid's inlet
//! temperature. The overall conductance combines the two film conductances in series
//! with the fouling resistances, which are degradation states written by the
//! degradation layer:
//!
//! ```text
//! 1 / UA = 1 / (hA)_h + 1 / (hA)_c + R_f,h + R_f,c                                (U1)
//! (hA)_i = (hA)_i,ref * (|mdot_i| / mdot_i,ref)^n_i                               (U2)
//! ```
//!
//! Zero flow gives `UA = 0` and therefore `Q = 0` continuously (as `mdot -> 0`,
//! `NTU -> infinity` and `eps -> 1`, so `Q = eps C_min dT -> 0`); reversed gas flow
//! acts on the stream that passes the cooler with `|mdot|`; `T_h,in < T_c,in` gives
//! negative `Q`, heat flowing to the gas. No sign is assumed anywhere.

use esim_flow::{FlowError, GasState, Orifice};
use esim_thermo::WorkingGas;
use libm::{exp, log, pow};

use crate::volume::{GasPoint, Stream};

/// Errors of the heat exchanger core constructors and the NTU inversion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeatExchangerError {
    /// Design effectiveness must lie in `[0, 1)` (dimensionless); at or above one no
    /// finite NTU reaches it.
    InvalidEffectiveness(f64),
    /// Hot-side share `beta_h` of the clean resistance must lie in `(0, 1)`
    /// (dimensionless) (A6).
    InvalidResistanceShare(f64),
    /// Film exponents must be finite and non-negative (U2).
    InvalidExponent(f64),
    /// Design capacity rate must be positive and finite (W/K).
    InvalidCapacityRate(f64),
    /// Design mass flow must be positive and finite (kg/s); it is the film reference.
    InvalidMassFlow(f64),
    /// Capacity ratio must be positive and at most one (dimensionless).
    InvalidCapacityRatio(f64),
    /// The effectiveness target cannot be reached by any NTU: it lies at or above the
    /// `NTU -> infinity` limit of the arrangement.
    EffectivenessUnreachable(f64),
    /// Reference pressure drop must be positive and finite (Pa).
    InvalidPressureDrop(f64),
    /// Downstream pressure must be positive and finite (Pa).
    InvalidPressure(f64),
    /// Upstream temperature must be positive and finite (K).
    InvalidTemperature(f64),
    /// The unit orifice could not be built; unreachable for the fixed unit values
    /// used, carried for type safety.
    Flow(FlowError),
}

impl core::fmt::Display for HeatExchangerError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidEffectiveness(v) => {
                write!(f, "design effectiveness must lie in [0, 1), got {v}")
            }
            Self::InvalidResistanceShare(v) => {
                write!(f, "hot-side resistance share must lie in (0, 1), got {v}")
            }
            Self::InvalidExponent(v) => write!(f, "film exponent must be finite and >= 0, got {v}"),
            Self::InvalidCapacityRate(v) => {
                write!(
                    f,
                    "design capacity rate must be positive and finite, got {v} W/K"
                )
            }
            Self::InvalidMassFlow(v) => {
                write!(
                    f,
                    "design mass flow must be positive and finite, got {v} kg/s"
                )
            }
            Self::InvalidCapacityRatio(v) => {
                write!(f, "capacity ratio must lie in [0, 1], got {v}")
            }
            Self::EffectivenessUnreachable(v) => {
                write!(
                    f,
                    "effectiveness {v} is at or above the arrangement's NTU limit"
                )
            }
            Self::InvalidPressureDrop(v) => {
                write!(
                    f,
                    "reference pressure drop must be positive and finite, got {v} Pa"
                )
            }
            Self::InvalidPressure(v) => {
                write!(f, "pressure must be positive and finite, got {v} Pa")
            }
            Self::InvalidTemperature(v) => {
                write!(f, "temperature must be positive and finite, got {v} K")
            }
            Self::Flow(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for HeatExchangerError {}

/// Flow arrangement of a two-stream exchanger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arrangement {
    /// Parallel flow, (E1).
    ParallelFlow,
    /// Counterflow, (E2), with the balanced limit (E2') at `|1 - R| < 1e-9`.
    Counterflow,
    /// Crossflow with the named physical side mixed; (E3) or (E4) is chosen by which
    /// side is `C_min`. The both-unmixed approximations of Lienhard Table 3.1 are not
    /// used: they are discontinuous at `R = 0.3`, `NTU = 1`, which would break the
    /// Newton iterations of the implicit air-path integrator.
    Crossflow {
        /// The side that is physically mixed (radiator: coolant; charge air cooler:
        /// cooling air, A3).
        mixed: Side,
    },
}

/// One side of a two-stream heat exchanger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The hot side.
    Hot,
    /// The cold side.
    Cold,
}

/// Effectiveness from NTU and capacity ratio, (E0)–(E4).
///
/// `c_ratio` is `R = C_min / C_max` in `(0, 1]` and `c_min_side` names which side is
/// `C_min`; for parallel and counterflow arrangements it is not read. For
/// `c_ratio < 1e-9` every arrangement returns (E0), `1 - exp(-NTU)`, avoiding the 0/0
/// of (E3) and (E4); (E1)–(E4) tend to (E0) as `R -> 0`. Negative `ntu` is treated as
/// zero.
///
/// The crossflow forms agree at `R = 1`, so the switch between them at `C_h = C_c` is
/// continuous.
#[must_use]
pub fn effectiveness(arrangement: &Arrangement, ntu: f64, c_ratio: f64, c_min_side: Side) -> f64 {
    let ntu = if ntu > 0.0 { ntu } else { 0.0 };
    if c_ratio < 1.0e-9 {
        // (E0): any arrangement, the other side isothermal.
        return 1.0 - exp(-ntu);
    }
    match arrangement {
        // (E1) parallel flow.
        Arrangement::ParallelFlow => (1.0 - exp(-(1.0 + c_ratio) * ntu)) / (1.0 + c_ratio),
        // (E2) counterflow, (E2') at the balanced limit.
        Arrangement::Counterflow => {
            if (1.0 - c_ratio).abs() < 1.0e-9 {
                ntu / (1.0 + ntu)
            } else {
                // Rewrite using -expm1 so small (1 - R) * NTU avoids 1 - exp(-x) cancellation.
                let em = -libm::expm1(-(1.0 - c_ratio) * ntu);
                em / ((1.0 - c_ratio) + c_ratio * em)
            }
        }
        // Crossflow: (E3) when the mixed side is C_max, (E4) when it is C_min.
        Arrangement::Crossflow { mixed } => {
            if *mixed == c_min_side {
                // (E4): C_min mixed, C_max unmixed.
                1.0 - exp(-(1.0 - exp(-ntu * c_ratio)) / c_ratio)
            } else {
                // (E3): C_max mixed, C_min unmixed.
                (1.0 - exp(-c_ratio * (1.0 - exp(-ntu)))) / c_ratio
            }
        }
    }
}

/// Inverse of [`effectiveness`] in NTU, for the parameter build (U3): the design
/// effectiveness and capacity rates give `UA_ref = NTU * C_min`.
///
/// Bracketed bisection on the strictly increasing `eps(NTU)`; `eps = 0` gives `NTU = 0`.
///
/// # Errors
///
/// [`HeatExchangerError::InvalidEffectiveness`] for a non-finite or negative `eps`,
/// [`HeatExchangerError::EffectivenessUnreachable`] when `eps` lies at or above the
/// `NTU -> infinity` limit of the arrangement (`1 / (1 + R)` for parallel flow, the
/// crossflow limits, and 1 for counterflow), and
/// [`HeatExchangerError::InvalidCapacityRatio`] outside `[0, 1]`; `c_ratio = 0` is the
/// isothermal limit (E0), inverted in closed form.
pub fn ntu_for_effectiveness(
    arrangement: &Arrangement,
    eps: f64,
    c_ratio: f64,
    c_min_side: Side,
) -> Result<f64, HeatExchangerError> {
    if !eps.is_finite() || eps < 0.0 {
        return Err(HeatExchangerError::InvalidEffectiveness(eps));
    }
    if eps >= 1.0 {
        return Err(HeatExchangerError::EffectivenessUnreachable(eps));
    }
    if !(c_ratio.is_finite() && (0.0..=1.0).contains(&c_ratio)) {
        return Err(HeatExchangerError::InvalidCapacityRatio(c_ratio));
    }
    if eps == 0.0 {
        return Ok(0.0);
    }
    if c_ratio < 1.0e-9 {
        // (E0) inverted in closed form.
        return Ok(-log(1.0 - eps));
    }
    let f = |ntu: f64| effectiveness(arrangement, ntu, c_ratio, c_min_side);
    let mut hi = 1.0;
    while f(hi) < eps {
        hi *= 2.0;
        if hi > 1.0e9 {
            return Err(HeatExchangerError::EffectivenessUnreachable(eps));
        }
    }
    let mut lo = 0.0;
    let mut iterations = 0;
    while (hi - lo) > 1.0e-14 * hi.max(1.0) && iterations < 200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) < eps {
            lo = mid;
        } else {
            hi = mid;
        }
        iterations += 1;
    }
    Ok(0.5 * (lo + hi))
}

/// Film conductance of one side against its mass flow, (U2):
/// `(hA) = (hA)_ref * (|mdot| / mdot_ref)^n`.
///
/// Domain: `ha_ref_w_per_k >= 0`, `mdot_ref_kg_per_s > 0` and a finite, non-negative
/// exponent; the turbulent-tube, fin-side and laminar exponents of the design document
/// are 0.8, 0.8 and 0. At zero flow the conductance is zero for any positive exponent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilmConductance {
    /// Clean film conductance at the reference flow (W/K).
    pub ha_ref_w_per_k: f64,
    /// Reference mass flow of the film (kg/s).
    pub mdot_ref_kg_per_s: f64,
    /// Flow exponent `n_i` of (U2) (dimensionless).
    pub exponent: f64,
}

/// Relative flow threshold below which [`FilmConductance::ha_w_per_k`] transitions with a
/// C¹ quadratic spline to linear in `|mdot|` so the film derivative stays finite at zero
/// flow, `Q(mdot)` stays linear through zero (`NTU` approaches a finite limit), and
/// `|r| >= FILM_FLOW_EPS` remains bit-identical to `|r|^n`.
pub const FILM_FLOW_EPS: f64 = 1.0e-4;

impl FilmConductance {
    /// Film conductance (W/K) at mass flow `mdot_kg_per_s` (kg/s), (U2), regularized with a
    /// C¹ transition below [`FILM_FLOW_EPS`] (zero at `mdot = 0`, finite slope
    /// `(2 - n) * FILM_FLOW_EPS^(n - 1)` near zero, exact `(|mdot|/mdot_ref)^n` at
    /// `|mdot|/mdot_ref >= FILM_FLOW_EPS`).
    #[must_use]
    pub fn ha_w_per_k(&self, mdot_kg_per_s: f64) -> f64 {
        if self.exponent == 0.0 {
            return self.ha_ref_w_per_k;
        }
        let r = mdot_kg_per_s.abs() / self.mdot_ref_kg_per_s;
        if r >= FILM_FLOW_EPS || self.exponent >= 1.0 {
            self.ha_ref_w_per_k * pow(r, self.exponent)
        } else {
            let u = r / FILM_FLOW_EPS;
            let n = self.exponent;
            let blend = u * ((2.0 - n) + (n - 1.0) * u);
            self.ha_ref_w_per_k * pow(FILM_FLOW_EPS, n) * blend
        }
    }
}

/// Fouling resistances written by the degradation layer between segments (K/W). New
/// engine values are zero; see the design document's "Degradation hooks".
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fouling {
    /// Fouling resistance on the hot side (K/W).
    pub r_hot_k_per_w: f64,
    /// Fouling resistance on the cold side (K/W).
    pub r_cold_k_per_w: f64,
}

/// Design point of a core: the effectiveness and flows at which `UA_ref` is built,
/// (U3). The capacity rates are evaluated as the design evaluation of the secant
/// specific heat of (G2)–(G3) would give them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DesignPoint {
    /// Design effectiveness (dimensionless).
    pub eps: f64,
    /// Design capacity rate of the hot side (W/K).
    pub c_hot_w_per_k: f64,
    /// Design capacity rate of the cold side (W/K).
    pub c_cold_w_per_k: f64,
    /// Design mass flow of the hot side, the hot film reference (kg/s).
    pub mdot_hot_ref_kg_per_s: f64,
    /// Design mass flow of the cold side, the cold film reference (kg/s).
    pub mdot_cold_ref_kg_per_s: f64,
}

/// One side of an exchanger at its inlet: mass flow, capacity rate and temperature.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inlet {
    /// Mass flow (kg/s); the sign carries the flow direction, the magnitude enters
    /// (U2) through `|mdot|`.
    pub mdot_kg_per_s: f64,
    /// Capacity rate `|mdot| * c_p_bar` (W/K); for a gas stream use
    /// [`gas_capacity_rate_w_per_k`].
    pub c_w_per_k: f64,
    /// Inlet temperature (K).
    pub t_k: f64,
}

/// A two-stream heat exchanger core built from one design point, (U1)–(U3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeatExchanger {
    arrangement: Arrangement,
    hot: FilmConductance,
    cold: FilmConductance,
}

impl HeatExchanger {
    /// Builds the core from a design point: effectiveness, flows, capacity rates and
    /// the hot-side share `beta_hot` of the clean resistance (U3):
    ///
    /// ```text
    /// (hA)_h,ref = UA_ref / beta_h,      (hA)_c,ref = UA_ref / (1 - beta_h)
    /// ```
    ///
    /// `UA_ref` is the design NTU (from inverting the arrangement's effectiveness at
    /// the design capacity ratio, a monotone 1-D root find) times `C_min`.
    /// `beta_hot` matters only off-design: it sets how strongly `UA` follows each
    /// side's flow.
    ///
    /// # Errors
    ///
    /// [`HeatExchangerError::InvalidResistanceShare`] unless `beta_hot` lies in
    /// `(0, 1)`; [`HeatExchangerError::InvalidExponent`] for a negative or non-finite
    /// exponent; [`HeatExchangerError::InvalidCapacityRate`] or
    /// [`HeatExchangerError::InvalidMassFlow`] for a non-positive or non-finite design
    /// value; and the errors of [`ntu_for_effectiveness`] for the design effectiveness.
    pub fn from_design(
        arrangement: Arrangement,
        design: &DesignPoint,
        beta_hot: f64,
        exponents: (f64, f64),
    ) -> Result<Self, HeatExchangerError> {
        if !(beta_hot.is_finite() && beta_hot > 0.0 && beta_hot < 1.0) {
            return Err(HeatExchangerError::InvalidResistanceShare(beta_hot));
        }
        let (n_hot, n_cold) = exponents;
        if !(n_hot.is_finite() && n_hot >= 0.0) {
            return Err(HeatExchangerError::InvalidExponent(n_hot));
        }
        if !(n_cold.is_finite() && n_cold >= 0.0) {
            return Err(HeatExchangerError::InvalidExponent(n_cold));
        }
        if !(design.c_hot_w_per_k.is_finite() && design.c_hot_w_per_k > 0.0) {
            return Err(HeatExchangerError::InvalidCapacityRate(
                design.c_hot_w_per_k,
            ));
        }
        if !(design.c_cold_w_per_k.is_finite() && design.c_cold_w_per_k > 0.0) {
            return Err(HeatExchangerError::InvalidCapacityRate(
                design.c_cold_w_per_k,
            ));
        }
        if !(design.mdot_hot_ref_kg_per_s.is_finite() && design.mdot_hot_ref_kg_per_s > 0.0) {
            return Err(HeatExchangerError::InvalidMassFlow(
                design.mdot_hot_ref_kg_per_s,
            ));
        }
        if !(design.mdot_cold_ref_kg_per_s.is_finite() && design.mdot_cold_ref_kg_per_s > 0.0) {
            return Err(HeatExchangerError::InvalidMassFlow(
                design.mdot_cold_ref_kg_per_s,
            ));
        }
        let c_min = design.c_hot_w_per_k.min(design.c_cold_w_per_k);
        let c_max = design.c_hot_w_per_k.max(design.c_cold_w_per_k);
        let c_min_side = if design.c_hot_w_per_k <= design.c_cold_w_per_k {
            Side::Hot
        } else {
            Side::Cold
        };
        let ntu = ntu_for_effectiveness(&arrangement, design.eps, c_min / c_max, c_min_side)?;
        let ua_ref = ntu * c_min;
        Ok(Self {
            arrangement,
            hot: FilmConductance {
                ha_ref_w_per_k: ua_ref / beta_hot,
                mdot_ref_kg_per_s: design.mdot_hot_ref_kg_per_s,
                exponent: n_hot,
            },
            cold: FilmConductance {
                ha_ref_w_per_k: ua_ref / (1.0 - beta_hot),
                mdot_ref_kg_per_s: design.mdot_cold_ref_kg_per_s,
                exponent: n_cold,
            },
        })
    }

    /// Overall conductance `UA` (W/K), (U1): the two films in series with the fouling
    /// resistances. A side at zero flow has zero film conductance and gives `UA = 0`.
    #[must_use]
    pub fn ua_w_per_k(&self, mdot_hot: f64, mdot_cold: f64, fouling: &Fouling) -> f64 {
        let ha_hot = self.hot.ha_w_per_k(mdot_hot);
        let ha_cold = self.cold.ha_w_per_k(mdot_cold);
        let r_total = 1.0 / ha_hot + 1.0 / ha_cold + fouling.r_hot_k_per_w + fouling.r_cold_k_per_w;
        1.0 / r_total
    }

    /// Heat flow hot -> cold (W) for the given capacity rates and inlet temperatures,
    /// (H1): `eps * C_min * (T_h,in - T_c,in)`.
    ///
    /// A non-positive or non-finite capacity rate on either side, or `UA = 0`, gives
    /// `Q = 0` exactly (zero flow). `T_h,in < T_c,in` gives negative `Q`: heat flows to
    /// the gas, with no sign assumption anywhere.
    #[must_use]
    pub fn duty_w(&self, hot: &Inlet, cold: &Inlet, fouling: &Fouling) -> f64 {
        let c_hot = hot.c_w_per_k;
        let c_cold = cold.c_w_per_k;
        if !(c_hot.is_finite() && c_hot > 0.0) || !(c_cold.is_finite() && c_cold > 0.0) {
            return 0.0;
        }
        let ua = self.ua_w_per_k(hot.mdot_kg_per_s, cold.mdot_kg_per_s, fouling);
        if !(ua.is_finite() && ua > 0.0) {
            return 0.0;
        }
        let (c_min, c_max) = if c_hot <= c_cold {
            (c_hot, c_cold)
        } else {
            (c_cold, c_hot)
        };
        let c_min_side = if c_hot <= c_cold {
            Side::Hot
        } else {
            Side::Cold
        };
        let eps = effectiveness(&self.arrangement, ua / c_min, c_min / c_max, c_min_side);
        eps * c_min * (hot.t_k - cold.t_k)
    }
}

/// Capacity rate of a gas stream against a target temperature with the secant specific
/// heat, (G2)–(G3):
///
/// ```text
/// c_p_bar = [h(T_in, f) - h(T_other, f)] / (T_in - T_other)
///         = cp(T_in, f)                when |T_in - T_other| < 1e-6 K
/// C       = |mdot| * c_p_bar
/// ```
///
/// `T_other` is the temperature the gas could at most reach: the inlet temperature of
/// the other fluid. With this secant, `eps = 1` removes exactly
/// `|mdot| * [h(T_in, f) - h(T_other, f)]`.
#[must_use]
pub fn gas_capacity_rate_w_per_k(
    gas: &WorkingGas,
    mdot_kg_per_s: f64,
    t_in_k: f64,
    t_other_k: f64,
    f: f64,
) -> f64 {
    let dt = t_in_k - t_other_k;
    let cp_bar = if dt.abs() < 1.0e-6 {
        gas.cp_j_per_kg_k(t_in_k, f)
    } else {
        (gas.h_j_per_kg(t_in_k, f) - gas.h_j_per_kg(t_other_k, f)) / dt
    };
    mdot_kg_per_s.abs() * cp_bar
}

/// A gas stream after a cooler: the stream with its enthalpy reduced by the duty, and
/// the duty itself. `q_w > 0` is heat leaving the gas.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CooledStream {
    /// The stream after the cooler: same `mdot` and `f`, enthalpy per (G4).
    pub stream: Stream,
    /// Heat flow hot -> cold (W); positive leaves the gas.
    pub q_w: f64,
}

/// Applies an exchanger to the stream leaving `upstream` with signed `mdot`; the other
/// side is `cold`. `q_w > 0` is heat leaving the gas.
///
/// The stream that passes the cooler is the one leaving `upstream`; reversed gas flow
/// (`mdot < 0`) acts on it with the same equations and `|mdot|`. The outlet stream
/// keeps `mdot` and `f`, with `h_out = h_in - Q / |mdot|` (G4); its temperature is
/// never needed by the cooler because the downstream volume receives `h_out` directly.
/// At `mdot = 0` the stream is unchanged and `Q = 0`.
#[must_use]
pub fn cool_stream(
    hx: &HeatExchanger,
    gas: &WorkingGas,
    upstream: &GasPoint,
    mdot_kg_per_s: f64,
    cold: &Inlet,
    fouling: &Fouling,
) -> CooledStream {
    if mdot_kg_per_s == 0.0 {
        return CooledStream {
            stream: Stream::from_point(0.0, upstream),
            q_w: 0.0,
        };
    }
    let c_hot = gas_capacity_rate_w_per_k(gas, mdot_kg_per_s, upstream.t_k, cold.t_k, upstream.f);
    let hot = Inlet {
        mdot_kg_per_s,
        c_w_per_k: c_hot,
        t_k: upstream.t_k,
    };
    let q_w = hx.duty_w(&hot, cold, fouling);
    CooledStream {
        stream: Stream {
            mdot_kg_per_s,
            h_j_per_kg: upstream.h_j_per_kg - q_w / mdot_kg_per_s.abs(),
            f: upstream.f,
        },
        q_w,
    }
}

/// Effective flow area of the cooler's gas passage for a pressure drop `dp_ref_pa`
/// (Pa) at mass flow `mdot_ref_kg_per_s` (kg/s), (P1):
///
/// ```text
/// A_eff = mdot_ref / mdot_orifice(A = 1 m^2, C_d = 1; p_up = p_down + dp_ref, p_down, T_up, f)
/// ```
///
/// The gas-side pressure drop is an [`Orifice`] on the same connection, so the cooler
/// adds no new flow law; its mass flow is linear in area, so the effective area is
/// exact in one evaluation. Fouling narrows the flow passages through
/// [`egr_deposit_flow_area_m2`].
///
/// # Errors
///
/// [`HeatExchangerError::InvalidMassFlow`] for a non-positive or non-finite reference
/// flow, [`HeatExchangerError::InvalidPressureDrop`] for a non-positive or non-finite
/// reference pressure drop, [`HeatExchangerError::InvalidPressure`] for a non-positive
/// or non-finite downstream pressure, and [`HeatExchangerError::InvalidTemperature`]
/// for a non-positive or non-finite upstream temperature.
pub fn effective_area_from_dp(
    mdot_ref_kg_per_s: f64,
    dp_ref_pa: f64,
    p_down_pa: f64,
    t_up_k: f64,
    gas: &WorkingGas,
    f: f64,
) -> Result<f64, HeatExchangerError> {
    if !(mdot_ref_kg_per_s.is_finite() && mdot_ref_kg_per_s > 0.0) {
        return Err(HeatExchangerError::InvalidMassFlow(mdot_ref_kg_per_s));
    }
    if !(dp_ref_pa.is_finite() && dp_ref_pa > 0.0) {
        return Err(HeatExchangerError::InvalidPressureDrop(dp_ref_pa));
    }
    if !(p_down_pa.is_finite() && p_down_pa > 0.0) {
        return Err(HeatExchangerError::InvalidPressure(p_down_pa));
    }
    if !(t_up_k.is_finite() && t_up_k > 0.0) {
        return Err(HeatExchangerError::InvalidTemperature(t_up_k));
    }
    if !(f.is_finite() && (0.0..=1.0).contains(&f)) {
        return Err(HeatExchangerError::InvalidTemperature(f));
    }
    let unit = Orifice::new(1.0, 1.0).map_err(HeatExchangerError::Flow)?;
    let r_j_per_kg_k = gas.r_j_per_kg_k(f);
    let gamma = gas.gamma(t_up_k, f);
    let up = GasState {
        p_pa: p_down_pa + dp_ref_pa,
        t_k: t_up_k,
        r_j_per_kg_k,
        gamma,
    };
    let down = GasState {
        p_pa: p_down_pa,
        t_k: t_up_k,
        r_j_per_kg_k,
        gamma,
    };
    let mdot_unit = unit.mass_flow_kg_per_s(&up, &down);
    Ok(mdot_ref_kg_per_s / mdot_unit)
}

/// Thermal conductivity of the porous EGR cooler deposit layer (W/(m K))
/// [src:lance-2009-sae-2009-01-1461].
pub const EGR_DEPOSIT_CONDUCTIVITY_W_PER_M_K: f64 = 0.041;

/// Fouling resistance of an EGR cooler deposit layer, (D1): `delta / (k_dep * A_g)`.
///
/// `delta_m` is the deposit thickness (m, `>= 0`, a degradation hook), `area_gas_m2`
/// the gas-side area (m^2, `> 0`). `A_g` follows from `(hA)_g,ref` with an assumed film
/// coefficient when the cooler geometry is not published (A43).
#[must_use]
pub fn egr_deposit_fouling_r_k_per_w(delta_m: f64, area_gas_m2: f64) -> f64 {
    delta_m / (EGR_DEPOSIT_CONDUCTIVITY_W_PER_M_K * area_gas_m2)
}

/// Tube flow area after deposit, (D2): `A_eff,0 * (1 - 2 delta / D_h)^2`, clamped at
/// zero for `delta >= D_h / 2`.
#[must_use]
pub fn egr_deposit_flow_area_m2(a_eff0_m2: f64, delta_m: f64, d_h_m: f64) -> f64 {
    if !(d_h_m.is_finite() && d_h_m > 0.0) {
        return 0.0;
    }
    let delta = delta_m.max(0.0);
    let factor = (1.0 - 2.0 * delta / d_h_m).max(0.0);
    a_eff0_m2 * factor * factor
}
