//! Control volumes with conservative states.
//!
//! A control volume holds well-mixed gas described by three conservative quantities:
//! the total mass `m`, the burned-gas mass `m_b = f m`, and the internal energy `U` in
//! the reference of `esim-thermo` (zero specific internal energy at
//! [`esim_thermo::T_REF_K`], enthalpy `h = u + R T`). [`ControlVolume::state`] maps a
//! thermodynamic state `(p, T, f)` to the conservative triple; [`ControlVolume::point`]
//! inverts it, so the round trip is exact to rounding error.
//!
//! The time evolution is assembled from [`Stream`]s and [`VolumeRate`]s: every stream
//! crossing a boundary carries its mass flow `mdot`, specific enthalpy `h` and
//! burned-gas fraction `f`, and the rates
//!
//! ```text
//! dm/dt   = sum(mdot)
//! dm_b/dt = sum(f mdot)
//! dU/dt   = sum(h mdot) + Q
//! ```
//!
//! are exactly the balances of an open system with the `h = u + R T` pairing, so total
//! mass, burned-gas mass and energy are conserved to rounding error by any integrator
//! when the streams are built once and applied with opposite signs to the two sides.

use esim_flow::{GasState, Orifice};
use esim_thermo::WorkingGas;

use crate::PlantError;

/// Tolerance on the burned-gas mass fraction: values outside [0, 1] by up to this
/// amount are clamped to the nearest bound instead of rejected.
const FRACTION_TOLERANCE: f64 = 1e-12;

/// Clamps a burned-gas mass fraction into [0, 1] within [`FRACTION_TOLERANCE`].
fn clamp_fraction(f: f64) -> Result<f64, PlantError> {
    if (0.0..=1.0).contains(&f) {
        Ok(f)
    } else if (-FRACTION_TOLERANCE..=(1.0 + FRACTION_TOLERANCE)).contains(&f) {
        Ok(if f < 0.0 { 0.0 } else { 1.0 })
    } else {
        Err(PlantError::InvalidBurnedFraction(f))
    }
}

/// Conservative state of a control volume.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VolumeState {
    /// Total mass (kg).
    pub m_kg: f64,
    /// Mass of burned gas (kg): the burned-gas fraction `f` times [`VolumeState::m_kg`].
    pub m_b_kg: f64,
    /// Internal energy (J), zero at the `esim-thermo` reference temperature.
    pub u_j: f64,
}

/// Rates of change of the conservative state of a control volume.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VolumeRate {
    /// Rate of total mass (kg/s).
    pub m_kg_per_s: f64,
    /// Rate of burned-gas mass (kg/s).
    pub m_b_kg_per_s: f64,
    /// Rate of internal energy (W).
    pub u_w: f64,
}

/// Thermodynamic state of a gas at a point of the plant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GasPoint {
    /// Absolute static pressure (Pa).
    pub p_pa: f64,
    /// Absolute static temperature (K).
    pub t_k: f64,
    /// Burned-gas mass fraction (dimensionless).
    pub f: f64,
    /// Specific gas constant (J/(kg K)).
    pub r_j_per_kg_k: f64,
    /// Specific heat at constant pressure (J/(kg K)).
    pub cp_j_per_kg_k: f64,
    /// Ratio of specific heats (dimensionless).
    pub gamma: f64,
    /// Specific enthalpy (J/kg).
    pub h_j_per_kg: f64,
    /// Density (kg/m^3).
    pub rho_kg_per_m3: f64,
}

impl GasPoint {
    /// The point as the state of one side of a restriction, for `esim-flow`.
    #[must_use]
    pub fn flow_state(&self) -> GasState {
        GasState {
            p_pa: self.p_pa,
            t_k: self.t_k,
            r_j_per_kg_k: self.r_j_per_kg_k,
            gamma: self.gamma,
        }
    }
}

/// A stream of gas crossing a control-volume boundary, carrying the properties of the
/// side it comes from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stream {
    /// Mass flow (kg/s), positive in the direction the stream flows.
    pub mdot_kg_per_s: f64,
    /// Specific enthalpy of the stream (J/kg).
    pub h_j_per_kg: f64,
    /// Burned-gas mass fraction of the stream (dimensionless).
    pub f: f64,
}

impl Stream {
    /// Stream of mass flow `mdot_kg_per_s` carrying the properties of `upstream`.
    #[must_use]
    pub fn from_point(mdot_kg_per_s: f64, upstream: &GasPoint) -> Self {
        Self {
            mdot_kg_per_s,
            h_j_per_kg: upstream.h_j_per_kg,
            f: upstream.f,
        }
    }
}

impl VolumeRate {
    /// Adds a stream entering the volume: its mass, burned-gas mass and enthalpy flow
    /// in. A negative `mdot_kg_per_s` removes instead.
    pub fn add_inflow(&mut self, s: &Stream) {
        self.m_kg_per_s += s.mdot_kg_per_s;
        self.m_b_kg_per_s += s.mdot_kg_per_s * s.f;
        self.u_w += s.mdot_kg_per_s * s.h_j_per_kg;
    }

    /// Subtracts a stream leaving the volume: its mass, burned-gas mass and enthalpy
    /// flow out. A negative `mdot_kg_per_s` (flow in the opposite direction) adds to
    /// the volume instead.
    pub fn add_outflow(&mut self, s: &Stream) {
        self.m_kg_per_s -= s.mdot_kg_per_s;
        self.m_b_kg_per_s -= s.mdot_kg_per_s * s.f;
        self.u_w -= s.mdot_kg_per_s * s.h_j_per_kg;
    }

    /// Adds heat transfer to the volume (W).
    pub fn add_heat(&mut self, q_w: f64) {
        self.u_w += q_w;
    }
}

/// A control volume of fixed volume holding a well-mixed working gas.
///
/// The state is the conservative triple `(m, m_b, U)`; pressure, temperature and
/// burned-gas fraction are recovered from it by [`ControlVolume::point`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlVolume {
    v_m3: f64,
}

impl ControlVolume {
    /// Control volume of volume `v_m3` (m^3).
    ///
    /// # Errors
    ///
    /// [`PlantError::InvalidVolume`] unless `v_m3` is finite and positive.
    pub fn new(v_m3: f64) -> Result<Self, PlantError> {
        if !(v_m3.is_finite() && v_m3 > 0.0) {
            return Err(PlantError::InvalidVolume(v_m3));
        }
        Ok(Self { v_m3 })
    }

    /// The volume (m^3).
    #[must_use]
    pub fn v_m3(&self) -> f64 {
        self.v_m3
    }

    /// Conservative state of the gas at pressure `p_pa` (Pa), temperature `t_k` (K) and
    /// burned-gas fraction `f`: `m = p V / (R T)`, `m_b = f m` and `U = m u(T, f)`.
    ///
    /// # Errors
    ///
    /// [`PlantError::InvalidPressure`] or [`PlantError::InvalidTemperature`] for a
    /// non-positive or non-finite pressure or temperature;
    /// [`PlantError::InvalidBurnedFraction`] unless `f` lies in [0, 1] within a
    /// tolerance of 1e-12, which is clamped to the nearest bound.
    pub fn state(
        &self,
        gas: &WorkingGas,
        p_pa: f64,
        t_k: f64,
        f: f64,
    ) -> Result<VolumeState, PlantError> {
        if !(p_pa.is_finite() && p_pa > 0.0) {
            return Err(PlantError::InvalidPressure(p_pa));
        }
        if !(t_k.is_finite() && (esim_thermo::T_MIN_K..=esim_thermo::T_MAX_K).contains(&t_k)) {
            return Err(PlantError::InvalidTemperature(t_k));
        }
        let f = clamp_fraction(f)?;
        let r_j_per_kg_k = gas.r_j_per_kg_k(f);
        let m_kg = p_pa * self.v_m3 / (r_j_per_kg_k * t_k);
        let u_j_per_kg = gas.u_j_per_kg(t_k, f);
        Ok(VolumeState {
            m_kg,
            m_b_kg: f * m_kg,
            u_j: m_kg * u_j_per_kg,
        })
    }

    /// Thermodynamic state of the gas in the conservative state `s`: the burned-gas
    /// fraction is `f = m_b / m` (clamped within 1e-12 of [0, 1]), the temperature
    /// solves `u(T, f) = U / m` by Newton iteration starting at `t_guess_k` (K), and
    /// the pressure is `p = m R T / V`.
    ///
    /// # Errors
    ///
    /// [`PlantError::InvalidMass`] for a non-positive or non-finite total or burned-gas
    /// mass; [`PlantError::InvalidBurnedFraction`] when `m_b / m` lies outside [0, 1]
    /// beyond the 1e-12 tolerance; [`PlantError::Thermo`] when the temperature
    /// inversion fails.
    pub fn point(
        &self,
        gas: &WorkingGas,
        s: &VolumeState,
        t_guess_k: f64,
    ) -> Result<GasPoint, PlantError> {
        if !(s.m_kg.is_finite() && s.m_kg > 0.0) {
            return Err(PlantError::InvalidMass(s.m_kg));
        }
        if !s.m_b_kg.is_finite() {
            return Err(PlantError::InvalidMass(s.m_b_kg));
        }
        let f = clamp_fraction(s.m_b_kg / s.m_kg)?;
        let u_j_per_kg = s.u_j / s.m_kg;
        let t_k = gas
            .temperature_from_u(u_j_per_kg, f, t_guess_k)
            .map_err(PlantError::Thermo)?;
        let r_j_per_kg_k = gas.r_j_per_kg_k(f);
        let p_pa = s.m_kg * r_j_per_kg_k * t_k / self.v_m3;
        let cp_j_per_kg_k = gas.cp_j_per_kg_k(t_k, f);
        Ok(GasPoint {
            p_pa,
            t_k,
            f,
            r_j_per_kg_k,
            cp_j_per_kg_k,
            gamma: cp_j_per_kg_k / (cp_j_per_kg_k - r_j_per_kg_k),
            h_j_per_kg: gas.h_j_per_kg(t_k, f),
            rho_kg_per_m3: p_pa / (r_j_per_kg_k * t_k),
        })
    }
}

/// Stream through `orifice` from `a` toward `b`.
///
/// `mdot_kg_per_s` is positive when the gas flows from `a` to `b`, and the stream then
/// carries the enthalpy and burned-gas fraction of `a`; a negative `mdot_kg_per_s`
/// means flow from `b` to `a`, and the stream then carries the properties of `b`.
#[must_use]
pub fn restriction_stream(orifice: &Orifice, a: &GasPoint, b: &GasPoint) -> Stream {
    let mdot_kg_per_s = orifice.mass_flow_kg_per_s(&a.flow_state(), &b.flow_state());
    let (h_j_per_kg, f) = if mdot_kg_per_s >= 0.0 {
        (a.h_j_per_kg, a.f)
    } else {
        (b.h_j_per_kg, b.f)
    };
    Stream {
        mdot_kg_per_s,
        h_j_per_kg,
        f,
    }
}
