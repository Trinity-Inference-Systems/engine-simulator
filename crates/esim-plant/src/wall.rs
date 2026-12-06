//! Exhaust-side wall heat transfer: the lumped wall node of an exhaust volume or pipe
//! and flow-through segments against an isothermal solid.
//!
//! Heat loss on the exhaust side lowers turbine inlet temperature and delays
//! aftertreatment light-off, so it is modelled where a temperature is consumed
//! ([design document](../../../docs/design/thermal-and-friction.md), "Exhaust wall and
//! aftertreatment heat transfer"):
//!
//! ```text
//! Q_gw  = (hA)_g * (T_gas - T_w),     (hA)_g = (hA)_g,ref * (|mdot_ex| / mdot_ex,ref)^0.8   (W1)
//! C_w dT_w/dt = Q_gw - Q_wa                                                           (W2)
//! Q_wa  = (hA)_o (T_w - T_amb) + eps_r * sigma * A_o * (T_w^4 - T_amb^4)              (W3)
//! ```
//!
//! `Q_gw` enters the volume's [`VolumeRate::add_heat`](crate::VolumeRate::add_heat) as
//! `-Q_gw` and the heat ledger as heat to the wall. A water-cooled manifold replaces
//! `T_amb` in (W3) by the coolant temperature and books `Q_wa` to the coolant; the
//! functions here take the sink temperature as an argument, so both variants are the
//! same code.
//!
//! A pipe segment not modelled as a volume, and each aftertreatment brick, acts on the
//! stream like a heat exchanger whose other side is an isothermal solid (E0):
//!
//! ```text
//! Q = [1 - exp(-NTU)] * |mdot| * c_p_bar * (T_in - T_s),    NTU = hA / (|mdot| c_p_bar)   (W4)
//! C_s dT_s/dt = Q - Q_s,amb
//! ```

use libm::exp;

use crate::heat_exchanger::{CooledStream, FilmConductance, gas_capacity_rate_w_per_k};
use crate::volume::{GasPoint, Stream};

/// Stefan–Boltzmann constant (W/(m^2 K^4))
/// [src:lienhard-2024-a-heat-transfer-textbook-6e p.44].
pub const STEFAN_BOLTZMANN_W_PER_M2_K4: f64 = 5.670374e-8;

/// Lumped wall of an exhaust volume or pipe, (W1)–(W3).
///
/// The wall node is a thermal state of seconds or longer and is integrated with the
/// engine thermal network; the gas side enters through the ledger as `Q_gw`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallNode {
    /// Wall heat capacity `C_w = m c_ci` (J/K); cast iron is 420 J/(kg K)
    /// [src:lienhard-2024-a-heat-transfer-textbook-6e p.753 Table A.1].
    pub c_j_per_k: f64,
    /// Gas-side film conductance against exhaust mass flow, (W1).
    pub gas_side: FilmConductance,
    /// Outer convective conductance `(hA)_o` (W/K); natural convection is 5 W/(m^2 K)
    /// (A21).
    pub ha_out_w_per_k: f64,
    /// Outer surface emittance `eps_r` (dimensionless); oxidized cast iron is
    /// 0.57–0.66 (A20).
    pub emissivity: f64,
    /// Outer surface area `A_o` (m^2).
    pub area_out_m2: f64,
}

impl WallNode {
    /// Gas-to-wall heat (W) for a well-mixed volume at `t_gas_k` (K) and wall at
    /// `t_wall_k` (K), (W1). The volume's temperature is consistent with a well-mixed
    /// volume; `mdot_kg_per_s` (kg/s) is the exhaust mass flow whose magnitude enters
    /// the film law.
    #[must_use]
    pub fn q_gas_to_wall_w(&self, mdot_kg_per_s: f64, t_gas_k: f64, t_wall_k: f64) -> f64 {
        self.gas_side.ha_w_per_k(mdot_kg_per_s) * (t_gas_k - t_wall_k)
    }

    /// Wall-to-surroundings heat (W), (W3): convection plus radiation to a sink at
    /// `t_amb_k` (K). For a water-cooled manifold pass the coolant temperature as the
    /// sink and book the result to the coolant.
    #[must_use]
    pub fn q_wall_to_ambient_w(&self, t_wall_k: f64, t_amb_k: f64) -> f64 {
        let t_w = t_wall_k * t_wall_k;
        let t_a = t_amb_k * t_amb_k;
        self.ha_out_w_per_k * (t_wall_k - t_amb_k)
            + STEFAN_BOLTZMANN_W_PER_M2_K4
                * self.emissivity
                * self.area_out_m2
                * (t_w * t_w - t_a * t_a)
    }
}

/// Flow-through segment against an isothermal solid at `t_solid_k` (K), (W4): the
/// stream's enthalpy is reduced toward the solid temperature with effectiveness
/// `1 - exp(-NTU)` of (E0).
///
/// `mdot_kg_per_s` (kg/s) is the signed stream flow; at zero flow the stream is
/// unchanged and `Q = 0`. For a substrate, `ha_w_per_k` is
/// `Nu k(T_gas) / D_h * S_v V_brick` with `Nu` = 2.976 for square channels at fixed
/// wall temperature [src:lienhard-2024-a-heat-transfer-textbook-6e p.401 Table 7.4].
/// The solid's own balance `C_s dT_s/dt = Q - Q_s,amb` is integrated by the thermal
/// network; `q_w > 0` is heat leaving the gas.
#[must_use]
pub fn segment_stream(
    gas: &esim_thermo::WorkingGas,
    upstream: &GasPoint,
    mdot_kg_per_s: f64,
    ha_w_per_k: f64,
    t_solid_k: f64,
) -> CooledStream {
    if mdot_kg_per_s == 0.0 {
        return CooledStream {
            stream: Stream::from_point(0.0, upstream),
            q_w: 0.0,
        };
    }
    let c = gas_capacity_rate_w_per_k(gas, mdot_kg_per_s, upstream.t_k, t_solid_k, upstream.f);
    let ntu = ha_w_per_k / c;
    let q_w = (1.0 - exp(-ntu)) * c * (upstream.t_k - t_solid_k);
    CooledStream {
        stream: Stream {
            mdot_kg_per_s,
            h_j_per_kg: upstream.h_j_per_kg - q_w / mdot_kg_per_s.abs(),
            f: upstream.f,
        },
        q_w,
    }
}
