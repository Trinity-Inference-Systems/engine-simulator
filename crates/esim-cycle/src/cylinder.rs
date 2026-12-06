//! One single-zone cylinder resolved in crank angle (crank-angle design, Sections 2–6).
//!
//! The state is the conservative triple of the cylinder charge, mass `m`, burned-gas
//! mass `m_b` and internal energy `U`, in the energy reference of `esim-thermo`, plus
//! thirteen running integrals of the flows that cross the cylinder boundary (intake and
//! exhaust valves, blow-by, wall heat, piston work, fuel). Because the integrals and the
//! state are advanced by the same Runge–Kutta stages, the change of the state over any
//! interval equals the integrated flows to rounding:
//!
//! ```text
//! dm/dt   = ṁ_iv + ṁ_ev − ṁ_bb + ṁ_f
//! dm_b/dt = ṁ_iv f_iv + ṁ_ev f_ev − ṁ_bb f + ṁ_f (1 + afr_s η_c)
//! dU/dt   = ṁ_iv h_iv + ṁ_ev h_ev − ṁ_bb h + ṁ_f e_f − Q̇_w − p dV/dt
//! e_f     = η_c LHV + c_f (T_f − T_REF) + e_mol(η_c)
//! ```
//!
//! Valve flows are positive into the cylinder and carry the properties of their
//! upstream side; the burned fuel enters at the Wiebe rate with the energy of the
//! mean-value cylinder's (E3), so both levels share one energy reference.

use std::f64::consts::PI;

use esim_flow::Orifice;
use esim_plant::{CombustionEfficiency, FuelData, GasPoint, Geometry};
use esim_thermo::T_REF_K;
use libm::{pow, sqrt};

use crate::combustion::{HeatRelease, Wiebe, try_ignition_delay_deg};
use crate::error::CycleError;
use crate::gas::GasModel;
use crate::heat::Woschni;
use crate::kinematics::SliderCrank;
use crate::valve::{Valve, ValveSpec, wrap_cycle};

/// State entries per cylinder.
pub const NS: usize = 16;

/// Indices into a cylinder's state block.
pub mod ix {
    /// Mass (kg).
    pub const M: usize = 0;
    /// Burned-gas mass (kg).
    pub const MB: usize = 1;
    /// Internal energy (J).
    pub const U: usize = 2;
    /// Integrated intake-valve mass into the cylinder (kg).
    pub const M_IV: usize = 3;
    /// Integrated intake-valve burned mass (kg).
    pub const MB_IV: usize = 4;
    /// Integrated intake-valve enthalpy (J).
    pub const H_IV: usize = 5;
    /// Integrated exhaust-valve mass into the cylinder (kg; negative when it leaves).
    pub const M_EV: usize = 6;
    /// Integrated exhaust-valve burned mass (kg).
    pub const MB_EV: usize = 7;
    /// Integrated exhaust-valve enthalpy (J).
    pub const H_EV: usize = 8;
    /// Integrated blow-by mass out of the cylinder (kg).
    pub const M_BB: usize = 9;
    /// Integrated blow-by burned mass (kg).
    pub const MB_BB: usize = 10;
    /// Integrated blow-by enthalpy (J).
    pub const H_BB: usize = 11;
    /// Integrated wall heat out of the gas (J).
    pub const Q_W: usize = 12;
    /// Integrated piston work `∫ p dV` (J).
    pub const W_P: usize = 13;
    /// Integrated burned fuel mass (kg).
    pub const M_F: usize = 14;
    /// Integrated fuel energy into the gas (J).
    pub const E_F: usize = 15;
}

/// How the combustion source enters the charge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Fuel burns at the Wiebe rate: mass, burned mass and energy enter, (E3).
    Fuel,
    /// Heat only, no mass: the latched quantity is a heat (J), for the analytic cases.
    Heat,
}

/// How the start of combustion follows the start of injection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ignition {
    /// Hardenberg–Hase delay at the compressed state from intake valve closing.
    HardenbergHase,
    /// A fixed delay (deg), for the analytic cases.
    Fixed(f64),
}

/// Double Wiebe parameters (C6, C7) and the fitted diffusion duration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReleaseSpec {
    /// Premixed fraction `β`.
    pub beta: f64,
    /// Premixed shape factor `m_p`.
    pub m_premixed: f64,
    /// Premixed duration (deg).
    pub dur_premixed_deg: f64,
    /// Mixing-controlled shape factor `m_d`.
    pub m_diffusion: f64,
    /// Mixing-controlled duration polynomial `d0 + d1 n̂ + d2 n̂²` (deg), `n̂ = n/1000 rpm`.
    pub dur_diffusion_deg: [f64; 3],
    /// Optional `[min_rpm, max_rpm]` clamp applied to speed before evaluating
    /// `dur_diffusion_deg`, so speed-fitted polynomials hold flat at cranking, idle, and
    /// overspeed instead of reversing slope outside the calibrated speed band.
    pub dur_rpm_bounds: Option<[f64; 2]>,
}

impl ReleaseSpec {
    /// The heat release at engine speed `n_rpm`.
    #[must_use]
    pub fn at(&self, n_rpm: f64) -> HeatRelease {
        let n_eval = match self.dur_rpm_bounds {
            Some([lo, hi]) if lo.is_finite() && hi.is_finite() && lo <= hi => n_rpm.clamp(lo, hi),
            _ => n_rpm,
        };
        let n = n_eval / 1000.0;
        let d = self.dur_diffusion_deg;
        HeatRelease {
            beta: self.beta,
            premixed: Wiebe {
                m: self.m_premixed,
                dur_rad: self.dur_premixed_deg.to_radians(),
            },
            diffusion: Wiebe {
                m: self.m_diffusion,
                dur_rad: (d[0] + d[1] * n + d[2] * n * n).max(1.0).to_radians(),
            },
        }
    }
}

/// The parameters of a cylinder bank at the crank-angle level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BankParams {
    /// Geometry shared with the mean-value bank.
    pub geometry: Geometry,
    /// Liquid fuel shared with the mean-value bank.
    pub fuel: FuelData,
    /// Combustion efficiency against trapped λ, shared with the mean-value bank.
    pub comb: CombustionEfficiency,
    /// Gas property model.
    pub gas: GasModel,
    /// Intake valve.
    pub intake: ValveSpec,
    /// Exhaust valve.
    pub exhaust: ValveSpec,
    /// Valve flows on; off for the closed-cylinder verification cases.
    pub valves: bool,
    /// Wall heat transfer.
    pub woschni: Woschni,
    /// Factor on head and piston-crown area over flat discs (C5).
    pub crown_factor: f64,
    /// Heat release.
    pub release: ReleaseSpec,
    /// Start of injection (deg after firing top dead centre), (C8).
    pub soi_deg: f64,
    /// Fuel cetane number, (C9).
    pub cetane: f64,
    /// Ignition-delay model.
    pub ignition: Ignition,
    /// Polytropic exponent of the compression to top dead centre in the ignition-delay
    /// correlation (K11, shared with the mean-value peak pressure).
    pub n_c: f64,
    /// Combustion source.
    pub source: Source,
}

/// Inputs held over a tick: the manifold states at the valves, the crankcase, walls and
/// fuel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Env {
    /// Intake manifold state at the intake valves.
    pub im: GasPoint,
    /// Exhaust manifold state at the exhaust valves.
    pub em: GasPoint,
    /// Crankcase gas (fresh air at the crankcase pressure).
    pub cc: GasPoint,
    /// Wall temperature (K): the metal node (K14).
    pub t_wall_k: f64,
    /// Fuel temperature (K).
    pub t_fuel_k: f64,
    /// Start-of-injection timing shift relative to [`BankParams::soi_deg`] (crank degrees,
    /// positive = retarded).
    pub dtheta_soi_deg: f64,
    /// Combustion degradation added to `a_c` (dimensionless).
    pub a_c_wear: f64,
}

/// Per-cylinder faults, written between ticks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderFaults {
    /// Injector flow factor on the delivered fuel (1 sound; 0 is a misfire).
    pub fuel_factor: f64,
    /// Effective leak area from the cylinder to the crankcase (m^2; 0 sound).
    pub leak_area_m2: f64,
}

impl Default for CylinderFaults {
    fn default() -> Self {
        Self {
            fuel_factor: 1.0,
            leak_area_m2: 0.0,
        }
    }
}

/// Quantities latched at intake valve closing for the coming combustion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Latch {
    /// Combustion quantity: fuel (kg) or heat (J) for [`Source::Heat`].
    pub q: f64,
    /// Mass entering the gas per unit of `q`.
    pub mass_per_q: f64,
    /// Burned mass created per unit of `q`, `1 + afr_s η_c`.
    pub burned_per_q: f64,
    /// Energy entering the gas per unit of `q` (J), `e_f`.
    pub energy_per_q: f64,
    /// Combustion efficiency.
    pub eta_c: f64,
    /// Trapped λ.
    pub lambda: f64,
    /// Start of combustion (rad, local cycle angle in [0, 4π)).
    pub soc_rad: f64,
    /// Burn window `[soc, soc + window)` (rad): to the next intake valve closing.
    pub window_rad: f64,
    /// Heat release of this cycle.
    pub release: HeatRelease,
    /// Woschni reference pressure (Pa).
    pub p_ref_pa: f64,
    /// Woschni reference volume (m^3).
    pub v_ref_m3: f64,
    /// `V_s T_r / (p_r V_r)` (K/Pa).
    pub ref_k_per_pa: f64,
    /// Trapped mass (kg).
    pub m_trapped_kg: f64,
    /// Temperature at intake valve closing (K).
    pub t_ivc_k: f64,
    /// Ignition delay (deg).
    pub ignition_delay_deg: f64,
}

/// Point quantities of one right-hand-side evaluation of one cylinder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylPoint {
    /// Pressure (Pa).
    pub p_pa: f64,
    /// Temperature (K).
    pub t_k: f64,
    /// `ds/dθ` (m/rad).
    pub ds_m: f64,
    /// `d²s/dθ²` (m/rad^2).
    pub d2s_m: f64,
}

/// A cylinder bank: the parameters and the constants derived from them.
#[derive(Clone, Copy, Debug)]
pub struct Bank {
    p: BankParams,
    kin: SliderCrank,
    iv: Valve,
    ev: Valve,
    psi: Orifice,
    r_a: f64,
    r_p: f64,
    afr: f64,
    inv_bore_02: f64,
}

impl Bank {
    /// The bank of `p`.
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidParameter`] for invalid geometry, valves or combustion
    /// parameters.
    pub fn new(p: BankParams) -> Result<Self, CycleError> {
        let kin = SliderCrank::new(&p.geometry)?;
        let iv = Valve::new(&p.intake)?;
        let ev = Valve::new(&p.exhaust)?;
        for (name, v) in [
            ("beta", p.release.beta),
            ("crown_factor", p.crown_factor),
            ("n_c", p.n_c),
            ("cetane", p.cetane),
            ("woschni.scale", p.woschni.scale),
        ] {
            if !v.is_finite() || v < 0.0 {
                return Err(CycleError::InvalidParameter { name, value: v });
            }
        }
        if !(p.release.dur_premixed_deg.is_finite() && p.release.dur_premixed_deg > 0.0) {
            return Err(CycleError::InvalidParameter {
                name: "dur_premixed_deg",
                value: p.release.dur_premixed_deg,
            });
        }
        if !(p.release.m_premixed.is_finite() && p.release.m_premixed > -1.0) {
            return Err(CycleError::InvalidParameter {
                name: "m_premixed",
                value: p.release.m_premixed,
            });
        }
        if !(p.release.m_diffusion.is_finite() && p.release.m_diffusion > -1.0) {
            return Err(CycleError::InvalidParameter {
                name: "m_diffusion",
                value: p.release.m_diffusion,
            });
        }
        if !p.release.dur_diffusion_deg.iter().all(|v| v.is_finite()) {
            return Err(CycleError::InvalidParameter {
                name: "dur_diffusion_deg",
                value: p.release.dur_diffusion_deg[0],
            });
        }
        if let Some([lo, hi]) = p.release.dur_rpm_bounds
            && !(lo.is_finite() && hi.is_finite() && lo <= hi)
        {
            return Err(CycleError::InvalidParameter {
                name: "dur_rpm_bounds",
                value: lo,
            });
        }
        if !p.soi_deg.is_finite() {
            return Err(CycleError::InvalidParameter {
                name: "soi_deg",
                value: p.soi_deg,
            });
        }
        if !(p.woschni.lift_blend_m.is_finite() && p.woschni.lift_blend_m > 0.0) {
            return Err(CycleError::InvalidParameter {
                name: "woschni.lift_blend_m",
                value: p.woschni.lift_blend_m,
            });
        }
        if p.release.beta > 1.0 {
            return Err(CycleError::InvalidParameter {
                name: "beta",
                value: p.release.beta,
            });
        }
        let psi = Orifice::new(1.0, 1.0).map_err(|_| CycleError::InvalidParameter {
            name: "orifice",
            value: 1.0,
        })?;
        let inv_bore_02 = pow(kin.bore_m, -0.2);
        Ok(Self {
            p,
            kin,
            iv,
            ev,
            psi,
            r_a: p.gas.r(0.0),
            r_p: p.gas.r(1.0),
            afr: p.gas.afr_stoich(),
            inv_bore_02,
        })
    }

    /// The parameters.
    #[must_use]
    pub fn params(&self) -> &BankParams {
        &self.p
    }

    /// The slider-crank.
    #[must_use]
    pub fn kinematics(&self) -> &SliderCrank {
        &self.kin
    }

    /// Intake valve.
    #[must_use]
    pub fn intake_valve(&self) -> &Valve {
        &self.iv
    }

    /// Exhaust valve.
    #[must_use]
    pub fn exhaust_valve(&self) -> &Valve {
        &self.ev
    }

    /// Mole-change term `e_mol(η_c)` (J per kg fuel) of the mean-value cylinder's (E2).
    #[must_use]
    pub fn e_mol_j_per_kg(&self, eta_c: f64) -> f64 {
        T_REF_K * ((1.0 + self.afr * eta_c) * self.r_p - self.afr * eta_c * self.r_a)
    }

    /// Charge state from a cylinder state block: `(p, T, V, f)` at local angle `theta`
    /// with temperature guess `t_guess_k`.
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidState`] for a non-positive mass; [`CycleError::Thermo`].
    pub fn charge(
        &self,
        idx: usize,
        y: &[f64],
        theta: f64,
        t_guess_k: f64,
    ) -> Result<(f64, f64, f64, f64), CycleError> {
        let m = y[ix::M];
        if !(m.is_finite() && m > 0.0) {
            return Err(CycleError::InvalidState {
                cylinder: idx,
                quantity: "mass",
                value: m,
            });
        }
        let f = (y[ix::MB] / m).clamp(0.0, 1.0);
        let t = self.p.gas.t_from_u(y[ix::U] / m, f, t_guess_k)?;
        let v = self.kin.volume_m3(self.kin.travel(theta).s_m);
        Ok((m * self.p.gas.r(f) * t / v, t, v, f))
    }

    /// Fills a cylinder state block with gas of `pt` at the volume of local angle
    /// `theta`, integrals zero.
    pub fn fill(&self, y: &mut [f64], pt: &GasPoint, theta: f64) {
        let v = self.kin.volume_m3(self.kin.travel(theta).s_m);
        let m = pt.p_pa * v / (self.p.gas.r(pt.f) * pt.t_k);
        y[..NS].fill(0.0);
        y[ix::M] = m;
        y[ix::MB] = m * pt.f;
        y[ix::U] = m * self.p.gas.u(pt.t_k, pt.f);
    }

    /// The latch at intake valve closing from the cylinder state `y` (at local angle
    /// `theta`, engine speed `omega`): combustion quantity `q` (fuel kg, or heat J), its
    /// efficiency and energy, the start of combustion from the Hardenberg–Hase delay and
    /// the Woschni reference state.
    ///
    /// # Errors
    ///
    /// As [`Bank::charge`].
    #[allow(clippy::too_many_arguments)]
    pub fn latch(
        &self,
        idx: usize,
        y: &[f64],
        theta: f64,
        omega: f64,
        q: f64,
        env: &Env,
        t_guess_k: f64,
    ) -> Result<Latch, CycleError> {
        let (p, t, v, f) = self.charge(idx, y, theta, t_guess_k)?;
        let m = y[ix::M];
        let n_rpm = omega * 30.0 / PI;
        let sp = self.p.geometry.stroke_m * omega / PI;
        let cr = v / self.kin.v_c_m3;
        let t_tdc = t * pow(cr, self.p.n_c - 1.0);
        let p_tdc = p * pow(cr, self.p.n_c);
        let soi_rad = wrap_cycle((self.p.soi_deg + env.dtheta_soi_deg).to_radians());
        // Maximum physical ignition delay before exhaust valve opening; a longer delay
        // (e.g., cold cranking near Hardenberg-Hase's lower threshold) misfires instead of
        // wrapping modulo 720 degrees into another stroke.
        let max_id_deg = wrap_cycle(self.ev.open_rad() - soi_rad).to_degrees();
        let (ignited, id_deg) = match self.p.ignition {
            Ignition::HardenbergHase => {
                match try_ignition_delay_deg(sp.max(0.0), t_tdc, p_tdc, self.p.cetane) {
                    Some(d) if d.is_finite() && d <= max_id_deg => (true, d),
                    _ => (false, 0.0),
                }
            }
            Ignition::Fixed(d) => (true, d),
        };
        let soc = wrap_cycle((self.p.soi_deg + env.dtheta_soi_deg + id_deg).to_radians());
        let ivc = self.iv.close_rad();
        let (mass_per_q, burned_per_q, energy_per_q, eta_c, lambda) = match self.p.source {
            Source::Fuel => {
                let lambda = if q > 0.0 {
                    m * (1.0 - f) / (self.afr * q)
                } else {
                    f64::INFINITY
                };
                let eta_c = if !ignited {
                    0.0
                } else if q > 0.0 {
                    self.p.comb.eta_c(lambda, env.a_c_wear)
                } else {
                    1.0
                };
                let e = eta_c * self.p.fuel.lhv_j_per_kg
                    + self.p.fuel.cp_liquid_j_per_kg_k * (env.t_fuel_k - T_REF_K)
                    + self.e_mol_j_per_kg(eta_c);
                (1.0, 1.0 + self.afr * eta_c, e, eta_c, lambda)
            }
            Source::Heat => (0.0, 0.0, 1.0, 1.0, f64::INFINITY),
        };
        Ok(Latch {
            q,
            mass_per_q,
            burned_per_q,
            energy_per_q,
            eta_c,
            lambda,
            soc_rad: soc,
            window_rad: wrap_cycle(ivc - soc),
            release: self.p.release.at(n_rpm),
            p_ref_pa: p,
            v_ref_m3: v,
            ref_k_per_pa: self.kin.v_s_m3 * t / (p * v),
            m_trapped_kg: m,
            t_ivc_k: t,
            ignition_delay_deg: id_deg,
        })
    }

    /// Mass flow (kg/s) through effective area `a` between the cylinder and a port,
    /// positive into the cylinder, with the upstream enthalpy and burned fraction.
    /// Cylinder `gamma` and `h` are computed lazily on outflow only.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn port_flow(
        &self,
        a: f64,
        p: f64,
        t: f64,
        r: f64,
        f: f64,
        port: &GasPoint,
        outflow_props: &mut Option<(f64, f64)>,
    ) -> (f64, f64, f64) {
        if a <= 0.0 || p == port.p_pa {
            return (0.0, 0.0, 0.0);
        }
        if port.p_pa > p {
            let mdot = a * port.p_pa / sqrt(port.r_j_per_kg_k * port.t_k)
                * self
                    .psi
                    .regularized_flow_function(p / port.p_pa, port.gamma);
            (mdot, port.h_j_per_kg, port.f)
        } else {
            let (gamma, h) =
                *outflow_props.get_or_insert_with(|| (self.p.gas.gamma(t, f), self.p.gas.h(t, f)));
            let mdot =
                a * p / sqrt(r * t) * self.psi.regularized_flow_function(port.p_pa / p, gamma);
            (-mdot, h, f)
        }
    }

    /// The rates of one cylinder: `d` receives `dy/dt` of the state block `y` at local
    /// angle `theta` and speed `omega` (rad/s).
    ///
    /// # Errors
    ///
    /// As [`Bank::charge`].
    #[allow(clippy::too_many_arguments)]
    pub fn rates(
        &self,
        idx: usize,
        y: &[f64],
        theta: f64,
        omega: f64,
        latch: &Latch,
        faults: &CylinderFaults,
        env: &Env,
        t_guess_k: f64,
        d: &mut [f64],
    ) -> Result<CylPoint, CycleError> {
        let m = y[ix::M];
        if !(m.is_finite() && m > 0.0) {
            return Err(CycleError::InvalidState {
                cylinder: idx,
                quantity: "mass",
                value: m,
            });
        }
        let f = (y[ix::MB] / m).clamp(0.0, 1.0);
        let gas = &self.p.gas;
        let t = gas.t_from_u(y[ix::U] / m, f, t_guess_k)?;
        let tr = self.kin.travel(theta);
        let v = self.kin.volume_m3(tr.s_m);
        let r = gas.r(f);
        let p = m * r * t / v;
        let dv_dt = self.kin.a_p_m2 * tr.ds_m * omega;

        // Valve and leak flows, positive into the cylinder.
        let (mut l_iv, mut l_ev) = (0.0, 0.0);
        let (mut w_iv, mut h_iv, mut f_iv) = (0.0, 0.0, 0.0);
        let (mut w_ev, mut h_ev, mut f_ev) = (0.0, 0.0, 0.0);
        let mut outflow_props = None;
        if self.p.valves {
            l_iv = self.iv.lift_m(theta);
            if l_iv > 0.0 {
                (w_iv, h_iv, f_iv) = self.port_flow(
                    self.iv.area_at_lift_m2(l_iv),
                    p,
                    t,
                    r,
                    f,
                    &env.im,
                    &mut outflow_props,
                );
            }
            l_ev = self.ev.lift_m(theta);
            if l_ev > 0.0 {
                (w_ev, h_ev, f_ev) = self.port_flow(
                    self.ev.area_at_lift_m2(l_ev),
                    p,
                    t,
                    r,
                    f,
                    &env.em,
                    &mut outflow_props,
                );
            }
        }
        let (w_lk, h_lk, f_lk) = if faults.leak_area_m2 > 0.0 {
            self.port_flow(faults.leak_area_m2, p, t, r, f, &env.cc, &mut outflow_props)
        } else {
            (0.0, 0.0, 0.0)
        };
        // Blow-by is positive out of the cylinder.
        let (w_bb, h_bb, f_bb) = (-w_lk, h_lk, f_lk);

        // Combustion source at the Wiebe rate inside the burn window (forward rotation only:
        // reverse crank rock-back cannot un-burn fuel).
        let phi = wrap_cycle(theta - latch.soc_rad);
        let w_q = if omega > 0.0 && latch.q > 0.0 && phi < latch.window_rad {
            latch.q * latch.release.rate(phi) * omega
        } else {
            0.0
        };

        // Woschni wall heat.
        let wos = &self.p.woschni;
        let q_w = if wos.scale > 0.0 {
            let sp = self.p.geometry.stroke_m * omega.abs() / PI;
            let g = wos.gas_exchange_weight(l_iv.max(l_ev));
            let p_mot = latch.p_ref_pa * pow(latch.v_ref_m3 / v, wos.n_motored);
            let w = wos.velocity_m_per_s(sp, g, p, p_mot, latch.ref_k_per_pa);
            let h = wos.h_with_bore_factor(p, t, self.inv_bore_02, w);
            h * self.kin.wall_area_m2(tr.s_m, self.p.crown_factor) * (t - env.t_wall_k)
        } else {
            0.0
        };

        d[ix::M] = w_iv + w_ev - w_bb + w_q * latch.mass_per_q;
        d[ix::MB] = w_iv * f_iv + w_ev * f_ev - w_bb * f_bb + w_q * latch.burned_per_q;
        d[ix::U] =
            w_iv * h_iv + w_ev * h_ev - w_bb * h_bb + w_q * latch.energy_per_q - q_w - p * dv_dt;
        d[ix::M_IV] = w_iv;
        d[ix::MB_IV] = w_iv * f_iv;
        d[ix::H_IV] = w_iv * h_iv;
        d[ix::M_EV] = w_ev;
        d[ix::MB_EV] = w_ev * f_ev;
        d[ix::H_EV] = w_ev * h_ev;
        d[ix::M_BB] = w_bb;
        d[ix::MB_BB] = w_bb * f_bb;
        d[ix::H_BB] = w_bb * h_bb;
        d[ix::Q_W] = q_w;
        d[ix::W_P] = p * dv_dt;
        d[ix::M_F] = w_q * latch.mass_per_q;
        d[ix::E_F] = w_q * latch.energy_per_q;
        Ok(CylPoint {
            p_pa: p,
            t_k: t,
            ds_m: tr.ds_m,
            d2s_m: tr.d2s_m,
        })
    }

    /// Whether local angle `theta0` advanced by `delta` (rad, ≥ 0) passes `event`: the
    /// event lies in `(theta0 + ε, theta0 + delta + ε]` with `ε` = 1e-9 rad, so an event
    /// that falls on a step boundary up to rounding counts once, in the step that ends
    /// there.
    #[must_use]
    pub fn passes(theta0: f64, delta: f64, event: f64) -> bool {
        const EPS: f64 = 1.0e-9;
        let d = wrap_cycle(event - theta0);
        d > EPS && d <= delta + EPS
    }

    /// Whether local angle `theta` lies in the compression or expansion stroke (from
    /// bottom dead centre before firing top dead centre to the one after).
    #[must_use]
    pub fn in_gross_strokes(theta: f64) -> bool {
        wrap_cycle(theta + PI) < 2.0 * PI
    }
}
