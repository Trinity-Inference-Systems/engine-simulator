//! The degradation states, their rates from operating stress (design: Mechanisms), the
//! plant hooks they drive (design: Coupling) and their observable signatures.
//!
//! Everything here is plain arithmetic on fixed-size values: the brute-force coupling
//! calls [`rates`] and [`hooks`] once per tick without allocating.

use crate::params::{Factor, N_FACTORS, WearParams};

/// Number of degradation states.
pub const N_STATES: usize = 18;

/// The degradation states of one engine (SI). Time is operating time unless stated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WearState {
    /// Soot in oil (mass fraction).
    pub soot: f64,
    /// Fuel in oil (mass fraction).
    pub fuel: f64,
    /// Oil TBN (kg KOH per kg oil).
    pub tbn: f64,
    /// Permanent shear loss of oil viscosity (fraction of new).
    pub shear: f64,
    /// Oil age since the last change (s).
    pub oil_age_s: f64,
    /// Dust captured by the air cleaner element (kg).
    pub dust_kg: f64,
    /// Charge air cooler fouling (fraction of its asymptote).
    pub cac: f64,
    /// Compressor fouling (fraction of its asymptote).
    pub comp: f64,
    /// Turbine fouling (fraction of its asymptote).
    pub turb: f64,
    /// Injector deposits (fraction of their asymptote).
    pub inj: f64,
    /// Liner wear at the top-ring reversal (m).
    pub liner_m: f64,
    /// Operating time since overhaul (s), for the run-in.
    pub engine_s: f64,
    /// Rod bearing clearance growth (m).
    pub bearing_m: f64,
    /// Intake valve seat recession since overhaul (m).
    pub rec_in_m: f64,
    /// Exhaust valve seat recession since overhaul (m).
    pub rec_ex_m: f64,
    /// Intake valve lash (m).
    pub lash_in_m: f64,
    /// Exhaust valve lash (m).
    pub lash_ex_m: f64,
    /// Coolant inhibitor (fraction of new).
    pub inhibitor: f64,
}

impl WearState {
    /// Every state zero: the neutral element of rate sums.
    pub const ZERO: Self = Self {
        soot: 0.0,
        fuel: 0.0,
        tbn: 0.0,
        shear: 0.0,
        oil_age_s: 0.0,
        dust_kg: 0.0,
        cac: 0.0,
        comp: 0.0,
        turb: 0.0,
        inj: 0.0,
        liner_m: 0.0,
        engine_s: 0.0,
        bearing_m: 0.0,
        rec_in_m: 0.0,
        rec_ex_m: 0.0,
        lash_in_m: 0.0,
        lash_ex_m: 0.0,
        inhibitor: 0.0,
    };

    /// A new engine with fresh fluids and new elements.
    #[must_use]
    pub fn new(p: &WearParams) -> Self {
        Self {
            soot: 0.0,
            fuel: 0.0,
            tbn: p.oil.tbn_new,
            shear: 0.0,
            oil_age_s: 0.0,
            dust_kg: 0.0,
            cac: 0.0,
            comp: 0.0,
            turb: 0.0,
            inj: 0.0,
            liner_m: 0.0,
            engine_s: 0.0,
            bearing_m: 0.0,
            rec_in_m: 0.0,
            rec_ex_m: 0.0,
            lash_in_m: p.valve.lash_intake_m,
            lash_ex_m: p.valve.lash_exhaust_m,
            inhibitor: 1.0,
        }
    }

    /// The states as an array, in declaration order.
    #[must_use]
    pub fn to_array(&self) -> [f64; N_STATES] {
        [
            self.soot,
            self.fuel,
            self.tbn,
            self.shear,
            self.oil_age_s,
            self.dust_kg,
            self.cac,
            self.comp,
            self.turb,
            self.inj,
            self.liner_m,
            self.engine_s,
            self.bearing_m,
            self.rec_in_m,
            self.rec_ex_m,
            self.lash_in_m,
            self.lash_ex_m,
            self.inhibitor,
        ]
    }

    /// The states from an array in declaration order.
    #[must_use]
    pub fn from_array(a: &[f64; N_STATES]) -> Self {
        Self {
            soot: a[0],
            fuel: a[1],
            tbn: a[2],
            shear: a[3],
            oil_age_s: a[4],
            dust_kg: a[5],
            cac: a[6],
            comp: a[7],
            turb: a[8],
            inj: a[9],
            liner_m: a[10],
            engine_s: a[11],
            bearing_m: a[12],
            rec_in_m: a[13],
            rec_ex_m: a[14],
            lash_in_m: a[15],
            lash_ex_m: a[16],
            inhibitor: a[17],
        }
    }

    /// `self + h * d`, state by state.
    #[must_use]
    pub fn add_scaled(&self, d: &Self, h: f64) -> Self {
        let a = self.to_array();
        let b = d.to_array();
        let mut out = [0.0; N_STATES];
        for i in 0..N_STATES {
            out[i] = a[i] + h * b[i];
        }
        Self::from_array(&out).clamped()
    }

    /// The state with every quantity inside its physical range (fractions and wear never
    /// negative, inhibitor and fouling fractions at most 1).
    #[must_use]
    pub fn clamped(mut self) -> Self {
        self.soot = self.soot.max(0.0);
        self.fuel = self.fuel.max(0.0);
        self.tbn = self.tbn.max(0.0);
        self.shear = self.shear.clamp(0.0, 1.0);
        self.dust_kg = self.dust_kg.max(0.0);
        self.cac = self.cac.clamp(0.0, 1.0);
        self.comp = self.comp.clamp(0.0, 1.0);
        self.turb = self.turb.clamp(0.0, 1.0);
        self.inj = self.inj.clamp(0.0, 1.0);
        self.liner_m = self.liner_m.max(0.0);
        self.bearing_m = self.bearing_m.max(0.0);
        self.rec_in_m = self.rec_in_m.max(0.0);
        self.rec_ex_m = self.rec_ex_m.max(0.0);
        self.inhibitor = self.inhibitor.clamp(0.0, 1.0);
        self
    }
}

/// The operating stress of one mode or one tick: what the plant gives the degradation
/// layer (design: Stress statistics).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stress {
    /// Crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Fuel mass flow (kg/s).
    pub mdot_fuel_kg_per_s: f64,
    /// Air mass flow through the air cleaner (kg/s).
    pub mdot_air_kg_per_s: f64,
    /// Fuel-air equivalence ratio.
    pub phi: f64,
    /// Peak cylinder pressure (Pa).
    pub p_max_pa: f64,
    /// Oil temperature (K).
    pub t_oil_k: f64,
    /// Coolant temperature (K).
    pub t_coolant_k: f64,
    /// Brake power (W).
    pub power_w: f64,
    /// Intake manifold pressure (Pa), an observable.
    pub p_im_pa: f64,
    /// Intake manifold temperature after the cooler (K), an observable.
    pub t_im_k: f64,
    /// Power short of the mode's demand (W): positive where a degraded engine cannot
    /// deliver a full-load mode's new-engine power.
    pub lost_power_w: f64,
}

/// Number of stress quantities.
pub const N_STRESS: usize = 11;

impl Stress {
    /// The quantities as an array, in declaration order.
    #[must_use]
    pub fn to_array(&self) -> [f64; N_STRESS] {
        [
            self.omega_rad_per_s,
            self.mdot_fuel_kg_per_s,
            self.mdot_air_kg_per_s,
            self.phi,
            self.p_max_pa,
            self.t_oil_k,
            self.t_coolant_k,
            self.power_w,
            self.p_im_pa,
            self.t_im_k,
            self.lost_power_w,
        ]
    }

    /// The quantities from an array in declaration order.
    #[must_use]
    pub fn from_array(a: &[f64; N_STRESS]) -> Self {
        Self {
            omega_rad_per_s: a[0],
            mdot_fuel_kg_per_s: a[1],
            mdot_air_kg_per_s: a[2],
            phi: a[3],
            p_max_pa: a[4],
            t_oil_k: a[5],
            t_coolant_k: a[6],
            power_w: a[7],
            p_im_pa: a[8],
            t_im_k: a[9],
            lost_power_w: a[10],
        }
    }
}

/// The environment of a duty: constant over a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Environment {
    /// Ambient air density (kg/m^3).
    pub rho_amb_kg_per_m3: f64,
    /// Dust at the air cleaner inlet (kg/m^3).
    pub dust_kg_per_m3: f64,
    /// Fuel sulfur mass fraction.
    pub fuel_sulfur: f64,
    /// Cold starts per operating second.
    pub cold_starts_per_s: f64,
    /// Operating seconds per calendar second.
    pub utilisation: f64,
}

/// One engine's unit-to-unit rate multipliers (1 for the nominal engine).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitFactors(pub [f64; N_FACTORS]);

impl UnitFactors {
    /// The nominal engine.
    pub const NOMINAL: Self = Self([1.0; N_FACTORS]);

    fn get(&self, f: Factor) -> f64 {
        self.0[f as usize]
    }
}

/// The plant hooks a degradation state drives (design: Coupling).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hooks {
    /// Air cleaner restriction at the reference flow over that of a clean element.
    pub filter_dp_ratio: f64,
    /// Charge air cooler fouling resistance (K/W).
    pub cac_r_k_per_w: f64,
    /// Compressor efficiency factor.
    pub comp_eta: f64,
    /// Turbine efficiency factor.
    pub turb_eta: f64,
    /// Injector flow factor `k_inj`.
    pub k_inj: f64,
    /// Spray-quality factor `k_eta_inj`.
    pub k_eta_inj: f64,
    /// Oil viscosity factor `k_visc`.
    pub k_visc: f64,
    /// Blow-by fraction of the trapped charge added to the new engine's.
    pub x_blowby: f64,
}

/// Number of hooks.
pub const N_HOOKS: usize = 8;

impl Hooks {
    /// The hooks of a new engine.
    pub const NEW: Self = Self {
        filter_dp_ratio: 1.0,
        cac_r_k_per_w: 0.0,
        comp_eta: 1.0,
        turb_eta: 1.0,
        k_inj: 1.0,
        k_eta_inj: 1.0,
        k_visc: 1.0,
        x_blowby: 0.0,
    };

    /// The hooks as an array, in declaration order.
    #[must_use]
    pub fn to_array(&self) -> [f64; N_HOOKS] {
        [
            self.filter_dp_ratio,
            self.cac_r_k_per_w,
            self.comp_eta,
            self.turb_eta,
            self.k_inj,
            self.k_eta_inj,
            self.k_visc,
            self.x_blowby,
        ]
    }

    /// The hooks from an array in declaration order.
    #[must_use]
    pub fn from_array(a: &[f64; N_HOOKS]) -> Self {
        Self {
            filter_dp_ratio: a[0],
            cac_r_k_per_w: a[1],
            comp_eta: a[2],
            turb_eta: a[3],
            k_inj: a[4],
            k_eta_inj: a[5],
            k_visc: a[6],
            x_blowby: a[7],
        }
    }

    /// The air cleaner's orifice area factor: restriction scales with `1 / area^2` at a
    /// given flow, so `area_factor = 1 / sqrt(ratio)`.
    #[must_use]
    pub fn filter_area_factor(&self) -> f64 {
        1.0 / self.filter_dp_ratio.max(1e-12).sqrt()
    }
}

/// Oil viscosity at 100 degC (m^2/s), (G9): logarithmic mixing of the sheared oil with the
/// diluting fuel, times the soot thickening.
#[must_use]
pub fn nu100_m2_per_s(x: &WearState, p: &WearParams) -> f64 {
    let o = &p.oil;
    let shear = x.shear.clamp(0.0, 1.0 - 1.0e-12);
    let base = o.nu100_new_m2_per_s * (1.0 - shear);
    let xf = x.fuel.clamp(0.0, 1.0);
    let mixed = libm::exp((1.0 - xf) * libm::log(base) + xf * libm::log(o.fuel_nu100_m2_per_s));
    mixed * (1.0 + o.soot_thickening * x.soot)
}

/// Oil condition index (G10): the largest of the four condition terms, each 1 at its
/// condemning limit.
#[must_use]
pub fn oil_index(x: &WearState, p: &WearParams) -> f64 {
    oil_index_at(x, p, nu100_m2_per_s(x, p))
}

/// [`oil_index`] given `nu100`, the state's [`nu100_m2_per_s`], for a caller that
/// already holds it.
fn oil_index_at(x: &WearState, p: &WearParams, nu100: f64) -> f64 {
    let o = &p.oil;
    let tbn = (o.tbn_new - x.tbn) / (o.tbn_new - o.limit_tbn);
    let soot = x.soot / o.limit_soot;
    let fuel = x.fuel / o.limit_fuel;
    let visc = (o.nu100_new_m2_per_s - nu100) / (o.nu100_new_m2_per_s - o.limit_nu100_m2_per_s);
    tbn.max(soot).max(fuel).max(visc)
}

/// Blow-by over that of a run-in engine (G13): 1 up to the run-in wear, then linear in
/// the wear beyond it, `blowby_limit_ratio` at the wear limit.
#[must_use]
pub fn blowby_ratio(x: &WearState, p: &WearParams) -> f64 {
    let l = &p.liner;
    1.0 + (l.blowby_limit_ratio - 1.0) * (x.liner_m - l.runin_wear_m).max(0.0)
        / (l.limit_m - l.runin_wear_m)
}

/// Air cleaner restriction at the reference flow (Pa), (G11).
#[must_use]
pub fn filter_dp_ref_pa(x: &WearState, p: &WearParams) -> f64 {
    let f = &p.filter;
    f.dp_new_pa + (f.dp_limit_pa - f.dp_new_pa) * x.dust_kg / f.dust_capacity_kg
}

/// The plant hooks of state `x` (design: Coupling).
#[must_use]
pub fn hooks(x: &WearState, p: &WearParams) -> Hooks {
    let loss = (p.cac.loss_inf * x.cac).clamp(0.0, 1.0 - 1.0e-9);
    Hooks {
        filter_dp_ratio: filter_dp_ref_pa(x, p) / p.filter.dp_new_pa,
        cac_r_k_per_w: loss / (1.0 - loss) / p.reference.cac_ua_w_per_k,
        comp_eta: 1.0 - p.turbo.comp_loss_inf * x.comp,
        turb_eta: 1.0 - p.turbo.turb_loss_inf * x.turb,
        k_inj: 1.0 - p.injector.flow_loss_inf * x.inj,
        k_eta_inj: 1.0 - p.injector.spray_loss_inf * x.inj,
        k_visc: nu100_m2_per_s(x, p) / p.oil.nu100_new_m2_per_s,
        x_blowby: (blowby_ratio(x, p) - 1.0) * p.reference.blowby_fraction,
    }
}

/// Valve recession driver at stress `s` relative to the reference (G15): impact energy
/// per closure grows with speed squared (`n` its exponent), closures with speed; sliding
/// with combustion pressure and speed.
#[must_use]
pub fn valve_drive(s: &Stress, p: &WearParams) -> f64 {
    let v = &p.valve;
    let r = &p.reference;
    let w = s.omega_rad_per_s / r.omega_rad_per_s;
    v.impact_share * libm::pow(w, 2.0 * v.impact_exponent + 1.0)
        + (1.0 - v.impact_share) * w * (s.p_max_pa / r.p_max_pa)
}

/// Ring and liner load factor relative to the reference duty (G12): peak pressure times
/// speed over the reference truck duty's, times the piston speed ratio.
#[must_use]
pub fn liner_load(s: &Stress, p: &WearParams) -> f64 {
    let r = &p.reference;
    (s.p_max_pa / r.p_max_pa) * (s.omega_rad_per_s / r.omega_rad_per_s) / p.liner.ref_load
        * p.liner.piston_speed_ratio
}

/// Abrasive wear multiplier from dust reaching the cylinders (G12).
#[must_use]
pub fn dust_wear_factor(env: &Environment, u: &UnitFactors, p: &WearParams) -> f64 {
    let c = env.dust_kg_per_m3 * u.get(Factor::Dust) * (1.0 - p.filter.efficiency);
    1.0 + libm::pow(c / p.liner.dust_ref_kg_per_m3, p.liner.dust_exponent)
}

/// Fuel evaporation time constant at oil temperature `t_oil_k` (s), (G8).
#[must_use]
pub fn evap_tau_s(t_oil_k: f64, p: &WearParams) -> f64 {
    p.oil.evap_tau_s * libm::exp(-(t_oil_k - 373.15) / p.oil.evap_t_e_k)
}

/// The rates of every state in the form `dx/dt = source − decay · x` (per operating
/// second): the slow clock integrates the decay exactly over a step, which keeps the fast
/// relaxing states (fuel evaporation, shear, oil turnover) stable at steps far longer than
/// their time constants.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rates {
    /// Source term of each state.
    pub source: WearState,
    /// Decay rate of each state (1/s, never negative).
    pub decay: WearState,
}

impl Rates {
    /// No source, no decay.
    pub const ZERO: Self = Self {
        source: WearState::ZERO,
        decay: WearState::ZERO,
    };

    /// `source − decay · x`.
    #[must_use]
    pub fn derivative(&self, x: &WearState) -> WearState {
        let (g, l, a) = (self.source.to_array(), self.decay.to_array(), x.to_array());
        let mut d = [0.0; N_STATES];
        for (i, di) in d.iter_mut().enumerate() {
            *di = g[i] - l[i] * a[i];
        }
        WearState::from_array(&d)
    }
}

/// Advances `x` by `h` seconds with source and decay held: each state relaxes exactly,
/// `x + (g − λ x) h φ1(−λ h)` with `φ1(z) = (e^z − 1)/z`; with no decay it is
/// `x + g h`.
#[must_use]
pub fn advance(x: &WearState, r: &Rates, h: f64) -> WearState {
    let (g, l, a) = (r.source.to_array(), r.decay.to_array(), x.to_array());
    let mut out = [0.0; N_STATES];
    for (i, o) in out.iter_mut().enumerate() {
        let z = l[i] * h;
        let phi1 = if z > 1e-8 {
            -libm::expm1(-z) / z
        } else {
            1.0 - 0.5 * z
        };
        *o = a[i] + (g[i] - l[i] * a[i]) * h * phi1;
    }
    WearState::from_array(&out).clamped()
}

/// The rates of every state at state `x` under stress `s`, design equations (G1)-(G16).
#[must_use]
pub fn rates(
    x: &WearState,
    s: &Stress,
    env: &Environment,
    p: &WearParams,
    u: &UnitFactors,
) -> Rates {
    let r = &p.reference;
    let o = &p.oil;
    let m_oil = o.mass_kg();
    let bb = blowby_ratio(x, p);
    let mf = s.mdot_fuel_kg_per_s.max(0.0);
    let k_oil = u.get(Factor::Oil);
    // (G1) oil turnover by consumption made up with new oil.
    let turnover = o.consumption_per_fuel * mf * bb / m_oil;
    // (G2) soot.
    let phi_ratio = (s.phi / r.phi).max(0.0);
    let g_soot = k_oil * o.k_soot * mf * libm::pow(phi_ratio, o.soot_phi_exponent) * bb / m_oil;
    // (G3) fuel dilution.
    let g_fuel = k_oil * (o.k_dilution * mf + env.cold_starts_per_s * o.cold_start_fuel_kg) / m_oil;
    let l_fuel = 1.0 / evap_tau_s(s.t_oil_k, p) + turnover;
    // (G4) acid neutralisation; no depletion below zero.
    let acid = k_oil * (o.k_acid + o.k_acid_sulfur * env.fuel_sulfur) * mf * bb / m_oil;
    let mut g_tbn = -acid + turnover * o.tbn_new;
    if x.tbn <= 0.0 && g_tbn < 0.0 {
        g_tbn = 0.0;
    }
    // (G5) shear of the viscosity-index improver.
    let l_shear = (s.omega_rad_per_s / r.omega_rad_per_s).max(0.0) / o.shear_tau_s;
    // (G11) air cleaner.
    let q_air = s.mdot_air_kg_per_s.max(0.0) / env.rho_amb_kg_per_m3;
    let g_dust = u.get(Factor::Dust) * env.dust_kg_per_m3 * q_air * p.filter.efficiency;
    // (G6) charge air cooler.
    let l_cac = u.get(Factor::Cac) / p.cac.tau_s
        * (env.dust_kg_per_m3 * u.get(Factor::Dust) / p.cac.dust_ref_kg_per_m3);
    // (G7) turbocharger and injectors.
    let air_ratio = s.mdot_air_kg_per_s.max(0.0) / r.mdot_air_kg_per_s;
    let fuel_ratio = mf / r.mdot_fuel_kg_per_s;
    let l_comp = u.get(Factor::Turbo) / p.turbo.tau_s * air_ratio;
    let l_turb = u.get(Factor::Turbo) / p.turbo.tau_s * fuel_ratio;
    let l_inj = u.get(Factor::Injector) / p.injector.tau_s * fuel_ratio;
    // (G12) rings and liners; the published wear rates come from oil changed on a normal
    // schedule, whose mean condition index is taken as 1/2. Run-in: the excess rate decays
    // with the run-in duration, the same excess wear as a step over it.
    let gamma = p.liner.oil_factor;
    let nu100 = nu100_m2_per_s(x, p);
    let oil_wear = (1.0 + gamma * oil_index_at(x, p, nu100).max(0.0)) / (1.0 + 0.5 * gamma);
    let runin = 1.0 + (p.liner.runin_ratio - 1.0) * libm::exp(-x.engine_s / p.liner.runin_s);
    let g_liner = u.get(Factor::Liner)
        * p.liner.steady_rate_m_per_s
        * liner_load(s, p)
        * runin
        * dust_wear_factor(env, u, p)
        * oil_wear;
    // (G14) bearings: thinner oil at temperature, thinner film.
    let nu_ref = o.nu_new_m2_per_s(r.t_oil_k);
    let nu = (o.nu_new_m2_per_s(s.t_oil_k) * nu100 / o.nu100_new_m2_per_s).max(1e-12);
    let g_bearing = u.get(Factor::Bearing)
        * p.bearing.k_m_per_s
        * (s.p_max_pa / r.p_max_pa)
        * (s.omega_rad_per_s / r.omega_rad_per_s)
        * libm::pow(nu_ref / nu, p.bearing.visc_exponent)
        * oil_wear;
    // (G15) valve seats: Lewis impact and sliding wear with seat-area feedback.
    let v = &p.valve;
    let drive = u.get(Factor::Valve) * v.k_m_per_s * valve_drive(s, p);
    let r_w = v.r_w_m();
    let g_rec_in = drive * libm::pow(1.0 + x.rec_in_m / r_w, -v.area_exponent);
    let g_rec_ex =
        v.exhaust_ratio * drive * libm::pow(1.0 + x.rec_ex_m / v.r_w_exhaust_m(), -v.area_exponent);
    // (G16) coolant inhibitor: calendar part per operating second through the utilisation.
    let c = &p.coolant;
    let l_inhib = u.get(Factor::Coolant)
        * (c.k_calendar_per_s / env.utilisation
            + c.k_operating_per_s * libm::exp((s.t_coolant_k - r.t_coolant_k) / c.t_e_k));
    Rates {
        source: WearState {
            soot: g_soot,
            fuel: g_fuel,
            tbn: g_tbn,
            shear: o.shear_inf * l_shear,
            oil_age_s: 1.0,
            dust_kg: g_dust,
            cac: l_cac,
            comp: l_comp,
            turb: l_turb,
            inj: l_inj,
            liner_m: g_liner,
            engine_s: 1.0,
            bearing_m: g_bearing,
            rec_in_m: g_rec_in,
            rec_ex_m: g_rec_ex,
            lash_in_m: -g_rec_in,
            lash_ex_m: -g_rec_ex,
            inhibitor: 0.0,
        },
        decay: WearState {
            soot: turnover,
            fuel: l_fuel,
            tbn: turnover,
            shear: l_shear,
            oil_age_s: 0.0,
            dust_kg: 0.0,
            cac: l_cac,
            comp: l_comp,
            turb: l_turb,
            inj: l_inj,
            liner_m: 0.0,
            engine_s: 0.0,
            bearing_m: 0.0,
            rec_in_m: 0.0,
            rec_ex_m: 0.0,
            lash_in_m: 0.0,
            lash_ex_m: 0.0,
            inhibitor: l_inhib,
        },
    }
}

/// Precomputed mode-weighted stress factors for one Heun stage: evaluating [`Self::rates`]
/// at any sub-step state `y` avoids repeating the mode loop and all stress-only
/// transcendentals (`pow`, `exp`) across sub-steps.
#[derive(Clone, Copy, Debug)]
pub(crate) struct StageRates {
    weight_sum: f64,
    turnover_per_bb: f64,
    soot_per_bb: f64,
    tbn_per_bb: f64,
    tbn_clamped_per_bb: f64,
    g_fuel: f64,
    l_fuel_evap: f64,
    l_shear: f64,
    g_dust: f64,
    l_cac: f64,
    l_comp: f64,
    l_turb: f64,
    l_inj: f64,
    liner_base: f64,
    bearing_base: f64,
    min_nu_mode: f64,
    drive_sum: f64,
    l_inhib: f64,
    pub(crate) mdot_fuel_kg_per_s: f64,
    pub(crate) lost_power_w: f64,
}

impl StageRates {
    pub(crate) fn new(
        modes: &[Stress],
        weights: &[f64],
        env: &Environment,
        p: &WearParams,
        u: &UnitFactors,
    ) -> Self {
        let r = &p.reference;
        let o = &p.oil;
        let v = &p.valve;
        let c = &p.coolant;
        let m_oil = o.mass_kg();
        let k_oil = u.get(Factor::Oil);
        let dust_factor = dust_wear_factor(env, u, p);
        let nu_ref = o.nu_new_m2_per_s(r.t_oil_k);
        let l_cac_one = u.get(Factor::Cac) / p.cac.tau_s
            * (env.dust_kg_per_m3 * u.get(Factor::Dust) / p.cac.dust_ref_kg_per_m3);
        let k_acid_total = k_oil * (o.k_acid + o.k_acid_sulfur * env.fuel_sulfur) / m_oil;
        let k_turn = o.consumption_per_fuel / m_oil;
        let k_soot = k_oil * o.k_soot / m_oil;
        let k_liner = u.get(Factor::Liner) * p.liner.steady_rate_m_per_s * dust_factor;
        let k_bearing = u.get(Factor::Bearing) * p.bearing.k_m_per_s;
        let k_valve = u.get(Factor::Valve) * v.k_m_per_s;
        let k_dust =
            u.get(Factor::Dust) * env.dust_kg_per_m3 * p.filter.efficiency / env.rho_amb_kg_per_m3;
        let k_comp = u.get(Factor::Turbo) / p.turbo.tau_s / r.mdot_air_kg_per_s;
        let k_turb = u.get(Factor::Turbo) / p.turbo.tau_s / r.mdot_fuel_kg_per_s;
        let k_inj = u.get(Factor::Injector) / p.injector.tau_s / r.mdot_fuel_kg_per_s;
        let k_cool = u.get(Factor::Coolant);
        let k_cool_cal = c.k_calendar_per_s / env.utilisation;
        let cold_fuel = env.cold_starts_per_s * o.cold_start_fuel_kg;

        let mut out = Self {
            weight_sum: 0.0,
            turnover_per_bb: 0.0,
            soot_per_bb: 0.0,
            tbn_per_bb: 0.0,
            tbn_clamped_per_bb: 0.0,
            g_fuel: 0.0,
            l_fuel_evap: 0.0,
            l_shear: 0.0,
            g_dust: 0.0,
            l_cac: 0.0,
            l_comp: 0.0,
            l_turb: 0.0,
            l_inj: 0.0,
            liner_base: 0.0,
            bearing_base: 0.0,
            min_nu_mode: f64::INFINITY,
            drive_sum: 0.0,
            l_inhib: 0.0,
            mdot_fuel_kg_per_s: 0.0,
            lost_power_w: 0.0,
        };
        for (s, &w) in modes.iter().zip(weights) {
            let mf = s.mdot_fuel_kg_per_s.max(0.0);
            let ma = s.mdot_air_kg_per_s.max(0.0);
            let turn_bb = k_turn * mf;
            let acid_bb = k_acid_total * mf;
            let tbn_bb = -acid_bb + turn_bb * o.tbn_new;
            let phi_ratio = (s.phi / r.phi).max(0.0);
            let nu_mode = o.nu_new_m2_per_s(s.t_oil_k);
            out.min_nu_mode = out.min_nu_mode.min(nu_mode);

            out.weight_sum += w;
            out.turnover_per_bb += w * turn_bb;
            out.soot_per_bb += w * k_soot * mf * libm::pow(phi_ratio, o.soot_phi_exponent);
            out.tbn_per_bb += w * tbn_bb;
            out.tbn_clamped_per_bb += w * tbn_bb.max(0.0);
            out.g_fuel += w * k_oil * (o.k_dilution * mf + cold_fuel) / m_oil;
            out.l_fuel_evap += w / evap_tau_s(s.t_oil_k, p);
            out.l_shear += w * (s.omega_rad_per_s / r.omega_rad_per_s).max(0.0) / o.shear_tau_s;
            out.g_dust += w * k_dust * ma;
            out.l_cac += w * l_cac_one;
            out.l_comp += w * k_comp * ma;
            out.l_turb += w * k_turb * mf;
            out.l_inj += w * k_inj * mf;
            out.liner_base += w * k_liner * liner_load(s, p);
            out.bearing_base += w
                * k_bearing
                * (s.p_max_pa / r.p_max_pa)
                * (s.omega_rad_per_s / r.omega_rad_per_s)
                * libm::pow(nu_ref / nu_mode, p.bearing.visc_exponent);
            out.drive_sum += w * k_valve * valve_drive(s, p);
            out.l_inhib += w
                * k_cool
                * (k_cool_cal
                    + c.k_operating_per_s * libm::exp((s.t_coolant_k - r.t_coolant_k) / c.t_e_k));
            out.mdot_fuel_kg_per_s += w * s.mdot_fuel_kg_per_s;
            out.lost_power_w += w * s.lost_power_w;
        }
        out
    }

    /// Returns `Some(rates)` when oil viscosity stays above the `1e-12` numerical floor,
    /// matching [`crate::sim::weighted_rates`] to floating-point precision in O(1) time.
    pub(crate) fn rates(&self, x: &WearState, p: &WearParams) -> Option<Rates> {
        let o = &p.oil;
        let v = &p.valve;
        let nu100 = nu100_m2_per_s(x, p);
        let visc_ratio = nu100 / o.nu100_new_m2_per_s;
        if self.min_nu_mode * visc_ratio <= 1e-12 {
            return None;
        }
        let bb = blowby_ratio(x, p);
        let turnover = self.turnover_per_bb * bb;
        let g_tbn = if x.tbn <= 0.0 {
            self.tbn_clamped_per_bb * bb
        } else {
            self.tbn_per_bb * bb
        };
        let gamma = p.liner.oil_factor;
        let oil_wear = (1.0 + gamma * oil_index_at(x, p, nu100).max(0.0)) / (1.0 + 0.5 * gamma);
        let runin = 1.0 + (p.liner.runin_ratio - 1.0) * libm::exp(-x.engine_s / p.liner.runin_s);
        let g_liner = self.liner_base * runin * oil_wear;
        let g_bearing =
            self.bearing_base * libm::pow(1.0 / visc_ratio, p.bearing.visc_exponent) * oil_wear;
        let g_rec_in = self.drive_sum * libm::pow(1.0 + x.rec_in_m / v.r_w_m(), -v.area_exponent);
        let g_rec_ex = v.exhaust_ratio
            * self.drive_sum
            * libm::pow(1.0 + x.rec_ex_m / v.r_w_exhaust_m(), -v.area_exponent);
        Some(Rates {
            source: WearState {
                soot: self.soot_per_bb * bb,
                fuel: self.g_fuel,
                tbn: g_tbn,
                shear: o.shear_inf * self.l_shear,
                oil_age_s: self.weight_sum,
                dust_kg: self.g_dust,
                cac: self.l_cac,
                comp: self.l_comp,
                turb: self.l_turb,
                inj: self.l_inj,
                liner_m: g_liner,
                engine_s: self.weight_sum,
                bearing_m: g_bearing,
                rec_in_m: g_rec_in,
                rec_ex_m: g_rec_ex,
                lash_in_m: -g_rec_in,
                lash_ex_m: -g_rec_ex,
                inhibitor: 0.0,
            },
            decay: WearState {
                soot: turnover,
                fuel: self.l_fuel_evap + turnover,
                tbn: turnover,
                shear: self.l_shear,
                oil_age_s: 0.0,
                dust_kg: 0.0,
                cac: self.l_cac,
                comp: self.l_comp,
                turb: self.l_turb,
                inj: self.l_inj,
                liner_m: 0.0,
                engine_s: 0.0,
                bearing_m: 0.0,
                rec_in_m: 0.0,
                rec_ex_m: 0.0,
                lash_in_m: 0.0,
                lash_ex_m: 0.0,
                inhibitor: self.l_inhib,
            },
        })
    }
}

/// Cavitation damage rate (per operating second) at inhibitor fraction `inhibitor`
/// (G17): proportional to the deficit below the limit, 1 after `cavitation_tau_s` with no
/// inhibitor.
#[must_use]
pub fn cavitation_rate(inhibitor: f64, p: &WearParams) -> f64 {
    let c = &p.coolant;
    ((c.limit - inhibitor) / c.limit).max(0.0) / c.cavitation_tau_s
}

/// What a technician or a sensor would read (design: Signatures).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observation {
    /// Oil TBN (mg KOH/g).
    pub tbn_mg_koh_per_g: f64,
    /// Soot (mass percent).
    pub soot_percent: f64,
    /// Fuel dilution (mass percent).
    pub fuel_percent: f64,
    /// Kinematic viscosity at 100 degC (cSt).
    pub nu100_cst: f64,
    /// Oil condition index (1 at the first condemning limit).
    pub oil_index: f64,
    /// Air cleaner restriction at the reference flow (Pa), the restriction indicator.
    pub filter_dp_pa: f64,
    /// Crankcase blow-by at the reference point (m^3/s).
    pub blowby_m3_per_s: f64,
    /// Intake and exhaust valve lash (m).
    pub lash_m: (f64, f64),
    /// Coolant inhibitor (fraction of new), the coolant test.
    pub inhibitor: f64,
    /// Rod bearing clearance (m).
    pub bearing_clearance_m: f64,
}

/// The observable signature of state `x`.
#[must_use]
pub fn observe(x: &WearState, p: &WearParams) -> Observation {
    let bb0 = p.liner.blowby_limit_m3_per_s / p.liner.blowby_limit_ratio;
    Observation {
        tbn_mg_koh_per_g: x.tbn * 1e3,
        soot_percent: x.soot * 100.0,
        fuel_percent: x.fuel * 100.0,
        nu100_cst: nu100_m2_per_s(x, p) * 1e6,
        oil_index: oil_index(x, p),
        filter_dp_pa: filter_dp_ref_pa(x, p),
        blowby_m3_per_s: bb0 * blowby_ratio(x, p),
        lash_m: (x.lash_in_m, x.lash_ex_m),
        inhibitor: x.inhibitor,
        bearing_clearance_m: p.bearing.clearance_new_m + x.bearing_m,
    }
}
