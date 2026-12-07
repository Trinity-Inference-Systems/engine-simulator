//! The wear parameter set (`<variant>.wear.toml`, built by `esim-params` from facts and
//! labelled assumptions) with its calibration overlay (`<variant>.wear-calibration.toml`),
//! read into typed parameters in SI.

use esim_engine::ParameterSet;
use esim_engine::description::LeafValue;

use crate::error::WearError;

/// Number of unit-to-unit variation factors ([`Factor`]).
pub const N_FACTORS: usize = 9;

/// The unit-to-unit variation factors, in the order of the `variation.cv` leaf.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Factor {
    /// Oil degradation rates (soot, fuel dilution, acid input).
    Oil = 0,
    /// Dust exposure (air filter loading, abrasive wear, cooler fouling).
    Dust = 1,
    /// Charge air cooler fouling.
    Cac = 2,
    /// Turbocharger fouling.
    Turbo = 3,
    /// Injector deposits.
    Injector = 4,
    /// Ring and liner wear.
    Liner = 5,
    /// Bearing wear.
    Bearing = 6,
    /// Valve seat recession.
    Valve = 7,
    /// Coolant inhibitor depletion.
    Coolant = 8,
}

/// Oil ageing (design: Oil).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OilParams {
    /// Oil fill (m^3).
    pub v_pan_m3: f64,
    /// Oil density (kg/m^3).
    pub rho_kg_per_m3: f64,
    /// TBN of new oil (kg KOH per kg oil).
    pub tbn_new: f64,
    /// Kinematic viscosity of new oil at 100 degC (m^2/s).
    pub nu100_new_m2_per_s: f64,
    /// Kinematic viscosity of new oil at 40 degC (m^2/s).
    pub nu40_new_m2_per_s: f64,
    /// Oil consumption per fuel mass of a new engine (dimensionless).
    pub consumption_per_fuel: f64,
    /// Soot in oil after 500 h of rated duty (mass fraction), the soot calibration target.
    pub soot_at_500h_rated: f64,
    /// Exponent of `phi / phi_ref` in the soot input.
    pub soot_phi_exponent: f64,
    /// Equilibrium fuel dilution at rated duty (mass fraction), the dilution target.
    pub dilution_eq_rated: f64,
    /// Evaporation time constant at 100 degC (s).
    pub evap_tau_s: f64,
    /// Evaporation e-fold temperature (K).
    pub evap_t_e_k: f64,
    /// Fuel into the sump per cold start (kg).
    pub cold_start_fuel_kg: f64,
    /// Asymptotic shear loss (fraction of new viscosity).
    pub shear_inf: f64,
    /// Shear time constant at reference speed (s).
    pub shear_tau_s: f64,
    /// Fuel viscosity at 100 degC (m^2/s).
    pub fuel_nu100_m2_per_s: f64,
    /// Relative viscosity rise per unit soot mass fraction.
    pub soot_thickening: f64,
    /// Condemning TBN (kg KOH per kg).
    pub limit_tbn: f64,
    /// Condemning soot (mass fraction).
    pub limit_soot: f64,
    /// Condemning fuel dilution (mass fraction).
    pub limit_fuel: f64,
    /// Condemning viscosity at 100 degC (m^2/s).
    pub limit_nu100_m2_per_s: f64,
    /// Calibrated soot input per fuel mass at `phi_ref` and new blow-by.
    pub k_soot: f64,
    /// Calibrated fuel input per fuel mass.
    pub k_dilution: f64,
    /// Calibrated sulfur-independent acid input (kg KOH per kg fuel).
    pub k_acid: f64,
    /// Calibrated acid input per unit fuel sulfur mass fraction (kg KOH per kg fuel).
    pub k_acid_sulfur: f64,
}

impl OilParams {
    /// Oil mass in the sump (kg).
    #[must_use]
    pub fn mass_kg(&self) -> f64 {
        self.v_pan_m3 * self.rho_kg_per_m3
    }

    /// Kinematic viscosity of new oil at `t_k` (m^2/s): log-linear between the 40 and
    /// 100 degC values (design: Bearings).
    #[must_use]
    pub fn nu_new_m2_per_s(&self, t_k: f64) -> f64 {
        let b = libm::log(self.nu40_new_m2_per_s / self.nu100_new_m2_per_s) / 60.0;
        self.nu100_new_m2_per_s * libm::exp(b * (373.15 - t_k))
    }
}

/// Air cleaner loading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilterParams {
    /// Restriction of a clean element at the reference (rated) air flow (Pa).
    pub dp_new_pa: f64,
    /// Restriction limit of a dirty element (Pa).
    pub dp_limit_pa: f64,
    /// Dust mass at the restriction limit (kg).
    pub dust_capacity_kg: f64,
    /// Mass efficiency (dimensionless).
    pub efficiency: f64,
}

/// Charge air cooler fouling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CacParams {
    /// Conductance loss of a fully fouled core (fraction).
    pub loss_inf: f64,
    /// Fouling time constant at the reference dust (s).
    pub tau_s: f64,
    /// Reference dust concentration (kg/m^3).
    pub dust_ref_kg_per_m3: f64,
}

/// Turbocharger fouling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurboParams {
    /// Compressor efficiency loss when fully fouled (fraction).
    pub comp_loss_inf: f64,
    /// Turbine efficiency loss when fully fouled (fraction).
    pub turb_loss_inf: f64,
    /// Fouling time constant at rated flow (s).
    pub tau_s: f64,
}

/// Injector deposits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InjectorParams {
    /// Flow loss when fully fouled (fraction).
    pub flow_loss_inf: f64,
    /// Spray-quality loss when fully fouled (fraction).
    pub spray_loss_inf: f64,
    /// Deposit time constant at rated fuel flow (s).
    pub tau_s: f64,
}

/// Ring and liner wear and blow-by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinerParams {
    /// Reference wear rate after run-in, per truck operating second (m/s).
    pub steady_rate_m_per_s: f64,
    /// Run-in rate over steady rate.
    pub runin_ratio: f64,
    /// Run-in duration (s).
    pub runin_s: f64,
    /// Liner wear at the end of run-in (m): blow-by is that of a run-in engine up to it.
    pub runin_wear_m: f64,
    /// Mean ring load factor of the reference duty.
    pub ref_load: f64,
    /// Rated mean piston speed over the reference engine's.
    pub piston_speed_ratio: f64,
    /// Liner wear limit (m).
    pub limit_m: f64,
    /// Blow-by at the wear limit over run-in blow-by.
    pub blowby_limit_ratio: f64,
    /// Blow-by limit (m^3/s).
    pub blowby_limit_m3_per_s: f64,
    /// Dust concentration at the cylinders that doubles wear (kg/m^3).
    pub dust_ref_kg_per_m3: f64,
    /// Exponent of the abrasive wear law.
    pub dust_exponent: f64,
    /// Oil-condition wear factor `gamma`.
    pub oil_factor: f64,
}

/// Bearing wear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BearingParams {
    /// New clearance (m).
    pub clearance_new_m: f64,
    /// Clearance wear limit (m).
    pub clearance_limit_m: f64,
    /// Bearing life over liner life at the OEM duty.
    pub life_ratio: f64,
    /// Viscosity exponent.
    pub visc_exponent: f64,
    /// Calibrated clearance growth rate at reference stress and new oil (m/s).
    pub k_m_per_s: f64,
}

/// Valve seat recession and lash.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ValveParams {
    /// Intake lash setting (m).
    pub lash_intake_m: f64,
    /// Exhaust lash setting (m).
    pub lash_exhaust_m: f64,
    /// Lower end of the intake checking range (m).
    pub lash_intake_min_m: f64,
    /// Lower end of the exhaust checking range (m).
    pub lash_exhaust_min_m: f64,
    /// New seat width (m).
    pub seat_width_m: f64,
    /// Seat angle (deg): the intake seat's, and the exhaust seat's where the parameter
    /// set gives no separate one.
    pub seat_angle_deg: f64,
    /// Exhaust seat angle (deg).
    pub seat_angle_exhaust_deg: f64,
    /// Impact exponent `n` of the Lewis model.
    pub impact_exponent: f64,
    /// Area exponent `j` of the Lewis model.
    pub area_exponent: f64,
    /// Share of impact wear at reference stress.
    pub impact_share: f64,
    /// Exhaust over intake recession rate.
    pub exhaust_ratio: f64,
    /// Calibrated intake recession rate of a new seat at reference stress (m/s).
    pub k_m_per_s: f64,
}

impl ValveParams {
    /// Recession at which the seat contact area has doubled (m): `w sin(theta) cos(theta)`
    /// (design: Valves).
    #[must_use]
    pub fn r_w_m(&self) -> f64 {
        let th = self.seat_angle_deg.to_radians();
        self.seat_width_m * libm::sin(th) * libm::cos(th)
    }

    /// [`Self::r_w_m`] of the exhaust seat.
    #[must_use]
    pub fn r_w_exhaust_m(&self) -> f64 {
        let th = self.seat_angle_exhaust_deg.to_radians();
        self.seat_width_m * libm::sin(th) * libm::cos(th)
    }
}

/// Coolant inhibitor depletion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoolantParams {
    /// Share of depletion on calendar time at the OEM duty.
    pub calendar_share: f64,
    /// e-fold temperature of the operating depletion (K).
    pub t_e_k: f64,
    /// Inhibitor fraction at which the coolant must be changed.
    pub limit: f64,
    /// Time to perforation with fully depleted inhibitor (s).
    pub cavitation_tau_s: f64,
    /// Calibrated calendar depletion rate (1/s of calendar time).
    pub k_calendar_per_s: f64,
    /// Calibrated operating depletion rate at reference coolant temperature (1/s).
    pub k_operating_per_s: f64,
}

/// The reference operating point (rated, new engine) and plant constants the hooks need;
/// written by the wear calibration from the plant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reference {
    /// Rated crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Fuel flow (kg/s).
    pub mdot_fuel_kg_per_s: f64,
    /// Air flow (kg/s).
    pub mdot_air_kg_per_s: f64,
    /// Peak cylinder pressure (Pa).
    pub p_max_pa: f64,
    /// Oil temperature (K).
    pub t_oil_k: f64,
    /// Coolant temperature (K).
    pub t_coolant_k: f64,
    /// Fuel-air equivalence ratio.
    pub phi: f64,
    /// Brake power (W).
    pub power_w: f64,
    /// Conductance of the clean charge air cooler at design flows (W/K).
    pub cac_ua_w_per_k: f64,
    /// Blow-by of the new engine as a fraction of the trapped charge.
    pub blowby_fraction: f64,
}

/// The manufacturer's service schedule and oil-interval grid (design: OEM recovery).
#[derive(Clone, Debug, PartialEq)]
pub struct OemSchedule {
    /// Oil and filter change (s).
    pub oil_interval_s: f64,
    /// Oil calendar limit (s of calendar time).
    pub oil_calendar_s: f64,
    /// Coolant drain (s).
    pub coolant_interval_s: f64,
    /// Coolant calendar limit (s of calendar time).
    pub coolant_calendar_s: f64,
    /// Coolant test (s).
    pub coolant_test_interval_s: f64,
    /// Valve clearance check and adjustment (s).
    pub valve_interval_s: f64,
    /// Upper bounds of the grid's fuel sulfur bands (mass fraction).
    pub grid_sulfur: Vec<f64>,
    /// Plus-50 intervals by sulfur band (rows) and pan column (s).
    pub grid_plus50_s: Vec<Vec<f64>>,
    /// Other-oil intervals by sulfur band and pan column (s).
    pub grid_other_s: Vec<Vec<f64>>,
    /// Oil volume of each pan column for engine 1's rating (m^3).
    pub grid_pan_m3: Vec<f64>,
    /// Engine 1's Plus-50 intervals by sulfur band (s).
    pub row86_plus50_s: Vec<f64>,
    /// Every interval value the manufacturer prints (s), ascending.
    pub interval_grid_s: Vec<f64>,
}

/// One duty cycle: steady modes with time shares, and its environment.
#[derive(Clone, Debug, PartialEq)]
pub struct Duty {
    /// Name.
    pub name: String,
    /// Mode speeds (rad/s).
    pub speed_rad_per_s: Vec<f64>,
    /// Torque as a fraction of the new engine's maximum at the mode speed; 1 is full load.
    pub torque_fraction: Vec<f64>,
    /// Time shares (sum 1).
    pub weight: Vec<f64>,
    /// Operating seconds per calendar second.
    pub utilisation: f64,
    /// Ambient dust at the air cleaner inlet (kg/m^3).
    pub dust_kg_per_m3: f64,
    /// Cold starts per operating second.
    pub cold_starts_per_s: f64,
    /// Fuel sulfur mass fraction.
    pub fuel_sulfur: f64,
}

/// Costs of maintenance actions and failures (currency units, CU) and their downtime.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Costs {
    /// Labour (CU per s).
    pub labour_per_s: f64,
    /// Downtime (CU per s).
    pub downtime_per_s: f64,
    /// Oil change parts (CU) and time (s).
    pub oil_change: (f64, f64),
    /// Air filter element parts and time.
    pub air_filter: (f64, f64),
    /// Charge air cooler cleaning parts and time.
    pub cac_clean: (f64, f64),
    /// Coolant change parts and time.
    pub coolant_change: (f64, f64),
    /// Valve adjustment parts and time.
    pub valve_adjust: (f64, f64),
    /// Planned overhaul parts and labour, and downtime.
    pub overhaul: (f64, f64),
    /// Failure factor on the overhaul cost, and downtime of a forced overhaul.
    pub failure: (f64, f64),
    /// Valve failure repair and downtime.
    pub valve_failure: (f64, f64),
    /// Cavitation failure repair and downtime.
    pub cavitation_failure: (f64, f64),
    /// One oil analysis sample (CU).
    pub oil_sample: f64,
    /// One coolant test (CU).
    pub coolant_test: f64,
    /// Fuel price (CU per kg).
    pub fuel_price: f64,
    /// Value of output not delivered (CU per J).
    pub lost_output_per_joule: f64,
}

impl Costs {
    /// Cost of a planned action with `parts` (CU) and `time_s` (s) of labour and downtime.
    #[must_use]
    pub fn action(&self, (parts, time_s): (f64, f64)) -> f64 {
        parts + (self.labour_per_s + self.downtime_per_s) * time_s
    }

    /// Cost of an overhaul forced by a limit reached in service.
    #[must_use]
    pub fn forced_overhaul(&self) -> f64 {
        self.failure.0 * self.overhaul.0 + self.downtime_per_s * self.failure.1
    }

    /// Cost of a repair after a failure with `parts` and `downtime_s`: no extra labour
    /// beyond the parts figure, which includes it.
    #[must_use]
    pub fn repair(&self, (parts, downtime_s): (f64, f64)) -> f64 {
        parts + self.downtime_per_s * downtime_s
    }
}

/// Every parameter of the degradation layer.
#[derive(Clone, Debug, PartialEq)]
pub struct WearParams {
    /// Oil.
    pub oil: OilParams,
    /// Air cleaner.
    pub filter: FilterParams,
    /// Charge air cooler.
    pub cac: CacParams,
    /// Turbocharger.
    pub turbo: TurboParams,
    /// Injectors.
    pub injector: InjectorParams,
    /// Rings and liners.
    pub liner: LinerParams,
    /// Bearings.
    pub bearing: BearingParams,
    /// Valves.
    pub valve: ValveParams,
    /// Coolant.
    pub coolant: CoolantParams,
    /// Reference point and plant constants.
    pub reference: Reference,
    /// Manufacturer's schedule.
    pub oem: OemSchedule,
    /// Duty cycles: OEM, C1, D2.
    pub duties: Vec<Duty>,
    /// Unit-to-unit coefficients of variation.
    pub cv: [f64; N_FACTORS],
    /// Slow-clock step (s).
    pub slow_step_s: f64,
    /// Costs.
    pub costs: Costs,
}

struct G<'a> {
    p: &'a ParameterSet,
    g: &'static str,
}

impl G<'_> {
    fn f(&self, k: &str) -> Result<f64, WearError> {
        Ok(self.p.scalar(self.g, k)?)
    }
    fn v(&self, k: &str) -> Result<Vec<f64>, WearError> {
        Ok(self.p.vector(self.g, k)?.to_vec())
    }
    fn t(&self, k: &str) -> Result<Vec<Vec<f64>>, WearError> {
        match &self.p.leaf(self.g, k)?.value {
            LeafValue::Table(rows) => Ok(rows.clone()),
            _ => Err(WearError::Invalid(format!("{}.{k} is not a table", self.g))),
        }
    }
    fn pair(&self, k: &str) -> Result<(f64, f64), WearError> {
        Ok((
            self.f(&format!("{k}_parts"))?,
            self.f(&format!("{k}_time_s"))?,
        ))
    }
}

/// The calibrated leaves before calibration: every rate constant the calibration writes,
/// set to zero, and the reference point at unit values. [`WearParams::from_base`] reads a
/// set without the overlay through these; the calibration replaces them.
fn uncalibrated() -> (Reference, [f64; 8]) {
    (
        Reference {
            omega_rad_per_s: 1.0,
            mdot_fuel_kg_per_s: 1.0,
            mdot_air_kg_per_s: 1.0,
            p_max_pa: 1.0,
            t_oil_k: 373.15,
            t_coolant_k: 363.15,
            phi: 1.0,
            power_w: 1.0,
            cac_ua_w_per_k: 1.0,
            blowby_fraction: 0.0,
        },
        [0.0; 8],
    )
}

impl WearParams {
    /// The parameters of a wear set with its calibration overlay merged.
    ///
    /// # Errors
    ///
    /// [`WearError::Params`] for a missing or misshapen leaf, [`WearError::Invalid`] or
    /// [`WearError::Duty`] for values out of range.
    pub fn from_params(p: &ParameterSet) -> Result<Self, WearError> {
        let r = G { p, g: "reference" };
        let reference = Reference {
            omega_rad_per_s: r.f("omega_rad_per_s")?,
            mdot_fuel_kg_per_s: r.f("mdot_fuel_kg_per_s")?,
            mdot_air_kg_per_s: r.f("mdot_air_kg_per_s")?,
            p_max_pa: r.f("p_max_pa")?,
            t_oil_k: r.f("t_oil_k")?,
            t_coolant_k: r.f("t_coolant_k")?,
            phi: r.f("phi")?,
            power_w: r.f("power_w")?,
            cac_ua_w_per_k: r.f("cac_ua_w_per_k")?,
            blowby_fraction: r.f("blowby_fraction")?,
        };
        let k = [
            p.scalar("oil", "k_soot")?,
            p.scalar("oil", "k_dilution")?,
            p.scalar("oil", "k_acid")?,
            p.scalar("oil", "k_acid_sulfur")?,
            p.scalar("bearing", "k_m_per_s")?,
            p.scalar("valve", "k_m_per_s")?,
            p.scalar("coolant", "k_calendar_per_s")?,
            p.scalar("coolant", "k_operating_per_s")?,
        ];
        Self::read(p, reference, k)
    }

    /// The parameters of a wear set without its calibration overlay: rate constants zero
    /// and the reference point at placeholder values, for the calibration to fill in.
    ///
    /// # Errors
    ///
    /// As [`WearParams::from_params`].
    pub fn from_base(p: &ParameterSet) -> Result<Self, WearError> {
        let (reference, k) = uncalibrated();
        Self::read(p, reference, k)
    }

    fn read(p: &ParameterSet, reference: Reference, k: [f64; 8]) -> Result<Self, WearError> {
        let o = G { p, g: "oil" };
        let oil = OilParams {
            v_pan_m3: o.f("v_pan_m3")?,
            rho_kg_per_m3: o.f("rho_kg_per_m3")?,
            tbn_new: o.f("tbn_new")?,
            nu100_new_m2_per_s: o.f("nu100_new_m2_per_s")?,
            nu40_new_m2_per_s: o.f("nu40_new_m2_per_s")?,
            consumption_per_fuel: o.f("consumption_per_fuel")?,
            soot_at_500h_rated: o.f("soot_at_500h_rated")?,
            soot_phi_exponent: o.f("soot_phi_exponent")?,
            dilution_eq_rated: o.f("dilution_eq_rated")?,
            evap_tau_s: o.f("evap_tau_s")?,
            evap_t_e_k: o.f("evap_t_e_k")?,
            cold_start_fuel_kg: o.f("cold_start_fuel_kg")?,
            shear_inf: o.f("shear_inf")?,
            shear_tau_s: o.f("shear_tau_s")?,
            fuel_nu100_m2_per_s: o.f("fuel_nu100_m2_per_s")?,
            soot_thickening: o.f("soot_thickening")?,
            limit_tbn: o.f("limit_tbn")?,
            limit_soot: o.f("limit_soot")?,
            limit_fuel: o.f("limit_fuel")?,
            limit_nu100_m2_per_s: o.f("limit_nu100_m2_per_s")?,
            k_soot: k[0],
            k_dilution: k[1],
            k_acid: k[2],
            k_acid_sulfur: k[3],
        };
        let f = G { p, g: "air_filter" };
        let filter = FilterParams {
            dp_new_pa: f.f("dp_new_pa")?,
            dp_limit_pa: f.f("dp_limit_pa")?,
            dust_capacity_kg: f.f("dust_capacity_kg")?,
            efficiency: f.f("efficiency")?,
        };
        let c = G { p, g: "cac" };
        let cac = CacParams {
            loss_inf: c.f("loss_inf")?,
            tau_s: c.f("tau_s")?,
            dust_ref_kg_per_m3: c.f("dust_ref_kg_per_m3")?,
        };
        let t = G { p, g: "turbo" };
        let turbo = TurboParams {
            comp_loss_inf: t.f("comp_loss_inf")?,
            turb_loss_inf: t.f("turb_loss_inf")?,
            tau_s: t.f("tau_s")?,
        };
        let i = G { p, g: "injector" };
        let injector = InjectorParams {
            flow_loss_inf: i.f("flow_loss_inf")?,
            spray_loss_inf: i.f("spray_loss_inf")?,
            tau_s: i.f("tau_s")?,
        };
        let l = G { p, g: "liner" };
        let liner = LinerParams {
            steady_rate_m_per_s: l.f("steady_rate_m_per_s")?,
            runin_ratio: l.f("runin_ratio")?,
            runin_s: l.f("runin_s")?,
            runin_wear_m: l.f("runin_wear_m")?,
            ref_load: l.f("ref_load")?,
            piston_speed_ratio: l.f("piston_speed_ratio")?,
            limit_m: l.f("limit_m")?,
            blowby_limit_ratio: l.f("blowby_limit_ratio")?,
            blowby_limit_m3_per_s: l.f("blowby_limit_m3_per_s")?,
            dust_ref_kg_per_m3: l.f("dust_ref_kg_per_m3")?,
            dust_exponent: l.f("dust_exponent")?,
            oil_factor: l.f("oil_factor")?,
        };
        let b = G { p, g: "bearing" };
        let bearing = BearingParams {
            clearance_new_m: b.f("clearance_new_m")?,
            clearance_limit_m: b.f("clearance_limit_m")?,
            life_ratio: b.f("life_ratio")?,
            visc_exponent: b.f("visc_exponent")?,
            k_m_per_s: k[4],
        };
        let v = G { p, g: "valve" };
        let valve = ValveParams {
            lash_intake_m: v.f("lash_intake_m")?,
            lash_exhaust_m: v.f("lash_exhaust_m")?,
            lash_intake_min_m: v.f("lash_intake_min_m")?,
            lash_exhaust_min_m: v.f("lash_exhaust_min_m")?,
            seat_width_m: v.f("seat_width_m")?,
            seat_angle_deg: v.f("seat_angle_deg")?,
            // Optional: an engine whose manual prints one angle per valve.
            seat_angle_exhaust_deg: if p
                .groups
                .get("valve")
                .is_some_and(|g| g.leaves.contains_key("seat_angle_exhaust_deg"))
            {
                v.f("seat_angle_exhaust_deg")?
            } else {
                v.f("seat_angle_deg")?
            },
            impact_exponent: v.f("impact_exponent")?,
            area_exponent: v.f("area_exponent")?,
            impact_share: v.f("impact_share")?,
            exhaust_ratio: v.f("exhaust_ratio")?,
            k_m_per_s: k[5],
        };
        let cl = G { p, g: "coolant" };
        let coolant = CoolantParams {
            calendar_share: cl.f("calendar_share")?,
            t_e_k: cl.f("t_e_k")?,
            limit: cl.f("limit")?,
            cavitation_tau_s: cl.f("cavitation_tau_s")?,
            k_calendar_per_s: k[6],
            k_operating_per_s: k[7],
        };
        let e = G { p, g: "oem" };
        let oem = OemSchedule {
            oil_interval_s: e.f("oil_interval_s")?,
            oil_calendar_s: e.f("oil_calendar_s")?,
            coolant_interval_s: e.f("coolant_interval_s")?,
            coolant_calendar_s: e.f("coolant_calendar_s")?,
            coolant_test_interval_s: e.f("coolant_test_interval_s")?,
            valve_interval_s: e.f("valve_interval_s")?,
            grid_sulfur: e.v("grid_sulfur")?,
            grid_plus50_s: e.t("grid_plus50_s")?,
            grid_other_s: e.t("grid_other_s")?,
            grid_pan_m3: e.v("grid_pan_m3")?,
            row86_plus50_s: e.v("row86_plus50_s")?,
            interval_grid_s: e.v("interval_grid_s")?,
        };
        let mut duties = Vec::new();
        for (name, g) in [("oem", "duty_oem"), ("c1", "duty_c1"), ("d2", "duty_d2")] {
            let d = G { p, g };
            let duty = Duty {
                name: name.to_string(),
                speed_rad_per_s: d.v("speed_rad_per_s")?,
                torque_fraction: d.v("torque_fraction")?,
                weight: d.v("weight")?,
                utilisation: d.f("utilisation")?,
                dust_kg_per_m3: d.f("dust_kg_per_m3")?,
                cold_starts_per_s: d.f("cold_starts_per_s")?,
                fuel_sulfur: d.f("fuel_sulfur")?,
            };
            duty.check()?;
            duties.push(duty);
        }
        let cv_v = p.vector("variation", "cv")?;
        if cv_v.len() != N_FACTORS {
            return Err(WearError::Invalid(format!(
                "variation.cv has {} entries, expected {N_FACTORS}",
                cv_v.len()
            )));
        }
        let mut cv = [0.0; N_FACTORS];
        cv.copy_from_slice(cv_v);
        let cs = G { p, g: "costs" };
        let costs = Costs {
            labour_per_s: cs.f("labour_per_s")?,
            downtime_per_s: cs.f("downtime_per_s")?,
            oil_change: cs.pair("oil_change")?,
            air_filter: cs.pair("air_filter")?,
            cac_clean: cs.pair("cac_clean")?,
            coolant_change: cs.pair("coolant_change")?,
            valve_adjust: cs.pair("valve_adjust")?,
            overhaul: cs.pair("overhaul")?,
            failure: (cs.f("failure_factor")?, cs.f("failure_time_s")?),
            valve_failure: cs.pair("valve_failure")?,
            cavitation_failure: cs.pair("cavitation_failure")?,
            oil_sample: cs.f("oil_sample")?,
            coolant_test: cs.f("coolant_test")?,
            fuel_price: cs.f("fuel_price")?,
            lost_output_per_joule: cs.f("lost_output_per_joule")?,
        };
        let out = Self {
            oil,
            filter,
            cac,
            turbo,
            injector,
            liner,
            bearing,
            valve,
            coolant,
            reference,
            oem,
            duties,
            cv,
            slow_step_s: p.scalar("integration", "slow_step_s")?,
            costs,
        };
        out.check()?;
        Ok(out)
    }

    fn check(&self) -> Result<(), WearError> {
        let positive = [
            ("oil.v_pan_m3", self.oil.v_pan_m3),
            ("oil.rho_kg_per_m3", self.oil.rho_kg_per_m3),
            ("oil.tbn_new", self.oil.tbn_new),
            ("oil.evap_tau_s", self.oil.evap_tau_s),
            ("oil.shear_tau_s", self.oil.shear_tau_s),
            ("air_filter.dust_capacity_kg", self.filter.dust_capacity_kg),
            ("cac.tau_s", self.cac.tau_s),
            ("turbo.tau_s", self.turbo.tau_s),
            ("injector.tau_s", self.injector.tau_s),
            ("liner.limit_m", self.liner.limit_m),
            ("liner.ref_load", self.liner.ref_load),
            ("valve.seat_width_m", self.valve.seat_width_m),
            ("coolant.cavitation_tau_s", self.coolant.cavitation_tau_s),
            ("integration.slow_step_s", self.slow_step_s),
        ];
        for (name, v) in positive {
            if !(v.is_finite() && v > 0.0) {
                return Err(WearError::Invalid(format!("{name} = {v} is not positive")));
            }
        }
        if self.oil.limit_tbn.partial_cmp(&self.oil.tbn_new) != Some(std::cmp::Ordering::Less) {
            return Err(WearError::Invalid(
                "oil.limit_tbn is not below the new TBN".into(),
            ));
        }
        if self.filter.dp_limit_pa.partial_cmp(&self.filter.dp_new_pa)
            != Some(std::cmp::Ordering::Greater)
        {
            return Err(WearError::Invalid(
                "air_filter.dp_limit_pa is not above dp_new_pa".into(),
            ));
        }
        Ok(())
    }

    /// The duty named `name` (`oem`, `c1`, `d2`).
    ///
    /// # Errors
    ///
    /// [`WearError::Duty`] for an unknown name.
    pub fn duty(&self, name: &str) -> Result<&Duty, WearError> {
        self.duties
            .iter()
            .find(|d| d.name == name)
            .ok_or_else(|| WearError::Duty(format!("no duty {name:?}")))
    }
}

impl Duty {
    /// Checks lengths, signs and that the time shares sum to one.
    ///
    /// # Errors
    ///
    /// [`WearError::Duty`] naming the defect.
    pub fn check(&self) -> Result<(), WearError> {
        let n = self.weight.len();
        if n == 0 || self.speed_rad_per_s.len() != n || self.torque_fraction.len() != n {
            return Err(WearError::Duty(format!(
                "{}: {} speeds, {} torque fractions, {} weights",
                self.name,
                self.speed_rad_per_s.len(),
                self.torque_fraction.len(),
                n
            )));
        }
        let sum: f64 = self.weight.iter().sum();
        if (sum - 1.0).abs() > 1e-9 || self.weight.iter().any(|w| *w < 0.0) {
            return Err(WearError::Duty(format!(
                "{}: weights sum to {sum}",
                self.name
            )));
        }
        if !(self.utilisation > 0.0 && self.utilisation <= 1.0) {
            return Err(WearError::Duty(format!(
                "{}: utilisation {} outside (0, 1]",
                self.name, self.utilisation
            )));
        }
        Ok(())
    }
}
