//! Derived parameters that need the kernel's own equations: gas and coolant properties,
//! orifice areas from a pressure drop at a flow, exchanger design points, the manifold
//! wall's film conductance, and the turbocharger map scaling of the turbomachinery design
//! (section 10). Each returns its value with the derivation text written into the
//! calibration overlay.

use std::f64::consts::PI;

use esim_flow::{GasState, Orifice};
use esim_plant::{Coolant, OMEGA_ETA_RAD_PER_S_K05, effective_area_from_dp};
use esim_thermo::WorkingGas;

use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};

/// Temperature at which the coolant flow is converted to mass flow and capacity rate
/// (K): the thermostat's fully open temperature, as in the radiator sizing of the thermal
/// design (95 degC).
fn t_coolant_design_k(m: &EngineModel) -> Result<f64, BenchError> {
    m.s("thermal", "t_full_k")
}

/// Mass flow (kg/s) through an orifice of area 1 m^2 with discharge coefficient `cd`
/// from `(p_up, t_up)` to `p_down`, dry air.
fn unit_area_flow(
    gas: &WorkingGas,
    cd: f64,
    pi_lin: f64,
    p_up: f64,
    t_up: f64,
    p_down: f64,
    f: f64,
) -> Result<f64, BenchError> {
    let orf = Orifice::new(1.0, cd)
        .and_then(|o| o.with_pi_lin(pi_lin))
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let state = |p: f64, t: f64| GasState {
        p_pa: p,
        t_k: t,
        r_j_per_kg_k: gas.r_j_per_kg_k(f),
        gamma: gas.gamma(t, f),
    };
    Ok(orf.mass_flow_kg_per_s(&state(p_up, t_up), &state(p_down, t_up)))
}

/// The rated targets in SI that several derivations share.
#[derive(Clone, Copy, Debug)]
pub struct Rated {
    /// Rated speed (rad/s).
    pub omega: f64,
    /// Ambient pressure and temperature of the test conditions (Pa, K).
    pub p_amb: f64,
    /// Ambient temperature (K).
    pub t_amb: f64,
    /// Air mass flow from the volumetric air flow at the test conditions (A1) (kg/s).
    pub w_air: f64,
    /// Fuel flow at rated from the full-load table (kg/s).
    pub w_fuel: f64,
    /// Fuel per cylinder and cycle at rated (kg).
    pub q_fuel: f64,
    /// Intake manifold pressure (Pa).
    pub p_im: f64,
    /// Compressor outlet temperature (K).
    pub t_co: f64,
    /// Compressor inlet pressure: ambient less the test intake restriction (Pa).
    pub p_ci: f64,
    /// Compressor outlet pressure: manifold pressure plus the charge air cooler drop (Pa).
    pub p_co: f64,
}

/// Fuel per cylinder and cycle (kg) from torque and BSFC: `ṁ_f = BSFC · T ω` and
/// `q = 4π ṁ_f / (z ω)`, so `q = 4π · BSFC · T / z`.
#[must_use]
pub fn fuel_per_cycle_kg(bsfc_kg_per_j: f64, torque_n_m: f64, n_cyl: f64) -> f64 {
    4.0 * PI * bsfc_kg_per_j * torque_n_m / n_cyl
}

/// Whether the parameter set of `m` carries its own turbocharger map factors (`comp.s_w`:
/// a maker's map, fitted, with ranged transfer factors, engine 2 since the assumption audit)
/// instead of having them derived by the map scaling.
#[must_use]
pub fn carries_map_factors(m: &EngineModel) -> bool {
    m.params.leaf("comp", "s_w").is_ok()
}

/// Whether the smoke hypothesis (E16) is a calibration equation of `m`: an engine-1 type
/// parameter set (no `cal_points`) with a wastegate regulator, whose opening pressure takes
/// the rated boost and leaves the turbine flow factor to the smoke constraint. A fixed
/// turbocharger sizes the turbine on the rated boost; the hypothesis is then a check.
#[must_use]
pub fn smoke_sizes_turbine(m: &EngineModel) -> bool {
    !m.params.groups.contains_key("cal_points") && m.params.groups.contains_key("wg_reg")
}

/// The full-load table: speed (rad/s), torque (N m), BSFC (kg/J), calibration flag. Where
/// the smoke hypothesis sizes the turbine ([`smoke_sizes_turbine`]), its point is a
/// calibration point as well.
///
/// # Errors
///
/// As [`EngineModel::v`].
pub fn full_load(m: &EngineModel) -> Result<Vec<(f64, f64, f64, bool)>, BenchError> {
    let w = m.v("full_load", "omega_rad_per_s")?;
    let t = m.v("full_load", "torque_n_m")?;
    let b = m.v("full_load", "bsfc_kg_per_j")?;
    let c = m.v("full_load", "calibration")?;
    let a = if smoke_sizes_turbine(m) {
        m.v("full_load", "air_constraint")?
    } else {
        Vec::new()
    };
    Ok((0..w.len())
        .map(|i| {
            let cal = c[i] > 0.5 || a.get(i).is_some_and(|x| *x > 0.5);
            (w[i], t[i], b[i], cal)
        })
        .collect())
}

/// The full-load speeds (rad/s) whose published torque must be reachable at the smoke
/// limit (`full_load.air_constraint`, E16): the turbine flow factor is fitted there.
///
/// # Errors
///
/// As [`EngineModel::v`].
pub fn air_constraint_speeds(m: &EngineModel) -> Result<Vec<f64>, BenchError> {
    let w = m.v("full_load", "omega_rad_per_s")?;
    let a = m.v("full_load", "air_constraint")?;
    Ok(w.iter()
        .zip(&a)
        .filter(|(_, a)| **a > 0.5)
        .map(|(w, _)| *w)
        .collect())
}

/// The table the calibration fits on: `cal_points` (speed, torque, BSFC, calibration flag)
/// when the parameter set names its calibration points apart from the controller's
/// full-load curve (engine 2's rating codes), else the full-load table.
///
/// # Errors
///
/// As [`EngineModel::v`].
pub fn calibration_table(m: &EngineModel) -> Result<Vec<(f64, f64, f64, bool)>, BenchError> {
    if !m.params.groups.contains_key("cal_points") {
        return full_load(m);
    }
    let w = m.v("cal_points", "omega_rad_per_s")?;
    let t = m.v("cal_points", "torque_n_m")?;
    let b = m.v("cal_points", "bsfc_kg_per_j")?;
    let c = m.v("cal_points", "calibration")?;
    Ok((0..w.len())
        .map(|i| (w[i], t[i], b[i], c[i] > 0.5))
        .collect())
}

/// The smoke-constraint speeds (rad/s) of [`calibration_table`].
///
/// # Errors
///
/// As [`EngineModel::v`].
pub fn calibration_air_speeds(m: &EngineModel) -> Result<Vec<f64>, BenchError> {
    if !m.params.groups.contains_key("cal_points") {
        // Engine-1 type sets: the constraint speeds enter the calibration only where the
        // smoke hypothesis sizes the turbine.
        return if smoke_sizes_turbine(m) {
            air_constraint_speeds(m)
        } else {
            Ok(Vec::new())
        };
    }
    let w = m.v("cal_points", "omega_rad_per_s")?;
    let a = m.v("cal_points", "air_constraint")?;
    Ok(w.iter()
        .zip(&a)
        .filter(|(_, a)| **a > 0.5)
        .map(|(w, _)| *w)
        .collect())
}

/// The rated targets.
///
/// # Errors
///
/// As [`EngineModel::s`].
pub fn rated(m: &EngineModel) -> Result<Rated, BenchError> {
    let gas = &m.gas;
    let p_amb = m.s("conditions", "p_amb_pa")?;
    let t_amb = m.s("conditions", "t_amb_k")?;
    let rho = p_amb / (gas.r_j_per_kg_k(0.0) * t_amb);
    let omega = m.s("rated", "omega_rad_per_s")?;
    let table = full_load(m)?;
    let &(_, tq, bsfc, _) = table
        .iter()
        .find(|r| (r.0 - omega).abs() < 1e-9 * omega)
        .ok_or_else(|| BenchError::Derivation("rated speed not in the full-load table".into()))?;
    let n_cyl = m.s("cyl", "n_cyl")?;
    let w_fuel = bsfc * tq * omega;
    let p_im = m.s("rated", "p_im_pa")?;
    Ok(Rated {
        omega,
        p_amb,
        t_amb,
        w_air: rho * m.s("rated", "vdot_air_m3_per_s")?,
        w_fuel,
        q_fuel: fuel_per_cycle_kg(bsfc, tq, n_cyl),
        p_im,
        t_co: m.s("rated", "t_co_k")?,
        p_ci: p_amb - m.s("conditions", "dp_intake_pa")?,
        p_co: p_im + m.s("rated", "dp_cac_pa")?,
    })
}

/// The derived leaves that do not depend on the calibration: orifice areas of the air
/// filter and the charge air cooler, the charge air cooler and radiator design points,
/// fan, pump, coolant capacity, cooling-air specific heat, the manifold wall's film
/// conductance, the cylinder wall-heat reference flow and the turbocharger scaling except
/// the fitted factors.
///
/// # Errors
///
/// [`BenchError`] for a missing parameter or a property inversion that fails.
pub fn static_leaves(m: &EngineModel, out: &mut Overlay) -> Result<(), BenchError> {
    let gas = &m.gas;
    let r = rated(m)?;

    // Air filter: C_d A from the test intake restriction at the rated air flow; none where
    // the restriction is absent.
    if !AbsentRestrictions::of(m)?.intake {
        let cd = m.s("air_filter", "cd")?;
        let pi_lin = m.s("air_filter", "pi_lin")?;
        let w1 = unit_area_flow(gas, cd, pi_lin, r.p_amb, r.t_amb, r.p_ci, 0.0)?;
        out.set(
            "air_filter",
            "area_m2",
            r.w_air / w1,
            "derived",
            "orifice law inverted for the area that passes the rated air flow (air.intake_flow \
             at the test conditions, A1) with the test intake restriction \
             (rating.test_intake_restriction)",
        );
    }

    // Charge air cooler pressure drop: effective area (thermal design P1).
    let a_eff = effective_area_from_dp(r.w_air, r.p_co - r.p_im, r.p_im, r.t_co, gas, 0.0)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    out.set(
        "cac",
        "area_m2",
        a_eff / m.s("cac", "cd")?,
        "derived",
        "effective area for the rated drop (air.cac.pressure_drop.max, A9) at the rated air \
         flow into the intake manifold pressure, upstream at the compressor outlet temperature \
         (thermal design, Charge air cooler P1)",
    );

    // Charge air cooler design point (thermal design, Parameters for an engine with data
    // sheets).
    let q_cac = m.s("rated", "q_cac_w")?;
    let q_rej = m.s("rated", "q_rej_w")?;
    let h_in = gas.h_j_per_kg(r.t_co, 0.0);
    let h_out = h_in - q_cac / r.w_air;
    let t_out = gas
        .temperature_from_h(h_out, 0.0, r.t_co - 80.0)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let eps = (r.t_co - t_out) / (r.t_co - r.t_amb);
    let c_hot = r.w_air * (h_in - h_out) / (r.t_co - t_out);
    let c_air = (q_rej + q_cac) / m.s("cac_design", "cooling_air_dt_k")?;
    let cp_air = gas.cp_j_per_kg_k(r.t_amb, 0.0);
    out.set(
        "cac_hx",
        "eps",
        eps,
        "derived",
        "(T_in - T_out)/(T_in - T_amb) with h(T_out) = h(T_in) - Q_cac/W: compressor outlet \
         temperature, cooler heat rejection and air flow at rated (thermal design)",
    );
    out.set(
        "cac_hx",
        "c_hot_w_per_k",
        c_hot,
        "derived",
        "rated air flow x mean c_p over the cooler",
    );
    out.set(
        "cac_hx",
        "c_cold_w_per_k",
        c_air,
        "derived",
        "cooling-air capacity rate (Q_rej + Q_cac) / cooling-air temperature rise (A2)",
    );
    out.set(
        "cac_hx",
        "mdot_hot_ref_kg_per_s",
        r.w_air,
        "derived",
        "rated air flow (air.intake_flow at the test conditions, A1)",
    );
    out.set(
        "cac_hx",
        "mdot_cold_ref_kg_per_s",
        c_air / cp_air,
        "derived",
        "cooling-air capacity rate / c_p of air at ambient",
    );

    // Radiator, limit sized (A35) at the minimum air-to-boil ambient and the maximum top
    // tank temperature, thermostat fully open, rated heat rejection.
    let coolant = Coolant::new(m.s("thermal", "glycol_mass_percent")?)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let t_c = t_coolant_design_k(m)?;
    let vdot_c = m.s("rated", "vdot_coolant_m3_per_s")?;
    let mdot_c = vdot_c * coolant.rho_kg_per_m3(t_c);
    let c_cool = mdot_c * coolant.cp_j_per_kg_k(t_c);
    let t_boil = m.s("rated", "t_air_to_boil_k")?;
    let t_top = m.s("rated", "t_top_tank_max_k")?;
    let t_air_in = t_boil + q_cac / c_air;
    let duty = q_rej * m.s("thermal_design", "radiator_oversize")?;
    let eps_rad = duty / (t_top - t_air_in) / c_air.min(c_cool);
    out.set(
        "thermal",
        "rad_eps",
        eps_rad,
        "derived",
        "limit-sized radiator (A35): rated heat rejection at the minimum air-to-boil ambient \
         (cooling.air_to_boil.min) and the maximum top tank temperature (cooling.coolant_temp.max), \
         air inlet raised by the charge air cooler (A7)",
    );
    out.set(
        "thermal",
        "rad_c_hot_w_per_k",
        c_cool,
        "derived",
        "rated coolant flow (cooling.coolant_flow) x rho c_p of the coolant at 95 degC",
    );
    out.set(
        "thermal",
        "rad_c_cold_w_per_k",
        c_air,
        "derived",
        "cooling-air capacity rate of the charge air cooler (same cooling air, A2, A7)",
    );
    out.set(
        "thermal",
        "rad_mdot_hot_ref_kg_per_s",
        mdot_c,
        "derived",
        "rated coolant flow x coolant density at 95 degC",
    );
    out.set(
        "thermal",
        "rad_mdot_cold_ref_kg_per_s",
        c_air / cp_air,
        "derived",
        "cooling-air capacity rate / c_p of air at ambient",
    );
    out.set(
        "thermal",
        "cp_air_j_per_kg_k",
        cp_air,
        "derived",
        "c_p of dry air at the test ambient temperature",
    );
    let rho_amb = r.p_amb / (gas.r_j_per_kg_k(0.0) * r.t_amb);
    // The fan turns at the drive ratio times the engine speed (a ratio of 1 leaves the
    // quotient unchanged).
    let fan_omega_ref = m.s("thermal", "fan_omega_ref_rad_per_s")?;
    let fan_ratio = m.s("thermal", "fan_drive_ratio")?;
    let n_ratio = fan_omega_ref / (fan_ratio * r.omega);
    let fan_text = if fan_ratio == 1.0 {
        // The record text of the parameter sets with a direct-drive fan, unchanged.
        "cooling-air flow of the rated design point (A2) at the test density, scaled to the fan \
         reference speed 1800 rpm by the fan law (flow proportional to speed)"
            .to_string()
    } else {
        format!(
            "cooling-air flow of the rated design point (A2) at the test density, scaled to the fan \
             reference speed {:.0} rpm by the fan law (flow proportional to speed), the fan \
             turning at {fan_ratio} times the engine speed",
            fan_omega_ref * 30.0 / PI
        )
    };
    out.set(
        "thermal",
        "fan_vdot_ref_m3_per_s",
        c_air / cp_air / rho_amb * n_ratio,
        "derived",
        &fan_text,
    );
    out.set(
        "thermal",
        "fan_rho_ref_kg_per_m3",
        rho_amb,
        "derived",
        "dry air at the test conditions (rating.test_barometer, rating.test_air_temp)",
    );
    out.set(
        "thermal",
        "pump_mdot_ref_kg_per_s",
        mdot_c,
        "derived",
        "rated coolant flow x coolant density at 95 degC",
    );
    let t_90 = 363.15;
    out.set(
        "thermal",
        "c_coolant_j_per_k",
        coolant.rho_kg_per_m3(t_90)
            * coolant.cp_j_per_kg_k(t_90)
            * m.s("thermal", "coolant_volume_m3")?,
        "derived",
        "rho c_p of the coolant at 90 degC x coolant volume (used by the energy check only: the \
         coolant node holds its energy)",
    );

    // Exhaust manifold wall: Gnielinski with the Filonenko friction factor on the runner
    // at the rated exhaust flow (thermal design, Wall node on a control volume).
    let w_exh = r.w_air + r.w_fuel;
    let ha = gnielinski_wall_ha(m, w_exh)?;
    out.set(
        "wall_em",
        "ha_ref_w_per_k",
        ha,
        "derived",
        "Gnielinski with the Filonenko friction factor on the runner (A19) at the rated exhaust \
         flow, air transport properties at 750 K (A13) (thermal design, Wall node)",
    );
    out.set(
        "wall_em",
        "mdot_ref_kg_per_s",
        w_exh,
        "derived",
        "rated exhaust flow: air flow (A1) plus fuel flow from the full-load table at rated",
    );
    out.set(
        "cyl",
        "mdot_ref_kg_per_s",
        w_exh,
        "derived",
        "reference flow of the wall-heat scaling (W1): rated exhaust flow, air (A1) plus fuel",
    );

    // Turbocharger scaling (turbomachinery design, section 10): the target compressor
    // point at rated against the LiU base point (E1).
    let ts = turbo_scaling(m, r.w_air, r.t_amb, r.p_ci, r.p_co, 1.0)?;
    out.set(
        "comp",
        "s_w",
        ts.s_w,
        "derived",
        "corrected rated air flow over the LiU base point's (E1) (turbomachinery design 10, step 2)",
    );
    out.set(
        "comp",
        "s_pi",
        ts.s_pi,
        "derived",
        "(Pi_target - 1)/(Pi_base - 1): rated compressor pressure ratio from the intake manifold \
         pressure plus the cooler drop over ambient less the intake restriction (step 2)",
    );
    out.set(
        "comp",
        "s_n",
        ts.s_n,
        "derived",
        "1/sqrt(s_W), geometric similarity S1 (step 3)",
    );
    out.set(
        "comp",
        "duct_area_m2",
        ts.duct_area_m2,
        "derived",
        "duct of the scaled impeller diameter D2_b sqrt(s_W) (S1, E3)",
    );
    out.set(
        "turb",
        "s_n_t",
        ts.s_n,
        "derived",
        "the compressor's s_N on the common shaft (S1)",
    );
    out.set(
        "turb",
        "r_t_m",
        ts.r_t_m,
        "derived",
        "LiU tip radius x sqrt(s_W) (S1): blade speed ratio unchanged at scaled points",
    );
    out.set(
        "tc",
        "inertia_kg_m2",
        ts.inertia_kg_m2,
        "derived",
        "LiU J_tc x s_W^2.5 (S1, step 3)",
    );
    out.set(
        "tc",
        "omega_max_rad_per_s",
        ts.omega_max_rad_per_s,
        "derived",
        "scaled map maximum corrected speed (range check bound)",
    );
    // A parameter set that carries the map factors itself (`comp.s_w`: the maker's map of
    // the turbocharger, fitted, with ranged transfer factors) keeps them and its own wheel
    // sizes: the leaves above that would repeat them are dropped, and the duct and the
    // speed bound follow the unscaled impeller. The rotor inertia and the wastegate port
    // stay scaled from the LiU base turbocharger by the flow ratio `ts.s_w`, since neither
    // is printed for the turbocharger.
    if carries_map_factors(m) {
        out.leaves.retain(|l| {
            !matches!(
                (l.group.as_str(), l.key.as_str()),
                ("comp", "s_w" | "s_pi" | "s_n") | ("turb", "s_n_t" | "r_t_m")
            )
        });
        let d2 = m.s("comp", "d2_m")?;
        out.set(
            "comp",
            "duct_area_m2",
            PI * d2 * d2 / 4.0,
            "derived",
            "duct of the impeller diameter D2 of the maker's map (E3)",
        );
        out.set(
            "tc",
            "inertia_kg_m2",
            ts.inertia_kg_m2,
            "derived",
            "LiU J_tc x s_W^2.5 with s_W the corrected design flow over the LiU base point's \
             (E1): the rotor inertia is not printed for the turbocharger and stays scaled (S1)",
        );
        out.set(
            "tc",
            "omega_max_rad_per_s",
            m.s("comp", "omega_corr_max_rad_per_s")? * m.s("comp", "s_n")?,
            "derived",
            "highest corrected speed of the maker's map (range check bound)",
        );
    }
    // The bypass area of a turbocharger with a wastegate; a fixed turbocharger has no
    // `wg` group.
    if m.params.groups.contains_key("wg") {
        out.set(
            "wg",
            "area_m2",
            m.s("turbo_base", "a_wg_m2")? * ts.s_w * m.s("turbo_base", "wg_area_factor")?,
            "derived",
            "LiU wastegate area x s_W x the area factor (E14): the turbine housing and its bypass \
             port scaled with the compressor flow (S1)",
        );
    }
    if !m
        .params
        .groups
        .get("turb")
        .is_some_and(|g| g.leaves.contains_key("r0"))
    {
        let (r0, r0_ls) = form_z_r0(m)?;
        let note = if r0 == r0_ls {
            String::new()
        } else {
            format!(
                "; the least-squares optimum {r0_ls:.4} on (1.5, 2] is clamped to the design bound"
            )
        };
        out.set(
            "turb",
            "r0",
            r0,
            "derived",
            &format!(
                "upper zero of Form Z: least squares against LiU's Form Q over BSR 0.7-0.95 and \
                 0.8-1.2 x the base point's speed parameter, clamped to [1.55, 2] (turbomachinery \
                 design 6.3, E9){note}"
            ),
        );
    }
    Ok(())
}

/// Form Z fitted to LiU's Form Q (turbomachinery design 6.3): `η_max` and `BSR_opt` are
/// LiU's polynomials exactly; `r0` by least squares over BSR 0.7–0.95 on a grid of the
/// speed parameter 0.8–1.2 times the base point's (`turbo_base`), clamped to [1.55, 2].
/// Below `r0 = 1.5` the cubic's slope at the origin turns negative (no stall torque,
/// negative efficiency at low BSR), so the form cannot follow a narrower parabola.
/// Returns the clamped and the unclamped least-squares value.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing `turb` or `turbo_base` leaf.
pub fn form_z_r0(m: &EngineModel) -> Result<(f64, f64), BenchError> {
    let n2_b = m.s("turbo_base", "omega_rad_per_s")?
        / m.s("turbo_base", "t_em_k")?.sqrt()
        / OMEGA_ETA_RAD_PER_S_K05;
    let eta_c = [
        m.s("turb", "eta_max0")?,
        m.s("turb", "eta_max1")?,
        m.s("turb", "eta_max2")?,
    ];
    let bsr_c = [
        m.s("turb", "bsr_opt0")?,
        m.s("turb", "bsr_opt1")?,
        m.s("turb", "bsr_opt2")?,
    ];
    let c_max = [m.s("turbo_base", "c_max0")?, m.s("turbo_base", "c_max1")?];
    let sse = |r0: f64| {
        let c = (r0 - 2.0) / ((r0 - 1.0) * (r0 - 1.0));
        let (a, b) = (2.0 + c, -1.0 - 2.0 * c);
        let mut s = 0.0;
        for i in 0..7 {
            let n2 = n2_b * (0.8 + 0.4 * f64::from(i) / 6.0);
            let poly = |k: [f64; 3]| k[0] + k[1] * n2 + k[2] * n2 * n2;
            let (eta_max, bsr_opt) = (poly(eta_c), poly(bsr_c));
            let k_eta = -(c_max[0] + c_max[1] * n2);
            for j in 0..11 {
                let bsr = 0.7 + 0.25 * f64::from(j) / 10.0;
                let q = eta_max - k_eta * (bsr - bsr_opt) * (bsr - bsr_opt);
                let r = bsr / bsr_opt;
                let z = eta_max * r * (a + r * (b + c * r));
                s += (z - q) * (z - q);
            }
        }
        s
    };
    // Golden-section search for the least-squares r0 on (1.5, 2]; the sum of squares is
    // smooth and unimodal there in r0.
    let (mut lo, mut hi) = (1.5 + 1e-9, 2.0);
    let gr = (5.0_f64.sqrt() - 1.0) / 2.0;
    for _ in 0..100 {
        let x1 = hi - gr * (hi - lo);
        let x2 = lo + gr * (hi - lo);
        if sse(x1) < sse(x2) {
            hi = x2;
        } else {
            lo = x1;
        }
    }
    let r0_ls = 0.5 * (lo + hi);
    Ok((r0_ls.clamp(1.55, 2.0), r0_ls))
}

/// The test restrictions of a model that are absent: a test intake restriction or a test
/// back pressure of zero means that the element is not there, not an orifice of infinite
/// area. Absent elements leave the plant (see [`topology_without_absent`]): the compressor
/// draws from the ambient, the turbine and its bypass discharge to it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AbsentRestrictions {
    /// No test intake restriction: no air filter element and no compressor inlet volume.
    pub intake: bool,
    /// No test back pressure and no exhaust filter line: no exhaust restriction element
    /// and no turbine outlet volume.
    pub exhaust: bool,
}

/// The restriction ids and the volumes behind them that an absent test restriction
/// removes: the air filter `air_filter` from the ambient to the compressor inlet `ci`, the
/// exhaust restriction `exhaust` from the turbine outlet `to` to the ambient.
const AIR_FILTER: (&str, &str) = ("air_filter", "ci");
const EXHAUST: (&str, &str) = ("exhaust", "to");

impl AbsentRestrictions {
    /// The absent test restrictions of `m`.
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a missing leaf.
    pub fn of(m: &EngineModel) -> Result<Self, BenchError> {
        // A parameter set without the test-condition leaves (the DT 466 sizes its
        // restrictions from its own design drops) derives no test restriction.
        if m.params.leaf("conditions", "dp_intake_pa").is_err() {
            return Ok(Self::default());
        }
        Ok(Self {
            intake: m.s("conditions", "dp_intake_pa")? == 0.0,
            exhaust: m.s("conditions", "dp_exhaust_pa")? == 0.0
                && !m.params.groups.contains_key("dpf"),
        })
    }

    /// Whether any test restriction is absent.
    #[must_use]
    pub fn any(&self) -> bool {
        self.intake || self.exhaust
    }
}

/// The topology of `m` without its absent test restrictions ([`AbsentRestrictions`]): the
/// restriction is deleted together with the volume on the engine side of it, and every
/// port of another element that named that volume names the ambient boundary instead.
/// With no absent restriction the topology text is returned unchanged.
///
/// # Errors
///
/// [`BenchError::Derivation`] for a topology that is not valid TOML or whose absent
/// restriction does not join the expected volume to a boundary.
pub fn topology_without_absent(m: &EngineModel) -> Result<String, BenchError> {
    let absent = AbsentRestrictions::of(m)?;
    if !absent.any() {
        return Ok(m.topology.clone());
    }
    let bad = |what: String| BenchError::Derivation(format!("absent test restriction: {what}"));
    let mut doc: toml::Table = m
        .topology
        .parse()
        .map_err(|e: toml::de::Error| bad(e.to_string()))?;
    let removed = [(absent.intake, AIR_FILTER), (absent.exhaust, EXHAUST)];
    for (id, volume) in removed.iter().filter(|r| r.0).map(|r| r.1) {
        let restrictions = doc
            .get_mut("restriction")
            .and_then(toml::Value::as_array_mut)
            .ok_or_else(|| bad("no restrictions".into()))?;
        let at = restrictions
            .iter()
            .position(|r| r.get("id").and_then(toml::Value::as_str) == Some(id))
            .ok_or_else(|| bad(format!("no restriction {id}")))?;
        let r = restrictions.remove(at);
        let ends = [r.get("from"), r.get("to")].map(|v| v.and_then(toml::Value::as_str));
        let boundary = match ends {
            [Some(a), Some(b)] if b == volume => a.to_string(),
            [Some(a), Some(b)] if a == volume => b.to_string(),
            _ => return Err(bad(format!("{id} does not join volume {volume}"))),
        };
        let volumes = doc
            .get_mut("volume")
            .and_then(toml::Value::as_array_mut)
            .ok_or_else(|| bad("no volumes".into()))?;
        volumes.retain(|v| v.get("id").and_then(toml::Value::as_str) != Some(volume));
        // Every port naming the removed volume names the boundary instead.
        for (_, list) in doc.iter_mut() {
            for element in list.as_array_mut().into_iter().flatten() {
                rename_ports(element, volume, &boundary);
            }
        }
    }
    toml::to_string(&doc).map_err(|e| bad(e.to_string()))
}

/// Renames the port `from` to `to` in the port fields of a topology element and its
/// sub-tables (a regulator's sensed and reference nodes).
fn rename_ports(element: &mut toml::Value, from: &str, to: &str) {
    let Some(t) = element.as_table_mut() else {
        return;
    };
    for (key, v) in t.iter_mut() {
        match v {
            toml::Value::String(s)
                if s == from
                    && matches!(
                        key.as_str(),
                        "from" | "to" | "intake" | "exhaust" | "sense" | "reference"
                    ) =>
            {
                *s = to.to_string();
            }
            toml::Value::Table(_) => rename_ports(v, from, to),
            _ => {}
        }
    }
}

/// The exhaust restriction's area for the test back pressure (rating.test_exhaust_backpressure)
/// at exhaust flow `w_exh` (kg/s) and turbine outlet temperature `t_to` (K), burned
/// fraction `f`; `None` where the test back pressure is zero and the element is absent
/// ([`AbsentRestrictions`]).
///
/// With an exhaust filter and throttle in the line ([`ExhaustLine`]), the exhaust
/// restriction is the tailpipe after them and takes the part of the test back pressure they
/// leave.
///
/// # Errors
///
/// As the orifice construction.
pub fn exhaust_area(
    m: &EngineModel,
    w_exh: f64,
    t_to: f64,
    f: f64,
) -> Result<Option<f64>, BenchError> {
    if AbsentRestrictions::of(m)?.exhaust {
        return Ok(None);
    }
    let p_amb = m.s("conditions", "p_amb_pa")?;
    let dp = match ExhaustLine::of(m)? {
        Some(line) => line.dp_tail_pa,
        None => m.s("conditions", "dp_exhaust_pa")?,
    };
    let w1 = unit_area_flow(
        &m.gas,
        m.s("exhaust", "cd")?,
        m.s("exhaust", "pi_lin")?,
        p_amb + dp,
        t_to,
        p_amb,
        f,
    )?;
    Ok(Some(w_exh / w1))
}

/// The rated pressure drops of an exhaust line with an exhaust throttle (`exh_throttle`)
/// and an exhaust filter (`dpf`) before the tailpipe (`exhaust`), the IT4 variant's
/// (assumptions I2, I3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExhaustLine {
    /// Clean exhaust filter drop at the rated exhaust flow (Pa).
    pub dp_filter_pa: f64,
    /// Open exhaust throttle drop at the rated exhaust flow (Pa).
    pub dp_throttle_pa: f64,
    /// Tailpipe drop (Pa): the test back pressure, plus the filter drop where the test back
    /// pressure excludes it, less the filter and throttle drops.
    pub dp_tail_pa: f64,
}

impl ExhaustLine {
    /// The line of `m`, or `None` for a model without an exhaust filter group.
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a missing leaf, or a tailpipe drop that is not positive.
    pub fn of(m: &EngineModel) -> Result<Option<Self>, BenchError> {
        if !m.params.groups.contains_key("dpf") {
            return Ok(None);
        }
        let dp_test = m.s("conditions", "dp_exhaust_pa")?;
        let dp_filter = m.s("rated", "dp_filter_clean_pa")?;
        let dp_throttle = m.s("exhaust_design", "dp_throttle_open_pa")?;
        let share = m.s("exhaust_design", "filter_in_test_backpressure")?;
        let dp_tail = dp_test + (1.0 - share) * dp_filter - dp_filter - dp_throttle;
        if dp_tail <= 0.0 {
            return Err(BenchError::Derivation(format!(
                "exhaust line: no tailpipe drop left ({dp_tail:.0} Pa)"
            )));
        }
        Ok(Some(Self {
            dp_filter_pa: dp_filter,
            dp_throttle_pa: dp_throttle,
            dp_tail_pa: dp_tail,
        }))
    }
}

/// Writes the exhaust throttle and exhaust filter areas of an [`ExhaustLine`] for exhaust
/// flow `w_exh` (kg/s) at turbine outlet temperature `t_to` (K), burned fraction `f`, and
/// returns the filter area (m^2); `None` without a line. Both restrictions are taken at the
/// turbine outlet temperature (the curves allow at most a 30 K drop to the filter).
///
/// # Errors
///
/// As [`ExhaustLine::of`] and the orifice construction.
pub fn exhaust_line_leaves(
    m: &EngineModel,
    out: &mut Overlay,
    w_exh: f64,
    t_to: f64,
    f: f64,
) -> Result<Option<f64>, BenchError> {
    let Some(line) = ExhaustLine::of(m)? else {
        return Ok(None);
    };
    let p_amb = m.s("conditions", "p_amb_pa")?;
    let p_fo = p_amb + line.dp_tail_pa;
    let p_tt = p_fo + line.dp_filter_pa;
    let area = |group: &str, p_up: f64, p_down: f64| -> Result<f64, BenchError> {
        let w1 = unit_area_flow(
            &m.gas,
            m.s(group, "cd")?,
            m.s(group, "pi_lin")?,
            p_up,
            t_to,
            p_down,
            f,
        )?;
        Ok(w_exh / w1)
    };
    let a_dpf = area("dpf", p_tt, p_fo)?;
    out.set(
        "dpf",
        "area_m2",
        a_dpf,
        "derived",
        "orifice law inverted for the area that passes the rated exhaust flow with the clean \
         exhaust filter drop (aftertreatment.exhaust_filter.pressure_drop_clean) into the \
         tailpipe pressure, at the turbine outlet temperature (I2)",
    );
    out.set(
        "exh_throttle",
        "area_m2",
        area("exh_throttle", p_tt + line.dp_throttle_pa, p_tt)?,
        "derived",
        "orifice law inverted for the area that passes the rated exhaust flow with the open \
         throttle drop (I3) into the filter inlet pressure",
    );
    Ok(Some(a_dpf))
}

/// Writes the EGR cooler design point of a model with an `egr_hx` group whose leaves the
/// parameter build leaves to the calibration (the IT4 variant, I10): the reference EGR flow
/// is the rated full-load EGR mass flow `W_air * f_rated / (1 - f_rated)` (falling back to
/// 0.1 of the rated air flow when full-load EGR is zero) at the published exhaust
/// temperature, and the coolant flow is the stated fraction of the rated pump flow. Nothing
/// without the group or with its design point already set.
///
/// # Errors
///
/// [`BenchError`] for a missing leaf or a coolant property that fails.
pub fn egr_cooler_leaves(m: &EngineModel, out: &mut Overlay) -> Result<(), BenchError> {
    let Some(g) = m.params.groups.get("egr_hx") else {
        return Ok(());
    };
    if g.leaves.contains_key("eps") {
        return Ok(());
    }
    let r = rated(m)?;
    let coolant = Coolant::new(m.s("thermal", "glycol_mass_percent")?)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let t_c = t_coolant_design_k(m)?;
    let mdot_c = m.s("rated", "vdot_coolant_m3_per_s")? * coolant.rho_kg_per_m3(t_c);
    let m_egr_c = m.s("egr_design", "coolant_fraction")? * mdot_c;
    let f_rated = m.s("egr_design", "fraction_rated").unwrap_or(0.0);
    let (w_egr, flow_desc) = if f_rated > 0.0 && f_rated < 1.0 {
        (
            r.w_air * f_rated / (1.0 - f_rated),
            "rated full-load EGR flow W_air * f_rated / (1 - f_rated) (I6)",
        )
    } else {
        (0.1 * r.w_air, "0.1 x rated air flow")
    };
    let t_exh = m.s("rated", "t_exh_k")?;
    let f_exh = ((1.0 + m.gas.afr_stoich()) * r.w_fuel / (r.w_air + r.w_fuel)).clamp(0.0, 1.0);
    out.set(
        "egr_hx",
        "eps",
        m.s("egr_design", "eps")?,
        "derived",
        "the design effectiveness I10",
    );
    out.set(
        "egr_hx",
        "c_hot_w_per_k",
        w_egr * m.gas.cp_j_per_kg_k(t_exh, f_exh),
        "derived",
        &format!(
            "reference EGR flow ({flow_desc}) x c_p of exhaust at the published exhaust \
             temperature"
        ),
    );
    out.set(
        "egr_hx",
        "mdot_hot_ref_kg_per_s",
        w_egr,
        "derived",
        &format!("reference EGR flow: {flow_desc}"),
    );
    out.set(
        "egr_hx",
        "mdot_cold_ref_kg_per_s",
        m_egr_c,
        "derived",
        "coolant fraction I10 x rated pump flow",
    );
    out.set(
        "egr_hx",
        "c_cold_w_per_k",
        m_egr_c * coolant.cp_j_per_kg_k(t_c),
        "derived",
        "coolant flow through the cooler x c_p",
    );
    Ok(())
}

/// Gnielinski film conductance `(hA)_ref` (W/K) with the Filonenko friction factor on the
/// exhaust manifold runner (`manifold_design`) at mass flow `w_kg_per_s` (kg/s) and air
/// transport properties at 750 K (A13).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing `manifold_design` leaf.
pub fn gnielinski_wall_ha(m: &EngineModel, w_kg_per_s: f64) -> Result<f64, BenchError> {
    let d = m.s("manifold_design", "d_m")?;
    let l = m.s("manifold_design", "l_m")?;
    let mu = m.s("manifold_design", "mu_pa_s")?;
    let k = m.s("manifold_design", "k_w_per_m_k")?;
    let re = 4.0 * w_kg_per_s / (PI * d * mu);
    let f = (0.790 * re.ln() - 1.64).powi(-2);
    let pr = m.gas.cp_j_per_kg_k(750.0, 0.0) * mu / k;
    let nu = (f / 8.0) * (re - 1000.0) * pr
        / (1.0 + 12.7 * (f / 8.0).sqrt() * (pr.powf(2.0 / 3.0) - 1.0));
    Ok(nu * k / d * PI * d * l)
}

/// Geometrically similar turbocharger scaling factors derived from a target compressor
/// point against the LiU base point (`turbo_base`, turbomachinery design Section 10).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurboScale {
    /// Flow scale `s_W`.
    pub s_w: f64,
    /// Pressure-ratio scale `s_Pi`.
    pub s_pi: f64,
    /// Speed scale `s_N = 1 / sqrt(s_W)`.
    pub s_n: f64,
    /// Compressor duct area from scaled impeller diameter (m^2).
    pub duct_area_m2: f64,
    /// Scaled turbine tip radius (m).
    pub r_t_m: f64,
    /// Scaled shaft inertia `J_tc * s_W^2.5` (kg m^2).
    pub inertia_kg_m2: f64,
    /// Scaled maximum corrected shaft speed (rad/s).
    pub omega_max_rad_per_s: f64,
}

/// Computes [`TurboScale`] for target air flow `w_air` (kg/s), compressor inlet `(t_ci, p_ci)`
/// and outlet pressure `p_co` (Pa), multiplied by `flow_match` (`1.0` for Engines 1–2,
/// `turbo_base.flow_match` for Engine 3).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing `comp` or `turbo_base` leaf.
pub fn turbo_scaling(
    m: &EngineModel,
    w_air: f64,
    t_ci: f64,
    p_ci: f64,
    p_co: f64,
    flow_match: f64,
) -> Result<TurboScale, BenchError> {
    let t_ref = m.s("comp", "t_ref_k")?;
    let p_ref = m.s("comp", "p_ref_pa")?;
    let w_b = m.s("turbo_base", "w_kg_per_s")?;
    let p1_b = m.s("turbo_base", "p_amb_pa")?;
    let t1_b = m.s("turbo_base", "t_amb_k")?;
    let wc_b = w_b * (t1_b / t_ref).sqrt() / (p1_b / p_ref);
    let pi_b = m.s("turbo_base", "p_out_pa")? / p1_b;
    let wc_t = w_air * (t_ci / t_ref).sqrt() / (p_ci / p_ref);
    let pi_t = p_co / p_ci;
    let s_w = if flow_match == 1.0 {
        wc_t / wc_b
    } else {
        flow_match * wc_t / wc_b
    };
    let s_pi = (pi_t - 1.0) / (pi_b - 1.0);
    let s_d = s_w.sqrt();
    let s_n = 1.0 / s_d;
    let d2 = m.s("comp", "d2_m")? * s_d;
    Ok(TurboScale {
        s_w,
        s_pi,
        s_n,
        duct_area_m2: PI * d2 * d2 / 4.0,
        r_t_m: m.s("turbo_base", "r_t_m")? * s_d,
        inertia_kg_m2: m.s("turbo_base", "j_kg_m2")? * s_w.powf(2.5),
        omega_max_rad_per_s: m.s("comp", "omega_corr_max_rad_per_s")? * s_n,
    })
}

/// Metal-to-coolant and oil-to-coolant thermal conductances `(g_mc, g_oc)` (W/K) at rated
/// state `p` (assumption A29).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing `thermal` or `thermal_design` leaf.
pub fn thermal_conductances(
    m: &EngineModel,
    p: &crate::point::Point,
) -> Result<(f64, f64), BenchError> {
    let x_pc = m.s("thermal", "x_pc")?;
    let x_fo = m.s("thermal", "x_fo")?;
    let dt_metal = m.s("thermal_design", "dt_metal_k")?;
    let dt_oil = m.s("thermal_design", "dt_oil_k")?;
    let g_mc = ((1.0 - x_pc) * p.q_wall_w + (1.0 - x_fo) * p.p_fric_w - p.q_surf_w) / dt_metal;
    let g_oc = (x_pc * p.q_wall_w + x_fo * p.p_fric_w + p.p_bearing_w) / dt_oil;
    Ok((g_mc, g_oc))
}

/// Least-squares pumping map `(c_p0_pa, c_i, c_e)` from crank-angle points `(p, ca_p)`.
/// When `use_f_im` is true, intake density uses `p.f_im`; otherwise dry air (`0.0`).
#[must_use]
pub fn fit_pumping_map<'a>(
    gas: &WorkingGas,
    geo: &esim_plant::Geometry,
    bank: &esim_cycle::Bank,
    pts: impl Iterator<Item = (&'a crate::point::Point, &'a crate::ca::CaPoint)>,
    use_f_im: bool,
) -> (f64, f64, f64) {
    let iv = bank.intake_valve();
    let ev = bank.exhaust_valve();
    let r_v = (iv.area_at_lift_m2(iv.l_max_m()) / ev.area_at_lift_m2(ev.l_max_m())).powi(2);
    let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (p, c) in pts {
        let c_m = geo.mean_piston_speed(p.spec.omega_rad_per_s * 30.0 / PI);
        let f_in = if use_f_im { p.f_im } else { 0.0 };
        let rho_im = p.p_im_pa / (gas.r_j_per_kg_k(f_in) * p.t_im_k);
        let rho_em = p.p_em_pa / (gas.r_j_per_kg_k(p.f_to) * p.t_em_k);
        let g = c_m * c_m * (rho_im + r_v * rho_em);
        let y = c.pmep_pa - (p.p_em_pa - p.p_im_pa);
        a11 += 1.0;
        a12 += g;
        a22 += g * g;
        b1 += y;
        b2 += g * y;
    }
    let det = a11 * a22 - a12 * a12;
    let c_p0 = (a22 * b1 - a12 * b2) / det;
    let c_i = (a11 * b2 - a12 * b1) / det;
    (c_p0, c_i, r_v * c_i)
}

/// Least-squares constant-volume combustion fraction `x_cv` from crank-angle peak pressures.
#[must_use]
pub fn fit_peak_x_cv<'a>(
    geo: &esim_plant::Geometry,
    n_c: f64,
    x_cv_old: f64,
    pts: impl Iterator<Item = (&'a crate::point::Point, &'a crate::ca::CaPoint)>,
) -> f64 {
    let (mut num, mut den) = (0.0, 0.0);
    for (p, c) in pts {
        let p_mot = p.p_im_pa * geo.r_c.powf(n_c);
        num += (c.p_max_pa - p_mot) * (p.p_max_pa - p_mot);
        den += (p.p_max_pa - p_mot) * (p.p_max_pa - p_mot);
    }
    x_cv_old * num / den
}

/// Relative least-squares wall-heat conductance level `(hA)_ref` (W/K) for fixed shape
/// `(wall_exponent, theta_g)` over `(mdot_ratio, t_im - t_metal, dt_ad, ca_q_wall)` tuples.
#[must_use]
pub fn fit_wall_heat_level(xs_w: &[(f64, f64, f64, f64)], wall_exponent: f64, theta_g: f64) -> f64 {
    let (num, den) = xs_w.iter().fold((0.0, 0.0), |(n, d), x| {
        let s = esim_plant::wall_flow_factor(x.0, wall_exponent) * (x.1 + theta_g * x.2);
        let r = s / x.3;
        (n + r, d + r * r)
    });
    if den > 0.0 { num / den } else { 0.0 }
}

/// Relative least-squares grid search for mean-value cylinder wall heat
/// `(wall_exponent, theta_g, ha_ref_w_per_k)` over `(mdot_ratio, t_im - t_metal, dt_ad,
/// ca_q_wall)` tuples, with `wall_exponent` bounded by the turbulent convective ceiling
/// `0.8` (K13) and `(hA)_ref` fitted by relative least squares so low-speed and part-load
/// states carry the same relative weight as rated.
#[must_use]
pub fn fit_wall_heat_map(
    xs_w: &[(f64, f64, f64, f64)],
    default_shape: (f64, f64),
) -> (f64, f64, f64) {
    let shape = |e: f64, th: f64, x: &(f64, f64, f64, f64)| {
        esim_plant::wall_flow_factor(x.0, e) * (x.1 + th * x.2)
    };
    let level = |e: f64, th: f64| fit_wall_heat_level(xs_w, e, th);
    let sse = |e: f64, th: f64| {
        let h = level(e, th);
        xs_w.iter()
            .map(|x| (h * shape(e, th, x) / x.3 - 1.0).powi(2))
            .sum::<f64>()
    };
    let mut best = (
        default_shape.0.clamp(0.5, 0.8),
        default_shape.1.clamp(0.3, 1.0),
        f64::INFINITY,
    );
    for ie in 100..=160 {
        for it in 60..=200 {
            let (e, th) = (f64::from(ie) * 5.0e-3, f64::from(it) * 5.0e-3);
            let v = sse(e, th);
            if v < best.2 {
                best = (e, th, v);
            }
        }
    }
    // Smooth local refinement around the coarse grid optimum so tiny iterate changes do
    // not flip discrete 0.005 grid cells and stall fixed-point calibration.
    let mut step = 2.5e-3;
    for _ in 0..32 {
        let mut improved = false;
        for (de, dt) in [
            (step, 0.0),
            (-step, 0.0),
            (0.0, step),
            (0.0, -step),
            (step, step),
            (step, -step),
            (-step, step),
            (-step, -step),
        ] {
            let e = (best.0 + de).clamp(0.5, 0.8);
            let th = (best.1 + dt).clamp(0.3, 1.0);
            let v = sse(e, th);
            if v < best.2 {
                best = (e, th, v);
                improved = true;
            }
        }
        if !improved {
            step *= 0.5;
        }
    }
    (best.0, best.1, level(best.0, best.1))
}
