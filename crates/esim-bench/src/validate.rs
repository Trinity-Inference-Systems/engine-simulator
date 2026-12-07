//! Validation of Engine 1 against its published data with the thresholds of
//! `docs/validation.md`: every row says whether its quantity was a calibration target or is
//! held out.

use esim_ecu::control::Controller;
use esim_engine::description::{crank_parts, cylinder_params};
use esim_engine::{CrankMode, SteadyGuess};

use crate::calibrate::{motoring_guess, rated_guess};
use crate::controller::controller_params;
use crate::derive::{air_constraint_speeds, fuel_per_cycle_kg, full_load, rated};
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};
use crate::point::{Point, PointSpec, solve_continued};

/// Whether a compared quantity was fitted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// A calibration target: agreement is consistency, not validation.
    Calibration,
    /// Held out: a prediction.
    HeldOut,
    /// Reported with no threshold of `docs/validation.md`.
    Reported,
}

/// How a row's deviation is measured against its threshold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measure {
    /// Relative deviation, threshold as a fraction.
    Relative,
    /// Absolute deviation in the quantity's unit (K for temperatures).
    Absolute,
}

/// One row of the validation table.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// What is compared, with its operating point.
    pub quantity: String,
    /// The published value (SI).
    pub published: f64,
    /// The model's value (SI).
    pub model: f64,
    /// Relative or absolute deviation.
    pub measure: Measure,
    /// Unit of an absolute deviation ("K", "W").
    pub unit: &'static str,
    /// Threshold (fraction or absolute), `None` when only reported.
    pub threshold: Option<f64>,
    /// Calibration, held out or reported.
    pub role: Role,
}

impl Row {
    /// The deviation: `(model − published)/published` or `model − published`.
    #[must_use]
    pub fn deviation(&self) -> f64 {
        match self.measure {
            Measure::Relative => (self.model - self.published) / self.published,
            Measure::Absolute => self.model - self.published,
        }
    }

    /// True when the deviation is within the threshold (always true without one).
    #[must_use]
    pub fn passes(&self) -> bool {
        self.threshold.is_none_or(|t| self.deviation().abs() <= t)
    }
}

/// The steady points of a validation: the full-load table speeds (in table order) and the
/// motoring point at rated speed with the fan on the crank.
#[derive(Clone, Debug)]
pub struct Validation {
    /// Full-load points in table order.
    pub full_load: Vec<Point>,
    /// Motored at rated speed with the water pump on the crank and without the fan: the
    /// maker's friction power is "without anything connected to the engine including fan"
    /// (fact `rating.friction_power.definition`).
    pub motoring: Point,
    /// The comparison rows.
    pub rows: Vec<Row>,
}

/// Solves the validation points of `model` (calibrated) and builds the table.
///
/// # Errors
///
/// [`BenchError`] for a steady point that does not converge.
pub fn validate(model: &EngineModel) -> Result<Validation, BenchError> {
    let cond = model.conditions()?;
    let mut plant = model.plant(CrankMode::Speed, &cond)?;
    let n_cyl = model.s("cyl", "n_cyl")?;
    let r = rated(model)?;
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
    let table = full_load(model)?;
    let mut guess: Option<SteadyGuess> = Some(rated_guess(model, &ov)?);
    let mut points: Vec<Point> = Vec::with_capacity(table.len());
    let mut rated_solution: Option<SteadyGuess> = None;
    // The table runs from rated speed down, so each point starts from its neighbour.
    for &(w, tq, bsfc, _) in &table {
        let spec = PointSpec {
            omega_rad_per_s: w,
            q_fuel_kg: fuel_per_cycle_kg(bsfc, tq, n_cyl),
            fan_on_crank: false,
        };
        let from = points.last().map(|p| p.spec).zip(guess.clone());
        let (p, next) = solve_continued(
            &mut plant,
            &spec,
            guess.as_ref(),
            from.as_ref().map(|(s, g)| (s, g)),
        )?;
        if points.is_empty() {
            rated_solution = Some(next.clone());
        }
        guess = Some(next);
        points.push(p);
    }
    let spec = PointSpec {
        omega_rad_per_s: r.omega,
        q_fuel_kg: 0.0,
        fan_on_crank: false,
    };
    let rated_from = points.first().map(|p| p.spec).zip(rated_solution);
    let (mot, _) = solve_continued(
        &mut plant,
        &spec,
        Some(&motoring_guess(model, &ov)?),
        rated_from.as_ref().map(|(s, g)| (s, g)),
    )?;

    let mut rows = Vec::new();
    // The table's calibration flag covers the η_cal speeds and, where the smoke hypothesis
    // sizes the turbine (a set with a wastegate), its point; with the fixed turbocharger
    // that point is held out and the hypothesis is reported as a check.
    let air = air_constraint_speeds(model)?;
    let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
    for (p, &(w, tq, bsfc, cal)) in points.iter().zip(&table) {
        let rpm = (w * 30.0 / std::f64::consts::PI).round();
        let role = if cal {
            Role::Calibration
        } else {
            Role::HeldOut
        };
        if air.iter().any(|a| (a - w).abs() <= 1e-9 * w) {
            rows.push(Row {
                quantity: format!(
                    "smoke-limited fuel over published fuel {rpm} rpm (E16, at least 1)"
                ),
                published: 1.0,
                model: ctrl.smoke_fuel(p.p_im_pa, p.t_cac_out_k, w) / p.spec.q_fuel_kg,
                measure: Measure::Relative,
                unit: "1",
                threshold: None,
                role: if cal {
                    Role::Calibration
                } else {
                    Role::Reported
                },
            });
        }
        rows.push(Row {
            quantity: format!("torque {rpm} rpm"),
            published: tq,
            model: p.torque_n_m,
            measure: Measure::Relative,
            unit: "N m",
            threshold: Some(0.03),
            role,
        });
        // Fuel per cycle is prescribed from published BSFC * torque, so BSFC relative error
        // is algebraically the inverse of torque error. Keep BSFC visible as Reported rather
        // than double-counting it as a second independent held-out check.
        rows.push(Row {
            quantity: format!("BSFC {rpm} rpm"),
            published: bsfc,
            model: p.bsfc_kg_per_j,
            measure: Measure::Relative,
            unit: "kg/J",
            threshold: Some(0.04),
            role: Role::Reported,
        });
    }
    let rp = points
        .iter()
        .find(|p| (p.spec.omega_rad_per_s - r.omega).abs() < 1e-9 * r.omega)
        .ok_or_else(|| BenchError::Derivation("no rated point".into()))?;
    let rated_row =
        |q: &str, unit: &'static str, published: f64, model: f64, measure, threshold, role| Row {
            quantity: format!("{q} at rated"),
            published,
            model,
            measure,
            unit,
            threshold,
            role,
        };
    rows.push(rated_row(
        "intake air flow",
        "kg/s",
        r.w_air,
        rp.w_air_kg_per_s,
        Measure::Relative,
        Some(0.05),
        Role::Calibration,
    ));
    rows.push(rated_row(
        "boost (intake manifold pressure)",
        "Pa",
        r.p_im,
        rp.p_im_pa,
        Measure::Relative,
        Some(0.05),
        Role::Calibration,
    ));
    rows.push(rated_row(
        "heat rejection to coolant",
        "W",
        model.s("rated", "q_rej_w")?,
        rp.q_rej_w,
        Measure::Relative,
        Some(0.10),
        // The wall-heat level comes from the crank-angle level's Woschni wall heat, not
        // from this figure (crank-angle design, Section 8).
        Role::HeldOut,
    ));
    rows.push(rated_row(
        "compressor outlet temperature",
        "K",
        r.t_co,
        rp.t_co_k,
        Measure::Absolute,
        None,
        Role::Calibration,
    ));
    rows.push(rated_row(
        "exhaust temperature (turbine outlet)",
        "K",
        model.s("rated", "t_exh_k")?,
        rp.t_to_k,
        Measure::Absolute,
        Some(40.0),
        Role::HeldOut,
    ));
    // Friction power at the oil temperature of the published measurement (A41). This 2200 rpm
    // 22 kW point was used in model selection (`f2989ca`, switching from Torino slopes to
    // heavy-duty Chen-Flynn slopes calibrated on the 1800 rpm 13 kW sheet to resolve a -35 to
    // -45 % miss), so it is classified as `Role::Reported` (post-hoc check) rather than a
    // blind held-out target. The plant's own motored steady state is reported alongside.
    let stroke = cylinder_params(&model.params, "cyl")?.geometry.stroke_m;
    let (_, friction, _) = crank_parts(&model.params, "crank", stroke)?;
    let f_visc = friction
        .viscosity()
        .ok_or_else(|| BenchError::Derivation("friction is not Chen-Flynn".into()))?
        .factor(mot.t_oil_k);
    let p_mot_plant = -mot.torque_n_m * mot.spec.omega_rad_per_s;
    rows.push(rated_row(
        "friction power (motored, water pump, no fan, oil at A41)",
        "W",
        model.s("rated", "p_fric_w")?,
        p_mot_plant - mot.p_fric_w + mot.p_fric_w / f_visc,
        Measure::Relative,
        Some(0.10),
        Role::Reported,
    ));
    rows.push(rated_row(
        "friction power (motored, water pump, no fan, plant's motored oil temperature)",
        "W",
        model.s("rated", "p_fric_w")?,
        p_mot_plant,
        Measure::Relative,
        None,
        Role::Reported,
    ));
    let r_gas = model.gas.r_j_per_kg_k(rp.f_to);
    rows.push(rated_row(
        "exhaust volume flow",
        "m^3/s",
        model.s("rated", "vdot_exh_m3_per_s")?,
        rp.w_exh_kg_per_s * r_gas * rp.t_to_k / rp.p_to_pa,
        Measure::Relative,
        None,
        Role::HeldOut,
    ));
    rows.push(rated_row(
        "air-fuel ratio",
        "1",
        model.s("rated", "air_fuel_ratio")?,
        rp.w_air_kg_per_s / rp.mdot_fuel_kg_per_s,
        Measure::Relative,
        None,
        Role::Reported,
    ));
    rows.push(rated_row(
        "charge air cooler outlet temperature (published maximum)",
        "K",
        model.s("rated", "t_cac_out_max_k")?,
        rp.t_cac_out_k,
        Measure::Absolute,
        None,
        Role::Reported,
    ));
    rows.push(rated_row(
        "charge air cooler heat",
        "W",
        model.s("rated", "q_cac_w")?,
        rp.q_cac_w,
        Measure::Relative,
        None,
        Role::Reported,
    ));
    // Thermal balance sanity check: fuel energy not carried by brake power, coolant,
    // charge air cooler or exhaust. Its ±12 kW band (~100 % of the residual itself) is a
    // coarse energy-accounting check rather than a tight held-out target, so it is Reported.
    let w_exh_pub = r.w_air + r.w_fuel;
    let h = |t: f64| model.gas.h_j_per_kg(t, rp.f_to);
    let q_residual_pub = r.w_fuel * model.s("cyl", "lhv_j_per_kg")?
        - model.s("rated", "power_w")?
        - model.s("rated", "q_rej_w")?
        - model.s("rated", "q_cac_w")?
        - w_exh_pub * (h(model.s("rated", "t_exh_k")?) - h(cond.t_amb_k));
    rows.push(rated_row(
        "energy residual (surface and exhaust wall heat)",
        "W",
        q_residual_pub,
        rp.q_surf_w + rp.q_wa_w,
        Measure::Absolute,
        Some(12.0e3),
        Role::Reported,
    ));
    // Coolant temperature is regulated inside the thermostat opening band by construction,
    // so it is Reported rather than counted as a held-out prediction.
    let band = model.v("rated", "t_coolant_range_k")?;
    rows.push(rated_row(
        "coolant temperature (normal range midpoint)",
        "K",
        0.5 * (band[0] + band[1]),
        rp.t_coolant_k,
        Measure::Absolute,
        Some(0.5 * (band[1] - band[0])),
        Role::Reported,
    ));
    Ok(Validation {
        full_load: points,
        motoring: mot,
        rows,
    })
}
