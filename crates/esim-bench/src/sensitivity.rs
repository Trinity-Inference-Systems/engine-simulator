//! One-at-a-time sensitivity of the held-out results to the main assumptions: each
//! variation changes one assumption in the base parameter set to an end of its audited
//! range, recalibrates (the calibration absorbs what it can), and validates again. Volumes
//! and inertia leave every steady result unchanged by construction; their effect shows in
//! transients, so for them the governor's speed dip after the 45 % load step is reported
//! as well. One variation is a named alternative configuration: the turbocharger with a
//! wastegate (E17), kept because the fact that the fitted turbocharger has none rests on a
//! chain of evidence. Another replaces the analytic valve lift shape by a sibling engine's
//! lift curve (C2), the input of a cycle simulation of the 4-valve 4045 read from a figure,
//! not a measurement of this engine.

use esim_engine::ParameterSet;

use crate::calibrate::{CalibrationOptions, calibrate};
use crate::duty::{Cycle, run_cycle};
use crate::error::BenchError;
use crate::model::{EngineModel, variant_dir};
use crate::validate::{Role, validate};

/// The sibling's valve lift curves (C2 alternative): the 4-valve 4045's intake and exhaust
/// lift against crank angle, read from a figure of a cycle-simulation thesis
/// (`zheng-2009-tamu-msc-biodiesel-cycle-simulation-jd4045` p.28).
const SIBLING_LIFT: &str =
    "../../data/reference/zheng-2009-tamu-msc-biodiesel-cycle-simulation-jd4045/valve_lift.toml";

/// Samples of a lift shape derived from the sibling's curve.
const LIFT_SHAPE_SAMPLES: usize = esim_cycle::LIFT_SHAPE_MAX_POINTS;

/// The lift shape of one event of the sibling's curve (`section` "intake" or "exhaust"):
/// the drawn curve from its first to its last point (ramps included), its crank angle
/// mapped onto `[0, 1]` and resampled at [`LIFT_SHAPE_SAMPLES`] equal fractions by linear
/// interpolation between the drawn points (spaced about 2 deg), then divided by its
/// largest sample. The valve model stretches it over this engine's open duration and
/// scales it to this engine's peak lift, the way the analytic shape is placed.
fn sibling_lift_shape(doc: &toml::Table, section: &str) -> Result<Vec<f64>, BenchError> {
    let bad = |what: &str| BenchError::Io(format!("{SIBLING_LIFT}: [{section}] {what}"));
    let points = doc
        .get(section)
        .and_then(|s| s.get("points"))
        .and_then(toml::Value::as_array)
        .ok_or_else(|| bad("has no points"))?;
    let xy: Vec<(f64, f64)> = points
        .iter()
        .map(|p| {
            let num = |i: usize| {
                p.get(i)
                    .and_then(|v| v.as_float().or_else(|| v.as_integer().map(|n| n as f64)))
            };
            num(0)
                .zip(num(1))
                .ok_or_else(|| bad("point is not two numbers"))
        })
        .collect::<Result<_, _>>()?;
    if xy.len() < 3 || xy.windows(2).any(|w| w[1].0 <= w[0].0) {
        return Err(bad("crank angles are not increasing"));
    }
    let (t0, t1) = (xy[0].0, xy[xy.len() - 1].0);
    let mut s: Vec<f64> = (0..LIFT_SHAPE_SAMPLES)
        .map(|k| {
            let t = if k == LIFT_SHAPE_SAMPLES - 1 {
                t1
            } else {
                t0 + (t1 - t0) * k as f64 / (LIFT_SHAPE_SAMPLES - 1) as f64
            };
            let j = xy.partition_point(|p| p.0 <= t).clamp(1, xy.len() - 1);
            let ((a, la), (b, lb)) = (xy[j - 1], xy[j]);
            la + (lb - la) * (t - a) / (b - a)
        })
        .collect();
    let (first, last) = (s[0], s[LIFT_SHAPE_SAMPLES - 1]);
    if first != 0.0 || last != 0.0 {
        return Err(bad("drawn curve does not start and end at zero lift"));
    }
    let peak = s.iter().copied().fold(0.0, f64::max);
    s.iter_mut().for_each(|v| *v /= peak);
    Ok(s)
}

/// Sets the crank-angle level's intake and exhaust lift shapes (`ca.iv_lift_shape`,
/// `ca.ev_lift_shape`) to the sibling's curves (C2 alternative).
fn sibling_lift(p: &mut ParameterSet) -> Result<(), BenchError> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(SIBLING_LIFT);
    let text = std::fs::read_to_string(&path)
        .map_err(|e| BenchError::Io(format!("{}: {e}", path.display())))?;
    let doc: toml::Table = text
        .parse()
        .map_err(|e| BenchError::Io(format!("{}: {e}", path.display())))?;
    let note = "sibling's lift curve (C2 alternative): a 4-valve 4045's cycle-simulation input \
                read from a figure [zheng-2009-tamu-msc-biodiesel-cycle-simulation-jd4045 p.28]";
    for (key, section) in [("iv_lift_shape", "intake"), ("ev_lift_shape", "exhaust")] {
        p.insert_vector(
            "ca",
            key,
            sibling_lift_shape(&doc, section)?,
            "assumed",
            note,
        )?;
    }
    Ok(())
}

/// The wastegated alternative's file tag (`<variant>.alt-wastegated.*`).
pub const ALT_WASTEGATED: &str = "alt-wastegated";

/// One variation: the assumption id, a label and how it changes the base parameters.
pub struct Variation {
    /// Assumption id (`assumptions.toml`), a fact key's short name, or "nominal".
    pub id: &'static str,
    /// What changes.
    pub label: &'static str,
    /// The change.
    pub apply: fn(&mut ParameterSet) -> Result<(), BenchError>,
    /// Whether to run the load-step cycle for the transient metric.
    pub transient: bool,
    /// A named alternative configuration merged before `apply` (topology and groups).
    pub alternative: Option<&'static str>,
}

fn scale(p: &mut ParameterSet, group: &str, key: &str, f: f64) -> Result<(), BenchError> {
    let v = p.scalar(group, key)?;
    p.set_scalar(group, key, v * f)?;
    Ok(())
}

fn set(p: &mut ParameterSet, group: &str, key: &str, v: f64) -> Result<(), BenchError> {
    Ok(p.set_scalar(group, key, v)?)
}

fn volumes(p: &mut ParameterSet, f: f64) -> Result<(), BenchError> {
    for v in ["vol_ci", "vol_co", "vol_im", "vol_em", "vol_to"] {
        scale(p, v, "v_m3", f)?;
    }
    Ok(())
}

fn emissivity(p: &mut ParameterSet, e: f64) -> Result<(), BenchError> {
    set(p, "thermal", "emissivity", e)?;
    set(p, "wall_em", "emissivity", e)
}

/// The variations of the study, nominal first. Values are the ends of the ranges in
/// `assumptions.toml` (for a fact with listed options, the ends of the options).
#[must_use]
pub fn variations() -> Vec<Variation> {
    let v = |id, label, apply: fn(&mut ParameterSet) -> Result<(), BenchError>| Variation {
        id,
        label,
        apply,
        transient: false,
        alternative: None,
    };
    let t = |id, label, apply: fn(&mut ParameterSet) -> Result<(), BenchError>| Variation {
        id,
        label,
        apply,
        transient: true,
        alternative: None,
    };
    vec![
        t("nominal", "as calibrated", |_| Ok(())),
        Variation {
            id: "E17",
            label: "wastegated turbocharger (named alternative; opening fitted to the boost, turbine to the smoke constraint)",
            apply: |_| Ok(()),
            transient: true,
            alternative: Some(ALT_WASTEGATED),
        },
        t("P1", "volumes x0.5", |p| volumes(p, 0.5)),
        t("P1", "volumes x2", |p| volumes(p, 2.0)),
        t(
            "inertia",
            "engine inertia 0.64 kg m2 (lightest listed flywheel and pulley)",
            |p| set(p, "crank", "j_kg_m2", 0.64),
        ),
        t(
            "inertia",
            "engine inertia 1.44 kg m2 (heaviest listed flywheel and pulley)",
            |p| set(p, "crank", "j_kg_m2", 1.44),
        ),
        t("fan", "fan power 1.5 kW (drive ratio 0.83)", |p| {
            set(p, "thermal", "fan_p_ref_w", 1.5e3)
        }),
        t("fan", "fan power 2.5 kW (drive ratio 1.00)", |p| {
            set(p, "thermal", "fan_p_ref_w", 2.5e3)
        }),
        v(
            "E1",
            "turbo scaling base point B (1500 rpm, 150 mg) for C",
            |p| {
                set(p, "turbo_base", "w_kg_per_s", 0.434)?;
                set(p, "turbo_base", "p_out_pa", 268.6e3)?;
                set(p, "turbo_base", "omega_rad_per_s", 9580.0)?;
                set(p, "turbo_base", "t_em_k", 668.0)
            },
        ),
        v("E2", "turbo bearing friction 0", |p| {
            set(p, "tc", "c_visc_n_m_s", 0.0)
        }),
        v("E2", "turbo bearing friction 1e-5 N m s", |p| {
            set(p, "tc", "c_visc_n_m_s", 1.0e-5)
        }),
        v("S3", "turbine efficiency factor 1.3", |p| {
            set(p, "turb", "s_eta_t", 1.3)
        }),
        v("A9", "charge air cooler drop 0 kPa", |p| {
            set(p, "rated", "dp_cac_pa", 0.0)
        }),
        v("A9", "charge air cooler drop 6.5 kPa", |p| {
            set(p, "rated", "dp_cac_pa", 6.5e3)
        }),
        v("C3", "Woschni wall-heat scale 0.8", |p| {
            set(p, "ca", "woschni_scale", 0.8)
        }),
        v("C3", "Woschni wall-heat scale 1.2", |p| {
            set(p, "ca", "woschni_scale", 1.2)
        }),
        v("C7", "premixed fraction 0.06", |p| {
            set(p, "ca", "wiebe_beta", 0.06)
        }),
        v("C7", "premixed fraction 0.15", |p| {
            set(p, "ca", "wiebe_beta", 0.15)
        }),
        v(
            "C8",
            "start of injection 5 deg before top dead centre",
            |p| set(p, "ca", "soi_deg", -5.0),
        ),
        v(
            "C8",
            "start of injection 2 deg after top dead centre",
            |p| set(p, "ca", "soi_deg", 2.0),
        ),
        v(
            "C2",
            "valve lift shape of the 4-valve sibling (its cycle-simulation input, read from a figure)",
            sibling_lift,
        ),
        v("K12", "exhaust valve discharge coefficient 0.42", |p| {
            set(p, "ca", "cd_ev", 0.42)
        }),
        v("K12", "exhaust valve discharge coefficient 0.78", |p| {
            set(p, "ca", "cd_ev", 0.78)
        }),
        v("K1", "fuel hydrogen to carbon ratio 1.93", |p| {
            set(p, "gas", "fuel_h_per_c", 1.93)
        }),
        v("K5", "charge heating 5 K", |p| {
            set(p, "cyl", "dt_charge_k", 5.0)
        }),
        v("K5", "charge heating 25 K", |p| {
            set(p, "cyl", "dt_charge_k", 25.0)
        }),
        v("K7", "combustion efficiency shortfall 0.02", |p| {
            set(p, "cyl", "comb_a_c", 0.02)
        }),
        v("K7", "combustion efficiency shortfall 0.1", |p| {
            set(p, "cyl", "comb_a_c", 0.1)
        }),
        v("K11", "compression exponent 1.30", |p| {
            set(p, "cyl", "n_c", 1.30)
        }),
        v("K11", "compression exponent 1.38", |p| {
            set(p, "cyl", "n_c", 1.38)
        }),
        v("A14", "coolant glycol 40 % by mass", |p| {
            set(p, "thermal", "glycol_mass_percent", 40.0)
        }),
        v("A14", "coolant glycol 60 % by mass", |p| {
            set(p, "thermal", "glycol_mass_percent", 60.0)
        }),
        v("A20", "emittance 0.57", |p| emissivity(p, 0.57)),
        v("A20", "emittance 0.85", |p| emissivity(p, 0.85)),
        v("A27", "wall heat to oil 0.05", |p| {
            set(p, "thermal", "x_pc", 0.05)
        }),
        v("A27", "wall heat to oil 0.2", |p| {
            set(p, "thermal", "x_pc", 0.2)
        }),
        v("A28", "friction heat to oil 0.2", |p| {
            set(p, "thermal", "x_fo", 0.2)
        }),
        v("A31", "water pump pressure rise 50 kPa", |p| {
            scale(p, "thermal", "pump_p_ref_w", 0.5)
        }),
        v("A31", "water pump pressure rise 200 kPa", |p| {
            scale(p, "thermal", "pump_p_ref_w", 2.0)
        }),
        v("A35", "radiator 10 % above the air-to-boil minimum", |p| {
            set(p, "thermal_design", "radiator_oversize", 1.1)
        }),
        v("A39", "friction viscosity exponent 0.24", |p| {
            set(p, "crank", "n_v", 0.24)
        }),
        v("A39", "friction viscosity exponent 0.5", |p| {
            set(p, "crank", "n_v", 0.5)
        }),
        v(
            "A41",
            "oil temperature of the friction measurements 90 degC",
            |p| set(p, "crank", "t_ref_k", 363.15),
        ),
        v(
            "A41",
            "oil temperature of the friction measurements 110 degC",
            |p| set(p, "crank", "t_ref_k", 383.15),
        ),
    ]
}

/// The held-out results of one variation.
#[derive(Clone, Debug)]
pub struct SensitivityRow {
    /// Torque deviation at the held-out speeds in table order (fraction): 2000, 1600, 1400
    /// and 1000 rpm with the fixed turbocharger.
    pub torque_held_out: Vec<f64>,
    /// BSFC deviations at the held-out speeds (fraction).
    pub bsfc_held_out: Vec<f64>,
    /// Exhaust temperature deviation at rated (K).
    pub t_exh_k: f64,
    /// Friction power deviation at rated (fraction).
    pub friction: f64,
    /// Exhaust volume flow deviation at rated (fraction).
    pub exhaust_flow: f64,
    /// Lowest speed after the 45 % load step at 1800 rpm (rpm), for transient variations.
    pub load_step_min_rpm: Option<f64>,
    /// Calibration iterations.
    pub iterations: usize,
}

/// One variation's outcome: its results, or the error that stopped its calibration or
/// validation (itself a finding: the assumption moves the plant out of the solver's reach).
#[derive(Debug)]
pub struct SensitivityOutcome {
    /// Assumption id.
    pub id: &'static str,
    /// What changed.
    pub label: &'static str,
    /// The results.
    pub result: Result<SensitivityRow, BenchError>,
}

fn extract_bsfc_at_held_out_speeds(val: &crate::validate::Validation) -> Vec<f64> {
    let held_out_speed_suffixes: Vec<&str> = val
        .rows
        .iter()
        .filter(|r| r.role == Role::HeldOut)
        .filter_map(|r| r.quantity.strip_prefix("torque "))
        .collect();
    val.rows
        .iter()
        .filter(|r| {
            r.quantity
                .strip_prefix("BSFC ")
                .is_some_and(|suffix| held_out_speed_suffixes.contains(&suffix))
        })
        .map(|r| r.deviation())
        .collect()
}

/// Runs `v` on the base model.
///
/// # Errors
///
/// [`BenchError`] for a calibration, validation or cycle that fails.
pub fn run_variation(base: &EngineModel, v: &Variation) -> Result<SensitivityRow, BenchError> {
    let mut m = match v.alternative {
        Some(name) => base.with_alternative(&variant_dir(&base.variant)?, name)?,
        None => base.clone(),
    };
    (v.apply)(&mut m.params)?;
    m.refresh_gas()?;
    let cal = calibrate(&m, &CalibrationOptions::default())?;
    let model = m.with_overlay(&cal.overlay)?;
    let val = validate(&model)?;
    let pick = |prefix: &str| -> Vec<f64> {
        val.rows
            .iter()
            .filter(|r| r.role == Role::HeldOut && r.quantity.starts_with(prefix))
            .map(|r| r.deviation())
            .collect()
    };
    let bsfc_held_out = extract_bsfc_at_held_out_speeds(&val);
    let one = |prefix: &str| pick(prefix).first().copied().unwrap_or(f64::NAN);
    let one_any = |prefix: &str| {
        val.rows
            .iter()
            .find(|r| r.quantity.starts_with(prefix))
            .map_or(f64::NAN, |r| r.deviation())
    };
    let load_step_min_rpm = if v.transient {
        let run = run_cycle(&model, Cycle::LoadSteps, 9.0)?;
        Some(
            run.summary
                .samples
                .iter()
                .filter(|s| s.t_s >= 3.0)
                .map(|s| s.omega * 30.0 / std::f64::consts::PI)
                .fold(f64::MAX, f64::min),
        )
    } else {
        None
    };
    Ok(SensitivityRow {
        torque_held_out: pick("torque"),
        bsfc_held_out,
        t_exh_k: one("exhaust temperature"),
        friction: one_any("friction power (motored, water pump, no fan, oil at A41)"),
        exhaust_flow: one("exhaust volume flow"),
        load_step_min_rpm,
        iterations: cal.iterations,
    })
}

/// Runs every variation of [`variations`] on the base model (parameter set and LiU
/// reference, no calibration overlay). The variations are independent and run on the
/// available hardware threads; the outcomes keep the order of [`variations`].
#[must_use]
pub fn run(base: &EngineModel) -> Vec<SensitivityOutcome> {
    let all = variations();
    let workers = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let slots: Vec<std::sync::Mutex<Option<Result<SensitivityRow, BenchError>>>> =
        all.iter().map(|_| std::sync::Mutex::new(None)).collect();
    std::thread::scope(|s| {
        for _ in 0..workers.min(all.len()) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(v) = all.get(i) else { break };
                    let r = run_variation(base, v);
                    if let Ok(mut slot) = slots[i].lock() {
                        *slot = Some(r);
                    }
                }
            });
        }
    });
    all.iter()
        .zip(slots)
        .map(|(v, slot)| SensitivityOutcome {
            id: v.id,
            label: v.label,
            result: slot
                .into_inner()
                .ok()
                .flatten()
                .unwrap_or_else(|| Err(BenchError::Calibration("variation did not run".into()))),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensitivity_row_populates_bsfc_at_held_out_speeds() {
        let model = EngineModel::deere().expect("calibrated Deere model");
        let val = validate(&model).expect("Deere validation");
        let torque_held_out: Vec<f64> = val
            .rows
            .iter()
            .filter(|r| r.role == Role::HeldOut && r.quantity.starts_with("torque"))
            .map(|r| r.deviation())
            .collect();
        let bsfc_held_out = extract_bsfc_at_held_out_speeds(&val);
        assert_eq!(torque_held_out.len(), 4);
        assert_eq!(
            bsfc_held_out.len(),
            torque_held_out.len(),
            "bsfc_held_out must track the held-out torque speeds even when BSFC rows are Role::Reported"
        );
        for (&tq, &bsfc) in torque_held_out.iter().zip(&bsfc_held_out) {
            let expected_bsfc = 1.0 / (1.0 + tq) - 1.0;
            assert!((bsfc - expected_bsfc).abs() < 1e-9);
        }
        let fric = val
            .rows
            .iter()
            .find(|r| {
                r.quantity
                    .starts_with("friction power (motored, water pump, no fan, oil at A41)")
            })
            .expect("friction row present")
            .deviation();
        assert!(fric.is_finite(), "friction deviation must remain finite");
    }
}
