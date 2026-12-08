//! The controller's unpublished calibration tables, derived from the nominal plant (Q31,
//! Q33): the friction torque estimate (motored with accessories, referred to the Q31 oil
//! temperature) and the MAP model over speed and fuel fraction (Q27). `esim-ecu-cal` writes
//! them to `<variant>.ecu-calibration.toml`.

use std::fmt::Write as _;

use esim_bench::calibrate::{motoring_guess, rated_guess};
use esim_bench::controller::controller_params;
use esim_bench::model::Overlay;
use esim_bench::point::{PointSpec, solve_continued};
use esim_bench::{BenchConfig, BenchError, EngineModel};
use esim_ecu::Controller;
use esim_engine::CrankMode;
use esim_engine::description::{crank_parts, cylinder_params};

use crate::build::EcuCalibration;
use crate::run::rpm;

/// Speeds of the grid (rpm): low idle to fast idle.
pub const SPEEDS_RPM: [f64; 9] = [
    2400.0, 2200.0, 2000.0, 1800.0, 1600.0, 1400.0, 1200.0, 1000.0, 800.0,
];
/// Fired fuel fractions of full load of the grid, walked downward; fraction 0 is the
/// motored chain.
pub const FRACTIONS: [f64; 4] = [1.0, 0.75, 0.5, 0.25];

/// Derives the tables from `model` by steady solves walked by continuation from rated.
///
/// # Errors
///
/// [`BenchError`] when a grid point does not converge.
pub fn derive(model: &EngineModel) -> Result<EcuCalibration, BenchError> {
    let cfg = BenchConfig::from_model(model)?;
    let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
    let mut plant = model.plant(CrankMode::Speed, &cfg.conditions)?;
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
    let mut guess = rated_guess(model, &ov)?;
    let stroke = cylinder_params(&model.params, "cyl")?.geometry.stroke_m;
    let (_, friction, _) = crank_parts(&model.params, "crank", stroke)?;
    let visc = friction
        .viscosity()
        .ok_or_else(|| BenchError::Derivation("friction is not Chen-Flynn".into()))?;
    let t_oil = model.s("ecu", "friction_oil_t_k")?;
    let egr_targets = esim_bench::it4::EgrTargets::of(model)?;
    let hold_if_it4 =
        |plant: &mut esim_engine::Plant, w: f64, load_frac: f64| -> Result<(), BenchError> {
            if let Some(t) = egr_targets {
                let u = esim_bench::it4::nominal_egr_command(&t, w, load_frac);
                esim_bench::it4::hold(model, plant, w, [u, 0.0])?;
            }
            Ok(())
        };
    let mut map_rows = Vec::new();
    let mut fric = Vec::new();
    // Motored chain: from the motoring guess at rated speed, continued from the fired
    // full-load solution there, down the speeds.
    let mut mot_guess = motoring_guess(model, &ov)?;
    let top_spec = PointSpec {
        omega_rad_per_s: rpm(SPEEDS_RPM[0]),
        q_fuel_kg: ctrl.full_load_fuel(rpm(SPEEDS_RPM[0])),
        fan_on_crank: cfg.fan_on_crank,
    };
    hold_if_it4(&mut plant, top_spec.omega_rad_per_s, 1.0)?;
    let (_, top_solution) = solve_continued(&mut plant, &top_spec, Some(&guess), None)?;
    let mut mot_prev: Option<PointSpec> = Some(top_spec);
    let mut mot_from = top_solution;
    let mut motored = Vec::new();
    for &n in &SPEEDS_RPM {
        let w = rpm(n);
        hold_if_it4(&mut plant, w, 0.0)?;
        let spec = PointSpec {
            omega_rad_per_s: w,
            q_fuel_kg: 0.0,
            fan_on_crank: cfg.fan_on_crank,
        };
        let from = mot_prev.map(|s| (s, mot_from.clone()));
        match solve_continued(
            &mut plant,
            &spec,
            Some(&mot_guess),
            from.as_ref().map(|(s, g)| (s, g)),
        ) {
            Ok((p, next)) => {
                mot_guess = next.clone();
                mot_from = next;
                mot_prev = Some(spec);
                // Brake torque is minus friction, pumping and accessories; the friction
                // part is referred to the Q31 oil temperature by the viscosity factor (F3).
                let p_mot = -p.torque_n_m * w;
                let p_ref =
                    p_mot - p.p_fric_w + p.p_fric_w * visc.factor(t_oil) / visc.factor(p.t_oil_k);
                fric.push((w, p_ref / w));
                motored.push(Some(p.p_im_pa));
            }
            // The steady solve does not converge at low speed without fuel (M3 open
            // issue): the point is held from the next higher speed below.
            Err(_) => motored.push(None),
        }
    }
    // Fired grid: each speed starts from the previous speed's full-load solution.
    let mut prev: Option<PointSpec> = None;
    let mut top = (guess.clone(), None::<PointSpec>);
    for (i, &n) in SPEEDS_RPM.iter().enumerate() {
        let w = rpm(n);
        let q_fl = ctrl.full_load_fuel(w);
        guess = top.0.clone();
        prev = top.1.or(prev);
        let mut row = Vec::new();
        for (j, &x) in FRACTIONS.iter().enumerate() {
            hold_if_it4(&mut plant, w, x)?;
            let spec = PointSpec {
                omega_rad_per_s: w,
                q_fuel_kg: x * q_fl,
                fan_on_crank: cfg.fan_on_crank,
            };
            let from = prev.map(|s| (s, guess.clone()));
            match solve_continued(
                &mut plant,
                &spec,
                Some(&guess),
                from.as_ref().map(|(s, g)| (s, g)),
            ) {
                Ok((p, next)) => {
                    if j == 0 {
                        top = (next.clone(), Some(spec));
                    }
                    guess = next;
                    prev = Some(spec);
                    row.push(Some(p.p_im_pa));
                }
                Err(e) if j == 0 => return Err(e),
                Err(_) => row.push(None),
            }
        }
        row.push(motored[i]);
        map_rows.push((w, row));
    }
    // Points the steady solve does not reach are held from the same fraction at the next
    // higher speed (rows run from high to low speed).
    let mut held = Vec::new();
    for i in 0..map_rows.len() {
        for j in 0..map_rows[i].1.len() {
            if map_rows[i].1[j].is_none() {
                let v = if i > 0 { map_rows[i - 1].1[j] } else { None };
                held.push((map_rows[i].0, j));
                map_rows[i].1[j] = v;
            }
        }
    }
    if fric.is_empty() {
        return Err(BenchError::Derivation("no motored point converged".into()));
    }
    let mut map_rows: Vec<(f64, Vec<f64>)> = map_rows
        .into_iter()
        .map(|(w, r)| (w, r.into_iter().map(|x| x.unwrap_or(f64::NAN)).collect()))
        .collect();
    if map_rows.iter().any(|r| r.1.iter().any(|x| x.is_nan())) {
        return Err(BenchError::Derivation(
            "a MAP model point has no converged neighbour".into(),
        ));
    }
    for (w, j) in &held {
        eprintln!(
            "esim-ecu-cal: MAP model point {:.0} rpm, fraction index {j} held from the next higher speed",
            w * 30.0 / std::f64::consts::PI
        );
    }
    map_rows.reverse();
    fric.reverse();
    let mut fr = FRACTIONS.to_vec();
    fr.push(0.0);
    fr.reverse();
    Ok(EcuCalibration {
        friction_omega_rad_per_s: fric.iter().map(|x| x.0).collect(),
        friction_torque_n_m: fric.iter().map(|x| x.1).collect(),
        map_omega_rad_per_s: map_rows.iter().map(|r| r.0).collect(),
        map_fuel_fraction: fr,
        map_pa: map_rows
            .into_iter()
            .map(|(_, mut r)| {
                r.reverse();
                r
            })
            .collect(),
    })
}

fn list(v: &[f64]) -> String {
    let items: Vec<String> = v.iter().map(|x| format!("{x:?}")).collect();
    format!("[{}]", items.join(", "))
}

/// The calibration file's text.
#[must_use]
pub fn to_toml(c: &EcuCalibration, variant: &str) -> String {
    let mut s = String::new();
    let _ = writeln!(
        s,
        "# Controller calibration of {variant} derived from the nominal plant (sensors design,"
    );
    let _ = writeln!(
        s,
        "# Q31, Q33): friction torque estimate, motored with accessories and referred to the Q31 oil"
    );
    let _ = writeln!(
        s,
        "# temperature; MAP model (Pa) over speed and fuel fraction of full load (Q27)."
    );
    let _ = writeln!(
        s,
        "# Generated by `cargo run --release -p esim-run --bin esim-ecu-cal`; do not edit.\n"
    );
    let _ = writeln!(
        s,
        "friction_omega_rad_per_s = {}",
        list(&c.friction_omega_rad_per_s)
    );
    let _ = writeln!(s, "friction_torque_n_m = {}", list(&c.friction_torque_n_m));
    let _ = writeln!(s, "map_omega_rad_per_s = {}", list(&c.map_omega_rad_per_s));
    let _ = writeln!(s, "map_fuel_fraction = {}", list(&c.map_fuel_fraction));
    let _ = writeln!(s, "map_pa = [");
    for r in &c.map_pa {
        let _ = writeln!(s, "  {},", list(r));
    }
    let _ = writeln!(s, "]");
    s
}
