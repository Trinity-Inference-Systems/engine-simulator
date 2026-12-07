//! `esim-report`: prints engine 1's validation table, the sensitivity study and the
//! duty-cycle summaries as Markdown tables for `docs/reports/m3-deere-4045hf285.md`.
//!
//! `cargo run --release -p esim-bench --bin esim-report -- [validate|sensitivity|duty]`.

use std::f64::consts::PI;
use std::process::ExitCode;

use esim_bench::controller::controller_params;
use esim_bench::duty::{Cycle, run_cycle};
use esim_bench::model::{DEERE, deere_dir};
use esim_bench::validate::{Measure, Role, validate};
use esim_bench::{BenchError, EngineModel, sensitivity};
use esim_ecu::control::Controller;
use esim_engine::description::{crank_parts, cylinder_params};

fn pct(x: f64) -> String {
    format!("{:+.2} %", 100.0 * x)
}

fn validation() -> Result<(), BenchError> {
    let model = EngineModel::deere()?;
    println!("parameter-set hash `{}`\n", model.params.hash());
    println!("| Quantity | Published | Model | Deviation | Threshold | Role | Result |");
    println!("|---|---|---|---|---|---|---|");
    let v = validate(&model)?;
    for r in &v.rows {
        let (dev, thr) = match r.measure {
            Measure::Relative => (
                pct(r.deviation()),
                r.threshold
                    .map_or("—".into(), |t| format!("±{:.0} %", 100.0 * t)),
            ),
            Measure::Absolute => (
                format!("{:+.1} {}", r.deviation(), r.unit),
                r.threshold
                    .map_or("—".into(), |t| format!("±{t:.0} {}", r.unit)),
            ),
        };
        let role = match r.role {
            Role::Calibration => "calibration",
            Role::HeldOut => "held out",
            Role::Reported => "reported",
        };
        let result = if r.threshold.is_none() {
            "—"
        } else if r.passes() {
            "pass"
        } else {
            "fail"
        };
        println!(
            "| {} | {:.6e} | {:.6e} | {dev} | {thr} | {role} | {result} |",
            r.quantity, r.published, r.model
        );
    }
    println!();
    println!(
        "| rpm | p_im kPa | p_em kPa | x_wg | W_wg g/s | q_smoke/q_fl | eta_cal | T_em K | T_to K | phi | eta_vol | omega_tc rad/s | eta_c | eta_t | p_max bar | P_fric kW | P_bearing W | Q_wall kW | T_c K | T_o K |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    let ctrl = Controller::new(controller_params(&model, 1.0e-3)?, 0.0);
    let c = [
        model.s("cyl", "c_0")?,
        model.s("cyl", "c_n1")?,
        model.s("cyl", "c_n2")?,
    ];
    for p in &v.full_load {
        let n_hat = p.spec.omega_rad_per_s * 30.0 / PI / 1000.0;
        println!(
            "| {:.0} | {:.1} | {:.1} | {:.2} | {:.1} | {:.3} | {:.3} | {:.0} | {:.0} | {:.3} | {:.3} | {:.0} | {:.3} | {:.3} | {:.1} | {:.2} | {:.0} | {:.2} | {:.1} | {:.1} |",
            p.spec.omega_rad_per_s * 30.0 / PI,
            p.p_im_pa / 1e3,
            p.p_em_pa / 1e3,
            p.x_wg,
            p.w_wg_kg_per_s * 1e3,
            ctrl.smoke_fuel(p.p_im_pa, p.t_cac_out_k, p.spec.omega_rad_per_s) / p.spec.q_fuel_kg,
            c[0] + c[1] * n_hat + c[2] * n_hat * n_hat,
            p.t_em_k,
            p.t_to_k,
            p.phi,
            p.eta_vol,
            p.omega_tc_rad_per_s,
            p.eta_comp,
            p.eta_turb,
            p.p_max_pa / 1e5,
            p.p_fric_w / 1e3,
            p.p_bearing_w,
            p.q_wall_w / 1e3,
            p.t_coolant_k,
            p.t_oil_k
        );
    }
    let m = &v.motoring;
    // Friction power of the held-out comparison with the measurement's oil temperature
    // varied over A41's range, the a0 calibration unchanged: friction scales with the
    // viscosity factor as a whole (F3).
    let stroke = cylinder_params(&model.params, "cyl")?.geometry.stroke_m;
    let (_, friction, _) = crank_parts(&model.params, "crank", stroke)?;
    let visc = friction
        .viscosity()
        .ok_or_else(|| BenchError::Derivation("friction is not Chen-Flynn".into()))?;
    let p_plant = -m.torque_n_m * m.spec.omega_rad_per_s;
    let published = model.s("rated", "p_fric_w")?;
    print!("\nfriction power at measurement oil temperature:");
    for t in [363.15, 373.15, 383.15, m.t_oil_k] {
        let p = p_plant - m.p_fric_w + m.p_fric_w * visc.factor(t) / visc.factor(m.t_oil_k);
        print!(
            " {t:.1} K {:.2} kW ({});",
            p / 1e3,
            pct(p / published - 1.0)
        );
    }
    println!();
    println!(
        "\nmotored 2200 rpm, water pump on the crank, no fan: torque {:.1} N m, P_fric {:.2} kW, P_wp {:.2} kW, P_fan {:.2} kW (not on the crank), pmep {:.0} Pa, p_max {:.1} bar",
        m.torque_n_m,
        m.p_fric_w / 1e3,
        m.p_wp_w / 1e3,
        m.p_fan_w / 1e3,
        m.pmep_pa,
        m.p_max_pa / 1e5
    );
    Ok(())
}

fn sensitivity_table() -> Result<(), BenchError> {
    let base = EngineModel::load_base(&deere_dir(), DEERE)?;
    println!(
        "| Id | Variation | Torque at the held-out speeds | Exhaust T | Friction | Exhaust flow | Load-step minimum |"
    );
    println!("|---|---|---|---|---|---|---|");
    for o in sensitivity::run(&base) {
        match &o.result {
            Ok(r) => println!(
                "| {} | {} | {} | {:+.1} K | {} | {} | {} |",
                o.id,
                o.label,
                r.torque_held_out
                    .iter()
                    .map(|x| pct(*x))
                    .collect::<Vec<_>>()
                    .join(" / "),
                r.t_exh_k,
                pct(r.friction),
                pct(r.exhaust_flow),
                r.load_step_min_rpm
                    .map_or("—".into(), |w| format!("{w:.0} rpm"))
            ),
            Err(e) => println!("| {} | {} | failed: {e} | | | | |", o.id, o.label),
        }
    }
    Ok(())
}

fn duty() -> Result<(), BenchError> {
    let model = EngineModel::deere()?;
    for cycle in Cycle::ALL {
        let r = run_cycle(&model, cycle, cycle.duration_s())?;
        let s = &r.summary;
        let n = |x: f64| x * 30.0 / PI;
        let (wmin, wmax) = s.samples.iter().fold((f64::MAX, f64::MIN), |(a, b), x| {
            (a.min(n(x.omega)), b.max(n(x.omega)))
        });
        let phi_max = s.samples.iter().map(|x| x.phi).fold(0.0, f64::max);
        let tc = s.samples.iter().map(|x| x.t_coolant);
        let (tcmin, tcmax) = tc.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
        let m = s.margins;
        println!(
            "| {cycle:?} | {:.0} s | {} | {} | {wmin:.0}–{wmax:.0} rpm | {phi_max:.3} | {tcmin:.1}–{tcmax:.1} K | {:.1e} | {:.1e} | {:.1e} | {:.1e} | {:.1e} | {:.1e} | {:.1e} |",
            cycle.duration_s(),
            s.ticks,
            s.violation
                .as_ref()
                .map_or("none".to_string(), |v| format!("{v:?}")),
            m.mass,
            m.burned_mass,
            m.energy,
            m.cumulative,
            m.shaft_energy,
            m.crank_energy,
            m.thermal_energy
        );
    }
    Ok(())
}

/// The one-at-a-time sensitivity of the rating-point validation (engine 2).
fn ratings_sensitivity(variant: &str) -> Result<(), BenchError> {
    use esim_bench::model::variant_dir;
    use esim_bench::ratings::{rating_sensitivity, rating_variations};
    let base = EngineModel::load_base(&variant_dir(variant)?, variant)?;
    println!(
        "| Id | Variation | Worst held-out torque, standard | Worst held-out torque, premium | Held-out rows failing | eta_cal max | Friction share at rated |"
    );
    println!("|---|---|---|---|---|---|---|");
    for v in rating_variations() {
        match rating_sensitivity(&base, &v) {
            Ok(r) => println!(
                "| {} | {} | {} | {} | {} | {:.3} | {:.3} |",
                r.id,
                r.label,
                pct(r.worst_standard),
                pct(r.worst_premium),
                r.failing,
                r.eta_cal_max,
                r.friction_share
            ),
            Err(e) => println!("| {} | {} | calibration fails: {e} | | | | |", v.0, v.1),
        }
    }
    Ok(())
}

/// The validation against every published rating point (engine 2).
fn ratings(variant: &str) -> Result<(), BenchError> {
    use esim_bench::model::variant_dir;
    use esim_bench::ratings::{Kind, validate_ratings};
    let model = EngineModel::load(&variant_dir(variant)?, variant)?;
    println!("parameter-set hash `{}`\n", model.params.hash());
    println!(
        "| Code | Group | Point | rpm | Torque pub. N m | Torque model | Dev. | BSFC pub. g/kWh | BSFC model | Dev. | phi | p_im kPa | Role | Result |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    let rows = validate_ratings(&model)?;
    for r in &rows {
        let role = match r.role {
            Role::Calibration => "calibration",
            Role::HeldOut => "held out",
            Role::Reported => "reported",
        };
        let g = ["low", "standard", "premium"][usize::from(r.group.min(2))];
        let kind = match r.kind {
            Kind::PeakPower => "peak power",
            Kind::PeakTorque => "peak torque",
        };
        println!(
            "| {} | {g} | {kind} | {:.0} | {:.1} | {:.1} | {} | {:.1} | {:.1} | {} | {:.3} | {:.1} | {role} | {} |",
            r.code,
            r.omega_rad_per_s * 30.0 / PI,
            r.torque_pub_n_m,
            r.torque_model_n_m,
            pct(r.torque_dev()),
            r.bsfc_pub_kg_per_j * 3.6e9,
            r.bsfc_model_kg_per_j * 3.6e9,
            pct(r.bsfc_dev()),
            r.phi,
            r.p_im_pa / 1e3,
            if r.passes() { "pass" } else { "fail" }
        );
    }
    // Plant state at the reference rating's points and code 1164's 1800 rpm point.
    let c = [
        model.s("cyl", "c_0")?,
        model.s("cyl", "c_n1")?,
        model.s("cyl", "c_n2")?,
    ];
    let ctrl = Controller::new(controller_params(&model, 1e-3)?, 0.0);
    println!(
        "\n| Point | rpm | p_im kPa | p_em kPa | x_wg | W_air kg/s | AFR | phi | eta_cal | eta_vol | T_em K | T_to K | omega_tc rad/s | p_max bar | P_fric kW | P_fric/(P_b+P_fric) | Q_rej kW | T_cac_out K | q_smoke/q |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    for (code, kind) in [
        (1167, Kind::PeakPower),
        (1164, Kind::PeakPower),
        (1167, Kind::PeakTorque),
    ] {
        let Some(r) = rows.iter().find(|r| r.code == code && r.kind == kind) else {
            continue;
        };
        let p = &r.state;
        let n = p.spec.omega_rad_per_s * 30.0 / PI;
        let x = n / 1000.0;
        let eta = c[0] + c[1] * x + c[2] * x * x;
        let smoke =
            ctrl.smoke_fuel(p.p_im_pa, p.t_cac_out_k, p.spec.omega_rad_per_s) / p.spec.q_fuel_kg;
        println!(
            "| {code} {} | {n:.0} | {:.1} | {:.1} | {:.2} | {:.4} | {:.1} | {:.3} | {eta:.3} | {:.3} | {:.0} | {:.0} | {:.0} | {:.1} | {:.2} | {:.3} | {:.1} | {:.1} | {smoke:.3} |",
            if kind == Kind::PeakPower {
                "peak power"
            } else {
                "peak torque"
            },
            p.p_im_pa / 1e3,
            p.p_em_pa / 1e3,
            p.x_wg,
            p.w_air_kg_per_s,
            p.w_air_kg_per_s / p.mdot_fuel_kg_per_s,
            p.phi,
            p.eta_vol,
            p.t_em_k,
            p.t_to_k,
            p.omega_tc_rad_per_s,
            p.p_max_pa / 1e5,
            p.p_fric_w / 1e3,
            p.p_fric_w / (p.power_w + p.p_fric_w),
            p.q_rej_w / 1e3,
            p.t_cac_out_k,
        );
    }
    Ok(())
}

/// The fit of the turbocharger maps against the stored chart points, evaluated with the
/// plant's components, and where the calibration points lie in the compressor map.
fn turbo_map(variant: &str) -> Result<(), BenchError> {
    use esim_bench::model::variant_dir;
    use esim_bench::ratings::{Kind, validate_ratings};
    use esim_bench::turbo_map::{load_points, map_fit, position};
    let dir = variant_dir(variant)?;
    let model = EngineModel::load(&dir, variant)?;
    let fit = map_fit(&model, &load_points(&dir, variant)?)?;
    println!("| Curve | Points | rms | Largest |");
    println!("|---|---|---|---|");
    for (omega, s) in &fit.per_speed_line {
        println!(
            "| speed line {:.0} rpm, distance | {} | {:.4} | {:.4} |",
            omega * 30.0 / PI,
            s.n,
            s.rms,
            s.max
        );
    }
    let s = fit.speed_lines;
    println!(
        "| all speed lines, distance | {} | {:.4} | {:.4} |",
        s.n, s.rms, s.max
    );
    for (eta, s) in &fit.per_contour {
        println!(
            "| efficiency contour {:.0} % | {} | {:.4} | {:.4} |",
            100.0 * eta,
            s.n,
            s.rms,
            s.max
        );
    }
    let s = fit.efficiency;
    println!(
        "| all efficiency contours | {} | {:.4} | {:.4} |",
        s.n, s.rms, s.max
    );
    let s = fit.turbine;
    println!(
        "| turbine flow curve, relative | {} | {:.4} | {:.4} |",
        s.n, s.rms, s.max
    );
    println!(
        "\n| Point | rpm | W corrected lb/min | Pressure ratio | n = speed / highest speed line | eta_c | eta_t | T_co K | p_co kPa | x_wg |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|");
    let rows = validate_ratings(&model)?;
    for (code, kind, name) in [
        (1167, Kind::PeakPower, "1167 peak power"),
        (1164, Kind::PeakPower, "1164 peak power"),
        (1167, Kind::PeakTorque, "1167 peak torque"),
    ] {
        let Some(r) = rows.iter().find(|r| r.code == code && r.kind == kind) else {
            continue;
        };
        let p = &r.state;
        let m = position(&model, p)?;
        println!(
            "| {name} | {:.0} | {:.1} | {:.3} | {:.3} | {:.3} | {:.3} | {:.1} | {:.1} | {:.2} |",
            p.spec.omega_rad_per_s * 30.0 / PI,
            m.w_corr_kg_per_s / 0.453_592_37 * 60.0,
            m.pi,
            m.n,
            p.eta_comp,
            p.eta_turb,
            p.t_co_k,
            p.p_co_pa / 1e3,
            p.x_wg
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    let what = std::env::args().nth(1).unwrap_or_else(|| "validate".into());
    let res = match what.as_str() {
        "validate" => validation(),
        "sensitivity" => sensitivity_table(),
        "duty" => duty(),
        "ratings-sensitivity" => ratings_sensitivity(
            &std::env::args()
                .nth(2)
                .unwrap_or_else(|| "ddc-s60-12.7-ddec4".into()),
        ),
        "turbo-map" => turbo_map(
            &std::env::args()
                .nth(2)
                .unwrap_or_else(|| "ddc-s60-12.7-ddec4".into()),
        ),
        "ratings" => ratings(
            &std::env::args()
                .nth(2)
                .unwrap_or_else(|| "ddc-s60-12.7-ddec4".into()),
        ),
        other => Err(BenchError::Io(format!("unknown report {other}"))),
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("esim-report: {e}");
            ExitCode::from(1)
        }
    }
}
