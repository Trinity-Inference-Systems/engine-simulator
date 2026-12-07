//! `esim-maint`: degradation and maintenance runs for Engines 1, 2, and 3 (M8).
//!
//! ```text
//! esim-maint calibrate [--variant <id>]   wear calibration; writes <variant>.wear-calibration.toml
//! esim-maint check [--variant <id>]       multi-rate scheme against brute force on a short horizon
//! esim-maint oem [--variant <id>]         manufacturer's oil interval recovered under its assumptions
//! esim-maint coupling [--variant <id>]    linear stress model against plant re-solves; hook effects
//! esim-maint optimise [--variant <id>]    fleet optimisation per item, condition-based policies
//! esim-maint sensitivity [--variant <id>] optimal oil interval and cost against the main assumptions
//! esim-maint dpf                          IT4 variant: clean filter drops, ash life and ash-cleaning sweep
//! ```

use std::process::ExitCode;

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, deere_dir, variant_dir};
use esim_maint::calibrate::{HOUR_S, calibrate, overlay_toml};
use esim_maint::{MaintError, report, wear_base};

fn run(cmd: &str, variant: &str) -> Result<(), MaintError> {
    if cmd == "dpf" {
        return dpf_study(&deere_dir());
    }
    let dir = variant_dir(variant)?;
    let model = EngineModel::load(&dir, variant)?;
    match cmd {
        "calibrate" => {
            let base = wear_base(&dir, variant)?;
            let cal = calibrate(&model, &base)?;
            let path = dir.join(format!("{variant}.wear-calibration.toml"));
            std::fs::write(&path, overlay_toml(&cal, &base))
                .map_err(|e| MaintError::Io(format!("{}: {e}", path.display())))?;
            println!("wrote {}", path.display());
            println!(
                "liner life at the OEM duty: {:.0} h",
                cal.liner_life_s / HOUR_S
            );
            println!("acid fit ({} iterations):", cal.iterations);
            for c in &cal.fit {
                println!(
                    "  column {} band {}: printed {:.0} h, model {:.0} h",
                    c.column,
                    c.band,
                    c.printed_s / HOUR_S,
                    c.model_s / HOUR_S
                );
            }
            Ok(())
        }
        "check" => report::check(&model),
        "oem" => report::oem(&model),
        "coupling" => report::coupling(&model),
        "optimise" => report::optimise(&model),
        "sensitivity" => report::sensitivity(&model),
        other => Err(MaintError::Io(format!("unknown command {other:?}"))),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    let Some(cmd) = args.get(1) else {
        eprintln!(
            "usage: esim-maint calibrate|check|oem|coupling|optimise|sensitivity|dpf [--variant <id>]"
        );
        return ExitCode::from(2);
    };
    let mut variant = DEERE.to_string();
    let mut i = 2;
    while i < args.len() {
        if args[i] == "--variant" {
            if let Some(v) = args.get(i + 1) {
                variant = v.clone();
                i += 2;
                continue;
            }
            eprintln!("esim-maint: --variant requires an argument");
            return ExitCode::from(2);
        }
        if args[i].starts_with('-') {
            eprintln!("esim-maint: unknown option {}", args[i]);
            return ExitCode::from(2);
        }
        variant = args[i].clone();
        i += 1;
    }
    match run(cmd, &variant) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("esim-maint: {e}");
            ExitCode::FAILURE
        }
    }
}

/// The IT4 variant's DOC/DPF: clean drops at the twelve curves, the duty modes at the
/// filter, the ash-cleaning sweep on the OEM, C1 and D2 duties (engine 1's duty
/// definitions, I1), 200 units of 30,000 h each, seed 2026.
fn dpf_study(dir: &std::path::Path) -> Result<(), MaintError> {
    use esim_maint::dpf;
    let m = esim_bench::it4::model()?;
    let (p, d3, rows) = dpf::clean_check(&m)?;
    println!(
        "wall permeability {:.3e} m2; size 3 substrate diameter {:.4} m (size 2: {:.4} m)",
        p.filter.k_wall_m2, d3, p.filter.d_m
    );
    println!(
        "| Curve | Size | Role | Published kPa | Model kPa | Deviation |\n|---|---|---|---|---|---|"
    );
    for r in &rows {
        println!(
            "| {} | {:.0} | {} | {:.2} | {:.2} | {:+.1} % |",
            r.curve,
            r.size,
            if r.fitted { "fitted" } else { "held out" },
            r.published_pa / 1e3,
            r.model_pa / 1e3,
            100.0 * (r.model_pa / r.published_pa - 1.0)
        );
    }
    let wear = esim_maint::wear_params(dir, DEERE)?;
    for name in ["oem", "c1", "d2"] {
        let duty = wear.duty(name)?;
        let modes = dpf::duty_modes(&m, duty)?;
        let rows = dpf::sweep(&p, &modes, 200, 30_000.0, 2026);
        println!("\n### Duty {name}\n");
        print!("{}", dpf::sweep_report(&rows));
    }
    Ok(())
}
