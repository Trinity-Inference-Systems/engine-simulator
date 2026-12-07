//! Engine 3, the Navistar DT 466 EPA04: `calibrate` writes each variant's calibration
//! overlay, `validate` prints the Appendix A comparison, `sensitivity` recalibrates and
//! validates with each assumption of [`sensitivity::VARIATIONS`] at a bound, `duty` runs
//! the transient cycles.
//!
//! `cargo run --release -p esim-bench --bin esim-dt466 -- calibrate|validate|sensitivity|duty
//! [variant] [--verbose] [--only=<i,j>]`; `--only` runs the sensitivity variations of those
//! indices (0-based, in the order of [`sensitivity::VARIATIONS`]).

use std::process::ExitCode;

use esim_bench::dt466::{VARIANTS, bench, calibrate, dir, sensitivity, validate};
use esim_bench::{BenchError, EngineModel};

fn run(
    cmd: &str,
    variants: &[&str],
    verbose: bool,
    only: Option<&[usize]>,
) -> Result<(), BenchError> {
    for &v in variants {
        match cmd {
            "calibrate" => {
                let base = EngineModel::load_base(&dir(), v)?;
                let cal = calibrate::calibrate(
                    &base,
                    &calibrate::Options {
                        verbose,
                        ..calibrate::Options::default()
                    },
                )?;
                let text = cal
                    .overlay
                    .to_toml(&base.params)?
                    .replace("--bin esim-calibrate", "--bin esim-dt466 -- calibrate");
                let path = dir().join(format!("{v}.calibration.toml"));
                std::fs::write(&path, text)
                    .map_err(|e| BenchError::Io(format!("{}: {e}", path.display())))?;
                eprintln!(
                    "{v}: {} iterations, last change {:.2e}; wrote {}",
                    cal.iterations,
                    cal.max_change,
                    path.display()
                );
            }
            "validate" => {
                let m = esim_bench::dt466::model(v)?;
                print!("{}", validate::report(&validate::validate(&m)?));
            }
            "sensitivity" => {
                let base = EngineModel::load_base(&dir(), v)?;
                let nominal = validate::validate(&esim_bench::dt466::model(v)?)?;
                // The start of every variation's continuation.
                let start = calibrate::calibrate(&base, &calibrate::Options::default())?.warm;
                // Each variation recalibrates its own copy: run them side by side.
                let outcomes = std::thread::scope(|s| {
                    let handles: Vec<_> = sensitivity::VARIATIONS
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| only.is_none_or(|o| o.contains(i)))
                        .map(|(_, &var)| {
                            let (base, start) = (&base, &start);
                            let opts = calibrate::Options {
                                verbose,
                                ..calibrate::Options::default()
                            };
                            s.spawn(move || sensitivity::run_variation(base, var, &opts, start))
                        })
                        .collect();
                    handles
                        .into_iter()
                        .map(|h| {
                            h.join().unwrap_or_else(|_| {
                                Err(BenchError::Calibration("variation panicked".into()))
                            })
                        })
                        .collect::<Result<Vec<_>, _>>()
                })?;
                println!("## {v}\n");
                print!("{}", sensitivity::report(&nominal, &outcomes));
            }
            "duty" => {
                let m = esim_bench::dt466::model(v)?;
                for cycle in bench::Cycle::ALL {
                    let s = bench::run_cycle(&m, cycle)?;
                    let last = s.samples.last();
                    println!(
                        "{v} {}: {} ticks, violation {:?}, margins {:?}, end {:.0} rpm {:.0} N m",
                        cycle.name(),
                        s.ticks,
                        s.violation,
                        s.margins,
                        last.map_or(f64::NAN, |x| x.omega * 30.0 / std::f64::consts::PI),
                        last.map_or(f64::NAN, |x| x.torque_brake)
                    );
                }
            }
            other => {
                return Err(BenchError::Io(format!("unknown command {other}")));
            }
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let verbose = args.iter().any(|a| a == "--verbose");
    let only: Option<Vec<usize>> = args
        .iter()
        .find_map(|a| a.strip_prefix("--only="))
        .map(|l| l.split(',').filter_map(|x| x.parse().ok()).collect());
    let rest: Vec<&str> = args
        .iter()
        .map(String::as_str)
        .filter(|a| !a.starts_with("--"))
        .collect();
    let Some((&cmd, picked)) = rest.split_first() else {
        eprintln!(
            "usage: esim-dt466 calibrate|validate|sensitivity|duty [variant] [--verbose] [--only=<i,j>]"
        );
        return ExitCode::FAILURE;
    };
    let variants: Vec<&str> = if picked.is_empty() {
        VARIANTS.to_vec()
    } else {
        picked.to_vec()
    };
    match run(cmd, &variants, verbose, only.as_deref()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("esim-dt466: {e}");
            ExitCode::FAILURE
        }
    }
}
