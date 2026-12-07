//! `esim-it4`: the IT4 PWX variant's rated-point validation and exhaust-line checks.
//!
//! `cargo run --release -p esim-bench --bin esim-it4 -- validate|egr|sweep`:
//!
//! - `validate`: the twelve rated points at the parameter set's full-load commands
//!   (split-range EGR valve and exhaust throttle at I6, CTM114619 p.504) against the
//!   published curves, Markdown.
//! - `egr`: held-out heat rejection and exhaust temperature at 0, 0.5, 1 and 1.5 times the
//!   full-load EGR fractions of I6, without recalibration.
//! - `sweep`: exhaust throttle closing at 1600 rpm and half the rated fuel, EGR valve at the
//!   rated reference opening (I7): back pressure, EGR fraction and exhaust temperature.

use std::f64::consts::PI;
use std::process::ExitCode;

use esim_bench::BenchError;
use esim_bench::derive::fuel_per_cycle_kg;
use esim_bench::it4::{self, Row, THRESHOLDS};

fn summary(rows: &[Row]) -> String {
    let held: Vec<&Row> = rows.iter().filter(|r| !r.rating.calibration).collect();
    let max = |f: &dyn Fn(&Row) -> f64| held.iter().map(|r| f(r).abs()).fold(0.0, f64::max);
    format!(
        "held out: boost max {:.1} %, air max {:.1} %, torque max {:.1} %, T_exh max {:.0} K, heat rejection max {:.0} %, pass {}/{}",
        100.0 * max(&Row::boost_dev),
        100.0 * max(&Row::air_dev),
        100.0 * max(&Row::torque_dev),
        max(&Row::t_exh_dev_k),
        100.0 * max(&Row::q_rej_dev),
        held.iter().filter(|r| r.passes(&THRESHOLDS)).count(),
        held.len()
    )
}

fn run(cmd: &str) -> Result<String, BenchError> {
    let m = it4::model()?;
    match cmd {
        "validate" => {
            let rows = it4::validate(&m)?;
            let egr: Vec<String> = rows
                .iter()
                .map(|r| {
                    format!(
                        "{}: dp {:.1} kPa (egr {:.0}%, u={:.2}, thr={:.2})",
                        r.rating.curve,
                        (r.model.point.p_em_pa - r.model.point.p_im_pa) / 1e3,
                        100.0 * r.model.egr_fraction,
                        r.model.commands[0],
                        r.model.commands[1],
                    )
                })
                .collect();
            Ok(format!(
                "parameter-set hash `{}`\n\n{}\n{}\n\nDriving pressure difference for EGR at the rated points: {}\n",
                m.params.hash(),
                it4::report(&rows),
                summary(&rows),
                egr.join("; ")
            ))
        }
        "egr" => {
            // The held-out checks of the EGR assumption I6 at 0, 0.5, 1 and 1.5 times its
            // nominal fractions, without recalibration.
            let mut s = String::new();
            for k in [0.0, 0.5, 1.0, 1.5] {
                match it4::validate_with(&m, k) {
                    Ok(rows) => {
                        let held: Vec<&Row> =
                            rows.iter().filter(|r| !r.rating.calibration).collect();
                        let mean = |f: &dyn Fn(&Row) -> f64| {
                            held.iter().map(|r| f(r)).sum::<f64>() / held.len() as f64
                        };
                        s += &format!(
                            "EGR x {k:.1}: held-out mean heat rejection {:+.1} %, mean exhaust temperature {:+.0} K, mean boost {:+.1} %, mean air {:+.1} %\n",
                            100.0 * mean(&Row::q_rej_dev),
                            mean(&Row::t_exh_dev_k),
                            100.0 * mean(&Row::boost_dev),
                            100.0 * mean(&Row::air_dev)
                        );
                    }
                    Err(e) => s += &format!("EGR x {k:.1}: no result: {e}\n"),
                }
            }
            Ok(s)
        }
        "sweep" => {
            let rs = it4::ratings(&m)?;
            let cal = rs
                .iter()
                .find(|r| r.calibration)
                .ok_or_else(|| BenchError::Derivation("no calibration curve".into()))?;
            let n_cyl = m.s("cyl", "n_cyl")?;
            let q = 0.5 * fuel_per_cycle_kg(cal.bsfc_kg_per_j, cal.torque_n_m, n_cyl);
            let omega = 1600.0 * PI / 30.0;
            let u_egr = m.s("egr_design", "u_ref_rated")?;
            let pts = it4::throttle_sweep(&m, omega, q, u_egr, &[0.0, 0.2, 0.4, 0.6, 0.8])?;
            let mut s = String::from(
                "| Throttle | p_to kPa | p_em kPa | p_im kPa | EGR fraction | T_to degC | Torque N m |\n|---|---|---|---|---|---|---|\n",
            );
            for p in &pts {
                let q = &p.point.point;
                s += &format!(
                    "| {:.1} | {:.1} | {:.1} | {:.1} | {:.3} | {:.0} | {:.1} |\n",
                    p.throttle,
                    q.p_to_pa / 1e3,
                    q.p_em_pa / 1e3,
                    q.p_im_pa / 1e3,
                    p.point.egr_fraction,
                    q.t_to_k - 273.15,
                    q.torque_n_m
                );
            }
            Ok(s)
        }
        other => Err(BenchError::Io(format!(
            "unknown command {other}: validate|egr|sweep"
        ))),
    }
}

fn main() -> ExitCode {
    let cmd = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "validate".to_string());
    match run(&cmd) {
        Ok(s) => {
            print!("{s}");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("esim-it4: {e}");
            ExitCode::from(1)
        }
    }
}
