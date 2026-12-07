//! `esim-calibrate`: calibrates an engine and writes its calibration overlay
//! (`data/engines/<engine>/model/<variant>.calibration.toml`).
//!
//! Run after the parameter build (`uv run esim-params build <variant>`):
//! `cargo run --release -p esim-bench --bin esim-calibrate -- [variant]`; the variant defaults
//! to engine 1, `deere-4045-hf285-t3`.

use std::process::ExitCode;

use esim_bench::calibrate::CalibrationOptions;
use esim_bench::model::{DEERE, variant_dir};
use esim_bench::{EngineModel, calibrate};

fn main() -> ExitCode {
    let variant = std::env::args().nth(1).unwrap_or_else(|| DEERE.to_string());
    let dir = match variant_dir(&variant) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("esim-calibrate: {e}");
            return ExitCode::from(2);
        }
    };
    let run = || -> Result<String, esim_bench::BenchError> {
        let base = EngineModel::load_base(&dir, &variant)?;
        let cal = calibrate(
            &base,
            &CalibrationOptions {
                verbose: std::env::var_os("ESIM_VERBOSE").is_some(),
                ..CalibrationOptions::default()
            },
        )?;
        eprintln!(
            "calibrated in {} iterations, last relative change {:.2e}",
            cal.iterations, cal.max_change
        );
        for l in &cal.overlay.leaves {
            eprintln!("{}.{} = {:?} ({})", l.group, l.key, l.value, l.class);
        }
        cal.overlay.to_toml(&base.params)
    };
    match run() {
        Ok(text) => {
            let path = dir.join(format!("{variant}.calibration.toml"));
            if let Err(e) = std::fs::write(&path, text) {
                eprintln!("esim-calibrate: {}: {e}", path.display());
                return ExitCode::from(2);
            }
            println!("{}", path.display());
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("esim-calibrate: {e}");
            ExitCode::from(1)
        }
    }
}
