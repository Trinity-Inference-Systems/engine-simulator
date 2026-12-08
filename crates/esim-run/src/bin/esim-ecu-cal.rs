//! Writes a Deere 4045 variant's controller calibration derived from its nominal plant
//! (`<variant>.ecu-calibration.toml`, Q31, Q33).

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, variant_dir};
use esim_run::build::model_file;
use esim_run::ecucal::{derive, to_toml};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let mut variant = DEERE.to_string();
    while let Some(a) = args.next() {
        if a == "--variant" {
            variant = args.next().ok_or("--variant expects a variant id")?;
        } else {
            return Err(format!("unknown argument {a:?} (expected [--variant <id>])").into());
        }
    }
    let dir = variant_dir(&variant)?;
    let model = EngineModel::load(&dir, &variant)?;
    let cal = derive(&model)?;
    let path = model_file(&dir, &variant, "ecu-calibration.toml");
    std::fs::write(&path, to_toml(&cal, &variant))?;
    println!("wrote {}", path.display());
    Ok(())
}
