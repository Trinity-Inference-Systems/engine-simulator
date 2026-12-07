//! An engine model from its description: topology, parameter set and calibration
//! overlay, the plants built from them, and the held inputs the bench writes each tick
//! (ambient boundary, accessories, cooler cold side).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use esim_engine::description::{LeafValue, unit_for_key, working_gas};
use esim_engine::{AirPath, BuildOptions, CrankMode, ParameterSet, Plant, build_plant};
use esim_plant::GasPoint;
use esim_thermo::WorkingGas;

use crate::error::BenchError;

/// Variant id of engine 1.
pub const DEERE: &str = "deere-4045-hf285-t3";

/// Modelled engine families.
///
/// Exhaustive enum dispatch replaces string prefix matching across the bench,
/// maintenance, runner, and Python binding crates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EngineFamily {
    /// John Deere 4045HF285 PowerTech Plus Tier 3 (4.5 L, wastegated).
    DeereT3,
    /// John Deere 4045HFG92 / PWX Interim Tier 4 (4.5 L, cooled EGR + DOC/DPF).
    DeereIt4,
    /// Detroit Diesel Series 60 12.7 L DDEC IV.
    DdcS60,
    /// Navistar DT 466 EPA 04 (7.6 L, HEUI, VGT + cooled EGR).
    NavistarDt466,
}

impl EngineFamily {
    /// Classifies a recognised variant id into its engine family.
    #[must_use]
    pub fn from_variant(variant: &str) -> Option<Self> {
        match variant {
            DEERE => Some(Self::DeereT3),
            crate::it4::VARIANT => Some(Self::DeereIt4),
            "ddc-s60-12.7-ddec4" | "ddc-s60-12.7-ddec4-premium" => Some(Self::DdcS60),
            crate::dt466::VARIANT | crate::dt466::VARIANT_245 => Some(Self::NavistarDt466),
            _ => None,
        }
    }

    /// Classifies a variant id or returns [`BenchError::UnknownVariant`] for an unknown id.
    ///
    /// # Errors
    ///
    /// [`BenchError::UnknownVariant`] when `variant` is not a recognised engine variant.
    pub fn parse_variant(variant: &str) -> Result<Self, BenchError> {
        Self::from_variant(variant).ok_or_else(|| BenchError::UnknownVariant(variant.to_string()))
    }
}

/// The model directory of engine 1 in the repository.
#[must_use]
pub fn deere_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/engines/deere-4045/model")
}

/// The model directory `data/engines/<engine>/model` of an engine in the repository.
#[must_use]
pub fn engine_dir(engine: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../data/engines")
        .join(engine)
        .join("model")
}

/// The model directory holding `<variant>.plant.toml`, searched over every engine of the
/// repository.
///
/// # Errors
///
/// [`BenchError::Io`] when no engine has a model of `variant`.
pub fn variant_dir(variant: &str) -> Result<PathBuf, BenchError> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/engines");
    let entries =
        std::fs::read_dir(&root).map_err(|e| BenchError::Io(format!("{}: {e}", root.display())))?;
    let mut dirs: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path().join("model"))
        .filter(|d| d.join(format!("{variant}.plant.toml")).is_file())
        .collect();
    dirs.sort();
    dirs.into_iter()
        .next()
        .ok_or_else(|| BenchError::Io(format!("no engine model for variant {variant}")))
}

fn read(path: &Path) -> Result<String, BenchError> {
    std::fs::read_to_string(path).map_err(|e| BenchError::Io(format!("{}: {e}", path.display())))
}

/// One leaf of the calibration overlay: a value the parameter build cannot compute.
#[derive(Clone, Debug, PartialEq)]
pub struct OverlayLeaf {
    /// Group name (must exist in the parameter set).
    pub group: String,
    /// Leaf key; its unit follows from the suffix.
    pub key: String,
    /// The value in SI.
    pub value: f64,
    /// `derived` or `calibrated`.
    pub class: &'static str,
    /// The derivation (derived) or the calibration record (calibrated).
    pub text: String,
}

/// The calibration overlay: derived and calibrated leaves plus a free-form record.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    /// The leaves, written sorted by group and key.
    pub leaves: Vec<OverlayLeaf>,
    /// `[calibration]` record lines (`key = value` TOML).
    pub record: Vec<(String, String)>,
}

impl Overlay {
    /// Sets (adds or replaces) one leaf.
    pub fn set(&mut self, group: &str, key: &str, value: f64, class: &'static str, text: &str) {
        let leaf = OverlayLeaf {
            group: group.to_string(),
            key: key.to_string(),
            value,
            class,
            text: text.to_string(),
        };
        match self
            .leaves
            .iter_mut()
            .find(|l| l.group == group && l.key == key)
        {
            Some(l) => *l = leaf,
            None => self.leaves.push(leaf),
        }
    }

    /// The value of one leaf.
    #[must_use]
    pub fn get(&self, group: &str, key: &str) -> Option<f64> {
        self.leaves
            .iter()
            .find(|l| l.group == group && l.key == key)
            .map(|l| l.value)
    }

    /// The overlay as TOML in the parameter-set format, groups typed from `base`.
    ///
    /// # Errors
    ///
    /// [`BenchError::Derivation`] for a leaf whose group is not in `base`.
    pub fn to_toml(&self, base: &ParameterSet) -> Result<String, BenchError> {
        let mut leaves = self.leaves.clone();
        leaves.sort_by(|a, b| (&a.group, &a.key).cmp(&(&b.group, &b.key)));
        let mut s = String::from(
            "# Calibration overlay: values the parameter build cannot compute without the\n\
             # kernel's equations (class derived) and fitted values (class calibrated).\n\
             # Written by `cargo run --release -p esim-bench --bin esim-calibrate`; do not edit.\n",
        );
        if !self.record.is_empty() {
            s.push_str("\n[calibration]\n");
            for (k, v) in &self.record {
                let _ = writeln!(s, "{k} = {v}");
            }
        }
        let mut current = "";
        for l in &leaves {
            let kind = &base
                .groups
                .get(&l.group)
                .ok_or_else(|| BenchError::Derivation(format!("no group {}", l.group)))?
                .kind;
            if l.group != current {
                let _ = write!(s, "\n[groups.{}]\ntype = \"{kind}\"\n", l.group);
                current = &l.group;
            }
            let field = if l.class == "calibrated" {
                "calibration"
            } else {
                "derivation"
            };
            if !l.value.is_finite() {
                return Err(BenchError::Derivation(format!(
                    "non-finite overlay value for {}.{}",
                    l.group, l.key
                )));
            }
            let escaped = l
                .text
                .replace('\\', "\\\\")
                .replace('"', "\\\"")
                .replace('\n', "\\n")
                .replace('\r', "\\r")
                .replace('\t', "\\t");
            let _ = write!(
                s,
                "\n[groups.{}.{}]\nvalue = {:?}\nunit = \"{}\"\nclass = \"{}\"\n{field} = \"{escaped}\"\n",
                l.group,
                l.key,
                l.value,
                unit_for_key(&l.key),
                l.class,
            );
        }
        Ok(s)
    }
}

/// An engine model: its topology and parameter set (with the overlay merged when
/// present) and the working gas.
#[derive(Clone, Debug)]
pub struct EngineModel {
    /// Variant id.
    pub variant: String,
    /// The topology TOML.
    pub topology: String,
    /// The parameter set.
    pub params: ParameterSet,
    /// The working gas of the `gas` group.
    pub gas: WorkingGas,
}

impl EngineModel {
    /// The topology and parameter set of `variant` in `dir`, without the overlay.
    ///
    /// # Errors
    ///
    /// [`BenchError::Io`] or [`BenchError::Description`].
    pub fn load_base(dir: &Path, variant: &str) -> Result<Self, BenchError> {
        let topology = read(&dir.join(format!("{variant}.plant.toml")))?;
        let mut params =
            ParameterSet::from_toml(&read(&dir.join(format!("{variant}.params.toml")))?)?;
        // Referenced parameter sets (the LGPL LiU base maps) supply defaults for leaves
        // the engine's own file does not set; paths are repository-relative.
        if let Some(refs) = params.meta.get("references").cloned() {
            let root = dir
                .ancestors()
                .find(|p| p.join("data").join("engines").is_dir())
                .ok_or_else(|| BenchError::Io(format!("{}: no repository root", dir.display())))?;
            for rel in refs.split(',').map(str::trim).filter(|s| !s.is_empty()) {
                params.merge_defaults(&read(&root.join(rel))?)?;
            }
        }
        let gas = working_gas(&params, "gas")?;
        Ok(Self {
            variant: variant.to_string(),
            topology,
            params,
            gas,
        })
    }

    /// The model with the calibration overlay `<variant>.calibration.toml` merged.
    ///
    /// # Errors
    ///
    /// As [`EngineModel::load_base`]; a missing overlay is [`BenchError::Io`].
    pub fn load(dir: &Path, variant: &str) -> Result<Self, BenchError> {
        let mut m = Self::load_base(dir, variant)?;
        let overlay = read(&dir.join(format!("{variant}.calibration.toml")))?;
        m.params.merge_overlay(&overlay)?;
        Ok(m)
    }

    /// This model in a named alternative configuration of the sensitivity study: the
    /// topology `<variant>.<name>.plant.toml` in place of the model's, and the groups of
    /// `<variant>.<name>.params.toml` merged into its parameter set.
    ///
    /// # Errors
    ///
    /// [`BenchError::Io`] for a missing file, [`BenchError::Description`] for groups that
    /// conflict with the set's.
    pub fn with_alternative(&self, dir: &Path, name: &str) -> Result<Self, BenchError> {
        let mut m = self.clone();
        m.topology = read(&dir.join(format!("{}.{name}.plant.toml", self.variant)))?;
        m.params.merge_overlay(&read(
            &dir.join(format!("{}.{name}.params.toml", self.variant)),
        )?)?;
        Ok(m)
    }

    /// Engine 1, calibrated.
    ///
    /// # Errors
    ///
    /// As [`EngineModel::load`].
    pub fn deere() -> Result<Self, BenchError> {
        Self::load(&deere_dir(), DEERE)
    }

    /// Recomputes `self.gas` from `self.params`'s `[groups.gas]` after parameter mutations
    /// (such as sensitivity variations of `fuel_h_per_c`).
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] if `[groups.gas]` is invalid.
    pub fn refresh_gas(&mut self) -> Result<(), BenchError> {
        self.gas = working_gas(&self.params, "gas")?;
        Ok(())
    }

    /// This model with `overlay` merged (the calibration's iterates).
    ///
    /// # Errors
    ///
    /// As [`ParameterSet::merge_overlay`].
    pub fn with_overlay(&self, overlay: &Overlay) -> Result<Self, BenchError> {
        let mut m = self.clone();
        m.params.merge_overlay(&overlay.to_toml(&self.params)?)?;
        m.refresh_gas()?;
        Ok(m)
    }

    /// A scalar parameter.
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] when it is missing or not a scalar.
    pub fn s(&self, group: &str, key: &str) -> Result<f64, BenchError> {
        Ok(self.params.scalar(group, key)?)
    }

    /// A vector parameter.
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] when it is missing or not a vector.
    pub fn v(&self, group: &str, key: &str) -> Result<Vec<f64>, BenchError> {
        match &self.params.leaf(group, key)?.value {
            LeafValue::Vector(v) => Ok(v.clone()),
            _ => Err(BenchError::Derivation(format!(
                "{group}.{key} is not a vector"
            ))),
        }
    }

    /// A table parameter (rows).
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] when it is missing, or [`BenchError::Derivation`] when it
    /// is not a table.
    pub fn table(&self, group: &str, key: &str) -> Result<Vec<Vec<f64>>, BenchError> {
        match &self.params.leaf(group, key)?.value {
            LeafValue::Table(v) => Ok(v.clone()),
            _ => Err(BenchError::Derivation(format!(
                "{group}.{key} is not a table"
            ))),
        }
    }

    /// The test conditions: ambient pressure (Pa) and temperature (K), fuel temperature
    /// (K).
    ///
    /// # Errors
    ///
    /// As [`EngineModel::s`].
    pub fn conditions(&self) -> Result<Conditions, BenchError> {
        Ok(Conditions {
            p_amb_pa: self.s("conditions", "p_amb_pa")?,
            t_amb_k: self.s("conditions", "t_amb_k")?,
            t_fuel_k: self.s("conditions", "t_fuel_k")?,
        })
    }

    /// The plant in crank mode `mode`, with the ambient boundary, fuel temperature and
    /// fan state held for `conditions`.
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] for a rejected description.
    pub fn plant(&self, mode: CrankMode, conditions: &Conditions) -> Result<Plant, BenchError> {
        // Test restrictions of zero are absent elements (derivation).
        let topology = crate::derive::topology_without_absent(self)?;
        let mut plant = build_plant(
            &topology,
            &self.params,
            &BuildOptions {
                crank_mode: Some(mode),
                integration: None,
            },
        )?;
        hold_ambient(&mut plant.air, &self.gas, conditions);
        Ok(plant)
    }
}

/// Ambient and fuel conditions of a run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Conditions {
    /// Ambient pressure (Pa).
    pub p_amb_pa: f64,
    /// Ambient temperature (K).
    pub t_amb_k: f64,
    /// Fuel temperature (K).
    pub t_fuel_k: f64,
}

/// A gas point of the working gas.
#[must_use]
pub fn gas_point(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
    let r = gas.r_j_per_kg_k(f);
    GasPoint {
        p_pa,
        t_k,
        f,
        r_j_per_kg_k: r,
        cp_j_per_kg_k: gas.cp_j_per_kg_k(t_k, f),
        gamma: gas.gamma(t_k, f),
        h_j_per_kg: gas.h_j_per_kg(t_k, f),
        rho_kg_per_m3: p_pa / (r * t_k),
    }
}

/// Holds the ambient boundary (every boundary of the plant is the ambient), the thermal
/// network's ambient, the fuel temperature and a direct-drive fan.
pub fn hold_ambient(air: &mut AirPath, gas: &WorkingGas, c: &Conditions) {
    let amb = gas_point(gas, c.p_amb_pa, c.t_amb_k, 0.0);
    let held = air.held_mut();
    held.boundaries.fill(amb);
    held.t_amb_k = c.t_amb_k;
    held.rho_amb_kg_per_m3 = amb.rho_kg_per_m3;
    held.t_fuel_k = c.t_fuel_k;
    held.s_fan = 1.0;
    held.ram_air_m3_per_s = 0.0;
}

/// Holds the speed-dependent inputs for crank speed `omega` (rad/s): water pump power to
/// the coolant, accessory power on the crank (water pump, plus the fan when
/// `fan_on_crank`), and the cooling-air side of every air-cooled cooler (fan flow at
/// ambient temperature, A7). Coolers cooled by the engine coolant (an EGR cooler) are left
/// as they are: the thermal state holds their inlet temperature and the engine's driver
/// their coolant flow. The plant must have a thermal network.
pub fn hold_speed_inputs(
    plant_air: &mut AirPath,
    thermal: &esim_plant::ThermalNetworkParams,
    omega: f64,
    fan_on_crank: bool,
) {
    let n_rpm = omega.max(0.0) * 30.0 / std::f64::consts::PI;
    let held = plant_air.held_mut();
    let p_wp = thermal.pump.power_w(n_rpm);
    let p_fan = thermal
        .fan
        .power_w(n_rpm, held.s_fan, held.rho_amb_kg_per_m3);
    held.p_water_pump_w = p_wp;
    held.p_acc_w = p_wp + if fan_on_crank { p_fan } else { 0.0 };
    let mdot_air = thermal.fan.air_mass_flow_kg_per_s(
        n_rpm,
        held.s_fan,
        held.rho_amb_kg_per_m3,
        held.ram_air_m3_per_s,
    );
    let t_amb = held.t_amb_k;
    for i in 0..plant_air.held().coolers.len() {
        if plant_air.coolant_cooler_holds().contains(&i) {
            continue;
        }
        let c = &mut plant_air.held_mut().coolers[i];
        c.mdot_kg_per_s = mdot_air;
        c.cp_j_per_kg_k = thermal.cp_air_j_per_kg_k;
        c.t_k = t_amb;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_family_classifies_all_known_variants_and_rejects_unknown() {
        assert_eq!(
            EngineFamily::from_variant("deere-4045-hf285-t3"),
            Some(EngineFamily::DeereT3)
        );
        assert_eq!(
            EngineFamily::from_variant("deere-4045-it4-below-130kw"),
            Some(EngineFamily::DeereIt4)
        );
        assert_eq!(
            EngineFamily::from_variant("ddc-s60-12.7-ddec4"),
            Some(EngineFamily::DdcS60)
        );
        assert_eq!(
            EngineFamily::from_variant("ddc-s60-12.7-ddec4-premium"),
            Some(EngineFamily::DdcS60)
        );
        assert_eq!(
            EngineFamily::from_variant("navistar-dt466-epa04"),
            Some(EngineFamily::NavistarDt466)
        );
        assert_eq!(
            EngineFamily::from_variant("navistar-dt466-epa04-245hp"),
            Some(EngineFamily::NavistarDt466)
        );
        assert_eq!(EngineFamily::from_variant("unknown-engine"), None);
        assert!(EngineFamily::parse_variant("unknown-engine").is_err());
    }
}
