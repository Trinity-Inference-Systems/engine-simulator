//! The TOML engine description (design document section 2): a hand-written topology that
//! names components, ports and parameter groups, and a parameter set of SI values with
//! provenance, built from facts by the Python parameter build, plus the calibration
//! overlay the calibration writes.
//!
//! [`ParameterSet`] reads a parameter set, checks every leaf's `unit` against the unit its
//! identifier suffix implies (design document section 2.4, check 1), merges an overlay that
//! adds leaves without replacing any, and hashes the whole set. [`build_plant`] reads a
//! topology and compiles it with the groups it names into a [`Plant`]; a group it reads must
//! have the component kind's `type`, every leaf the component needs, and no leaf it does
//! not read. The kernel reads only `value` and `unit`; the provenance (`class`, `facts`,
//! `assumptions`, `derivation`, `note`) travels into the hash.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use esim_plant::{
    Arrangement, ChenFlynn, CombustionEfficiency, Compressor, CompressorMap, CompressorScale,
    Coolant, Crankshaft, CubicEfficiency, CylinderBank, CylinderParams, DesignPoint,
    EllipseCompressor, EllipseParams, ExhaustClosure, Fan, FilmConductance, Fouling, Friction,
    FuelData, Geometry, HeatExchanger, IndicatedEfficiency, IsentropicModel, MapReference,
    NozzleTurbine, PeakPressure, Pumping, Shaft, Side, ThermalNetworkParams, Thermostat, Turbine,
    TurbineEfficiency, TurbineMap, TurbineScale, VgtArea, ViscosityCorrection,
    VolumetricEfficiency, WallHeat, WallNode, Walther, WaterPump, turbo::Causality,
};
use esim_thermo::{DryAir, Fuel, WorkingGas};
use sha2::{Digest, Sha256};
use toml::{Table, Value};

use crate::airpath::{AREA_CURVE_MAX, AreaLaw, CrankMode};
use crate::error::BuildError;
use crate::held::ColdSide;
use crate::spec::{BoundaryKind, IntegrationSettings, Integrator, Plant, PlantSpec};

/// Why an engine description was rejected.
#[derive(Debug, Clone, PartialEq)]
pub enum DescriptionError {
    /// The text is not valid TOML, or a table or field has the wrong shape; the message
    /// says where.
    Parse(String),
    /// A leaf's `unit` differs from the unit its identifier suffix implies.
    Unit {
        /// Group name.
        group: String,
        /// Leaf key.
        key: String,
        /// The unit the file states.
        unit: String,
        /// The unit the suffix implies.
        expected: &'static str,
    },
    /// The topology names a group the parameter set lacks.
    MissingGroup {
        /// Group name.
        group: String,
    },
    /// A group's `type` does not match the component kind that reads it.
    GroupType {
        /// Group name.
        group: String,
        /// The type the component needs.
        expected: &'static str,
        /// The type the file states.
        found: String,
    },
    /// A leaf the component needs is missing.
    MissingLeaf {
        /// Group name.
        group: String,
        /// Leaf key.
        key: String,
    },
    /// A leaf of a group the component reads is not one it uses.
    UnknownLeaf {
        /// Group name.
        group: String,
        /// Leaf key.
        key: String,
    },
    /// A leaf has the wrong shape (scalar, vector of a length, text).
    Shape {
        /// Group name.
        group: String,
        /// Leaf key.
        key: String,
        /// What was expected.
        expected: &'static str,
    },
    /// An overlay leaf already exists in the parameter set.
    OverlayConflict {
        /// Group name.
        group: String,
        /// Leaf key.
        key: String,
    },
    /// A component rejected its parameters; the message names it.
    Component {
        /// Group name.
        group: String,
        /// The component's error.
        message: String,
    },
    /// The assembled description was rejected by [`PlantSpec::build`].
    Build(BuildError),
}

impl fmt::Display for DescriptionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parse(m) => write!(f, "description: {m}"),
            Self::Unit {
                group,
                key,
                unit,
                expected,
            } => write!(
                f,
                "parameter {group}.{key}: unit {unit:?}, its suffix implies {expected:?}"
            ),
            Self::MissingGroup { group } => write!(f, "parameter group {group} missing"),
            Self::GroupType {
                group,
                expected,
                found,
            } => write!(
                f,
                "parameter group {group}: type {found:?}, expected {expected:?}"
            ),
            Self::MissingLeaf { group, key } => write!(f, "parameter {group}.{key} missing"),
            Self::UnknownLeaf { group, key } => {
                write!(f, "parameter {group}.{key} is not read by the component")
            }
            Self::Shape {
                group,
                key,
                expected,
            } => write!(f, "parameter {group}.{key}: expected {expected}"),
            Self::OverlayConflict { group, key } => {
                write!(f, "overlay parameter {group}.{key} already exists")
            }
            Self::Component { group, message } => write!(f, "group {group}: {message}"),
            Self::Build(e) => write!(f, "build: {e}"),
        }
    }
}

impl std::error::Error for DescriptionError {}

impl From<BuildError> for DescriptionError {
    fn from(e: BuildError) -> Self {
        Self::Build(e)
    }
}

/// Identifier suffix to SI unit, longest suffix first where suffixes overlap. A key with
/// none of these suffixes is dimensionless (`"1"`).
const SUFFIX_UNITS: &[(&str, &str)] = &[
    ("_n_m_s_per_rad", "N m s/rad"),
    ("_m_per_s_k", "m/(s K)"),
    ("_pa_s2_per_m2", "Pa s2/m2"),
    ("_kg_s_per_rad", "kg s/rad"),
    ("_n_m_per_rad", "N m/rad"),
    ("_j_per_kg_k", "J/(kg K)"),
    ("_m_per_s", "m/s"),
    ("_pa_s_per_m", "Pa s/m"),
    ("_w_per_m_k", "W/(m K)"),
    ("_kg_per_m3", "kg/m3"),
    ("_rad_per_s", "rad/s"),
    ("_m2_per_s", "m2/s"),
    ("_m3_per_s", "m3/s"),
    ("_kg_per_s", "kg/s"),
    ("_kg_per_j", "kg/J"),
    ("_kg_per_rad", "kg/rad"),
    ("_j_per_kg", "J/kg"),
    ("_j_per_mol", "J/mol"),
    ("_per_deg2", "1/deg2"),
    ("_per_m2", "1/m2"),
    ("_per_m", "1/m"),
    ("_deg", "deg"),
    ("_j_per_k", "J/K"),
    ("_w_per_k", "W/K"),
    ("_n_m_s", "N m s"),
    ("_kg_m2", "kg m2"),
    ("_per_k", "1/K"),
    ("_per_s", "1/s"),
    ("_pa_s", "Pa s"),
    ("_n_m", "N m"),
    ("_m3", "m3"),
    ("_m2", "m2"),
    ("_kg", "kg"),
    ("_ohm", "ohm"),
    ("_volt", "V"),
    ("_amp", "A"),
    ("_rad", "rad"),
    ("_pa", "Pa"),
    ("_m", "m"),
    ("_k", "K"),
    ("_s", "s"),
    ("_w", "W"),
];

/// The SI unit a parameter identifier implies by its suffix (design document section 2.4).
#[must_use]
pub fn unit_for_key(key: &str) -> &'static str {
    let mut best: Option<(&str, &'static str)> = None;
    for &(suffix, unit) in SUFFIX_UNITS {
        if key.ends_with(suffix) && best.is_none_or(|(s, _)| suffix.len() > s.len()) {
            best = Some((suffix, unit));
        }
    }
    best.map_or("1", |(_, u)| u)
}

/// The value of one leaf.
#[derive(Clone, Debug, PartialEq)]
pub enum LeafValue {
    /// A number.
    Scalar(f64),
    /// A flat array of numbers.
    Vector(Vec<f64>),
    /// An array of rows.
    Table(Vec<Vec<f64>>),
}

/// One parameter: its value, unit and provenance class; the remaining provenance is kept as
/// canonical text for the hash.
#[derive(Clone, Debug, PartialEq)]
pub struct Leaf {
    /// The value in SI.
    pub value: LeafValue,
    /// The SI unit, equal to the unit the key's suffix implies.
    pub unit: String,
    /// The provenance class: `fact`, `derived`, `assumed` or `calibrated`.
    pub class: String,
    /// The other provenance fields (`facts`, `assumptions`, `derivation`, `note`,
    /// `calibration`) as canonical text, for the hash.
    pub provenance: String,
}

/// A parameter group: the component type and its leaves.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamGroup {
    /// Component type (`volume`, `orifice`, `compressor`, ...).
    pub kind: String,
    /// Leaves by key.
    pub leaves: BTreeMap<String, Leaf>,
}

/// A parameter set (design document section 2.3).
#[derive(Clone, Debug, PartialEq)]
pub struct ParameterSet {
    /// The `[meta]` table, as text.
    pub meta: BTreeMap<String, String>,
    /// Groups by name.
    pub groups: BTreeMap<String, ParamGroup>,
}

fn parse_number(v: &Value) -> Option<f64> {
    match v {
        Value::Float(x) if x.is_finite() => Some(*x),
        Value::Integer(i) => Some(*i as f64),
        _ => None,
    }
}

fn parse_value(v: &Value) -> Option<LeafValue> {
    if let Some(x) = parse_number(v) {
        return Some(LeafValue::Scalar(x));
    }
    let Value::Array(items) = v else {
        return None;
    };
    if items.iter().all(|i| matches!(i, Value::Array(_))) && !items.is_empty() {
        let mut rows = Vec::with_capacity(items.len());
        for row in items {
            let Value::Array(cells) = row else {
                return None;
            };
            rows.push(
                cells
                    .iter()
                    .map(parse_number)
                    .collect::<Option<Vec<f64>>>()?,
            );
        }
        return Some(LeafValue::Table(rows));
    }
    items
        .iter()
        .map(parse_number)
        .collect::<Option<Vec<f64>>>()
        .map(LeafValue::Vector)
}

fn canonical_number(x: f64) -> String {
    // Rust's `{:?}` for f64 is the shortest decimal that round-trips.
    format!("{x:?}")
}

fn canonical_value(v: &LeafValue) -> String {
    match v {
        LeafValue::Scalar(x) => canonical_number(*x),
        LeafValue::Vector(xs) => format!(
            "[{}]",
            xs.iter()
                .map(|x| canonical_number(*x))
                .collect::<Vec<_>>()
                .join(",")
        ),
        LeafValue::Table(rows) => format!(
            "[{}]",
            rows.iter()
                .map(|r| canonical_value(&LeafValue::Vector(r.clone())))
                .collect::<Vec<_>>()
                .join(",")
        ),
    }
}

impl ParameterSet {
    /// Reads a parameter set (`[meta]` and `[groups.<name>]` tables with leaves `{ value,
    /// unit, class, ... }`), checking every unit against its key's suffix.
    ///
    /// # Errors
    ///
    /// [`DescriptionError::Parse`] for invalid TOML or a leaf of the wrong shape,
    /// [`DescriptionError::Unit`] for a unit that does not match its suffix.
    pub fn from_toml(text: &str) -> Result<Self, DescriptionError> {
        let mut set = Self {
            meta: BTreeMap::new(),
            groups: BTreeMap::new(),
        };
        set.merge_overlay(text)?;
        Ok(set)
    }

    /// Adds the meta entries and leaves of `text` (same format) to the set: a new group
    /// is created with its `type`, an existing group must have the same `type`, and a leaf
    /// that already exists is a conflict, so an overlay never silently replaces a value.
    ///
    /// # Errors
    ///
    /// As [`ParameterSet::from_toml`], and [`DescriptionError::OverlayConflict`] for a
    /// leaf that exists already.
    /// Merges a calibration overlay TOML string into this parameter set. Every leaf in the
    /// overlay must be absent from `self` (`OverlayConflict` otherwise).
    ///
    /// # Errors
    ///
    /// [`DescriptionError`] on parse failure, unit mismatch, group-type mismatch, or a leaf
    /// that already exists in `self`.
    pub fn merge_overlay(&mut self, text: &str) -> Result<(), DescriptionError> {
        self.merge_toml(text, false)
    }

    /// Merges a referenced default parameter set (e.g. a shared base map) into `self`:
    /// leaves already present in `self` are kept, so an engine's own parameter file takes
    /// precedence over its references.
    ///
    /// # Errors
    ///
    /// [`DescriptionError`] on parse failure, unit mismatch, or group-type mismatch.
    pub fn merge_defaults(&mut self, text: &str) -> Result<(), DescriptionError> {
        self.merge_toml(text, true)
    }

    fn merge_toml(&mut self, text: &str, skip_existing: bool) -> Result<(), DescriptionError> {
        let doc: Table = text
            .parse()
            .map_err(|e: toml::de::Error| DescriptionError::Parse(e.to_string()))?;
        for (key, value) in &doc {
            match (key.as_str(), value) {
                ("meta", Value::Table(t)) => {
                    for (k, v) in t {
                        if skip_existing && self.meta.contains_key(k) {
                            continue;
                        }
                        let s = match v {
                            Value::String(s) => s.clone(),
                            other => other.to_string(),
                        };
                        self.meta.insert(k.clone(), s);
                    }
                }
                ("groups", Value::Table(groups)) => {
                    for (name, g) in groups {
                        let Value::Table(g) = g else {
                            return Err(DescriptionError::Parse(format!(
                                "groups.{name} is not a table"
                            )));
                        };
                        self.merge_group(name, g, skip_existing)?;
                    }
                }
                (other, _) => {
                    // Other top-level tables (a calibration record) belong to the
                    // provenance only.
                    if !(skip_existing && self.meta.contains_key(other)) {
                        self.meta.insert(other.to_string(), value.to_string());
                    }
                }
            }
        }
        Ok(())
    }

    fn merge_group(
        &mut self,
        name: &str,
        g: &Table,
        skip_existing: bool,
    ) -> Result<(), DescriptionError> {
        let kind = match g.get("type") {
            Some(Value::String(s)) => s.clone(),
            _ => {
                return Err(DescriptionError::Parse(format!(
                    "groups.{name} has no string type"
                )));
            }
        };
        let group = self
            .groups
            .entry(name.to_string())
            .or_insert_with(|| ParamGroup {
                kind: kind.clone(),
                leaves: BTreeMap::new(),
            });
        if group.kind != kind {
            return Err(DescriptionError::Parse(format!(
                "groups.{name}: type {kind:?} differs from {:?}",
                group.kind
            )));
        }
        for (key, leaf) in g {
            if key == "type" {
                continue;
            }
            let Value::Table(leaf) = leaf else {
                return Err(DescriptionError::Parse(format!(
                    "groups.{name}.{key} is not a leaf table"
                )));
            };
            let value = leaf.get("value").and_then(parse_value).ok_or_else(|| {
                DescriptionError::Parse(format!("groups.{name}.{key}: no numeric value"))
            })?;
            let unit = match leaf.get("unit") {
                Some(Value::String(u)) => u.clone(),
                _ => {
                    return Err(DescriptionError::Parse(format!(
                        "groups.{name}.{key}: no unit"
                    )));
                }
            };
            let expected = unit_for_key(key);
            if unit != expected {
                return Err(DescriptionError::Unit {
                    group: name.to_string(),
                    key: key.clone(),
                    unit,
                    expected,
                });
            }
            let class = match leaf.get("class") {
                Some(Value::String(c)) => c.clone(),
                _ => {
                    return Err(DescriptionError::Parse(format!(
                        "groups.{name}.{key}: no class"
                    )));
                }
            };
            let mut provenance = String::new();
            for (k, v) in leaf {
                if !matches!(k.as_str(), "value" | "unit" | "class") {
                    provenance.push_str(k);
                    provenance.push('=');
                    provenance.push_str(&v.to_string());
                    provenance.push(';');
                }
            }
            if group.leaves.contains_key(key) {
                if skip_existing {
                    continue;
                }
                return Err(DescriptionError::OverlayConflict {
                    group: name.to_string(),
                    key: key.clone(),
                });
            }
            group.leaves.insert(
                key.clone(),
                Leaf {
                    value,
                    unit,
                    class,
                    provenance,
                },
            );
        }
        Ok(())
    }

    /// The leaf `group.key`.
    ///
    /// # Errors
    ///
    /// [`DescriptionError::MissingGroup`] or [`DescriptionError::MissingLeaf`].
    pub fn leaf(&self, group: &str, key: &str) -> Result<&Leaf, DescriptionError> {
        let g = self
            .groups
            .get(group)
            .ok_or_else(|| DescriptionError::MissingGroup {
                group: group.to_string(),
            })?;
        g.leaves
            .get(key)
            .ok_or_else(|| DescriptionError::MissingLeaf {
                group: group.to_string(),
                key: key.to_string(),
            })
    }

    /// The scalar `group.key`.
    ///
    /// # Errors
    ///
    /// As [`ParameterSet::leaf`], and [`DescriptionError::Shape`] for a non-scalar.
    pub fn scalar(&self, group: &str, key: &str) -> Result<f64, DescriptionError> {
        match &self.leaf(group, key)?.value {
            LeafValue::Scalar(x) => Ok(*x),
            _ => Err(DescriptionError::Shape {
                group: group.to_string(),
                key: key.to_string(),
                expected: "a scalar",
            }),
        }
    }

    /// The flat vector `group.key`.
    ///
    /// # Errors
    ///
    /// As [`ParameterSet::leaf`], and [`DescriptionError::Shape`] for a non-vector.
    pub fn vector(&self, group: &str, key: &str) -> Result<&[f64], DescriptionError> {
        match &self.leaf(group, key)?.value {
            LeafValue::Vector(x) => Ok(x),
            _ => Err(DescriptionError::Shape {
                group: group.to_string(),
                key: key.to_string(),
                expected: "a vector",
            }),
        }
    }

    /// Replaces the value of the existing scalar `group.key` (sensitivity studies and
    /// calibration iterates; the class and provenance stay).
    ///
    /// # Errors
    ///
    /// As [`ParameterSet::scalar`].
    pub fn set_scalar(
        &mut self,
        group: &str,
        key: &str,
        value: f64,
    ) -> Result<(), DescriptionError> {
        self.scalar(group, key)?;
        if let Some(leaf) = self
            .groups
            .get_mut(group)
            .and_then(|g| g.leaves.get_mut(key))
        {
            leaf.value = LeafValue::Scalar(value);
        }
        Ok(())
    }

    /// Inserts or replaces the scalar `group.key` with the unit its suffix implies, class
    /// `class` and provenance text `provenance`, in an existing group.
    ///
    /// # Errors
    ///
    /// [`DescriptionError::MissingGroup`] when the group does not exist.
    pub fn insert_scalar(
        &mut self,
        group: &str,
        key: &str,
        value: f64,
        class: &str,
        provenance: &str,
    ) -> Result<(), DescriptionError> {
        let g = self
            .groups
            .get_mut(group)
            .ok_or_else(|| DescriptionError::MissingGroup {
                group: group.to_string(),
            })?;
        g.leaves.insert(
            key.to_string(),
            Leaf {
                value: LeafValue::Scalar(value),
                unit: unit_for_key(key).to_string(),
                class: class.to_string(),
                provenance: provenance.to_string(),
            },
        );
        Ok(())
    }

    /// Inserts or replaces the flat vector `group.key` with the unit its suffix implies,
    /// class `class` and provenance text `provenance`, in an existing group.
    ///
    /// # Errors
    ///
    /// [`DescriptionError::MissingGroup`] when the group does not exist.
    pub fn insert_vector(
        &mut self,
        group: &str,
        key: &str,
        value: Vec<f64>,
        class: &str,
        provenance: &str,
    ) -> Result<(), DescriptionError> {
        let g = self
            .groups
            .get_mut(group)
            .ok_or_else(|| DescriptionError::MissingGroup {
                group: group.to_string(),
            })?;
        g.leaves.insert(
            key.to_string(),
            Leaf {
                value: LeafValue::Vector(value),
                unit: unit_for_key(key).to_string(),
                class: class.to_string(),
                provenance: provenance.to_string(),
            },
        );
        Ok(())
    }

    /// SHA-256 of the canonical serialization (groups and keys sorted, numbers as the
    /// shortest round-trip decimal, units, classes and provenance included), as
    /// `sha256:<hex>` (design document section 9.4).
    #[must_use]
    pub fn hash(&self) -> String {
        let mut h = Sha256::new();
        for (k, v) in &self.meta {
            h.update(format!("meta.{k}={v}\n").as_bytes());
        }
        for (name, g) in &self.groups {
            h.update(format!("group {name} type={}\n", g.kind).as_bytes());
            for (key, leaf) in &g.leaves {
                h.update(
                    format!(
                        "{name}.{key} value={} unit={} class={} {}\n",
                        canonical_value(&leaf.value),
                        leaf.unit,
                        leaf.class,
                        leaf.provenance
                    )
                    .as_bytes(),
                );
            }
        }
        let digest = h.finalize();
        let mut s = String::from("sha256:");
        for b in digest {
            s.push_str(&format!("{b:02x}"));
        }
        s
    }
}

/// Reads the leaves of one group for one component and checks that the component used
/// all of them.
struct Reader<'a> {
    name: &'a str,
    group: &'a ParamGroup,
    used: BTreeSet<&'a str>,
}

impl<'a> Reader<'a> {
    fn new(
        params: &'a ParameterSet,
        name: &'a str,
        kind: &'static str,
    ) -> Result<Self, DescriptionError> {
        let group = params
            .groups
            .get(name)
            .ok_or_else(|| DescriptionError::MissingGroup {
                group: name.to_string(),
            })?;
        if group.kind != kind {
            return Err(DescriptionError::GroupType {
                group: name.to_string(),
                expected: kind,
                found: group.kind.clone(),
            });
        }
        Ok(Self {
            name,
            group,
            used: BTreeSet::new(),
        })
    }

    fn get(&mut self, key: &'a str) -> Result<&'a LeafValue, DescriptionError> {
        let leaf = self
            .group
            .leaves
            .get(key)
            .ok_or_else(|| DescriptionError::MissingLeaf {
                group: self.name.to_string(),
                key: key.to_string(),
            })?;
        self.used.insert(key);
        Ok(&leaf.value)
    }

    fn f(&mut self, key: &'a str) -> Result<f64, DescriptionError> {
        match self.get(key)? {
            LeafValue::Scalar(x) => Ok(*x),
            _ => Err(self.shape(key, "a scalar")),
        }
    }

    fn flag(&mut self, key: &'a str) -> Result<bool, DescriptionError> {
        Ok(self.f(key)? > 0.5)
    }

    fn arr<const N: usize>(&mut self, key: &'a str) -> Result<[f64; N], DescriptionError> {
        match self.get(key)? {
            LeafValue::Vector(v) if v.len() == N => {
                let mut out = [0.0; N];
                out.copy_from_slice(v);
                Ok(out)
            }
            _ => Err(self.shape(key, "a vector of the component's length")),
        }
    }

    fn shape(&self, key: &str, expected: &'static str) -> DescriptionError {
        DescriptionError::Shape {
            group: self.name.to_string(),
            key: key.to_string(),
            expected,
        }
    }

    fn component(&self, message: impl fmt::Display) -> DescriptionError {
        DescriptionError::Component {
            group: self.name.to_string(),
            message: message.to_string(),
        }
    }

    /// Every leaf of the group was read.
    fn finish(self) -> Result<(), DescriptionError> {
        for key in self.group.leaves.keys() {
            if !self.used.contains(key.as_str()) {
                return Err(DescriptionError::UnknownLeaf {
                    group: self.name.to_string(),
                    key: key.clone(),
                });
            }
        }
        Ok(())
    }
}

fn rad_per_s_to_rpm(w: f64) -> f64 {
    w * 30.0 / std::f64::consts::PI
}

/// The working gas of the `gas` group: dry standard air burning `C H_y O_z`.
///
/// # Errors
///
/// [`DescriptionError::MissingGroup`], [`DescriptionError::GroupType`],
/// [`DescriptionError::MissingLeaf`] or [`DescriptionError::UnknownLeaf`] for a group that
/// is absent, of another type, or lacks or has extra leaves; [`DescriptionError::Component`] when the fuel is
/// rejected.
pub fn working_gas(params: &ParameterSet, group: &str) -> Result<WorkingGas, DescriptionError> {
    let mut r = Reader::new(params, group, "gas")?;
    let h = r.f("fuel_h_per_c")?;
    let o = r.f("fuel_o_per_c")?;
    let fuel = Fuel::new(h, o).map_err(|e| r.component(e))?;
    let gas = WorkingGas::new(DryAir::standard().mixture(), &fuel).map_err(|e| r.component(e))?;
    r.finish()?;
    Ok(gas)
}

fn wall_node(params: &ParameterSet, group: &str) -> Result<WallNode, DescriptionError> {
    let mut r = Reader::new(params, group, "wall")?;
    let w = WallNode {
        c_j_per_k: r.f("c_j_per_k")?,
        gas_side: FilmConductance {
            ha_ref_w_per_k: r.f("ha_ref_w_per_k")?,
            mdot_ref_kg_per_s: r.f("mdot_ref_kg_per_s")?,
            exponent: r.f("exponent")?,
        },
        ha_out_w_per_k: r.f("ha_out_w_per_k")?,
        emissivity: r.f("emissivity")?,
        area_out_m2: r.f("area_out_m2")?,
    };
    r.finish()?;
    Ok(w)
}

/// An exchanger core from its design point; `prefix` selects the leaves (`""` for a
/// `heat_exchanger` group, `"rad_"` for the radiator inside the thermal group). A group
/// with the optional flag `counterflow` set is a counterflow core and has no crossflow
/// mixing leaf; every other group is a crossflow core.
fn exchanger(
    r: &mut Reader<'_>,
    keys: &[&'static str; 9],
) -> Result<HeatExchanger, DescriptionError> {
    let arrangement = if r.group.leaves.contains_key(COUNTERFLOW_KEY) && r.flag(COUNTERFLOW_KEY)? {
        Arrangement::Counterflow
    } else if r.flag(keys[0])? {
        Arrangement::Crossflow { mixed: Side::Hot }
    } else {
        Arrangement::Crossflow { mixed: Side::Cold }
    };
    let design = DesignPoint {
        eps: r.f(keys[1])?,
        c_hot_w_per_k: r.f(keys[2])?,
        c_cold_w_per_k: r.f(keys[3])?,
        mdot_hot_ref_kg_per_s: r.f(keys[4])?,
        mdot_cold_ref_kg_per_s: r.f(keys[5])?,
    };
    let beta = r.f(keys[6])?;
    let n = (r.f(keys[7])?, r.f(keys[8])?);
    HeatExchanger::from_design(arrangement, &design, beta, n).map_err(|e| r.component(e))
}

/// Optional flag of a heat exchanger group: 1 for a counterflow core.
const COUNTERFLOW_KEY: &str = "counterflow";

const HX_KEYS: [&str; 9] = [
    "mixed_hot",
    "eps",
    "c_hot_w_per_k",
    "c_cold_w_per_k",
    "mdot_hot_ref_kg_per_s",
    "mdot_cold_ref_kg_per_s",
    "beta_hot",
    "n_hot",
    "n_cold",
];

const RAD_KEYS: [&str; 9] = [
    "rad_mixed_hot",
    "rad_eps",
    "rad_c_hot_w_per_k",
    "rad_c_cold_w_per_k",
    "rad_mdot_hot_ref_kg_per_s",
    "rad_mdot_cold_ref_kg_per_s",
    "rad_beta_hot",
    "rad_n_hot",
    "rad_n_cold",
];

fn compressor(
    params: &ParameterSet,
    group: &str,
    backward: bool,
) -> Result<Compressor, DescriptionError> {
    let mut r = Reader::new(params, group, "compressor")?;
    let c_wzs = [r.f("c_wzs1_kg_per_s")?, r.f("c_wzs2")?];
    let e = EllipseParams {
        w_corr_max_kg_per_s: r.f("w_corr_max_kg_per_s")?,
        pi_max: r.f("pi_max")?,
        omega_corr_max_rad_per_s: r.f("omega_corr_max_rad_per_s")?,
        c_wch: r.arr("c_wch")?,
        c_pich: r.arr("c_pich")?,
        c_wzs,
        c_pizs: r.arr("c_pizs")?,
        c_cur: r.arr("c_cur")?,
        gamma_surge: r.f("gamma_surge")?,
        k_reverse_t: r.f("k_reverse_t")?,
        k_reverse_0: r.f("k_reverse_0")?,
        x_sw: r.f("x_sw")?,
        u_cap: r.f("u_cap")?,
        delta_h_max_j_per_kg: r.f("delta_h_max_j_per_kg")?,
        c_b: r.arr("c_b")?,
        c_a: r.arr("c_a")?,
        c_loss: r.f("c_loss")?,
        rho_ref_kg_per_m3: r.f("rho_ref_kg_per_m3")?,
        d2_m: r.f("d2_m")?,
    };
    let map = EllipseCompressor::new(&e).map_err(|err| r.component(err))?;
    let reference = MapReference::new(r.f("p_ref_pa")?, r.f("t_ref_k")?, None)
        .map_err(|err| r.component(err))?;
    let scale = CompressorScale {
        s_w: r.f("s_w")?,
        s_pi: r.f("s_pi")?,
        s_eta: r.f("s_eta")?,
        s_n: r.f("s_n")?,
    };
    let duct_area_m2 = r.f("duct_area_m2")?;
    let duct_length_m = r.f("duct_length_m")?;
    let causality = if backward {
        Causality::Backward {
            duct_area_m2,
            duct_length_m,
        }
    } else {
        Causality::Forward
    };
    r.finish()?;
    Ok(Compressor {
        map: CompressorMap::Ellipse(map),
        reference,
        scale,
        causality,
        isentropic: IsentropicModel::VariableProperties,
    })
}

/// The turbine of a `turbine` group; with `vgt`, the group also carries Wahlström's
/// effective-area coefficients `c_f1`, `c_f2`, `c_vgt1`, `c_vgt2` and the closed-vane
/// efficiency loss `vgt_eta_loss` (design document section 2.2, turbomachinery design 6.1
/// and 6.3).
fn turbine(params: &ParameterSet, group: &str, vgt: bool) -> Result<Turbine, DescriptionError> {
    let mut r = Reader::new(params, group, "turbine")?;
    let nt = NozzleTurbine::new(
        r.f("c00")?,
        r.f("c02")?,
        r.f("c10")?,
        r.f("c11")?,
        r.f("c20")?,
        r.f("c21")?,
        r.f("c22")?,
        r.f("pi_lin")?,
    )
    .map_err(|e| r.component(e))?;
    let eff = CubicEfficiency::new(
        r.f("eta_max0")?,
        r.f("eta_max1")?,
        r.f("eta_max2")?,
        r.f("bsr_opt0")?,
        r.f("bsr_opt1")?,
        r.f("bsr_opt2")?,
        r.f("r0")?,
    )
    .map_err(|e| r.component(e))?;
    let t = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::ZeroEndCubic(eff),
        vgt: if vgt {
            let (c1, c2, v1, v2) = (r.f("c_f1")?, r.f("c_f2")?, r.f("c_vgt1")?, r.f("c_vgt2")?);
            let k = r.f("vgt_eta_loss")?;
            Some(
                VgtArea::new(c1, c2, v1, v2)
                    .and_then(|v| v.with_eta_loss(k))
                    .map_err(|e| r.component(e))?,
            )
        } else {
            None
        },
        r_map_j_per_kg_k: None,
        r_t_m: r.f("r_t_m")?,
        scale: TurbineScale {
            s_w_t: r.f("s_w_t")?,
            s_pi_t: r.f("s_pi_t")?,
            s_eta_t: r.f("s_eta_t")?,
            s_n_t: r.f("s_n_t")?,
        },
        isentropic: IsentropicModel::VariableProperties,
    };
    r.finish()?;
    Ok(t)
}

/// The compressor of a `compressor` group and the fixed-geometry turbine of a `turbine`
/// group, as the plant builds them (backward causality for the compressor): for checks of
/// a parameter set's maps against the points they were fitted to.
///
/// # Errors
///
/// As [`cylinder_params`], and [`DescriptionError::Component`] for coefficients a
/// component rejects.
pub fn turbo_components(
    params: &ParameterSet,
    compressor_group: &str,
    turbine_group: &str,
) -> Result<(Compressor, Turbine), DescriptionError> {
    Ok((
        compressor(params, compressor_group, true)?,
        turbine(params, turbine_group, false)?,
    ))
}

/// The cylinder-bank parameters of a `cylinders` group.
///
/// # Errors
///
/// [`DescriptionError::MissingGroup`], [`DescriptionError::GroupType`],
/// [`DescriptionError::MissingLeaf`] or [`DescriptionError::UnknownLeaf`] for a group that
/// is absent, of another type, or lacks or has extra leaves.
pub fn cylinder_params(
    params: &ParameterSet,
    group: &str,
) -> Result<CylinderParams, DescriptionError> {
    let mut r = Reader::new(params, group, "cylinders")?;
    let n_cyl = r.f("n_cyl")?;
    if !(n_cyl >= 1.0 && n_cyl.fract() == 0.0 && n_cyl <= 64.0) {
        return Err(r.component(format!("n_cyl {n_cyl} is not a cylinder count")));
    }
    let p = CylinderParams {
        geometry: Geometry {
            bore_m: r.f("bore_m")?,
            stroke_m: r.f("stroke_m")?,
            rod_m: r.f("rod_m")?,
            n_cyl: n_cyl as u32,
            r_c: r.f("r_c")?,
        },
        fuel: FuelData {
            lhv_j_per_kg: r.f("lhv_j_per_kg")?,
            cp_liquid_j_per_kg_k: r.f("cp_liquid_j_per_kg_k")?,
            rho_ref_kg_per_m3: r.f("rho_ref_kg_per_m3")?,
            t_rho_ref_k: r.f("t_rho_ref_k")?,
            beta_per_k: r.f("beta_per_k")?,
        },
        vol: VolumetricEfficiency {
            c_v: [r.f("c_v0")?, r.f("c_v1")?, r.f("c_v2")?],
            residual_correction: r.flag("residual_correction")?,
            dt_charge_k: r.f("dt_charge_k")?,
        },
        comb: CombustionEfficiency::Smoke {
            a_c: r.f("comb_a_c")?,
            b_c: r.f("comb_b_c")?,
            p: r.f("comb_p")?,
        },
        ind: IndicatedEfficiency {
            c_gamma: r.arr("c_gamma")?,
            c_n: [r.f("c_0")?, r.f("c_n1")?, r.f("c_n2")?],
            c_q1: r.arr("c_q1")?,
            c_q2: r.arr("c_q2")?,
            k_theta_per_deg2: r.f("k_theta_per_deg2")?,
        },
        pump: Pumping {
            c_p0_pa: r.f("c_p0_pa")?,
            c_p1: r.f("c_p1")?,
            c_i: r.f("c_i")?,
            c_e: r.f("c_e")?,
        },
        peak: PeakPressure {
            n_c: r.f("n_c")?,
            x_cv: r.f("x_cv")?,
        },
        exhaust: ExhaustClosure::EnergyBalance(WallHeat {
            ha_ref_w_per_k: r.f("ha_ref_w_per_k")?,
            mdot_ref_kg_per_s: r.f("mdot_ref_kg_per_s")?,
            exponent: r.f("wall_exponent")?,
            theta_g: r.f("theta_g")?,
        }),
        lambda_smoke: r.f("lambda_smoke")?,
        omega_eps_rad_per_s: r.f("omega_eps_rad_per_s")?,
        injection_lag: false,
    };
    r.finish()?;
    Ok(p)
}

fn thermal(
    params: &ParameterSet,
    group: &str,
    wall: WallNode,
) -> Result<ThermalNetworkParams, DescriptionError> {
    let mut r = Reader::new(params, group, "thermal")?;
    let radiator = exchanger(&mut r, &RAD_KEYS)?;
    let coolant = Coolant::new(r.f("glycol_mass_percent")?).map_err(|e| r.component(e))?;
    let thermostat = Thermostat::new(
        r.f("t_open_k")?,
        r.f("t_full_k")?,
        r.f("hysteresis_k")?,
        r.f("leak_fraction")?,
        r.f("tau_wax_s")?,
    )
    .map_err(|e| r.component(e))?;
    let p = ThermalNetworkParams {
        c_metal_j_per_k: r.f("c_metal_j_per_k")?,
        c_coolant_j_per_k: r.f("c_coolant_j_per_k")?,
        c_oil_j_per_k: r.f("c_oil_j_per_k")?,
        c_wall_j_per_k: wall.c_j_per_k,
        g_mc_w_per_k: r.f("g_mc_w_per_k")?,
        g_mo_w_per_k: r.f("g_mo_w_per_k")?,
        g_oc_w_per_k: r.f("g_oc_w_per_k")?,
        g_sa_w_per_k: r.f("g_sa_w_per_k")?,
        emissivity: r.f("emissivity")?,
        area_engine_m2: r.f("area_engine_m2")?,
        x_pc: r.f("x_pc")?,
        x_fo: r.f("x_fo")?,
        coolant,
        coolant_volume_m3: r.f("coolant_volume_m3")?,
        coolant_enthalpy_state: r.flag("coolant_enthalpy_state")?,
        radiator,
        cp_air_j_per_kg_k: r.f("cp_air_j_per_kg_k")?,
        fan: Fan {
            p_ref_w: r.f("fan_p_ref_w")?,
            n_ref_rpm: rad_per_s_to_rpm(r.f("fan_omega_ref_rad_per_s")?),
            vdot_ref_m3_per_s: r.f("fan_vdot_ref_m3_per_s")?,
            rho_ref_kg_per_m3: r.f("fan_rho_ref_kg_per_m3")?,
            drive_ratio: r.f("fan_drive_ratio")?,
        },
        pump: WaterPump {
            mdot_ref_kg_per_s: r.f("pump_mdot_ref_kg_per_s")?,
            n_ref_rpm: rad_per_s_to_rpm(r.f("pump_omega_ref_rad_per_s")?),
            p_ref_w: r.f("pump_p_ref_w")?,
        },
        thermostat,
        wall,
        manifold_to_coolant: r.flag("manifold_to_coolant")?,
    };
    r.finish()?;
    Ok(p)
}

/// The crankshaft, friction and high-idle speed of a `crank` group; the Chen–Flynn
/// mean piston speed uses the bank's stroke `stroke_m`.
///
/// # Errors
///
/// [`DescriptionError::MissingGroup`], [`DescriptionError::GroupType`],
/// [`DescriptionError::MissingLeaf`] or [`DescriptionError::UnknownLeaf`] for a group that
/// is absent, of another type, or lacks or has extra leaves.
pub fn crank_parts(
    params: &ParameterSet,
    group: &str,
    stroke_m: f64,
) -> Result<(Crankshaft, Friction, f64), DescriptionError> {
    let mut r = Reader::new(params, group, "crank")?;
    let crank = Crankshaft {
        j_kg_m2: r.f("j_kg_m2")?,
        omega_eps_rad_per_s: r.f("omega_eps_rad_per_s")?,
    };
    let oil = Walther::from_two_points(
        r.f("nu_a_m2_per_s")?,
        r.f("t_a_k")?,
        r.f("nu_b_m2_per_s")?,
        r.f("t_b_k")?,
    )
    .map_err(|e| r.component(e))?;
    let friction = Friction::new(
        ChenFlynn {
            a0_pa: r.f("a0_pa")?,
            a_p: r.f("a_p")?,
            a_c_pa_s_per_m: r.f("a_c_pa_s_per_m")?,
            a_cc_pa_s2_per_m2: r.f("a_cc_pa_s2_per_m2")?,
            stroke_m,
        },
        ViscosityCorrection {
            oil,
            t_ref_k: r.f("t_ref_k")?,
            exponent: r.f("n_v")?,
        },
    )
    .with_low_speed_floor(r.f("fmep_floor_pa")?, r.f("fmep_floor_eps_pa")?)
    .map_err(|e| r.component(e))?;
    let omega_high_idle = r.f("omega_high_idle_rad_per_s")?;
    r.finish()?;
    Ok((crank, friction, omega_high_idle))
}

/// Options that override the topology for one build.
#[derive(Clone, Copy, Debug, Default)]
pub struct BuildOptions {
    /// Crank mode in place of the topology's (steady states and the calibration run the
    /// engine at an imposed speed).
    pub crank_mode: Option<CrankMode>,
    /// Integration settings in place of the topology's.
    pub integration: Option<IntegrationSettings>,
}

fn table<'a>(v: &'a Value, what: &str) -> Result<&'a Table, DescriptionError> {
    match v {
        Value::Table(t) => Ok(t),
        _ => Err(DescriptionError::Parse(format!("{what} is not a table"))),
    }
}

fn tables<'a>(doc: &'a Table, key: &str) -> Result<Vec<&'a Table>, DescriptionError> {
    match doc.get(key) {
        None => Ok(Vec::new()),
        Some(Value::Array(items)) => items.iter().map(|v| table(v, key)).collect(),
        Some(_) => Err(DescriptionError::Parse(format!(
            "{key} is not an array of tables"
        ))),
    }
}

/// A string field of a topology table, checking the table has no other fields than
/// `allowed`.
fn field<'a>(t: &'a Table, what: &str, key: &str) -> Result<&'a str, DescriptionError> {
    match t.get(key) {
        Some(Value::String(s)) => Ok(s),
        _ => Err(DescriptionError::Parse(format!(
            "{what}: no string field {key}"
        ))),
    }
}

fn only(t: &Table, what: &str, allowed: &[&str]) -> Result<(), DescriptionError> {
    for k in t.keys() {
        if !allowed.contains(&k.as_str()) {
            return Err(DescriptionError::Parse(format!(
                "{what}: unknown field {k}"
            )));
        }
    }
    Ok(())
}

fn integration_settings(t: &Table) -> Result<IntegrationSettings, DescriptionError> {
    only(
        t,
        "integration",
        &[
            "tick_s",
            "air_path",
            "substeps",
            "newton_tol",
            "newton_max_iter",
            "newton_reuse",
            "truth_every_ticks",
            "measured_every_ticks",
        ],
    )?;
    let num = |k: &str| {
        t.get(k)
            .and_then(parse_number)
            .ok_or_else(|| DescriptionError::Parse(format!("integration: no number {k}")))
    };
    let int = |k: &str| match t.get(k) {
        Some(Value::Integer(i)) if *i >= 0 => Ok(*i as u64),
        _ => Err(DescriptionError::Parse(format!(
            "integration: no non-negative integer {k}"
        ))),
    };
    let air_path = match field(t, "integration", "air_path")? {
        "sdirk3" => Integrator::Sdirk3,
        "sdirk2" => Integrator::Sdirk2,
        "rk4" => Integrator::Rk4,
        other => {
            return Err(DescriptionError::Parse(format!(
                "integration: unknown air_path {other}"
            )));
        }
    };
    Ok(IntegrationSettings {
        tick_s: num("tick_s")?,
        air_path,
        substeps: int("substeps")? as usize,
        newton_tol: num("newton_tol")?,
        newton_max_iter: int("newton_max_iter")? as usize,
        newton_reuse: match t.get("newton_reuse") {
            None => 0.0,
            Some(v) => parse_number(v)
                .filter(|x| (0.0..1.0).contains(x))
                .ok_or_else(|| {
                    DescriptionError::Parse("integration: newton_reuse not in [0, 1)".into())
                })?,
        },
        truth_every_ticks: int("truth_every_ticks")?,
        measured_every_ticks: int("measured_every_ticks")?,
    })
}

/// Compiles the topology `topology` (design document section 2.2) with the parameter set
/// `params` into a [`Plant`], applying `options`.
///
/// Every component reads its group strictly: the group's `type` must match, every leaf
/// it needs must exist with the unit its suffix implies, and a leaf it does not read is an
/// error. The thermal network takes the exhaust wall of the one walled volume.
///
/// # Errors
///
/// [`DescriptionError`] naming the table, group or leaf at fault; a graph error of
/// [`PlantSpec::build`] as [`DescriptionError::Build`].
pub fn build_plant(
    topology: &str,
    params: &ParameterSet,
    options: &BuildOptions,
) -> Result<Plant, DescriptionError> {
    let doc: Table = topology
        .parse()
        .map_err(|e: toml::de::Error| DescriptionError::Parse(e.to_string()))?;
    only(
        &doc,
        "topology",
        &[
            "model",
            "boundary",
            "volume",
            "restriction",
            "compressor",
            "turbine",
            "cylinders",
            "shaft",
            "crank",
            "thermal",
            "sensor_location",
            "integration",
            "actuator",
        ],
    )?;
    let model = table(
        doc.get("model")
            .ok_or_else(|| DescriptionError::Parse("no [model] table".to_string()))?,
        "model",
    )?;
    only(model, "model", &["variant", "gas"])?;
    let gas = working_gas(params, field(model, "model", "gas")?)?;
    let mut spec = PlantSpec::new(gas);
    // Actuators first: their order is the order of the command vector the controller
    // writes (`Simulation::set_commands`).
    for t in tables(&doc, "actuator")? {
        only(t, "actuator", &["id", "params"])?;
        let mut r = Reader::new(params, field(t, "actuator", "params")?, "actuator")?;
        spec.actuator(
            field(t, "actuator", "id")?,
            r.f("tau_s")?,
            r.f("x_min")?,
            r.f("x_max")?,
        );
        r.finish()?;
    }

    for t in tables(&doc, "boundary")? {
        only(t, "boundary", &["id", "kind"])?;
        let kind = match field(t, "boundary", "kind")? {
            "ambient" => BoundaryKind::Ambient,
            "prescribed" => BoundaryKind::Prescribed,
            other => {
                return Err(DescriptionError::Parse(format!(
                    "boundary: unknown kind {other}"
                )));
            }
        };
        spec.boundary(field(t, "boundary", "id")?, kind);
    }

    let mut walls = Vec::new();
    for t in tables(&doc, "volume")? {
        only(t, "volume", &["id", "params", "wall"])?;
        let id = field(t, "volume", "id")?;
        let mut r = Reader::new(params, field(t, "volume", "params")?, "volume")?;
        let v = r.f("v_m3")?;
        r.finish()?;
        match t.get("wall") {
            Some(Value::String(w)) => {
                let wall = wall_node(params, w)?;
                walls.push(wall);
                spec.volume_wall(id, v, wall);
            }
            None => {
                spec.volume(id, v);
            }
            Some(_) => {
                return Err(DescriptionError::Parse(
                    "volume: wall is not a string".into(),
                ));
            }
        }
    }

    let mut cyl_stroke = None;
    // Edges are declared kind by kind: all restrictions, then compressors, turbines and
    // cylinder banks, each kind in the order of its tables in the file. Declaration order
    // fixes the summation order of the rates (design document section 2.4), so a
    // description's numbers are reproducible but need not follow the file's interleaving.
    for t in tables(&doc, "restriction")? {
        only(
            t,
            "restriction",
            &[
                "id",
                "from",
                "to",
                "params",
                "cooler",
                "regulator",
                "normally_closed",
                "actuator",
                "actuator_closes",
            ],
        )?;
        let id = field(t, "restriction", "id")?;
        let mut r = Reader::new(params, field(t, "restriction", "params")?, "orifice")?;
        spec.restriction(
            id,
            field(t, "restriction", "from")?,
            field(t, "restriction", "to")?,
            r.f("area_m2")?,
            r.f("cd")?,
            r.f("pi_lin")?,
        );
        // A closing actuator (an exhaust throttle) leaves the restriction open at command 0
        // and closes it to `closed_area_fraction` of its area at command 1.
        let closing = match t.get("actuator_closes") {
            None | Some(Value::Boolean(false)) => None,
            Some(Value::Boolean(true)) => Some(r.f("closed_area_fraction")?),
            Some(_) => {
                return Err(DescriptionError::Parse(format!(
                    "restriction {id}: actuator_closes is not a boolean"
                )));
            }
        };
        // A measured characteristic of the closing actuator (`area_curve_cmd`,
        // `area_curve_scale`), where the parameter group has one, replaces the straight
        // line between open and `closed_area_fraction`.
        let curve = if closing.is_some() && r.group.leaves.contains_key("area_curve_cmd") {
            let (LeafValue::Vector(u), LeafValue::Vector(s)) =
                (r.get("area_curve_cmd")?, r.get("area_curve_scale")?)
            else {
                return Err(r.shape("area_curve_cmd", "a vector"));
            };
            let ok = u.len() == s.len()
                && (2..=AREA_CURVE_MAX).contains(&u.len())
                && u.iter().all(|x| (0.0..=1.0).contains(x))
                && u.windows(2).all(|w| w[0] < w[1])
                && s.iter().all(|x| (0.0..=1.0).contains(x));
            if !ok {
                return Err(r.shape(
                    "area_curve_cmd",
                    "2 to 8 ascending commands with as many area scales in [0, 1]",
                ));
            }
            let mut law = ([0.0; AREA_CURVE_MAX], [0.0; AREA_CURVE_MAX], u.len());
            law.0[..u.len()].copy_from_slice(u);
            law.1[..s.len()].copy_from_slice(s);
            Some(law)
        } else {
            None
        };
        r.finish()?;
        match t.get("normally_closed") {
            None | Some(Value::Boolean(false)) => {}
            Some(Value::Boolean(true)) => {
                spec.restriction_normally_closed(id);
            }
            Some(_) => {
                return Err(DescriptionError::Parse(format!(
                    "restriction {id}: normally_closed is not a boolean"
                )));
            }
        }
        if let Some(a) = t.get("actuator") {
            let Value::String(a) = a else {
                return Err(DescriptionError::Parse(format!(
                    "restriction {id}: actuator is not a string"
                )));
            };
            let law = match (closing, curve) {
                (Some(_), Some((u, s, n))) => AreaLaw::Curve { u, s, n },
                (Some(s_closed), None) => AreaLaw::Linear {
                    s_min: 1.0,
                    s_max: s_closed,
                },
                (None, _) => AreaLaw::LinearThroughZero,
            };
            spec.restriction_actuator(id, a, law);
        } else if closing.is_some() {
            return Err(DescriptionError::Parse(format!(
                "restriction {id}: actuator_closes without an actuator"
            )));
        }
        if let Some(c) = t.get("cooler") {
            let c = table(c, "restriction.cooler")?;
            only(c, "restriction.cooler", &["params", "cold"])?;
            let cold = match field(c, "restriction.cooler", "cold")? {
                "coolant" => ColdSide::Coolant,
                "cooling_air" => ColdSide::CoolingAir,
                "ambient" => ColdSide::Ambient,
                other => {
                    return Err(DescriptionError::Parse(format!(
                        "cooler: unknown cold side {other}"
                    )));
                }
            };
            let mut r = Reader::new(
                params,
                field(c, "restriction.cooler", "params")?,
                "heat_exchanger",
            )?;
            let hx = exchanger(&mut r, &HX_KEYS)?;
            r.finish()?;
            spec.restriction_cooler(id, hx, cold, Fouling::default());
        }
        if let Some(g) = t.get("regulator") {
            let g = table(g, "restriction.regulator")?;
            only(
                g,
                "restriction.regulator",
                &["params", "sense", "reference"],
            )?;
            let mut r = Reader::new(
                params,
                field(g, "restriction.regulator", "params")?,
                "regulator",
            )?;
            spec.restriction_regulator(
                id,
                field(g, "restriction.regulator", "sense")?,
                field(g, "restriction.regulator", "reference")?,
                r.f("p_crack_pa")?,
                r.f("p_span_pa")?,
            );
            r.finish()?;
        }
    }
    for t in tables(&doc, "compressor")? {
        only(
            t,
            "compressor",
            &["id", "from", "to", "shaft", "causality", "params"],
        )?;
        let backward = match field(t, "compressor", "causality")? {
            "backward" => true,
            "forward" => false,
            other => {
                return Err(DescriptionError::Parse(format!(
                    "compressor: unknown causality {other}"
                )));
            }
        };
        let c = compressor(params, field(t, "compressor", "params")?, backward)?;
        spec.compressor(
            field(t, "compressor", "id")?,
            field(t, "compressor", "from")?,
            field(t, "compressor", "to")?,
            field(t, "compressor", "shaft")?,
            c,
        );
    }
    for t in tables(&doc, "turbine")? {
        only(
            t,
            "turbine",
            &["id", "from", "to", "shaft", "params", "vgt"],
        )?;
        let id = field(t, "turbine", "id")?;
        let vgt = match t.get("vgt") {
            None => None,
            Some(Value::String(a)) => Some(a.as_str()),
            Some(_) => {
                return Err(DescriptionError::Parse(format!(
                    "turbine {id}: vgt is not a string"
                )));
            }
        };
        let tu = turbine(params, field(t, "turbine", "params")?, vgt.is_some())?;
        spec.turbine(
            id,
            field(t, "turbine", "from")?,
            field(t, "turbine", "to")?,
            field(t, "turbine", "shaft")?,
            tu,
        );
        if let Some(a) = vgt {
            spec.turbine_vgt(id, a);
        }
    }
    for t in tables(&doc, "cylinders")? {
        only(
            t,
            "cylinders",
            &["id", "intake", "exhaust", "crank", "params"],
        )?;
        if field(t, "cylinders", "crank")? != "crank" || !doc.contains_key("crank") {
            return Err(DescriptionError::Parse(
                "cylinders: crank must name the [crank] table".to_string(),
            ));
        }
        let group = field(t, "cylinders", "params")?;
        let p = cylinder_params(params, group)?;
        cyl_stroke = Some(p.geometry.stroke_m);
        let bank = CylinderBank::new(p, gas).map_err(|e| DescriptionError::Component {
            group: group.to_string(),
            message: e.to_string(),
        })?;
        spec.cylinders(
            field(t, "cylinders", "id")?,
            field(t, "cylinders", "intake")?,
            field(t, "cylinders", "exhaust")?,
            bank,
        );
    }
    for t in tables(&doc, "shaft")? {
        only(t, "shaft", &["id", "params"])?;
        let mut r = Reader::new(params, field(t, "shaft", "params")?, "shaft")?;
        let shaft =
            Shaft::new(r.f("inertia_kg_m2")?, r.f("c_visc_n_m_s")?).map_err(|e| r.component(e))?;
        let omega_max = r.f("omega_max_rad_per_s")?;
        r.finish()?;
        spec.shaft(field(t, "shaft", "id")?, shaft, omega_max);
    }
    if let Some(c) = doc.get("crank") {
        let c = table(c, "crank")?;
        only(c, "crank", &["mode", "params"])?;
        let mode = match field(c, "crank", "mode")? {
            "free" => CrankMode::Free,
            "speed" => CrankMode::Speed,
            other => {
                return Err(DescriptionError::Parse(format!(
                    "crank: unknown mode {other}"
                )));
            }
        };
        let stroke = cyl_stroke.ok_or_else(|| {
            DescriptionError::Parse("crank: Chen-Flynn friction needs a cylinder bank".into())
        })?;
        let (crank, friction, omega_hi) =
            crank_parts(params, field(c, "crank", "params")?, stroke)?;
        spec.crank(
            options.crank_mode.unwrap_or(mode),
            crank,
            friction,
            omega_hi,
        );
    }
    if let Some(th) = doc.get("thermal") {
        let th = table(th, "thermal")?;
        only(th, "thermal", &["params"])?;
        let wall = match walls.as_slice() {
            [w] => *w,
            _ => {
                return Err(DescriptionError::Parse(
                    "thermal: the network needs exactly one walled volume".to_string(),
                ));
            }
        };
        spec.thermal(thermal(params, field(th, "thermal", "params")?, wall)?);
    }
    for t in tables(&doc, "sensor_location")? {
        only(t, "sensor_location", &["id", "signal"])?;
        spec.sensor_location(
            field(t, "sensor_location", "id")?,
            field(t, "sensor_location", "signal")?,
        );
    }
    let settings = match doc.get("integration") {
        Some(i) => integration_settings(table(i, "integration")?)?,
        None => IntegrationSettings::default(),
    };
    spec.integration(options.integration.unwrap_or(settings));
    Ok(spec.build()?)
}
