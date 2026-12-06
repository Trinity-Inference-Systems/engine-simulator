//! The plant builder (design document section 2): the Rust description of an engine,
//! its validation, and the compiled [`Plant`] with the fixed state layout, ledger slots
//! and signal table.
//!
//! A [`PlantSpec`] collects the declarations — boundaries, volumes, edges (restrictions
//! with optional actuator and cooler, compressors, turbines, cylinder banks), shafts,
//! crank, actuators, thermal network and integration settings — in declaration order.
//! [`PlantSpec::build`] validates the graph, computes the state layout, the ledger
//! slots and the signal table, and compiles the [`AirPath`]. The build rejects the
//! invalid graphs the design names (design document section 2.4), for example two
//! pressure-drop elements in series without a volume between them.

use esim_plant::{
    Compressor, ControlVolume, Crankshaft, CylinderBank, Friction, GasPoint, HeatExchanger, Shaft,
    ThermalNetwork, ThermalNetworkParams, Turbine,
};

use crate::airpath::{
    AirPath, AreaLaw, CompressorEdge, CoolerEdge, CrankEdge, CrankMode, CylindersEdge, EdgeRef,
    LedgerMap, Regulator, RestrictionEdge, TurbineEdge, WallLink,
};
use crate::error::BuildError;
use crate::held::{ColdSide, HeldInputs};
use crate::layout::{Layout, SignalTable, StateName};
use crate::ledger::{Node, SlotDef, SlotRole, SlotTrio};
use crate::monitor::{CrankCheck, ShaftCheck, ThermalCheck};

/// The kind of a boundary (design document section 2.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BoundaryKind {
    /// Ambient: pressure, temperature and humidity come from the scenario at tick
    /// boundaries.
    Ambient,
    /// Prescribed: a scenario signal (test rigs).
    Prescribed,
}

/// The air-path integrator (design document section 6.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Integrator {
    /// Three-stage SDIRK, order 3, the default.
    Sdirk3,
    /// Two-stage SDIRK, order 2.
    Sdirk2,
    /// Classic RK4, the independent cross-check.
    Rk4,
}

/// Integration settings (design document section 2.2, `[integration]`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IntegrationSettings {
    /// Controller base tick `Δt` (s); positive.
    pub tick_s: f64,
    /// Air-path integrator.
    pub air_path: Integrator,
    /// Air-path substeps `N_f` per tick; at least 1.
    pub substeps: usize,
    /// Simplified Newton tolerance of [`esim_solve::Sdirk`]; positive.
    pub newton_tol: f64,
    /// Simplified Newton maximum iterations; 0 makes every step fail.
    pub newton_max_iter: usize,
    /// Jacobian reuse across air-path steps (design document section 6.2): the largest
    /// final Newton contraction after which the Jacobian is kept for the next step; 0
    /// forms a fresh Jacobian for every step.
    pub newton_reuse: f64,
    /// Truth log sampling period in ticks.
    pub truth_every_ticks: u64,
    /// Measured log sampling period in ticks.
    pub measured_every_ticks: u64,
}

impl Default for IntegrationSettings {
    fn default() -> Self {
        Self {
            tick_s: 1.0e-3,
            air_path: Integrator::Sdirk3,
            substeps: 1,
            newton_tol: 1.0e-10,
            newton_max_iter: 8,
            newton_reuse: 0.0,
            truth_every_ticks: 10,
            measured_every_ticks: 10,
        }
    }
}

/// A gas point at pressure, temperature and burned fraction.
fn gas_point(gas: &esim_thermo::WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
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

struct BoundaryDecl {
    id: String,
}

struct VolumeDecl {
    id: String,
    v_m3: f64,
    wall: Option<esim_plant::WallNode>,
}

struct CoolerDecl {
    hx: HeatExchanger,
    cold: ColdSide,
    fouling: esim_plant::Fouling,
}

struct RegulatorDecl {
    sense: String,
    reference: String,
    p_crack_pa: f64,
    p_span_pa: f64,
}

enum EdgeDecl {
    Restriction {
        id: String,
        from: String,
        to: String,
        area_m2: f64,
        cd: f64,
        pi_lin: f64,
        actuator: Option<String>,
        law: AreaLaw,
        flow_law: esim_flow::FlowLaw,
        cooler: Option<CoolerDecl>,
        regulator: Option<RegulatorDecl>,
        area_factor: f64,
    },
    Compressor {
        id: String,
        from: String,
        to: String,
        shaft: String,
        c: Compressor,
    },
    Turbine {
        id: String,
        from: String,
        to: String,
        shaft: String,
        t: Turbine,
        vgt: Option<String>,
    },
    Cylinders {
        id: String,
        intake: String,
        exhaust: String,
        bank: Box<CylinderBank>,
    },
}

impl EdgeDecl {
    fn id(&self) -> &str {
        match self {
            Self::Restriction { id, .. }
            | Self::Compressor { id, .. }
            | Self::Turbine { id, .. }
            | Self::Cylinders { id, .. } => id,
        }
    }

    /// The port ids this edge declares, as (field, port) pairs.
    fn ports(&self) -> Vec<(&'static str, &str)> {
        match self {
            Self::Restriction { from, to, .. }
            | Self::Compressor { from, to, .. }
            | Self::Turbine { from, to, .. } => vec![("from", from), ("to", to)],
            Self::Cylinders {
                intake, exhaust, ..
            } => {
                vec![("intake", intake), ("exhaust", exhaust)]
            }
        }
    }
}

struct ShaftDecl {
    id: String,
    shaft: Shaft,
    omega_max: f64,
}

struct CrankDecl {
    mode: CrankMode,
    crank: Crankshaft,
    friction: Friction,
    omega_high_idle: f64,
}

struct ActuatorDecl {
    id: String,
    tau_s: f64,
    x_min: f64,
    x_max: f64,
}

/// A sensor location (design document section 2.2): a truth signal a sensor reads.
pub struct SensorLocation {
    /// Location id.
    pub id: String,
    /// The truth signal name it reads.
    pub signal: String,
}

/// The engine description under construction (design document section 2).
///
/// Declarations are collected in order; [`PlantSpec::build`] validates and compiles
/// them. Every numeric parameter is supplied directly (the TOML description and the
/// Python parameter build are later work).
pub struct PlantSpec {
    gas: esim_thermo::WorkingGas,
    boundaries: Vec<BoundaryDecl>,
    volumes: Vec<VolumeDecl>,
    edges: Vec<EdgeDecl>,
    shafts: Vec<ShaftDecl>,
    crank: Option<CrankDecl>,
    actuators: Vec<ActuatorDecl>,
    thermal: Option<ThermalNetworkParams>,
    integration: IntegrationSettings,
    sensor_locations: Vec<SensorLocation>,
    /// The first error found while declaring (a modifier naming no edge of its kind,
    /// a second crankshaft); [`PlantSpec::build`] returns it.
    deferred: Option<BuildError>,
}

impl PlantSpec {
    /// A new description for the working gas `gas`.
    pub fn new(gas: esim_thermo::WorkingGas) -> Self {
        Self {
            gas,
            boundaries: Vec::new(),
            volumes: Vec::new(),
            edges: Vec::new(),
            shafts: Vec::new(),
            crank: None,
            actuators: Vec::new(),
            thermal: None,
            integration: IntegrationSettings::default(),
            sensor_locations: Vec::new(),
            deferred: None,
        }
    }

    /// The working gas.
    #[must_use]
    pub fn gas(&self) -> &esim_thermo::WorkingGas {
        &self.gas
    }

    /// Declares a boundary.
    pub fn boundary(&mut self, id: &str, _kind: BoundaryKind) -> &mut Self {
        self.boundaries.push(BoundaryDecl { id: id.to_string() });
        self
    }

    /// Declares a control volume of volume `v_m3` (m^3).
    pub fn volume(&mut self, id: &str, v_m3: f64) -> &mut Self {
        self.volumes.push(VolumeDecl {
            id: id.to_string(),
            v_m3,
            wall: None,
        });
        self
    }

    /// Declares a control volume with an attached wall node whose temperature lives in
    /// the thermal state, or, in a plant without a thermal network, is the held wall
    /// temperature [`crate::HeldInputs::t_wall_k`].
    pub fn volume_wall(&mut self, id: &str, v_m3: f64, wall: esim_plant::WallNode) -> &mut Self {
        self.volumes.push(VolumeDecl {
            id: id.to_string(),
            v_m3,
            wall: Some(wall),
        });
        self
    }

    /// Declares a restriction (orifice edge) from node `from` to node `to`.
    pub fn restriction(
        &mut self,
        id: &str,
        from: &str,
        to: &str,
        area_m2: f64,
        cd: f64,
        pi_lin: f64,
    ) -> &mut Self {
        self.edges.push(EdgeDecl::Restriction {
            id: id.to_string(),
            from: from.to_string(),
            to: to.to_string(),
            area_m2,
            cd,
            pi_lin,
            actuator: None,
            law: AreaLaw::LinearThroughZero,
            flow_law: esim_flow::FlowLaw::Isentropic,
            cooler: None,
            regulator: None,
            area_factor: 1.0,
        });
        self
    }

    /// Makes a restriction a normally closed fault edge: its area factor starts at 0, so
    /// it carries no flow until the fault layer opens it with
    /// [`crate::AirPath::set_plant_hook`] (a charge air leak). A restriction id that names
    /// no restriction makes [`PlantSpec::build`] fail with [`BuildError::UnknownEdge`].
    pub fn restriction_normally_closed(&mut self, id: &str) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Restriction { area_factor, .. }) => *area_factor = 0.0,
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "normally_closed",
            }),
        }
        self
    }

    /// Scales a restriction's area by an actuator through `law`. A restriction id that
    /// names no restriction makes [`PlantSpec::build`] fail with
    /// [`BuildError::UnknownEdge`].
    pub fn restriction_actuator(&mut self, id: &str, actuator: &str, law: AreaLaw) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Restriction {
                actuator: a,
                law: l,
                ..
            }) => {
                *a = Some(actuator.to_string());
                *l = law;
            }
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "actuator",
            }),
        }
        self
    }

    /// Opens a restriction by a pressure regulator (a pneumatic wastegate actuator): the
    /// area scale is `clamp((p_sense − p_reference − p_crack_pa) / p_span_pa, 0, 1)`, with
    /// `sense` and `reference` volume or boundary ids. A restriction id that names no
    /// restriction makes [`PlantSpec::build`] fail with [`BuildError::UnknownEdge`].
    pub fn restriction_regulator(
        &mut self,
        id: &str,
        sense: &str,
        reference: &str,
        p_crack_pa: f64,
        p_span_pa: f64,
    ) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Restriction { regulator, .. }) => {
                *regulator = Some(RegulatorDecl {
                    sense: sense.to_string(),
                    reference: reference.to_string(),
                    p_crack_pa,
                    p_span_pa,
                });
            }
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "regulator",
            }),
        }
        self
    }

    /// Sets a restriction's flow law, replacing the default
    /// [`esim_flow::FlowLaw::Isentropic`]. A restriction id that names no restriction
    /// makes [`PlantSpec::build`] fail with [`BuildError::UnknownEdge`].
    pub fn restriction_flow_law(&mut self, id: &str, law: esim_flow::FlowLaw) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Restriction { flow_law, .. }) => *flow_law = law,
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "flow_law",
            }),
        }
        self
    }

    /// Attaches a cooler to a restriction: the cold side and the exchanger core. A
    /// restriction id that names no restriction makes [`PlantSpec::build`] fail with
    /// [`BuildError::UnknownEdge`].
    pub fn restriction_cooler(
        &mut self,
        id: &str,
        hx: HeatExchanger,
        cold: ColdSide,
        fouling: esim_plant::Fouling,
    ) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Restriction { cooler, .. }) => {
                *cooler = Some(CoolerDecl { hx, cold, fouling });
            }
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "cooler",
            }),
        }
        self
    }

    /// Declares a compressor edge on shaft `shaft`.
    pub fn compressor(
        &mut self,
        id: &str,
        from: &str,
        to: &str,
        shaft: &str,
        c: Compressor,
    ) -> &mut Self {
        self.edges.push(EdgeDecl::Compressor {
            id: id.to_string(),
            from: from.to_string(),
            to: to.to_string(),
            shaft: shaft.to_string(),
            c,
        });
        self
    }

    /// Declares a turbine edge on shaft `shaft`.
    pub fn turbine(
        &mut self,
        id: &str,
        from: &str,
        to: &str,
        shaft: &str,
        t: Turbine,
    ) -> &mut Self {
        self.edges.push(EdgeDecl::Turbine {
            id: id.to_string(),
            from: from.to_string(),
            to: to.to_string(),
            shaft: shaft.to_string(),
            t,
            vgt: None,
        });
        self
    }

    /// Sets a turbine's VGT actuator. A turbine id that names no turbine makes
    /// [`PlantSpec::build`] fail with [`BuildError::UnknownEdge`].
    pub fn turbine_vgt(&mut self, id: &str, vgt: &str) -> &mut Self {
        match self.edge_mut(id) {
            Some(EdgeDecl::Turbine { vgt: v, .. }) => *v = Some(vgt.to_string()),
            _ => self.defer(BuildError::UnknownEdge {
                edge: id.to_string(),
                field: "vgt",
            }),
        }
        self
    }

    /// Declares a cylinder-bank edge from intake node to exhaust node. The displacement
    /// and the standstill regularization speed of the indicated torque are the bank's
    /// own, so torque, friction and the cylinder model use one geometry.
    pub fn cylinders(
        &mut self,
        id: &str,
        intake: &str,
        exhaust: &str,
        bank: CylinderBank,
    ) -> &mut Self {
        self.edges.push(EdgeDecl::Cylinders {
            id: id.to_string(),
            intake: intake.to_string(),
            exhaust: exhaust.to_string(),
            bank: Box::new(bank),
        });
        self
    }

    /// Declares a turbocharger shaft with maximum speed `omega_max` (rad/s), for the
    /// range bound.
    pub fn shaft(&mut self, id: &str, shaft: Shaft, omega_max: f64) -> &mut Self {
        self.shafts.push(ShaftDecl {
            id: id.to_string(),
            shaft,
            omega_max,
        });
        self
    }

    /// Declares the crankshaft. A second declaration makes [`PlantSpec::build`] fail
    /// with [`BuildError::DuplicateCrank`] (design document section 2.4, check 5).
    pub fn crank(
        &mut self,
        mode: CrankMode,
        crank: Crankshaft,
        friction: Friction,
        omega_high_idle: f64,
    ) -> &mut Self {
        if self.crank.is_some() {
            self.defer(BuildError::DuplicateCrank);
            return self;
        }
        self.crank = Some(CrankDecl {
            mode,
            crank,
            friction,
            omega_high_idle,
        });
        self
    }

    /// Declares a first-order actuator with time constant `tau_s` (s) and position
    /// limits.
    pub fn actuator(&mut self, id: &str, tau_s: f64, x_min: f64, x_max: f64) -> &mut Self {
        self.actuators.push(ActuatorDecl {
            id: id.to_string(),
            tau_s,
            x_min,
            x_max,
        });
        self
    }

    /// Declares the thermal network from its construction parameters.
    pub fn thermal(&mut self, params: ThermalNetworkParams) -> &mut Self {
        self.thermal = Some(params);
        self
    }

    /// Sets the integration settings.
    pub fn integration(&mut self, settings: IntegrationSettings) -> &mut Self {
        self.integration = settings;
        self
    }

    /// Declares a sensor location reading the truth signal `signal`. A signal name not
    /// in the plant's signal table makes [`PlantSpec::build`] fail with
    /// [`BuildError::UnknownSignal`].
    pub fn sensor_location(&mut self, id: &str, signal: &str) -> &mut Self {
        self.sensor_locations.push(SensorLocation {
            id: id.to_string(),
            signal: signal.to_string(),
        });
        self
    }

    fn edge_mut(&mut self, id: &str) -> Option<&mut EdgeDecl> {
        self.edges.iter_mut().find(|e| e.id() == id)
    }

    /// Keeps the first declaration error for [`PlantSpec::build`].
    fn defer(&mut self, e: BuildError) {
        if self.deferred.is_none() {
            self.deferred = Some(e);
        }
    }

    /// Validates and compiles the description into a [`Plant`].
    ///
    /// # Errors
    ///
    /// [`BuildError`] naming the table id and field for any invalid graph or parameter
    /// (design document section 2.4).
    pub fn build(self) -> Result<Plant, BuildError> {
        build(self)
    }
}

/// Resolves a port id to a global node index; volumes are `0..n_vol`, boundaries
/// `n_vol..n_vol + n_bnd`.
fn resolve_port(
    port: &str,
    volume_ids: &[String],
    boundary_ids: &[String],
    edge_ids: &[String],
    n_vol: usize,
    comp: &str,
    field: &'static str,
) -> Result<usize, BuildError> {
    if let Some(p) = volume_ids.iter().position(|id| id == port) {
        return Ok(p);
    }
    if let Some(p) = boundary_ids.iter().position(|id| id == port) {
        return Ok(n_vol + p);
    }
    if edge_ids.iter().any(|id| id == port) {
        return Err(BuildError::EdgeToEdge {
            component: comp.to_string(),
            field,
            port: port.to_string(),
        });
    }
    Err(BuildError::UnknownPort {
        component: comp.to_string(),
        field,
        port: port.to_string(),
    })
}

fn find(parent: &mut [usize], x: usize) -> usize {
    let mut r = x;
    while parent[r] != r {
        r = parent[r];
    }
    let mut cur = x;
    while parent[cur] != cur {
        let next = parent[cur];
        parent[cur] = r;
        cur = next;
    }
    r
}

fn union(parent: &mut [usize], a: usize, b: usize) {
    let ra = find(parent, a);
    let rb = find(parent, b);
    if ra != rb {
        parent[ra] = rb;
    }
}

struct ValidatedTopology {
    volume_ids: Vec<String>,
    boundary_ids: Vec<String>,
    edge_ids: Vec<String>,
    edge_nodes: Vec<(usize, usize)>,
    edge_shaft: Vec<usize>,
    shafts_without_turbine: Vec<String>,
}

struct StateOffsets {
    n_bw: usize,
    comp_flows_off: usize,
    shafts_off: usize,
    crank_off: Option<usize>,
    phase_off: Option<usize>,
    actuators_off: usize,
    ledger_off: usize,
    crank_free: bool,
    has_crank: bool,
}

struct CompiledGraph {
    slot_defs: Vec<SlotDef>,
    slot_roles: Vec<SlotRole>,
    signal_names: Vec<String>,
    signal_units: Vec<&'static str>,
    restrictions: Vec<RestrictionEdge>,
    compressors: Vec<CompressorEdge>,
    turbines: Vec<TurbineEdge>,
    cylinders: Vec<CylindersEdge>,
    edges: Vec<EdgeRef>,
    walls: Vec<Option<WallLink>>,
    shaft_wc: Vec<Vec<usize>>,
    shaft_wt: Vec<Vec<usize>>,
    cooler_coolant_slots: Vec<usize>,
    cooler_air_slots: Vec<usize>,
    n_coolers: usize,
    cyl_q_wall_slots: Vec<usize>,
    cyl_tq_sigs: Vec<usize>,
    crank_v_d_m3: f64,
    coolant_cooler_holds: Vec<usize>,
    shaft_torque_sigs: Vec<usize>,
    actuator_sig0: usize,
    crank_sig_tq_brake: usize,
    q_gas_wall_slots: Vec<usize>,
    crank_slots: Option<(usize, usize, usize)>,
    shaft_fric_slots: Vec<usize>,
}

fn node_of(idx: usize, n_vol: usize) -> Node {
    if idx < n_vol {
        Node::volume(idx)
    } else {
        Node::boundary(idx - n_vol)
    }
}

fn validate_topology(spec: &PlantSpec) -> Result<ValidatedTopology, BuildError> {
    let n_vol = spec.volumes.len();
    let n_bnd = spec.boundaries.len();
    let n_edge = spec.edges.len();
    let node_name = |idx: usize| -> String {
        if idx < n_vol {
            spec.volumes[idx].id.clone()
        } else {
            spec.boundaries[idx - n_vol].id.clone()
        }
    };

    // 1. Unique ids across all tables.
    let mut all_ids: Vec<&str> = Vec::new();
    all_ids.extend(spec.boundaries.iter().map(|b| b.id.as_str()));
    all_ids.extend(spec.volumes.iter().map(|v| v.id.as_str()));
    all_ids.extend(spec.edges.iter().map(|e| e.id()));
    all_ids.extend(spec.shafts.iter().map(|s| s.id.as_str()));
    all_ids.extend(spec.actuators.iter().map(|a| a.id.as_str()));
    for (i, id) in all_ids.iter().enumerate() {
        if all_ids[i + 1..].contains(id) {
            return Err(BuildError::DuplicateId {
                id: (*id).to_string(),
            });
        }
    }

    // 2. Volume sizes positive.
    for v in &spec.volumes {
        if !(v.v_m3.is_finite() && v.v_m3 > 0.0) {
            return Err(BuildError::InvalidVolume {
                volume: v.id.clone(),
                value: v.v_m3,
            });
        }
    }

    let volume_ids: Vec<String> = spec.volumes.iter().map(|v| v.id.clone()).collect();
    let boundary_ids: Vec<String> = spec.boundaries.iter().map(|b| b.id.clone()).collect();
    let edge_ids: Vec<String> = spec.edges.iter().map(|e| e.id().to_string()).collect();

    // 3. Resolve every port; reject edge-to-edge and unknown ports.
    let mut edge_nodes: Vec<(usize, usize)> = Vec::with_capacity(n_edge);
    for e in &spec.edges {
        let mut nodes = [usize::MAX; 2];
        for (k, (field, port)) in e.ports().into_iter().enumerate() {
            nodes[k] = resolve_port(
                port,
                &volume_ids,
                &boundary_ids,
                &edge_ids,
                n_vol,
                e.id(),
                field,
            )?;
        }
        edge_nodes.push((nodes[0], nodes[1]));
    }

    // Shaft index per edge.
    let mut edge_shaft: Vec<usize> = Vec::with_capacity(n_edge);
    for e in &spec.edges {
        let si = match e {
            EdgeDecl::Compressor { shaft, .. } | EdgeDecl::Turbine { shaft, .. } => spec
                .shafts
                .iter()
                .position(|s| &s.id == shaft)
                .ok_or_else(|| BuildError::UnknownShaft {
                    machine: e.id().to_string(),
                    shaft: shaft.clone(),
                })?,
            _ => usize::MAX,
        };
        edge_shaft.push(si);
    }

    // 4. Every volume and boundary has at least one edge; the graph is connected.
    let mut degree = vec![0usize; n_vol + n_bnd];
    for (from, to) in &edge_nodes {
        degree[*from] += 1;
        degree[*to] += 1;
    }
    for (i, &d) in degree.iter().enumerate() {
        if d == 0 {
            return Err(BuildError::IsolatedNode { node: node_name(i) });
        }
    }
    if n_vol + n_bnd > 0 {
        let mut parent: Vec<usize> = (0..n_vol + n_bnd).collect();
        for (from, to) in &edge_nodes {
            union(&mut parent, *from, *to);
        }
        let root = find(&mut parent, 0);
        for i in 1..n_vol + n_bnd {
            if find(&mut parent, i) != root {
                return Err(BuildError::Disconnected { node: node_name(i) });
            }
        }
    }

    // 5. A cylinder bank requires a crank.
    if spec.crank.is_none()
        && let Some(cyl) = spec
            .edges
            .iter()
            .find(|e| matches!(e, EdgeDecl::Cylinders { .. }))
    {
        return Err(BuildError::CylindersWithoutCrank {
            cylinders: cyl.id().to_string(),
        });
    }

    // 6. Every actuator is referenced by exactly one component.
    for a in &spec.actuators {
        let mut refs = 0usize;
        for e in &spec.edges {
            let hit = match e {
                EdgeDecl::Restriction { actuator, .. } => {
                    actuator.as_deref() == Some(a.id.as_str())
                }
                EdgeDecl::Turbine { vgt, .. } => vgt.as_deref() == Some(a.id.as_str()),
                _ => false,
            };
            if hit {
                refs += 1;
            }
        }
        if refs != 1 {
            return Err(BuildError::ActuatorReference {
                actuator: a.id.clone(),
                references: refs,
            });
        }
    }

    // 7. Coolant coolers need the thermal network. A wall without the network is held
    // at the held wall temperature.
    if spec.thermal.is_none() {
        for e in &spec.edges {
            if let EdgeDecl::Restriction {
                id,
                cooler:
                    Some(CoolerDecl {
                        cold: ColdSide::Coolant,
                        ..
                    }),
                ..
            } = e
            {
                return Err(BuildError::MissingThermal {
                    component: id.clone(),
                });
            }
        }
    }

    // 8. Integration settings, actuator and shaft parameters.
    validate_parameters(spec)?;

    // Shafts with no turbine: flagged (compressor test rigs).
    let mut shafts_without_turbine: Vec<String> = Vec::new();
    for (si, sd) in spec.shafts.iter().enumerate() {
        let n_turbines = spec
            .edges
            .iter()
            .enumerate()
            .filter(|(ei, e)| matches!(e, EdgeDecl::Turbine { .. }) && edge_shaft[*ei] == si)
            .count();
        if n_turbines == 0 {
            shafts_without_turbine.push(sd.id.clone());
        }
    }

    Ok(ValidatedTopology {
        volume_ids,
        boundary_ids,
        edge_ids,
        edge_nodes,
        edge_shaft,
        shafts_without_turbine,
    })
}

fn validate_parameters(spec: &PlantSpec) -> Result<(), BuildError> {
    let st = &spec.integration;
    if !(st.tick_s.is_finite() && st.tick_s > 0.0) {
        return Err(BuildError::InvalidParameter {
            name: "tick_s",
            value: st.tick_s,
        });
    }
    if st.substeps == 0 {
        return Err(BuildError::InvalidParameter {
            name: "substeps",
            value: st.substeps as f64,
        });
    }
    if !(st.newton_tol.is_finite() && st.newton_tol > 0.0) {
        return Err(BuildError::InvalidParameter {
            name: "newton_tol",
            value: st.newton_tol,
        });
    }
    if !(st.newton_reuse.is_finite() && (0.0..1.0).contains(&st.newton_reuse)) {
        return Err(BuildError::InvalidParameter {
            name: "newton_reuse",
            value: st.newton_reuse,
        });
    }
    for a in &spec.actuators {
        if !(a.tau_s.is_finite() && a.tau_s > 0.0) {
            return Err(BuildError::InvalidParameter {
                name: "actuator.tau_s",
                value: a.tau_s,
            });
        }
        if !(a.x_min.is_finite() && a.x_max.is_finite() && a.x_min <= a.x_max) {
            return Err(BuildError::InvalidParameter {
                name: "actuator.x_min",
                value: a.x_min,
            });
        }
    }
    if let Some(cr) = &spec.crank {
        if !(cr.omega_high_idle.is_finite() && cr.omega_high_idle > 0.0) {
            return Err(BuildError::InvalidParameter {
                name: "crank.omega_high_idle",
                value: cr.omega_high_idle,
            });
        }
        if !(cr.crank.j_kg_m2.is_finite() && cr.crank.j_kg_m2 > 0.0) {
            return Err(BuildError::InvalidParameter {
                name: "crank.j_kg_m2",
                value: cr.crank.j_kg_m2,
            });
        }
    }
    for sd in &spec.shafts {
        if !(sd.omega_max.is_finite() && sd.omega_max > 0.0) {
            return Err(BuildError::InvalidParameter {
                name: "shaft.omega_max",
                value: sd.omega_max,
            });
        }
    }
    Ok(())
}

fn compute_state_offsets(spec: &PlantSpec) -> StateOffsets {
    let n_vol = spec.volumes.len();
    let n_bw = spec
        .edges
        .iter()
        .filter(|e| {
            matches!(
                e,
                EdgeDecl::Compressor { c, .. }
                    if matches!(c.causality, esim_plant::Causality::Backward { .. })
            )
        })
        .count();
    let n_shaft = spec.shafts.len();
    let n_act = spec.actuators.len();
    let crank_free = matches!(&spec.crank, Some(c) if c.mode == CrankMode::Free);
    let has_crank = spec.crank.is_some();

    let comp_flows_off = 3 * n_vol;
    let shafts_off = comp_flows_off + n_bw;
    let mut off = shafts_off + n_shaft;
    let crank_off = if crank_free {
        let o = off;
        off += 1;
        Some(o)
    } else {
        None
    };
    let phase_off = if has_crank {
        let o = off;
        off += 1;
        Some(o)
    } else {
        None
    };
    let actuators_off = off;
    off += n_act;
    let ledger_off = off;

    StateOffsets {
        n_bw,
        comp_flows_off,
        shafts_off,
        crank_off,
        phase_off,
        actuators_off,
        ledger_off,
        crank_free,
        has_crank,
    }
}

fn push_slot(
    slot_defs: &mut Vec<SlotDef>,
    slot_roles: &mut Vec<SlotRole>,
    name: String,
    unit: &'static str,
    role: SlotRole,
) -> usize {
    let idx = slot_defs.len();
    slot_defs.push(SlotDef { name, unit, role });
    slot_roles.push(role);
    idx
}

fn compile_graph(
    spec: &PlantSpec,
    topo: &ValidatedTopology,
    offsets: &StateOffsets,
) -> Result<CompiledGraph, BuildError> {
    let n_vol = spec.volumes.len();
    let n_edge = spec.edges.len();
    let n_shaft = spec.shafts.len();

    let mut slot_defs: Vec<SlotDef> = Vec::new();
    let mut slot_roles: Vec<SlotRole> = Vec::new();
    let mut signal_names: Vec<String> = Vec::new();
    let mut signal_units: Vec<&'static str> = Vec::new();

    let mut restrictions: Vec<RestrictionEdge> = Vec::new();
    let mut compressors: Vec<CompressorEdge> = Vec::new();
    let mut turbines: Vec<TurbineEdge> = Vec::new();
    let mut cylinders: Vec<CylindersEdge> = Vec::new();
    let mut edges: Vec<EdgeRef> = Vec::with_capacity(n_edge);
    let mut walls: Vec<Option<WallLink>> = vec![None; n_vol];

    let mut shaft_wc: Vec<Vec<usize>> = vec![Vec::new(); n_shaft];
    let mut shaft_wt: Vec<Vec<usize>> = vec![Vec::new(); n_shaft];
    let mut cooler_coolant_slots: Vec<usize> = Vec::new();
    let mut cooler_air_slots: Vec<usize> = Vec::new();
    let mut n_coolers = 0usize;
    let mut cyl_q_wall_slots: Vec<usize> = Vec::new();
    let mut cyl_tq_sigs: Vec<usize> = Vec::new();
    let mut crank_v_d_m3 = 0.0;
    let mut coolant_cooler_holds: Vec<usize> = Vec::new();
    let mut next_comp_flow = 0usize;

    let actuator_idx = |edge: &str, field: &'static str, id: &str| {
        spec.actuators
            .iter()
            .position(|a| a.id == id)
            .ok_or_else(|| BuildError::UnknownActuator {
                component: edge.to_string(),
                field,
                actuator: id.to_string(),
            })
    };

    // Volume signals first (p_pa, t_k, f per volume).
    for v in &spec.volumes {
        signal_names.push(format!("{}.p_pa", v.id));
        signal_units.push("pa");
        signal_names.push(format!("{}.t_k", v.id));
        signal_units.push("k");
        signal_names.push(format!("{}.f", v.id));
        signal_units.push("1");
    }

    for (ei, e) in spec.edges.iter().enumerate() {
        let comp_index = n_vol + ei;
        let (n0, n1) = topo.edge_nodes[ei];
        let from = node_of(n0, n_vol);
        let to = node_of(n1, n_vol);
        let from_is_bnd = n0 >= n_vol;
        let to_is_bnd = n1 >= n_vol;

        // Boundary slot trio when an endpoint is a boundary.
        let trio = if from_is_bnd || to_is_bnd {
            let m = push_slot(
                &mut slot_defs,
                &mut slot_roles,
                format!("ledger.m_bnd_{}_kg", e.id()),
                "kg",
                SlotRole { m: -1, b: 0, e: 0 },
            );
            let mb = push_slot(
                &mut slot_defs,
                &mut slot_roles,
                format!("ledger.mb_bnd_{}_kg", e.id()),
                "kg",
                SlotRole { m: 0, b: -1, e: 0 },
            );
            let h = push_slot(
                &mut slot_defs,
                &mut slot_roles,
                format!("ledger.h_bnd_{}_j", e.id()),
                "j",
                SlotRole { m: 0, b: 0, e: -1 },
            );
            Some(SlotTrio { m, mb, h })
        } else {
            None
        };

        match e {
            EdgeDecl::Restriction {
                area_m2,
                cd,
                pi_lin,
                actuator,
                law,
                flow_law,
                cooler,
                regulator,
                area_factor,
                ..
            } => {
                let sig_mdot = signal_names.len();
                signal_names.push(format!("{}.mdot_kg_per_s", e.id()));
                signal_units.push("kg_per_s");
                let act_idx = match actuator {
                    Some(a) => Some(actuator_idx(e.id(), "actuator", a)?),
                    None => None,
                };
                let regulator = match regulator {
                    Some(rd) => {
                        if !(rd.p_span_pa.is_finite() && rd.p_span_pa > 0.0) {
                            return Err(BuildError::InvalidParameter {
                                name: "regulator.p_span_pa",
                                value: rd.p_span_pa,
                            });
                        }
                        if !rd.p_crack_pa.is_finite() {
                            return Err(BuildError::InvalidParameter {
                                name: "regulator.p_crack_pa",
                                value: rd.p_crack_pa,
                            });
                        }
                        let port = |p: &str, field| {
                            resolve_port(
                                p,
                                &topo.volume_ids,
                                &topo.boundary_ids,
                                &topo.edge_ids,
                                n_vol,
                                e.id(),
                                field,
                            )
                            .map(|idx| node_of(idx, n_vol))
                        };
                        let sig_x = signal_names.len();
                        signal_names.push(format!("{}.x", e.id()));
                        signal_units.push("1");
                        Some(Regulator {
                            sense: port(&rd.sense, "regulator.sense")?,
                            reference: port(&rd.reference, "regulator.reference")?,
                            p_crack_pa: rd.p_crack_pa,
                            p_span_pa: rd.p_span_pa,
                            sig_x,
                        })
                    }
                    None => None,
                };
                let mut cooler_edge = None;
                if let Some(cdcl) = cooler {
                    let slot = push_slot(
                        &mut slot_defs,
                        &mut slot_roles,
                        format!("ledger.q_cooler_{}_j", e.id()),
                        "j",
                        SlotRole { m: 0, b: 0, e: 1 },
                    );
                    let sig_t_out = signal_names.len();
                    signal_names.push(format!("{}.t_out_k", e.id()));
                    signal_units.push("k");
                    let sig_q = signal_names.len();
                    signal_names.push(format!("{}.q_w", e.id()));
                    signal_units.push("w");
                    let hold = n_coolers;
                    n_coolers += 1;
                    match cdcl.cold {
                        ColdSide::Coolant => {
                            cooler_coolant_slots.push(slot);
                            coolant_cooler_holds.push(hold);
                        }
                        ColdSide::CoolingAir => cooler_air_slots.push(slot),
                        ColdSide::Ambient => {}
                    }
                    cooler_edge = Some(CoolerEdge {
                        hx: cdcl.hx,
                        fouling: cdcl.fouling,
                        slot,
                        sig_t_out,
                        sig_q,
                        hold,
                    });
                }
                restrictions.push(RestrictionEdge {
                    from,
                    to,
                    area_m2: *area_m2,
                    cd: *cd,
                    pi_lin: *pi_lin,
                    flow_law: *flow_law,
                    actuator: act_idx,
                    law: *law,
                    cooler: cooler_edge,
                    regulator,
                    area_factor: *area_factor,
                    trio,
                    sig_mdot,
                    comp: comp_index,
                });
                edges.push(EdgeRef::Restriction(restrictions.len() - 1));
            }
            EdgeDecl::Compressor { c, .. } => {
                let sig_mdot = signal_names.len();
                signal_names.push(format!("{}.mdot_kg_per_s", e.id()));
                signal_units.push("kg_per_s");
                let sig_eta = signal_names.len();
                signal_names.push(format!("{}.eta_is", e.id()));
                signal_units.push("1");
                let sig_t_out = signal_names.len();
                signal_names.push(format!("{}.t_out_k", e.id()));
                signal_units.push("k");
                let sig_region = signal_names.len();
                signal_names.push(format!("{}.region", e.id()));
                signal_units.push("1");
                let power_slot = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.w_c_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: -1 },
                );
                let flow_state = match c.causality {
                    esim_plant::Causality::Forward => None,
                    esim_plant::Causality::Backward { .. } => {
                        let fi = offsets.comp_flows_off + next_comp_flow;
                        next_comp_flow += 1;
                        Some(fi)
                    }
                };
                let si = topo.edge_shaft[ei];
                if si < n_shaft {
                    shaft_wc[si].push(power_slot);
                }
                compressors.push(CompressorEdge {
                    eta_base: c.scale.s_eta,
                    c: c.clone(),
                    from,
                    to,
                    shaft: si,
                    flow_state,
                    trio,
                    power_slot,
                    sig_mdot,
                    sig_eta,
                    sig_t_out,
                    sig_region,
                    comp: comp_index,
                });
                edges.push(EdgeRef::Compressor(compressors.len() - 1));
            }
            EdgeDecl::Turbine { t, vgt, .. } => {
                let sig_mdot = signal_names.len();
                signal_names.push(format!("{}.mdot_kg_per_s", e.id()));
                signal_units.push("kg_per_s");
                let sig_eta = signal_names.len();
                signal_names.push(format!("{}.eta", e.id()));
                signal_units.push("1");
                let sig_bsr = signal_names.len();
                signal_names.push(format!("{}.bsr", e.id()));
                signal_units.push("1");
                let power_slot = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.w_t_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: 1 },
                );
                let vgt_idx = match vgt {
                    Some(a) => Some(actuator_idx(e.id(), "vgt", a)?),
                    None => None,
                };
                let si = topo.edge_shaft[ei];
                if si < n_shaft {
                    shaft_wt[si].push(power_slot);
                }
                turbines.push(TurbineEdge {
                    eta_base: t.scale.s_eta_t,
                    t: t.clone(),
                    from,
                    to,
                    shaft: si,
                    vgt: vgt_idx,
                    trio,
                    power_slot,
                    sig_mdot,
                    sig_eta,
                    sig_bsr,
                    comp: comp_index,
                });
                edges.push(EdgeRef::Turbine(turbines.len() - 1));
            }
            EdgeDecl::Cylinders { bank, .. } => {
                let sig_mdot_in = signal_names.len();
                signal_names.push(format!("{}.mdot_in_kg_per_s", e.id()));
                signal_units.push("kg_per_s");
                let sig_mdot_out = signal_names.len();
                signal_names.push(format!("{}.mdot_out_kg_per_s", e.id()));
                signal_units.push("kg_per_s");
                let sig_tq = signal_names.len();
                signal_names.push(format!("{}.tq_ind_n_m", e.id()));
                signal_units.push("n_m");
                let sig_pmax = signal_names.len();
                signal_names.push(format!("{}.p_max_pa", e.id()));
                signal_units.push("pa");
                let sig_texh = signal_names.len();
                signal_names.push(format!("{}.t_exh_k", e.id()));
                signal_units.push("k");
                for (name, unit) in [
                    ("imep_g_pa", "pa"),
                    ("pmep_pa", "pa"),
                    ("phi", "1"),
                    ("q_wall_w", "w"),
                    ("eta_vol", "1"),
                    ("mdot_fuel_kg_per_s", "kg_per_s"),
                ] {
                    signal_names.push(format!("{}.{name}", e.id()));
                    signal_units.push(unit);
                }
                let fuel_m = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.fuel_m_{}_kg", e.id()),
                    "kg",
                    SlotRole { m: -1, b: 0, e: 0 },
                );
                let fuel_e = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.fuel_e_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: -1 },
                );
                let mb_created = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.mb_created_{}_kg", e.id()),
                    "kg",
                    SlotRole { m: 0, b: -1, e: 0 },
                );
                let w_ind = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.w_ind_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: 1 },
                );
                let q_wall = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.q_wall_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: 1 },
                );
                let bb_m = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.m_bb_{}_kg", e.id()),
                    "kg",
                    SlotRole { m: -1, b: 0, e: 0 },
                );
                let bb_mb = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.mb_bb_{}_kg", e.id()),
                    "kg",
                    SlotRole { m: 0, b: -1, e: 0 },
                );
                let bb_h = push_slot(
                    &mut slot_defs,
                    &mut slot_roles,
                    format!("ledger.h_bb_{}_j", e.id()),
                    "j",
                    SlotRole { m: 0, b: 0, e: -1 },
                );
                cyl_q_wall_slots.push(q_wall);
                cyl_tq_sigs.push(sig_tq);
                crank_v_d_m3 += bank.v_d_m3();
                cylinders.push(CylindersEdge {
                    bank: **bank,
                    intake: from,
                    exhaust: to,
                    trio_intake: trio,
                    trio_exhaust: trio,
                    fuel_m,
                    fuel_e,
                    mb_created,
                    w_ind,
                    q_wall,
                    blowby: SlotTrio {
                        m: bb_m,
                        mb: bb_mb,
                        h: bb_h,
                    },
                    sig_mdot_in,
                    sig_mdot_out,
                    sig_tq,
                    sig_pmax,
                    sig_texh,
                    comp: comp_index,
                });
                edges.push(EdgeRef::Cylinders(cylinders.len() - 1));
            }
        }
    }

    // Shaft signals: torque and power per shaft, after the edge signals.
    let mut shaft_torque_sigs: Vec<usize> = Vec::with_capacity(n_shaft);
    for sd in &spec.shafts {
        let tq = signal_names.len();
        signal_names.push(format!("{}.torque_n_m", sd.id));
        signal_units.push("n_m");
        signal_names.push(format!("{}.power_w", sd.id));
        signal_units.push("w");
        shaft_torque_sigs.push(tq);
    }
    // Actuator position signals, one per actuator, after the shaft signals.
    let actuator_sig0 = signal_names.len();
    for a in &spec.actuators {
        signal_names.push(format!("{}.x", a.id));
        signal_units.push("1");
    }
    // Crank brake torque signal, after the actuator signals.
    let crank_sig_tq_brake = signal_names.len();
    if spec.crank.is_some() {
        signal_names.push("crank.tq_brake_n_m".to_string());
        signal_units.push("n_m");
    }
    // Wall slots: one q_gas_wall slot per walled volume, declaration order.
    let mut q_gas_wall_slots: Vec<usize> = Vec::new();
    for (vi, v) in spec.volumes.iter().enumerate() {
        if let Some(wall) = &v.wall {
            let slot = push_slot(
                &mut slot_defs,
                &mut slot_roles,
                format!("ledger.q_gas_wall_{}_j", v.id),
                "j",
                SlotRole { m: 0, b: 0, e: 1 },
            );
            q_gas_wall_slots.push(slot);
            walls[vi] = Some(WallLink { wall: *wall, slot });
        }
    }
    // Crank slots.
    let crank_slots = if spec.crank.is_some() {
        let none = SlotRole { m: 0, b: 0, e: 0 };
        let w_fric = push_slot(
            &mut slot_defs,
            &mut slot_roles,
            "ledger.w_fric_j".to_string(),
            "j",
            none,
        );
        let w_acc = push_slot(
            &mut slot_defs,
            &mut slot_roles,
            "ledger.w_acc_j".to_string(),
            "j",
            none,
        );
        let w_load = push_slot(
            &mut slot_defs,
            &mut slot_roles,
            "ledger.w_load_j".to_string(),
            "j",
            none,
        );
        Some((w_fric, w_acc, w_load))
    } else {
        None
    };
    // Shaft bearing-friction slots.
    let mut shaft_fric_slots: Vec<usize> = Vec::with_capacity(n_shaft);
    for sd in &spec.shafts {
        let slot = push_slot(
            &mut slot_defs,
            &mut slot_roles,
            format!("ledger.w_fric_tc_{}_j", sd.id),
            "j",
            SlotRole { m: 0, b: 0, e: 0 },
        );
        shaft_fric_slots.push(slot);
    }

    Ok(CompiledGraph {
        slot_defs,
        slot_roles,
        signal_names,
        signal_units,
        restrictions,
        compressors,
        turbines,
        cylinders,
        edges,
        walls,
        shaft_wc,
        shaft_wt,
        cooler_coolant_slots,
        cooler_air_slots,
        n_coolers,
        cyl_q_wall_slots,
        cyl_tq_sigs,
        crank_v_d_m3,
        coolant_cooler_holds,
        shaft_torque_sigs,
        actuator_sig0,
        crank_sig_tq_brake,
        q_gas_wall_slots,
        crank_slots,
        shaft_fric_slots,
    })
}

fn build_layout(spec: &PlantSpec, offsets: &StateOffsets, slot_defs: &[SlotDef]) -> Layout {
    let n_vol = spec.volumes.len();
    let n_shaft = spec.shafts.len();
    let n_act = spec.actuators.len();
    let n_ledger = slot_defs.len();
    let dim = offsets.ledger_off + n_ledger;

    let mut names: Vec<StateName> = Vec::with_capacity(dim);
    for v in &spec.volumes {
        names.push(StateName {
            name: format!("{}.m_kg", v.id),
            unit: "kg",
            block: "volume",
        });
        names.push(StateName {
            name: format!("{}.m_b_kg", v.id),
            unit: "kg",
            block: "volume",
        });
        names.push(StateName {
            name: format!("{}.u_j", v.id),
            unit: "j",
            block: "volume",
        });
    }
    let mut bw_k = 0usize;
    for e in &spec.edges {
        if let EdgeDecl::Compressor { id, c, .. } = e
            && matches!(c.causality, esim_plant::Causality::Backward { .. })
        {
            names.push(StateName {
                name: format!("{id}.w_c_kg_per_s"),
                unit: "kg_per_s",
                block: "compressor_flow",
            });
            bw_k += 1;
        }
    }
    debug_assert_eq!(bw_k, offsets.n_bw);
    for sd in &spec.shafts {
        names.push(StateName {
            name: format!("{}.omega_rad_per_s", sd.id),
            unit: "rad_per_s",
            block: "shaft",
        });
    }
    if offsets.crank_free {
        names.push(StateName {
            name: "crank.omega_rad_per_s".to_string(),
            unit: "rad_per_s",
            block: "crank",
        });
    }
    if offsets.has_crank {
        names.push(StateName {
            name: "crank.theta_rad".to_string(),
            unit: "rad",
            block: "phase",
        });
    }
    for a in &spec.actuators {
        names.push(StateName {
            name: format!("{}.x", a.id),
            unit: "1",
            block: "actuator",
        });
    }
    for sd in slot_defs {
        names.push(StateName {
            name: sd.name.clone(),
            unit: sd.unit,
            block: "ledger",
        });
    }
    debug_assert_eq!(names.len(), dim);

    Layout {
        n_volumes: n_vol,
        volumes_off: 0,
        n_comp_flows: offsets.n_bw,
        comp_flows_off: offsets.comp_flows_off,
        n_shafts: n_shaft,
        shafts_off: offsets.shafts_off,
        crank_off: offsets.crank_off,
        phase_off: offsets.phase_off,
        n_actuators: n_act,
        actuators_off: offsets.actuators_off,
        ledger_off: offsets.ledger_off,
        n_ledger,
        dim,
        names,
    }
}

fn build_component_ids(spec: &PlantSpec, has_crank: bool) -> Vec<String> {
    let mut component_ids: Vec<String> = Vec::with_capacity(
        spec.volumes.len() + spec.edges.len() + spec.shafts.len() + 2 + spec.actuators.len(),
    );
    for v in &spec.volumes {
        component_ids.push(v.id.clone());
    }
    for e in &spec.edges {
        component_ids.push(e.id().to_string());
    }
    for sd in &spec.shafts {
        component_ids.push(sd.id.clone());
    }
    if has_crank {
        component_ids.push("crank".to_string());
    }
    for a in &spec.actuators {
        component_ids.push(a.id.clone());
    }
    component_ids
}

/// The build pipeline (design document section 2.4).
fn build(spec: PlantSpec) -> Result<Plant, BuildError> {
    if let Some(e) = &spec.deferred {
        return Err(e.clone());
    }
    let topo = validate_topology(&spec)?;
    let offsets = compute_state_offsets(&spec);
    let g = compile_graph(&spec, &topo, &offsets)?;
    let layout = build_layout(&spec, &offsets, &g.slot_defs);
    let component_ids = build_component_ids(&spec, offsets.has_crank);

    // ---- Compiled mechanical parts ----
    let volumes: Vec<ControlVolume> = spec
        .volumes
        .iter()
        .map(|v| ControlVolume::new(v.v_m3))
        .collect::<Result<_, _>>()?;
    let shafts: Vec<Shaft> = spec.shafts.iter().map(|sd| sd.shaft).collect();
    let actuators: Vec<crate::airpath::ActuatorSpec> = spec
        .actuators
        .iter()
        .map(|a| crate::airpath::ActuatorSpec {
            tau_s: a.tau_s,
            x_min: a.x_min,
            x_max: a.x_max,
        })
        .collect();
    let crank_edge = spec
        .crank
        .as_ref()
        .zip(g.crank_slots)
        .map(|(cr, (w_fric, w_acc, w_load))| CrankEdge {
            crank: cr.crank,
            friction: cr.friction,
            mode: cr.mode,
            w_fric,
            w_acc,
            w_load,
            sig_tq_brake: g.crank_sig_tq_brake,
        });

    let thermal = match &spec.thermal {
        Some(p) => Some(ThermalNetwork::new(p).map_err(|e| BuildError::Component(e.to_string()))?),
        None => None,
    };
    let thermal_check = spec
        .thermal
        .as_ref()
        .zip(thermal)
        .map(|(p, network)| ThermalCheck {
            network,
            c_metal: p.c_metal_j_per_k,
            c_coolant: p.c_coolant_j_per_k,
            c_oil: p.c_oil_j_per_k,
            c_wall: p.c_wall_j_per_k,
            coolant_enthalpy_state: p.coolant_enthalpy_state,
            manifold_to_coolant: p.manifold_to_coolant,
            q_wall: g.cyl_q_wall_slots.clone(),
            w_fric: g.crank_slots.map(|s| s.0),
            shaft_fric: g.shaft_fric_slots.clone(),
            coolers_coolant: g.cooler_coolant_slots.clone(),
            q_gas_wall: g.q_gas_wall_slots.clone(),
            loss_ledger_off: 5,
        });

    let shaft_checks: Vec<ShaftCheck> = spec
        .shafts
        .iter()
        .enumerate()
        .map(|(si, sd)| ShaftCheck {
            w_c: g.shaft_wc[si].clone(),
            w_t: g.shaft_wt[si].clone(),
            w_fric_tc: g.shaft_fric_slots[si],
            inertia_j_kg_m2: sd.shaft.inertia_kg_m2,
            omega_max: sd.omega_max,
        })
        .collect();

    let crank_check =
        spec.crank
            .as_ref()
            .zip(g.crank_slots)
            .map(|(cr, (w_fric, w_acc, w_load))| CrankCheck {
                w_ind: g.cylinders.iter().map(|c| c.w_ind).collect(),
                w_fric,
                w_acc,
                w_load,
                j_crank: cr.crank.j_kg_m2,
                omega_high_idle: cr.omega_high_idle,
            });

    let actuator_bounds: Vec<(f64, f64)> =
        spec.actuators.iter().map(|a| (a.x_min, a.x_max)).collect();

    let ledger_map = LedgerMap {
        q_wall: g.cyl_q_wall_slots,
        w_fric: g.crank_slots.map(|s| s.0),
        coolers_coolant: g.cooler_coolant_slots,
        coolers_cooling_air: g.cooler_air_slots,
        q_gas_wall: g.q_gas_wall_slots,
    };

    let signal_table = SignalTable {
        names: g.signal_names,
        units: g.signal_units,
    };

    // Every sensor location names a signal of the table.
    for loc in &spec.sensor_locations {
        if signal_table.index_of(&loc.signal).is_none() {
            return Err(BuildError::UnknownSignal {
                location: loc.id.clone(),
                signal: loc.signal.clone(),
            });
        }
    }

    let ambient = gas_point(&spec.gas, 101_325.0, 288.15, 0.0);
    let held = HeldInputs::new(
        spec.actuators.len(),
        spec.boundaries.len(),
        g.n_coolers,
        ambient,
    );

    let air = AirPath::new(
        spec.gas,
        volumes,
        g.walls,
        g.edges,
        g.restrictions,
        g.compressors,
        g.turbines,
        g.cylinders,
        shafts,
        crank_edge,
        actuators,
        layout,
        held,
        ledger_map,
        signal_table,
        g.slot_roles,
        component_ids,
        spec.boundaries.len(),
        g.crank_v_d_m3,
        g.shaft_fric_slots,
        g.shaft_torque_sigs,
        g.cyl_tq_sigs,
        g.coolant_cooler_holds,
        g.actuator_sig0,
    );

    Ok(Plant {
        air,
        thermal,
        thermal_params: spec.thermal,
        settings: spec.integration,
        slot_defs: g.slot_defs,
        shaft_checks,
        crank_check,
        thermal_check,
        actuator_bounds,
        sensor_locations: spec.sensor_locations,
        shafts_without_turbine: topo.shafts_without_turbine,
    })
}

/// The compiled plant (design document section 13, `Plant`).
pub struct Plant {
    /// The assembled air path.
    pub air: AirPath,
    /// The thermal network, when declared.
    pub thermal: Option<ThermalNetwork>,
    /// The thermal network parameters, kept for the energy check and the tick loop.
    pub thermal_params: Option<ThermalNetworkParams>,
    /// Integration settings.
    pub settings: IntegrationSettings,
    /// Ledger slot definitions (name and unit).
    pub slot_defs: Vec<SlotDef>,
    /// Shaft energy check data.
    pub shaft_checks: Vec<ShaftCheck>,
    /// Crank energy check data.
    pub crank_check: Option<CrankCheck>,
    /// Thermal energy check data.
    pub thermal_check: Option<ThermalCheck>,
    /// Actuator position bounds, for the range check.
    pub actuator_bounds: Vec<(f64, f64)>,
    /// Sensor locations.
    pub sensor_locations: Vec<SensorLocation>,
    /// Shafts with no turbine (compressor test rigs), flagged.
    pub shafts_without_turbine: Vec<String>,
}
