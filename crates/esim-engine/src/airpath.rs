//! The assembled air-path right-hand side (design document section 4): the compiled
//! component graph, the four evaluation stages over index tables, and the ledger sink.
//!
//! [`AirPath`] implements [`esim_solve::OdeSystem`]. One evaluation of `rhs(t, y, dydt)`
//! runs four fixed stages — unpack volumes, edges in declaration order, mechanical,
//! actuators and ledger — over buffers owned by the plant: no allocation, no hashing,
//! no trait objects, enum dispatch only. The only data flow between stages is forward,
//! so no algebraic loop arises. A component that rejects a Newton iterate makes the
//! right-hand side return NaN derivatives (design document section 6.2), which the
//! implicit integrator turns into a failed attempt and a step halving.
//!
//! The sink methods (`AirPath::draw`, `AirPath::fill`, `AirPath::power`,
//! `AirPath::heat`, `AirPath::outflow`) are the only writers of the volume rates
//! and the ledger slots: components never touch the rates directly, so the mass,
//! burned-gas mass and energy balances close to rounding by construction.

use esim_flow::Orifice;
use esim_plant::{
    Compressor, ControlVolume, CrankTorques, Crankshaft, CylinderBank, CylinderInputs, Friction,
    GasPoint, HeatExchanger, Shaft, Stream, Turbine, VolumeRate, restriction_stream,
};
use esim_solve::OdeSystem;
use esim_thermo::WorkingGas;

use crate::held::HeldInputs;
use crate::layout::{Layout, SignalTable};
use crate::ledger::{Node, SlotTrio};

/// Two pi over two pi, for the rad/s to rpm conversion.
const TWO_PI: f64 = std::f64::consts::TAU;

/// The area law of an actuator-scaled restriction (design document section 2.2): the
/// actuator position `u` in [0, 1] scales the restriction's base area.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AreaLaw {
    /// `s(u) = u`: the area closes linearly to zero at `u = 0` (wastegate, throttle).
    LinearThroughZero,
    /// `s(u) = s_min + (s_max − s_min) u` between the stated scale limits.
    Linear {
        /// Scale at `u = 0` (dimensionless), in [0, 1].
        s_min: f64,
        /// Scale at `u = 1` (dimensionless), in [0, 1].
        s_max: f64,
    },
    /// `s(u)` piecewise linear through up to [`AREA_CURVE_MAX`] points `(u, s)` with `u`
    /// ascending from 0 to 1 (a measured valve characteristic); held beyond the ends.
    Curve {
        /// Actuator positions of the points, ascending; the first `n` are used.
        u: [f64; AREA_CURVE_MAX],
        /// Area scales at the points, in [0, 1].
        s: [f64; AREA_CURVE_MAX],
        /// Number of points, at least 2.
        n: usize,
    },
}

/// Most points of an [`AreaLaw::Curve`].
pub const AREA_CURVE_MAX: usize = 8;

impl AreaLaw {
    /// The area scale at actuator position `u`, clamped into [0, 1] (non-finite `u`
    /// propagates `NaN` so restriction evaluation rejects it).
    fn scale(&self, u: f64) -> f64 {
        if !u.is_finite() {
            return f64::NAN;
        }
        let u = u.clamp(0.0, 1.0);
        match self {
            Self::LinearThroughZero => u,
            Self::Linear { s_min, s_max } => s_min + (s_max - s_min) * u,
            Self::Curve { u: us, s, n } => {
                let n = (*n).clamp(1, AREA_CURVE_MAX);
                if u <= us[0] {
                    return s[0];
                }
                for i in 1..n {
                    if u <= us[i] {
                        let du = us[i] - us[i - 1];
                        if du <= 0.0 {
                            return s[i];
                        }
                        let w = (u - us[i - 1]) / du;
                        return s[i - 1] + (s[i] - s[i - 1]) * w;
                    }
                }
                s[n - 1]
            }
        }
    }
}

/// A pressure regulator on a restriction edge: a spring-loaded diaphragm actuator that
/// opens the restriction with the pressure difference between a sensed node and a
/// reference node (a pneumatic wastegate actuator reading boost against ambient). The
/// position is the quasi-static force balance of diaphragm and spring,
/// `x = clamp((p_sense − p_ref − p_crack) / p_span, 0, 1)`, rounded at both stops
/// ([`regulator_ramp`]); the actuator's own lag is not modelled (design document
/// section 2.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Regulator {
    pub sense: Node,
    pub reference: Node,
    /// Pressure difference at which the restriction starts to open (Pa).
    pub p_crack_pa: f64,
    /// Pressure difference over which it travels from closed to fully open (Pa); positive.
    pub p_span_pa: f64,
    /// Signal index of the position `x`.
    pub sig_x: usize,
}

/// Half-width of the rounding of the regulator's stops, as a fraction of its travel.
const REGULATOR_ROUNDING: f64 = 0.05;

/// `clamp(z, 0, 1)` with each corner replaced by the parabola tangent to both sides over
/// `±REGULATOR_ROUNDING`: continuous slope, so the steady and implicit solvers do not meet
/// a kink where the wastegate closes or reaches its stop (a numerical regularization like
/// the orifice's linearization near `Π = 1`).
fn regulator_ramp(z: f64) -> f64 {
    if !z.is_finite() {
        return f64::NAN;
    }
    let w = REGULATOR_ROUNDING;
    if z <= -w {
        0.0
    } else if z < w {
        (z + w) * (z + w) / (4.0 * w)
    } else if z <= 1.0 - w {
        z
    } else if z < 1.0 + w {
        1.0 - (1.0 + w - z) * (1.0 + w - z) / (4.0 * w)
    } else {
        1.0
    }
}

/// A cooler on a restriction edge: an algebraic modifier of the stream (design document
/// sections 2.2 and 5.1). The restriction flow is computed first, then
/// [`esim_plant::cool_stream`] reduces the stream's enthalpy by the duty from the
/// upstream point and the held cold-side inlet.
#[derive(Clone, Copy)]
pub(crate) struct CoolerEdge {
    pub hx: HeatExchanger,
    pub fouling: esim_plant::Fouling,
    /// Ledger slot of the duty (`q_cooler`).
    pub slot: usize,
    /// Signal index of the cooled outlet temperature `t_out_k`.
    pub sig_t_out: usize,
    /// Signal index of the duty `q_w`.
    pub sig_q: usize,
    /// Index into [`HeldInputs::coolers`] of this cooler's cold-side hold.
    pub hold: usize,
}

/// An orifice edge between two nodes, with optional actuator and cooler.
#[derive(Clone, Copy)]
pub(crate) struct RestrictionEdge {
    pub from: Node,
    pub to: Node,
    /// Global component index, for rejection reporting.
    pub comp: usize,
    /// Base flow area (m^2), positive.
    pub area_m2: f64,
    /// Discharge coefficient (dimensionless).
    pub cd: f64,
    /// Linearization pressure ratio of the orifice law.
    pub pi_lin: f64,
    /// Flow law of the orifice.
    pub flow_law: esim_flow::FlowLaw,
    /// Actuator index scaling the area, when declared.
    pub actuator: Option<usize>,
    pub law: AreaLaw,
    /// Pressure regulator scaling the area, when declared.
    pub regulator: Option<Regulator>,
    pub cooler: Option<CoolerEdge>,
    /// Boundary slot triple when an endpoint is a boundary.
    pub trio: Option<SlotTrio>,
    /// Signal index of `mdot_kg_per_s`.
    pub sig_mdot: usize,
    /// Area factor written by the fault layer between ticks (dimensionless, ≥ 0): 1 for
    /// a sound restriction, 0 for a closed fault edge.
    pub area_factor: f64,
}

/// A compressor edge between two nodes on a shaft (design document section 5.3).
pub(crate) struct CompressorEdge {
    pub c: Compressor,
    /// The efficiency scale `s_η` of the description, which the efficiency fault hook
    /// multiplies.
    pub eta_base: f64,
    pub from: Node,
    pub to: Node,
    /// Global component index, for rejection reporting.
    pub comp: usize,
    /// Shaft index.
    pub shaft: usize,
    /// `y_f` index of the flow state `W_c` in backward mode; `None` in forward mode.
    pub flow_state: Option<usize>,
    /// Boundary slot triple when an endpoint is a boundary.
    pub trio: Option<SlotTrio>,
    /// Ledger slot of the shaft power `P_c` (`w_c`).
    pub power_slot: usize,
    pub sig_mdot: usize,
    pub sig_eta: usize,
    pub sig_t_out: usize,
    pub sig_region: usize,
}

/// A turbine edge between two nodes on a shaft, with optional VGT actuator.
pub(crate) struct TurbineEdge {
    pub t: Turbine,
    /// The efficiency scale `s_η,t` of the description, which the efficiency fault hook
    /// multiplies.
    pub eta_base: f64,
    pub from: Node,
    pub to: Node,
    /// Global component index, for rejection reporting.
    pub comp: usize,
    /// Shaft index.
    pub shaft: usize,
    /// Actuator index of the VGT position, when declared.
    pub vgt: Option<usize>,
    /// Boundary slot triple when an endpoint is a boundary.
    pub trio: Option<SlotTrio>,
    /// Ledger slot of the shaft power `P_t` (`w_t`).
    pub power_slot: usize,
    pub sig_mdot: usize,
    pub sig_eta: usize,
    pub sig_bsr: usize,
}

/// A cylinder-bank edge (design document section 4.3): the intake stream leaves the
/// intake node, the exhaust stream enters the exhaust node, and the energy terms
/// `P_fuel`, `P_ind`, `Q_wall`, the burned-gas creation and the blow-by go to ledger
/// slots.
#[derive(Clone, Copy)]
pub(crate) struct CylindersEdge {
    pub bank: CylinderBank,
    pub intake: Node,
    pub exhaust: Node,
    /// Global component index, for rejection reporting.
    pub comp: usize,
    pub trio_intake: Option<SlotTrio>,
    pub trio_exhaust: Option<SlotTrio>,
    /// Ledger slot of the fuel mass `W_fuel`.
    pub fuel_m: usize,
    /// Ledger slot of the fuel energy `P_fuel`.
    pub fuel_e: usize,
    /// Ledger slot of the burned-gas creation `W_b,created`.
    pub mb_created: usize,
    /// Ledger slot of the indicated power `P_ind`.
    pub w_ind: usize,
    /// Ledger slot of the wall heat `Q_wall`.
    pub q_wall: usize,
    /// Blow-by slot triple (mass, burned mass, enthalpy), positive out of the plant.
    pub blowby: SlotTrio,
    pub sig_mdot_in: usize,
    pub sig_mdot_out: usize,
    pub sig_tq: usize,
    pub sig_pmax: usize,
    pub sig_texh: usize,
}

/// A plant parameter the fault layer writes between ticks, resolved once by
/// [`AirPath::plant_hook`] (the index is into the restriction, compressor or turbine
/// table).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlantHook {
    /// Area factor of a restriction (dimensionless).
    AreaFactor(usize),
    /// Hot-side fouling resistance of a restriction's cooler (K/W).
    CoolerFouling(usize),
    /// Isentropic-efficiency factor of a compressor (dimensionless).
    CompressorEta(usize),
    /// Efficiency factor of a turbine (dimensionless).
    TurbineEta(usize),
}

/// An edge of the flow graph in declaration order: a tag plus the index into the
/// per-kind storage. `Copy`, so dispatching an edge never holds a borrow of the edge
/// table across a mutable call.
#[derive(Clone, Copy)]
pub(crate) enum EdgeRef {
    /// Index into [`AirPath::restrictions`].
    Restriction(usize),
    /// Index into [`AirPath::compressors`].
    Compressor(usize),
    /// Index into [`AirPath::turbines`].
    Turbine(usize),
    /// Index into [`AirPath::cylinders`].
    Cylinders(usize),
}

/// The crank mode (design document section 2.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CrankMode {
    /// Load torque from the load model; `ω_e` is a state.
    Free,
    /// Speed prescribed by the load model; `ω_e` is a held input, not a state.
    Speed,
}

/// The crankshaft edge (design document section 4.1 stage 3).
#[derive(Clone, Copy)]
pub(crate) struct CrankEdge {
    pub crank: Crankshaft,
    pub friction: Friction,
    pub mode: CrankMode,
    /// Ledger slot of the friction power (`w_fric`).
    pub w_fric: usize,
    /// Ledger slot of the accessory power (`w_acc`).
    pub w_acc: usize,
    /// Ledger slot of the load power (`w_load`).
    pub w_load: usize,
    /// Signal index of the brake torque `crank.tq_brake_n_m`.
    pub sig_tq_brake: usize,
}

/// A first-order actuator (design document section 7).
#[derive(Clone, Copy)]
pub(crate) struct ActuatorSpec {
    /// Time constant (s); positive.
    pub tau_s: f64,
    /// Lower position limit.
    pub x_min: f64,
    /// Upper position limit.
    pub x_max: f64,
}

/// A wall attached to a volume (design document section 2.2): the gas-to-wall heat of
/// the walled volume, booked to the ledger and the thermal network.
#[derive(Clone, Copy)]
pub(crate) struct WallLink {
    pub wall: esim_plant::WallNode,
    /// Ledger slot of the gas-to-wall heat (`q_gas_wall`).
    pub slot: usize,
}

/// The map from ledger slots to the thermal network's [`esim_plant::LedgerPowers`]
/// fields, built at build time.
#[derive(Default)]
pub(crate) struct LedgerMap {
    /// `q_wall` slots of the cylinder banks (summed for the thermal input).
    pub q_wall: Vec<usize>,
    /// `w_fric` slot (friction power to the oil and metal).
    pub w_fric: Option<usize>,
    /// Coolant-duty cooler slots (`q_egr`).
    pub coolers_coolant: Vec<usize>,
    /// Cooling-air-duty cooler slots (`q_cac_to_air`).
    pub coolers_cooling_air: Vec<usize>,
    /// Gas-to-wall heat slots (`q_gas_to_wall`).
    pub q_gas_wall: Vec<usize>,
}

/// Why a right-hand-side evaluation rejected its state. The right-hand side returns NaN
/// derivatives in this case (design document section 6.2); the index resolves to a
/// component id for the error and the report.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Rejection {
    /// Global component index.
    pub comp: usize,
    /// The rejected quantity.
    pub quantity: &'static str,
    /// The rejected value.
    pub value: f64,
}

/// The inputs of one edge evaluation and its output, reused when a later evaluation sees
/// the same inputs bit for bit: a Jacobian column perturbs one state, and every edge that
/// does not read it reproduces its output exactly. The keys hold the inputs that vary
/// with `y` (two node points and up to two scalars); the parameters, held inputs and
/// guesses an edge also reads change only through the [`AirPath`] mutators, which clear
/// every memo. A hit replays the same booking code as a miss, so results are
/// bit-identical to evaluating every edge.
#[derive(Clone, Copy)]
struct EdgeMemo<O> {
    a: GasPoint,
    b: GasPoint,
    x: [f64; 2],
    out: O,
}

/// Bitwise equality of two gas points (`-0.0` and `0.0` differ, a NaN equals itself).
fn same_point(a: &GasPoint, b: &GasPoint) -> bool {
    a.p_pa.to_bits() == b.p_pa.to_bits()
        && a.t_k.to_bits() == b.t_k.to_bits()
        && a.f.to_bits() == b.f.to_bits()
        && a.r_j_per_kg_k.to_bits() == b.r_j_per_kg_k.to_bits()
        && a.cp_j_per_kg_k.to_bits() == b.cp_j_per_kg_k.to_bits()
        && a.gamma.to_bits() == b.gamma.to_bits()
        && a.h_j_per_kg.to_bits() == b.h_j_per_kg.to_bits()
        && a.rho_kg_per_m3.to_bits() == b.rho_kg_per_m3.to_bits()
}

impl<O: Copy> EdgeMemo<O> {
    /// The memoised output when `memo` holds exactly these inputs.
    fn hit(memo: &Option<Self>, a: &GasPoint, b: &GasPoint, x: [f64; 2]) -> Option<O> {
        match memo {
            Some(m)
                if same_point(&m.a, a)
                    && same_point(&m.b, b)
                    && m.x[0].to_bits() == x[0].to_bits()
                    && m.x[1].to_bits() == x[1].to_bits() =>
            {
                Some(m.out)
            }
            _ => None,
        }
    }

    /// A memo of `out` computed from these inputs.
    fn of(a: &GasPoint, b: &GasPoint, x: [f64; 2], out: O) -> Option<Self> {
        Some(Self {
            a: *a,
            b: *b,
            x,
            out,
        })
    }
}

/// The assembled air path: the compiled component graph and all the buffers one
/// right-hand-side evaluation needs, sized at build.
///
/// The right-hand side is a pure function of `(t, y)` within a tick: the temperature
/// guesses [`AirPath::evaluate_boundary`] caches at the tick boundary, and the held
/// inputs are written before the tick and not touched during it.
pub struct AirPath {
    pub(crate) gas: WorkingGas,
    pub(crate) volumes: Vec<ControlVolume>,
    /// Edges in declaration order.
    pub(crate) edges: Vec<EdgeRef>,
    pub(crate) restrictions: Vec<RestrictionEdge>,
    pub(crate) compressors: Vec<CompressorEdge>,
    pub(crate) turbines: Vec<TurbineEdge>,
    pub(crate) cylinders: Vec<CylindersEdge>,
    /// Per-volume wall link, `None` when the volume has no wall.
    pub(crate) walls: Vec<Option<WallLink>>,
    pub(crate) shafts: Vec<Shaft>,
    pub(crate) crank: Option<CrankEdge>,
    pub(crate) actuators: Vec<ActuatorSpec>,
    pub(crate) layout: Layout,
    pub(crate) held: HeldInputs,
    pub(crate) ledger_map: LedgerMap,
    /// Signal table; names and units of every algebraic output.
    pub(crate) signal_table: SignalTable,
    /// Roles of the ledger slots, parallel to the slots: which balance each enters and
    /// with which sign (design document section 8.1).
    pub(crate) slot_roles: Vec<crate::ledger::SlotRole>,
    /// Global component ids, indexed by the rejection's component index: volumes, then
    /// edges in declaration order, then shafts, crank, actuators.
    pub(crate) component_ids: Vec<String>,
    pub(crate) n_boundaries: usize,
    /// Total cylinder-bank displacement (m^3), for the crank friction torque.
    pub(crate) crank_v_d_m3: f64,
    /// `w_fric_tc` ledger slot per shaft.
    pub(crate) shaft_fric_slots: Vec<usize>,
    /// Torque signal index per shaft (the power signal is the next index).
    pub(crate) shaft_torque_sigs: Vec<usize>,
    /// `tq_ind` signal index per cylinder edge, summed for the crank.
    pub(crate) cyl_tq_sigs: Vec<usize>,
    /// Indices into [`HeldInputs::coolers`] of the `cold = "coolant"` coolers, whose
    /// cold-side inlet temperature is the held coolant temperature.
    pub(crate) coolant_cooler_holds: Vec<usize>,
    /// Signal index of the first actuator position `x`; one signal per actuator.
    pub(crate) actuator_sig0: usize,

    // Scratch, sized at build; `rhs` takes `&mut self` and writes into them.
    /// Temperature guesses, one per volume, cached at the tick boundary.
    t_guess: Vec<f64>,
    /// The bit patterns of `(m, m_b, U, t_guess)` each volume's entry of `points` was last
    /// computed from (`None` before the first and after a rejected computation). A
    /// Jacobian column perturbs one state, so every other volume's point is reused
    /// bit for bit instead of being recomputed.
    point_keys: Vec<Option<[u64; 4]>>,
    /// Gas points of the nodes: `n_volumes + n_boundaries` entries.
    points: Vec<GasPoint>,
    /// Volume rates, one per volume.
    rates: Vec<VolumeRate>,
    /// Ledger slot accumulators, one per slot.
    slots: Vec<f64>,
    /// Signal values, one per signal table entry.
    signals: Vec<f64>,
    /// Per volume: the sum of absolute mass flows of its incident edges.
    w_abs: Vec<f64>,
    /// Per volume: the sum of absolute enthalpy flows of its incident edges.
    wh_abs: Vec<f64>,
    /// Per shaft: `|P_t| + |P_c|` of the machines on it.
    shaft_pw_abs: Vec<f64>,
    /// Per shaft: the summed turbine torque (positive driving).
    shaft_tq_t: Vec<f64>,
    /// Per shaft: the summed compressor torque (positive braking).
    shaft_tq_c: Vec<f64>,
    /// Peak cylinder pressure from the cylinder edges, for the friction model.
    crank_p_max: f64,
    /// Cylinder-out temperature guess, cached at the tick boundary.
    t_e_guess: f64,
    /// The rejection of the last evaluation, when it rejected its state.
    rejection: Option<Rejection>,
    /// The first rejection since the last tick-boundary evaluation: the component whose
    /// rejection started a tick's non-finite cascade.
    first_rejection: Option<Rejection>,
    /// Audit mode (design document section 8.1).
    audit: bool,
    /// Worst audit cancellation residual since the last read.
    audit_worst: f64,
    /// Whether algebraic diagnostic signals that do not feed `dydt` (cooler `t_out`,
    /// compressor `t_out`/`eta_is`) are inverted on this evaluation; `true` at tick
    /// boundaries and steady solves, `false` during inner SDIRK/RK4 substeps.
    compute_signals: bool,
    /// Derivative scratch of the tick-boundary evaluation, sized at build.
    scratch_dydt: Vec<f64>,
    /// Per restriction: the raw stream of the last evaluation and the effective area and
    /// node points it came from (see [`EdgeMemo`]).
    restriction_memo: Vec<Option<EdgeMemo<Stream>>>,
    /// Per restriction with a cooler: the cooled stream and outlet temperature of the
    /// last evaluation, keyed by the upstream point and the raw flow.
    cooler_memo: Vec<Option<EdgeMemo<(esim_plant::CooledStream, f64)>>>,
    /// Per compressor: the last output, keyed by its node points, `ω` and flow state.
    compressor_memo: Vec<Option<EdgeMemo<esim_plant::CompressorOutput>>>,
    /// Per turbine: the last output, keyed by its node points, `ω` and VGT position.
    turbine_memo: Vec<Option<EdgeMemo<esim_plant::TurbineOutput>>>,
    /// Per mean-value cylinder edge: the last output, keyed by its node points and `ω_e`.
    cylinder_memo: Vec<Option<EdgeMemo<esim_plant::CylinderOutput>>>,
    /// Test-only hook: a ledger slot whose bookings are dropped (design document
    /// section 12.3, A9).
    #[cfg(test)]
    dropped_slot: Option<usize>,
}

impl AirPath {
    /// Builds the air path from the compiled parts. Called by the plant builder; the
    /// buffers are sized here and never again.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        gas: WorkingGas,
        volumes: Vec<ControlVolume>,
        walls: Vec<Option<WallLink>>,
        edges: Vec<EdgeRef>,
        restrictions: Vec<RestrictionEdge>,
        compressors: Vec<CompressorEdge>,
        turbines: Vec<TurbineEdge>,
        cylinders: Vec<CylindersEdge>,
        shafts: Vec<Shaft>,
        crank: Option<CrankEdge>,
        actuators: Vec<ActuatorSpec>,
        layout: Layout,
        held: HeldInputs,
        ledger_map: LedgerMap,
        signal_table: SignalTable,
        slot_roles: Vec<crate::ledger::SlotRole>,
        component_ids: Vec<String>,
        n_boundaries: usize,
        crank_v_d_m3: f64,
        shaft_fric_slots: Vec<usize>,
        shaft_torque_sigs: Vec<usize>,
        cyl_tq_sigs: Vec<usize>,
        coolant_cooler_holds: Vec<usize>,
        actuator_sig0: usize,
    ) -> Self {
        let n_vol = volumes.len();
        let n_ledger = layout.n_ledger;
        let dim = layout.dim;
        let n_signals = signal_table.names.len();
        let n_shafts = shafts.len();
        let (n_restr, n_comp, n_turb, n_cyl) = (
            restrictions.len(),
            compressors.len(),
            turbines.len(),
            cylinders.len(),
        );
        Self {
            gas,
            volumes,
            walls,
            edges,
            restrictions,
            compressors,
            turbines,
            cylinders,
            shafts,
            crank,
            actuators,
            layout,
            held,
            ledger_map,
            signal_table,
            slot_roles,
            component_ids,
            n_boundaries,
            crank_v_d_m3,
            shaft_fric_slots,
            shaft_torque_sigs,
            cyl_tq_sigs,
            coolant_cooler_holds,
            actuator_sig0,
            t_guess: vec![esim_thermo::T_REF_K; n_vol],
            point_keys: vec![None; n_vol],
            points: vec![
                GasPoint {
                    p_pa: 1.0e5,
                    t_k: esim_thermo::T_REF_K,
                    f: 0.0,
                    r_j_per_kg_k: 287.0,
                    cp_j_per_kg_k: 1005.0,
                    gamma: 1.4,
                    h_j_per_kg: 0.0,
                    rho_kg_per_m3: 1.0,
                };
                n_vol + n_boundaries
            ],
            rates: vec![VolumeRate::default(); n_vol],
            slots: vec![0.0; n_ledger],
            signals: vec![0.0; n_signals],
            w_abs: vec![0.0; n_vol],
            wh_abs: vec![0.0; n_vol],
            shaft_pw_abs: vec![0.0; n_shafts],
            shaft_tq_t: vec![0.0; n_shafts],
            shaft_tq_c: vec![0.0; n_shafts],
            crank_p_max: 0.0,
            t_e_guess: esim_thermo::T_REF_K,
            rejection: None,
            first_rejection: None,
            audit: false,
            audit_worst: 0.0,
            compute_signals: true,
            scratch_dydt: vec![0.0; dim],
            restriction_memo: vec![None; n_restr],
            cooler_memo: vec![None; n_restr],
            compressor_memo: vec![None; n_comp],
            turbine_memo: vec![None; n_turb],
            cylinder_memo: vec![None; n_cyl],
            #[cfg(test)]
            dropped_slot: None,
        }
    }

    /// The working gas.
    #[must_use]
    pub fn gas(&self) -> &WorkingGas {
        &self.gas
    }

    /// The state layout.
    #[must_use]
    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    /// The signal table.
    #[must_use]
    pub fn signal_table(&self) -> &SignalTable {
        &self.signal_table
    }

    /// The signal values of the last right-hand-side evaluation.
    #[must_use]
    pub fn signals(&self) -> &[f64] {
        &self.signals
    }

    /// The held inputs, written before each tick.
    pub fn held_mut(&mut self) -> &mut HeldInputs {
        self.clear_memos();
        &mut self.held
    }

    /// Forgets every memoised edge output (see [`EdgeMemo`]); called by each mutator of
    /// what an edge reads besides its keyed inputs.
    fn clear_memos(&mut self) {
        self.restriction_memo.fill(None);
        self.cooler_memo.fill(None);
        self.compressor_memo.fill(None);
        self.turbine_memo.fill(None);
        self.cylinder_memo.fill(None);
    }

    /// The held inputs.
    #[must_use]
    pub fn held(&self) -> &HeldInputs {
        &self.held
    }

    /// The indices into `held().coolers` of the coolers whose cold side is the engine
    /// coolant (`cold = "coolant"`): [`AirPath::hold_thermal`] writes their inlet
    /// temperature, the driver their coolant flow.
    #[must_use]
    pub fn coolant_cooler_holds(&self) -> &[usize] {
        &self.coolant_cooler_holds
    }

    /// The crank mode, when a crankshaft is present.
    #[must_use]
    pub fn crank_mode(&self) -> Option<CrankMode> {
        self.crank.map(|c| c.mode)
    }

    /// The volume gas points of the last evaluation (`n_volumes` entries).
    #[must_use]
    pub fn volume_points(&self) -> &[GasPoint] {
        &self.points[..self.volumes.len()]
    }

    /// The volume rates of the last evaluation.
    #[must_use]
    pub fn volume_rates(&self) -> &[VolumeRate] {
        &self.rates
    }

    /// Turns audit mode on or off (design document section 8.1): with it on, every
    /// evaluation's rate and ledger sums are checked to cancel to rounding, pinning a
    /// violation to the evaluation and component that produced it.
    pub fn set_audit(&mut self, audit: bool) {
        self.audit = audit;
        self.audit_worst = 0.0;
    }

    /// The worst audit cancellation residual since the last read, in kg/s (the mass
    /// balance). Zero when audit mode is off.
    pub fn audit_residual(&mut self) -> f64 {
        let w = self.audit_worst;
        self.audit_worst = 0.0;
        w
    }

    /// The rejection of the last evaluation, when it rejected its state: the component
    /// id, the quantity and the value.
    #[must_use]
    pub fn rejection(&self) -> Option<(&str, &'static str, f64)> {
        self.rejection.map(|r| self.describe(r))
    }

    /// The first rejection since the last tick-boundary evaluation, as
    /// [`AirPath::rejection`]: when a tick ends non-finite, the component that rejected
    /// a state first.
    #[must_use]
    pub fn first_rejection(&self) -> Option<(&str, &'static str, f64)> {
        self.first_rejection.map(|r| self.describe(r))
    }

    /// A rejection as component id, quantity and value.
    fn describe(&self, r: Rejection) -> (&str, &'static str, f64) {
        (
            self.component_ids.get(r.comp).map_or("?", String::as_str),
            r.quantity,
            r.value,
        )
    }

    /// Index of the signal named `name`.
    #[must_use]
    pub fn signal_index(&self, name: &str) -> Option<usize> {
        self.signal_table.index_of(name)
    }

    /// The fault hook `hook` of component `component` (M5 fault injection, faults design
    /// Section 3): `area_factor` of a restriction, `fouling` of a restriction's cooler,
    /// `eta_factor` of a compressor or turbine. `None` when the component does not exist
    /// or has no such hook.
    #[must_use]
    pub fn plant_hook(&self, component: &str, hook: &str) -> Option<PlantHook> {
        let named =
            |comp: usize| self.component_ids.get(comp).map(String::as_str) == Some(component);
        match hook {
            "area_factor" => self
                .restrictions
                .iter()
                .position(|r| named(r.comp))
                .map(PlantHook::AreaFactor),
            "fouling" => self
                .restrictions
                .iter()
                .position(|r| named(r.comp) && r.cooler.is_some())
                .map(PlantHook::CoolerFouling),
            "eta_factor" => self
                .compressors
                .iter()
                .position(|c| named(c.comp))
                .map(PlantHook::CompressorEta)
                .or_else(|| {
                    self.turbines
                        .iter()
                        .position(|t| named(t.comp))
                        .map(PlantHook::TurbineEta)
                }),
            _ => None,
        }
    }

    /// The current value of a fault hook: the area factor, the hot-side fouling
    /// resistance (K/W), or the efficiency factor relative to the description.
    #[must_use]
    pub fn plant_hook_value(&self, hook: PlantHook) -> f64 {
        match hook {
            PlantHook::AreaFactor(i) => self.restrictions[i].area_factor,
            PlantHook::CoolerFouling(i) => self.restrictions[i]
                .cooler
                .map_or(0.0, |c| c.fouling.r_hot_k_per_w),
            PlantHook::CompressorEta(i) => {
                let c = &self.compressors[i];
                c.c.scale.s_eta / c.eta_base
            }
            PlantHook::TurbineEta(i) => {
                let t = &self.turbines[i];
                t.t.scale.s_eta_t / t.eta_base
            }
        }
    }

    /// Writes `value` into a fault hook between ticks; the right-hand side reads it from
    /// the next evaluation. Area factors and fouling resistances below zero are taken as
    /// zero; an efficiency factor multiplies the description's efficiency scale.
    pub fn set_plant_hook(&mut self, hook: PlantHook, value: f64) {
        self.clear_memos();
        // Propagate NaN (so evaluation rejects it instead of silently closing to 0.0);
        // clamp finite negative values to 0.0 per contract.
        let nonneg = |v: f64| if v.is_nan() { f64::NAN } else { v.max(0.0) };
        match hook {
            PlantHook::AreaFactor(i) => self.restrictions[i].area_factor = nonneg(value),
            PlantHook::CoolerFouling(i) => {
                if let Some(c) = self.restrictions[i].cooler.as_mut() {
                    c.fouling.r_hot_k_per_w = nonneg(value);
                }
            }
            PlantHook::CompressorEta(i) => {
                let c = &mut self.compressors[i];
                c.c.scale.s_eta = c.eta_base * nonneg(value);
            }
            PlantHook::TurbineEta(i) => {
                let t = &mut self.turbines[i];
                t.t.scale.s_eta_t = t.eta_base * nonneg(value);
            }
        }
    }

    /// Snapshots every modifiable plant hook value for deterministic violation replay.
    #[must_use]
    pub fn snapshot_plant_hooks(&self) -> Vec<(PlantHook, f64)> {
        let mut out = Vec::new();
        for (i, r) in self.restrictions.iter().enumerate() {
            out.push((PlantHook::AreaFactor(i), r.area_factor));
            if let Some(c) = r.cooler.as_ref() {
                out.push((PlantHook::CoolerFouling(i), c.fouling.r_hot_k_per_w));
            }
        }
        for (i, c) in self.compressors.iter().enumerate() {
            if c.eta_base > 0.0 {
                out.push((PlantHook::CompressorEta(i), c.c.scale.s_eta / c.eta_base));
            }
        }
        for (i, t) in self.turbines.iter().enumerate() {
            if t.eta_base > 0.0 {
                out.push((PlantHook::TurbineEta(i), t.t.scale.s_eta_t / t.eta_base));
            }
        }
        out
    }

    /// The per-volume sums of absolute mass and enthalpy flows of the last evaluation,
    /// for the steady solver's physical residual criterion (design document section 11).
    #[must_use]
    pub fn flow_tallies(&self) -> (&[f64], &[f64]) {
        (&self.w_abs, &self.wh_abs)
    }

    /// The per-shaft `|P_t| + |P_c|` of the last evaluation.
    #[must_use]
    pub fn shaft_power_sums(&self) -> &[f64] {
        &self.shaft_pw_abs
    }

    /// The cylinder-out temperature guess of the last evaluation.
    #[must_use]
    pub fn t_e_guess(&self) -> f64 {
        self.t_e_guess
    }

    /// Controls whether algebraic diagnostic signals that do not enter `dydt` (cooler
    /// outlet temperature, compressor outlet temperature and isentropic efficiency) are
    /// computed on subsequent `rhs` calls. Tick-boundary evaluations always enable them.
    pub fn set_compute_signals(&mut self, on: bool) {
        self.compute_signals = on;
    }

    /// Tick-boundary evaluation (design document section 6.1 step 1): caches the
    /// temperature guesses and the cylinder-out guess from the volume temperatures of
    /// `y`, and evaluates the right-hand side once at `(0, y)` to fill
    /// [`AirPath::signals`].
    ///
    /// # Errors
    ///
    /// [`crate::EngineError::InvalidState`] when a component rejects the state at the
    /// start of the tick: the right-hand side is not defined there, so the tick cannot
    /// begin.
    pub fn evaluate_boundary(&mut self, y: &[f64]) -> Result<(), crate::EngineError> {
        self.compute_signals = true;
        let n_vol = self.volumes.len();
        self.first_rejection = None;
        for i in 0..n_vol {
            let state = esim_plant::VolumeState {
                m_kg: y[self.layout.volume_m(i)],
                m_b_kg: y[self.layout.volume_mb(i)],
                u_j: y[self.layout.volume_u(i)],
            };
            if let Ok(pt) = self.volumes[i].point(&self.gas, &state, self.t_guess[i]) {
                self.t_guess[i] = pt.t_k;
            }
        }
        // The scratch is sized at build; taking it out keeps `rhs` free to borrow
        // `self` mutably without allocating (design document section 4.2).
        let mut dydt = std::mem::take(&mut self.scratch_dydt);
        self.rhs(0.0, y, &mut dydt);
        self.scratch_dydt = dydt;
        // Cache the cylinder-out guess for the tick's substeps.
        if let Some(texh) = self.first_t_exh_signal() {
            let t = self.signals[texh];
            if t.is_finite() && t > 0.0 {
                self.t_e_guess = t;
                self.clear_memos();
            }
        }
        match self.rejection {
            Some(r) => {
                self.rejection = None;
                let name = self
                    .component_ids
                    .get(r.comp)
                    .map(String::as_str)
                    .unwrap_or("?")
                    .to_owned();
                Err(crate::EngineError::InvalidState {
                    component: name,
                    quantity: r.quantity,
                    value: r.value,
                })
            }
            None => Ok(()),
        }
    }

    /// The signal index of the first cylinder edge's `t_exh_k`, if any.
    fn first_t_exh_signal(&self) -> Option<usize> {
        self.cylinders.first().map(|c| c.sig_texh)
    }

    /// The average ledger powers over a tick whose ledger started at zero and ended at
    /// the ledger entries of `y_end`, divided by `dt_s` (design document section 6.1
    /// step 7), mapped to the thermal network's [`esim_plant::LedgerPowers`].
    #[must_use]
    pub fn ledger_powers(&self, y_end: &[f64], dt_s: f64) -> esim_plant::LedgerPowers {
        let inv = 1.0 / dt_s;
        let slot = |j: Option<usize>| -> f64 {
            j.map(|j| y_end[self.layout.ledger(j)] * inv).unwrap_or(0.0)
        };
        let sum =
            |js: &[usize]| -> f64 { js.iter().map(|&j| y_end[self.layout.ledger(j)] * inv).sum() };
        esim_plant::LedgerPowers {
            q_wall_w: sum(&self.ledger_map.q_wall),
            p_friction_w: slot(self.ledger_map.w_fric),
            p_water_pump_w: self.held.p_water_pump_w,
            q_egr_w: sum(&self.ledger_map.coolers_coolant),
            q_gas_to_wall_w: sum(&self.ledger_map.q_gas_wall),
            q_cac_to_air_w: sum(&self.ledger_map.coolers_cooling_air),
            p_bearing_friction_w: sum(&self.shaft_fric_slots),
        }
    }

    /// Maps instantaneous ledger slot rates to the thermal network's
    /// [`esim_plant::LedgerPowers`] (design document section 11: the steady solver
    /// feeds these to the network instead of the tick averages).
    #[must_use]
    pub fn ledger_powers_from_slots(&self, slots: &[f64]) -> esim_plant::LedgerPowers {
        let slot = |j: Option<usize>| -> f64 { j.map(|j| slots[j]).unwrap_or(0.0) };
        let sum = |js: &[usize]| -> f64 { js.iter().map(|&j| slots[j]).sum() };
        esim_plant::LedgerPowers {
            q_wall_w: sum(&self.ledger_map.q_wall),
            p_friction_w: slot(self.ledger_map.w_fric),
            p_water_pump_w: self.held.p_water_pump_w,
            q_egr_w: sum(&self.ledger_map.coolers_coolant),
            q_gas_to_wall_w: sum(&self.ledger_map.q_gas_wall),
            q_cac_to_air_w: sum(&self.ledger_map.coolers_cooling_air),
            p_bearing_friction_w: sum(&self.shaft_fric_slots),
        }
    }

    /// The position limits (x_min, x_max) of actuator `a`.
    #[must_use]
    pub fn actuator_bounds(&self, a: usize) -> (f64, f64) {
        match self.actuators.get(a) {
            Some(act) => (act.x_min, act.x_max),
            None => (f64::NEG_INFINITY, f64::INFINITY),
        }
    }

    /// The ledger slot rates of the last evaluation (W or kg/s per slot), in slot
    /// order. Design document section 11: the steady solver feeds the thermal network
    /// these instantaneous rates instead of tick averages.
    #[must_use]
    pub fn slot_rates(&self) -> &[f64] {
        &self.slots
    }

    /// Holds the thermal temperatures for the next evaluations (design document section
    /// 6.1 step 5): the metal, oil and exhaust-wall temperatures the cylinders, the
    /// friction model and the walls read, and the coolant temperature as the cold-side
    /// inlet of every `cold = "coolant"` cooler.
    pub fn hold_thermal(&mut self, st: &esim_plant::ThermalState) {
        self.clear_memos();
        self.held.t_metal_k = st.t_metal_k;
        self.held.t_oil_k = st.t_oil_k;
        self.held.t_wall_k = st.t_exhaust_wall_k;
        for &h in &self.coolant_cooler_holds {
            self.held.coolers[h].t_k = st.t_coolant_k;
        }
    }

    /// The largest relative physical residual of the steady criterion (design document
    /// section 11) at the last evaluation, which must have been at `y` with derivatives
    /// `dydt`: per volume `|dm/dt| / Σ|W|` and `|dU/dt| / Σ|W h|` over its edges, per
    /// shaft `|J ω dω/dt| / (|P_t| + |P_c|)`, and for a free crank `|J ω dω/dt|` over
    /// the sum of its power magnitudes. A zero residual counts as zero against any
    /// scale; a non-zero residual against a zero scale is infinite.
    pub(crate) fn physical_residual(&self, y: &[f64], dydt: &[f64]) -> f64 {
        let ratio = |r: f64, s: f64| {
            if !r.is_finite() || !s.is_finite() {
                f64::INFINITY
            } else if r == 0.0 {
                0.0
            } else {
                r.abs() / s
            }
        };
        let upd = |worst: f64, v: f64| {
            if !worst.is_finite() || !v.is_finite() {
                f64::INFINITY
            } else {
                worst.max(v)
            }
        };
        let mut worst = 0.0f64;
        for i in 0..self.volumes.len() {
            worst = upd(worst, ratio(dydt[self.layout.volume_m(i)], self.w_abs[i]));
            worst = upd(worst, ratio(dydt[self.layout.volume_mb(i)], self.w_abs[i]));
            worst = upd(worst, ratio(dydt[self.layout.volume_u(i)], self.wh_abs[i]));
        }
        for c in &self.compressors {
            if let Some(idx) = c.flow_state {
                // Backward-mode compressor momentum state: residual |dW/dt| scaled by
                // reference flow / tau_c (~W_corr_max / 1 ms, or W_corr_max * 100 s^-1).
                let scale = (c.c.map.w_corr_max_kg_per_s() * c.c.scale.s_w).max(1.0e-6);
                let rate_scale = match c.c.causality {
                    esim_plant::Causality::Backward {
                        duct_length_m,
                        duct_area_m2,
                    } => {
                        let l_over_a = (duct_length_m / duct_area_m2.max(1.0e-9)).max(1.0);
                        scale / (l_over_a * 1.0e-4)
                    }
                    esim_plant::Causality::Forward => scale,
                };
                worst = upd(worst, ratio(dydt[idx], rate_scale.max(scale)));
            }
        }
        for (j, shaft) in self.shafts.iter().enumerate() {
            let k = self.layout.shaft_omega(j);
            worst = upd(
                worst,
                ratio(shaft.inertia_kg_m2 * y[k] * dydt[k], self.shaft_pw_abs[j]),
            );
        }
        if let (Some(cr), Some(off)) = (self.crank, self.layout.crank_off) {
            let j_tot = cr.crank.j_kg_m2 + self.held.load.inertia_kg_m2();
            let mut p_abs = self.slots[cr.w_fric].abs()
                + self.slots[cr.w_acc].abs()
                + self.slots[cr.w_load].abs();
            for cy in &self.cylinders {
                p_abs += self.slots[cy.w_ind].abs();
            }
            worst = upd(worst, ratio(j_tot * y[off] * dydt[off], p_abs));
        }
        worst
    }

    /// The temperature guesses the next evaluations start from: per volume (K), and
    /// the cylinder-out guess (K). A replayed tick restores them for bitwise
    /// reproduction.
    pub(crate) fn guesses(&self) -> (&[f64], f64) {
        (&self.t_guess, self.t_e_guess)
    }

    /// Restores the temperature guesses saved by [`AirPath::guesses`].
    pub(crate) fn set_guesses(&mut self, t_guess: &[f64], t_e_guess: f64) {
        self.clear_memos();
        self.t_guess.copy_from_slice(t_guess);
        self.t_e_guess = t_e_guess;
    }

    /// Test-only hook (design document section 12.3, A9): drops every booking into
    /// ledger slot `slot`, as if its registration were missing.
    #[cfg(test)]
    pub(crate) fn drop_slot(&mut self, slot: usize) {
        self.dropped_slot = Some(slot);
    }

    /// The crank phase `θ` rewrapped into `[0, 4π)`; returns the whole cycles added.
    ///
    /// Design document section 3.1: the phase is rewrapped at each tick boundary with
    /// the cycle count kept as an integer.
    pub fn rewrap_phase(&mut self, y: &mut [f64]) -> i64 {
        if let Some(off) = self.layout.phase_off {
            let four_pi = 2.0 * TWO_PI;
            let theta = y[off];
            let cycles = libm::floor(theta / four_pi) as i64;
            y[off] = theta - cycles as f64 * four_pi;
            cycles
        } else {
            0
        }
    }

    /// The gas point of `node` in the current `points` buffer.
    fn point(&self, node: Node) -> GasPoint {
        match node {
            Node::Volume(v) => self.points[v],
            Node::Boundary(b) => self.points[self.volumes.len() + b],
        }
    }

    // ---- the ledger sink: the only writers of the rates and slots ----

    /// The `node` loses the stream `s`; a boundary at `node` books `+s` to `trio`.
    fn draw(&mut self, trio: Option<SlotTrio>, node: Node, s: &Stream) {
        if let Some(v) = node.volume_idx() {
            self.rates[v].add_outflow(s);
        }
        if let (Some(t), true) = (trio, node.is_boundary()) {
            self.slots[t.m] += s.mdot_kg_per_s;
            self.slots[t.mb] += s.mdot_kg_per_s * s.f;
            self.slots[t.h] += s.mdot_kg_per_s * s.h_j_per_kg;
        }
    }

    /// The `node` gains the stream `s`; a boundary at `node` books `−s` to `trio`.
    fn fill(&mut self, trio: Option<SlotTrio>, node: Node, s: &Stream) {
        if let Some(v) = node.volume_idx() {
            self.rates[v].add_inflow(s);
        }
        if let (Some(t), true) = (trio, node.is_boundary()) {
            self.slots[t.m] -= s.mdot_kg_per_s;
            self.slots[t.mb] -= s.mdot_kg_per_s * s.f;
            self.slots[t.h] -= s.mdot_kg_per_s * s.h_j_per_kg;
        }
    }

    /// Adds a stream between two nodes: `from` loses it, `to` gains it, with the
    /// boundary booking of [`AirPath::draw`] and [`AirPath::fill`].
    fn stream(&mut self, trio: Option<SlotTrio>, from: Node, to: Node, s: &Stream) {
        self.draw(trio, from, s);
        self.fill(trio, to, s);
    }

    /// Adds a stream across a cooler on the edge `from → to`: the actual upstream node
    /// loses the raw stream and the actual downstream node gains the cooled stream, so
    /// the gas loses exactly the cooler duty.
    fn cooled(
        &mut self,
        trio: Option<SlotTrio>,
        from: Node,
        to: Node,
        s_raw: &Stream,
        s_cooled: &Stream,
    ) {
        if s_raw.mdot_kg_per_s >= 0.0 {
            self.draw(trio, from, s_raw);
            self.fill(trio, to, s_cooled);
        } else {
            self.fill(trio, to, s_raw);
            self.draw(trio, from, s_cooled);
        }
    }

    /// Adds a power to one slot only.
    fn power(&mut self, slot: usize, p_w: f64) {
        #[cfg(test)]
        if self.dropped_slot == Some(slot) {
            return;
        }
        self.slots[slot] += p_w;
    }

    /// Adds heat `q_w` leaving the gas of volume `vol` and books `q_w` to `slot`.
    fn heat(&mut self, slot: usize, vol: Node, q_w: f64) {
        if let Some(v) = vol.volume_idx() {
            self.rates[v].add_heat(-q_w);
        }
        self.slots[slot] += q_w;
    }

    /// Books a mass, burned-mass and enthalpy flow leaving the plant (a blow-by stream):
    /// the slots take `−s`, positive out of the plant.
    fn outflow(&mut self, trio: SlotTrio, s: &Stream) {
        self.slots[trio.m] -= s.mdot_kg_per_s;
        self.slots[trio.mb] -= s.mdot_kg_per_s * s.f;
        self.slots[trio.h] -= s.mdot_kg_per_s * s.h_j_per_kg;
    }

    /// Records a rejection: NaN derivatives and the offending component.
    fn reject(&mut self, comp: usize, quantity: &'static str, value: f64, dydt: &mut [f64]) {
        let r = Rejection {
            comp,
            quantity,
            value,
        };
        self.rejection = Some(r);
        self.first_rejection.get_or_insert(r);
        for d in dydt.iter_mut() {
            *d = f64::NAN;
        }
    }

    /// Clears the per-evaluation scratch.
    fn clear_scratch(&mut self) {
        self.rejection = None;
        for r in self.rates.iter_mut() {
            *r = VolumeRate::default();
        }
        for s in self.slots.iter_mut() {
            *s = 0.0;
        }
        for w in self.w_abs.iter_mut() {
            *w = 0.0;
        }
        for w in self.wh_abs.iter_mut() {
            *w = 0.0;
        }
        for p in self.shaft_pw_abs.iter_mut() {
            *p = 0.0;
        }
        for t in self.shaft_tq_t.iter_mut() {
            *t = 0.0;
        }
        for t in self.shaft_tq_c.iter_mut() {
            *t = 0.0;
        }
        self.crank_p_max = 0.0;
    }

    /// Stage 1: unpack the nodes. Returns `true` when a volume rejected its state.
    fn unpack_nodes(&mut self, y: &[f64], dydt: &mut [f64]) -> bool {
        let n_vol = self.volumes.len();
        for i in 0..n_vol {
            let state = esim_plant::VolumeState {
                m_kg: y[self.layout.volume_m(i)],
                m_b_kg: y[self.layout.volume_mb(i)],
                u_j: y[self.layout.volume_u(i)],
            };
            let key = [
                state.m_kg.to_bits(),
                state.m_b_kg.to_bits(),
                state.u_j.to_bits(),
                self.t_guess[i].to_bits(),
            ];
            if self.point_keys[i] == Some(key) {
                continue;
            }
            match self.volumes[i].point(&self.gas, &state, self.t_guess[i]) {
                Ok(pt) => {
                    self.points[i] = pt;
                    self.point_keys[i] = Some(key);
                }
                Err(e) => {
                    self.point_keys[i] = None;
                    let (qty, val) = match e {
                        esim_plant::PlantError::InvalidMass(v) => ("m_kg", v),
                        esim_plant::PlantError::InvalidBurnedFraction(v) => ("f", v),
                        _ => ("u_j", state.u_j),
                    };
                    self.reject(i, qty, val, dydt);
                    return true;
                }
            }
        }
        // Volume signals: p_pa, t_k, f (design document section 3.3). The volume
        // signals are the first three entries per volume in the signal table.
        for i in 0..n_vol {
            self.signals[3 * i] = self.points[i].p_pa;
            self.signals[3 * i + 1] = self.points[i].t_k;
            self.signals[3 * i + 2] = self.points[i].f;
        }
        for b in 0..self.n_boundaries {
            self.points[n_vol + b] = self.held.boundaries[b];
        }
        false
    }

    /// Stage 2: evaluate one edge. Returns `true` when it rejected the state.
    fn eval_edge(&mut self, ei: usize, y: &[f64], dydt: &mut [f64]) -> bool {
        match self.edges[ei] {
            EdgeRef::Restriction(ri) => {
                let r = self.restrictions[ri];
                self.eval_restriction(ri, &r, y, dydt)
            }
            EdgeRef::Compressor(ci) => self.eval_compressor(ci, y, dydt),
            EdgeRef::Turbine(ti) => self.eval_turbine(ti, y, dydt),
            EdgeRef::Cylinders(xi) => {
                let cy = self.cylinders[xi];
                self.eval_cylinders(xi, &cy, y, dydt)
            }
        }
    }

    fn eval_restriction(
        &mut self,
        ri: usize,
        r: &RestrictionEdge,
        y: &[f64],
        dydt: &mut [f64],
    ) -> bool {
        let pt_from = self.point(r.from);
        let pt_to = self.point(r.to);
        // The effective area: base area scaled by the actuator law, when declared.
        let mut scale = match r.actuator {
            Some(ai) => r.law.scale(y[self.layout.actuators_off + ai]),
            None => 1.0,
        };
        // The pressure regulator, when declared: the diaphragm's force balance.
        if let Some(reg) = r.regulator {
            let dp = self.point(reg.sense).p_pa - self.point(reg.reference).p_pa;
            let x = regulator_ramp((dp - reg.p_crack_pa) / reg.p_span_pa);
            self.signals[reg.sig_x] = x;
            scale *= x;
        }
        let eff_area = r.area_m2 * scale * r.area_factor;
        if !(eff_area.is_finite() && eff_area >= 0.0) {
            self.reject(r.comp, "area_m2", eff_area, dydt);
            return true;
        }
        let s_raw = if let Some(s) = EdgeMemo::hit(
            &self.restriction_memo[ri],
            &pt_from,
            &pt_to,
            [eff_area, 0.0],
        ) {
            s
        } else if eff_area > 0.0 {
            match Orifice::new(eff_area, r.cd)
                .and_then(|o| o.with_pi_lin(r.pi_lin))
                .map(|o| o.with_flow_law(r.flow_law))
            {
                Ok(orf) => {
                    let s = restriction_stream(&orf, &pt_from, &pt_to);
                    self.restriction_memo[ri] = EdgeMemo::of(&pt_from, &pt_to, [eff_area, 0.0], s);
                    s
                }
                Err(_) => {
                    self.reject(r.comp, "area_m2", eff_area, dydt);
                    return true;
                }
            }
        } else {
            // Closed: no flow, the stream carries the upstream point at zero mass flow.
            Stream {
                mdot_kg_per_s: 0.0,
                h_j_per_kg: pt_from.h_j_per_kg,
                f: pt_from.f,
            }
        };

        // The cooler, when present: the duty from the upstream point and the held
        // cold-side inlet reduces the stream's enthalpy.
        let mut s_cooled: Option<Stream> = None;
        if let Some(cl) = r.cooler {
            let up_pt = if s_raw.mdot_kg_per_s >= 0.0 {
                pt_from
            } else {
                pt_to
            };
            let x = [s_raw.mdot_kg_per_s, 0.0];
            let (cooled, t_out) = match EdgeMemo::hit(&self.cooler_memo[ri], &up_pt, &up_pt, x)
                .filter(|(_, t)| !self.compute_signals || !t.is_nan())
            {
                Some(c) => c,
                None => {
                    let hold = self.held.coolers[cl.hold];
                    let cold = esim_plant::Inlet {
                        mdot_kg_per_s: hold.mdot_kg_per_s,
                        c_w_per_k: hold.mdot_kg_per_s * hold.cp_j_per_kg_k,
                        t_k: hold.t_k,
                    };
                    let cooled = esim_plant::cool_stream(
                        &cl.hx,
                        &self.gas,
                        &up_pt,
                        s_raw.mdot_kg_per_s,
                        &cold,
                        &cl.fouling,
                    );
                    // The cooled outlet temperature, for the sensor signal (skipped during
                    // inner ODE stages that do not read `signals`).
                    let t_out = if self.compute_signals {
                        match self.gas.temperature_from_h(
                            cooled.stream.h_j_per_kg,
                            cooled.stream.f,
                            up_pt.t_k,
                        ) {
                            Ok(t) => t,
                            Err(_) => {
                                self.reject(r.comp, "t_out_k", cooled.stream.h_j_per_kg, dydt);
                                return true;
                            }
                        }
                    } else {
                        f64::NAN
                    };
                    self.cooler_memo[ri] = EdgeMemo::of(&up_pt, &up_pt, x, (cooled, t_out));
                    (cooled, t_out)
                }
            };
            self.power(cl.slot, cooled.q_w);
            self.signals[cl.sig_t_out] = t_out;
            self.signals[cl.sig_q] = cooled.q_w;
            s_cooled = Some(cooled.stream);
        }

        // Apply the stream: raw and cooled differ only with a cooler.
        match s_cooled {
            Some(sc) => self.cooled(r.trio, r.from, r.to, &s_raw, &sc),
            None => self.stream(r.trio, r.from, r.to, &s_raw),
        }

        // Tally the absolute flows for the steady residual criterion.
        if let Some(v) = r.from.volume_idx() {
            self.w_abs[v] += s_raw.mdot_kg_per_s.abs();
            self.wh_abs[v] += (s_raw.mdot_kg_per_s * s_raw.h_j_per_kg).abs();
        }
        if let Some(v) = r.to.volume_idx() {
            self.w_abs[v] += s_raw.mdot_kg_per_s.abs();
            self.wh_abs[v] += (s_raw.mdot_kg_per_s * s_raw.h_j_per_kg).abs();
        }

        self.signals[r.sig_mdot] = s_raw.mdot_kg_per_s;
        false
    }

    fn eval_compressor(&mut self, ci: usize, y: &[f64], dydt: &mut [f64]) -> bool {
        let (
            from,
            to,
            shaft,
            flow_state,
            trio,
            power_slot,
            sig_mdot,
            sig_eta,
            sig_t_out,
            sig_region,
            comp,
        ) = {
            let c = &self.compressors[ci];
            (
                c.from,
                c.to,
                c.shaft,
                c.flow_state,
                c.trio,
                c.power_slot,
                c.sig_mdot,
                c.sig_eta,
                c.sig_t_out,
                c.sig_region,
                c.comp,
            )
        };
        let inlet = self.point(from);
        let outlet = self.point(to);
        let omega = y[self.layout.shaft_omega(shaft)];
        let w_state = match flow_state {
            Some(fi) => y[fi],
            None => 0.0,
        };
        let x = [omega, w_state];
        let out = match EdgeMemo::hit(&self.compressor_memo[ci], &inlet, &outlet, x)
            .filter(|o| !self.compute_signals || !o.t_out_k.is_nan())
        {
            Some(o) => o,
            None => {
                let compute_signals = self.compute_signals;
                let result = {
                    let c = &self.compressors[ci];
                    c.c.evaluate_with_diagnostics(
                        &self.gas,
                        &inlet,
                        &outlet,
                        omega,
                        w_state,
                        compute_signals,
                    )
                };
                match result {
                    Ok(o) => {
                        self.compressor_memo[ci] = EdgeMemo::of(&inlet, &outlet, x, o);
                        o
                    }
                    Err(_) => {
                        self.reject(comp, "state", f64::NAN, dydt);
                        return true;
                    }
                }
            }
        };

        // The stream and the power. The compressor work enters the gas; a share that
        // would land on a boundary node is routed there instead of dropped (review
        // finding 1): a boundary inlet sends the whole power to the outlet volume, a
        // boundary outlet takes its share into the boundary enthalpy slot (the work the
        // gas leaves with), and a both-boundary edge books the full power to the slot.
        self.stream(trio, from, to, &out.stream);
        let share = out.outlet_power_share;
        let p = out.power_w;
        if from.is_boundary() {
            if let Some(v) = to.volume_idx() {
                self.rates[v].add_heat(p);
            } else if let Some(t) = trio {
                self.slots[t.h] -= p;
            }
        } else {
            if let Some(v) = from.volume_idx() {
                self.rates[v].add_heat((1.0 - share) * p);
            }
            if to.is_boundary() {
                if let Some(t) = trio {
                    self.slots[t.h] -= share * p;
                }
            } else if let Some(v) = to.volume_idx() {
                self.rates[v].add_heat(share * p);
            }
        }
        self.power(power_slot, p);

        if let Some(v) = from.volume_idx() {
            self.w_abs[v] += out.stream.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.stream.mdot_kg_per_s * out.stream.h_j_per_kg).abs();
        }
        if let Some(v) = to.volume_idx() {
            self.w_abs[v] += out.stream.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.stream.mdot_kg_per_s * out.stream.h_j_per_kg).abs();
        }

        // The flow-state rate in backward mode.
        if let Some(fi) = flow_state {
            dydt[fi] = out.dmdot_dt_kg_per_s2;
        }
        self.shaft_tq_c[shaft] += out.torque_n_m;
        self.shaft_pw_abs[shaft] += out.power_w.abs();

        self.signals[sig_mdot] = out.stream.mdot_kg_per_s;
        self.signals[sig_eta] = out.eta_is;
        self.signals[sig_t_out] = out.t_out_k;
        self.signals[sig_region] = region_code(out.point.region);
        false
    }

    fn eval_turbine(&mut self, ti: usize, y: &[f64], dydt: &mut [f64]) -> bool {
        let (from, to, shaft, vgt, trio, power_slot, sig_mdot, sig_eta, sig_bsr, comp) = {
            let t = &self.turbines[ti];
            (
                t.from,
                t.to,
                t.shaft,
                t.vgt,
                t.trio,
                t.power_slot,
                t.sig_mdot,
                t.sig_eta,
                t.sig_bsr,
                t.comp,
            )
        };
        let inlet = self.point(from);
        let outlet = self.point(to);
        let omega = y[self.layout.shaft_omega(shaft)];
        let u_vgt = match vgt {
            Some(ai) => y[self.layout.actuators_off + ai],
            None => 0.0,
        };
        let x = [omega, u_vgt];
        let out = match EdgeMemo::hit(&self.turbine_memo[ti], &inlet, &outlet, x) {
            Some(o) => o,
            None => {
                let result = {
                    let t = &self.turbines[ti];
                    t.t.evaluate(&self.gas, &inlet, &outlet, omega, u_vgt)
                };
                match result {
                    Ok(o) => {
                        self.turbine_memo[ti] = EdgeMemo::of(&inlet, &outlet, x, o);
                        o
                    }
                    Err(_) => {
                        self.reject(comp, "state", f64::NAN, dydt);
                        return true;
                    }
                }
            }
        };

        self.stream(trio, from, to, &out.stream);
        // The extracted work leaves the gas at the outlet side; when the outlet is a
        // boundary it leaves with the stream, booked into the boundary enthalpy slot
        // (review finding 1).
        let p_t = out.power_w;
        if let Some(v) = to.volume_idx() {
            self.rates[v].add_heat(-p_t);
        } else if let Some(t) = trio {
            self.slots[t.h] += p_t;
        }
        self.power(power_slot, p_t);

        if let Some(v) = from.volume_idx() {
            self.w_abs[v] += out.stream.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.stream.mdot_kg_per_s * out.stream.h_j_per_kg).abs();
        }
        if let Some(v) = to.volume_idx() {
            self.w_abs[v] += out.stream.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.stream.mdot_kg_per_s * out.stream.h_j_per_kg).abs();
        }

        self.shaft_tq_t[shaft] += out.torque_n_m;
        self.shaft_pw_abs[shaft] += out.power_w.abs();

        self.signals[sig_mdot] = out.stream.mdot_kg_per_s;
        self.signals[sig_eta] = out.eta;
        self.signals[sig_bsr] = out.bsr;

        false
    }

    fn eval_cylinders(
        &mut self,
        xi: usize,
        cy: &CylindersEdge,
        y: &[f64],
        dydt: &mut [f64],
    ) -> bool {
        if let Some(ct) = self.held.cylinder_tick {
            self.book_cylinder_tick(cy, &ct);
            return false;
        }
        let im = self.point(cy.intake);
        let em = self.point(cy.exhaust);
        let omega_e = self.crank_omega(y);
        let n_rpm = omega_e * 60.0 / TWO_PI;
        let x = [omega_e, 0.0];
        let out = match EdgeMemo::hit(&self.cylinder_memo[xi], &im, &em, x) {
            Some(o) => o,
            None => {
                let inputs = CylinderInputs {
                    im: &im,
                    em: &em,
                    n_rpm,
                    q_fuel_kg: self.held.q_fuel_kg,
                    dtheta_soi_deg: self.held.dtheta_soi_deg,
                    t_metal_k: self.held.t_metal_k,
                    t_fuel_k: self.held.t_fuel_k,
                    t_e_guess_k: self.t_e_guess,
                    wear: &self.held.cylinder_wear,
                };
                match cy.bank.evaluate(&inputs) {
                    Ok(o) => {
                        self.cylinder_memo[xi] = EdgeMemo::of(&im, &em, x, o);
                        o
                    }
                    Err(_) => {
                        self.reject(cy.comp, "state", f64::NAN, dydt);
                        return true;
                    }
                }
            }
        };

        // The streams: intake leaves the intake node, exhaust enters the exhaust node.
        self.draw(cy.trio_intake, cy.intake, &out.intake);
        self.fill(cy.trio_exhaust, cy.exhaust, &out.exhaust);
        if out.blowby.mdot_kg_per_s != 0.0 {
            self.outflow(cy.blowby, &out.blowby);
        }

        // The energy terms and the burned-gas creation. The burned-gas creation is the
        // stream-based difference (exhaust plus blow-by minus intake), which equals the
        // bank's `mdot_b_created` and closes the burned-gas balance by construction.
        self.power(cy.fuel_m, out.mdot_fuel_kg_per_s);
        self.power(cy.fuel_e, out.p_fuel_w);
        let mb_created = out.exhaust.mdot_kg_per_s * out.exhaust.f
            + out.blowby.mdot_kg_per_s * out.blowby.f
            - out.intake.mdot_kg_per_s * out.intake.f;
        self.power(cy.mb_created, mb_created);
        let tq_ind =
            out.indicated_torque_n_m(cy.bank.v_d_m3(), omega_e, cy.bank.omega_eps_rad_per_s());
        self.power(cy.w_ind, tq_ind * omega_e);
        // Q_wall leaves the gas through the exhaust enthalpy; it is booked to the slot
        // for the energy check and the thermal network, not subtracted from a volume.
        self.power(cy.q_wall, out.q_wall_w);

        if let Some(v) = cy.intake.volume_idx() {
            self.w_abs[v] += out.intake.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.intake.mdot_kg_per_s * out.intake.h_j_per_kg).abs();
        }
        if let Some(v) = cy.exhaust.volume_idx() {
            self.w_abs[v] += out.exhaust.mdot_kg_per_s.abs();
            self.wh_abs[v] += (out.exhaust.mdot_kg_per_s * out.exhaust.h_j_per_kg).abs();
        }

        self.crank_p_max = self.crank_p_max.max(out.p_max_pa);

        self.signals[cy.sig_mdot_in] = out.intake.mdot_kg_per_s;
        self.signals[cy.sig_mdot_out] = out.exhaust.mdot_kg_per_s;
        self.signals[cy.sig_tq] = tq_ind;
        self.signals[cy.sig_pmax] = out.p_max_pa;
        self.signals[cy.sig_texh] = out.t_e_k;
        // The diagnostics block after t_exh (spec.rs): φ = 1/λ stays finite at zero fuel.
        let d = cy.sig_texh + 1;
        self.signals[d] = out.imep_g_pa;
        self.signals[d + 1] = out.pmep_pa;
        self.signals[d + 2] = if out.lambda.is_finite() {
            1.0 / out.lambda
        } else {
            0.0
        };
        self.signals[d + 3] = out.q_wall_w;
        self.signals[d + 4] = out.eta_vol;
        self.signals[d + 5] = out.mdot_fuel_kg_per_s;
        false
    }

    /// Books the held crank-angle tick on the cylinder edge: the intake and exhaust flows
    /// on their nodes, the storage change and blow-by out of the plant, and the energy
    /// terms on the ledger, so every balance of the air path closes.
    fn book_cylinder_tick(&mut self, cy: &CylindersEdge, ct: &crate::held::CylinderTick) {
        for (node, trio, flow, sign) in [
            (cy.intake, cy.trio_intake, ct.intake, -1.0),
            (cy.exhaust, cy.trio_exhaust, ct.exhaust, 1.0),
        ] {
            if let Some(v) = node.volume_idx() {
                let r = &mut self.rates[v];
                r.m_kg_per_s += sign * flow[0];
                r.m_b_kg_per_s += sign * flow[1];
                r.u_w += sign * flow[2];
                self.w_abs[v] += flow[0].abs();
                self.wh_abs[v] += flow[2].abs();
            }
            if let (Some(t), true) = (trio, node.is_boundary()) {
                self.slots[t.m] -= sign * flow[0];
                self.slots[t.mb] -= sign * flow[1];
                self.slots[t.h] -= sign * flow[2];
            }
        }
        self.slots[cy.blowby.m] -= ct.out[0];
        self.slots[cy.blowby.mb] -= ct.out[1];
        self.slots[cy.blowby.h] -= ct.out[2];
        self.power(cy.fuel_m, ct.fuel_kg_per_s);
        self.power(cy.fuel_e, ct.fuel_w);
        self.power(cy.mb_created, ct.exhaust[1] + ct.out[1] - ct.intake[1]);
        self.power(cy.w_ind, ct.piston_w);
        self.power(cy.q_wall, ct.q_wall_w);
        self.crank_p_max = self.crank_p_max.max(ct.p_max_pa);
        self.signals[cy.sig_mdot_in] = ct.intake[0];
        self.signals[cy.sig_mdot_out] = ct.exhaust[0];
        self.signals[cy.sig_tq] = ct.tq_ind_n_m;
        self.signals[cy.sig_pmax] = ct.p_max_pa;
        self.signals[cy.sig_texh] = ct.t_exh_k;
        let d = cy.sig_texh + 1;
        self.signals[d] = ct.imep_g_pa;
        self.signals[d + 1] = ct.pmep_pa;
        self.signals[d + 2] = ct.phi;
        self.signals[d + 3] = ct.q_wall_w;
        self.signals[d + 4] = ct.eta_vol;
        self.signals[d + 5] = ct.fuel_kg_per_s;
    }

    /// The crank speed: the state in `mode = "free"`, the held input in `mode = "speed"`.
    fn crank_omega(&self, y: &[f64]) -> f64 {
        match self.crank {
            Some(cr) if cr.mode == CrankMode::Free => y[self.layout.crank_off.unwrap_or(0)],
            _ => self.held.omega_e_rad_per_s,
        }
    }

    /// Stage 3: the mechanical side.
    fn eval_mechanical(&mut self, y: &[f64], dydt: &mut [f64]) {
        for j in 0..self.shafts.len() {
            let omega = y[self.layout.shaft_omega(j)];
            let rate = self.shafts[j].rate(
                omega,
                self.shaft_tq_t[j],
                self.shaft_tq_c[j],
                self.held.oil_viscosity_ratio,
            );
            dydt[self.layout.shaft_omega(j)] = rate.domega_dt_rad_per_s2;
            self.slots[self.shaft_fric_slots[j]] = rate.friction_power_w;
            let tq_fric = self.shafts[j].c_visc_n_m_s * self.held.oil_viscosity_ratio * omega;
            let tq_net = self.shaft_tq_t[j] - self.shaft_tq_c[j] - tq_fric;
            let sig = self.shaft_torque_sigs[j];
            self.signals[sig] = tq_net;
            self.signals[sig + 1] = tq_net * omega;
        }

        if let Some(cr) = self.crank {
            let omega_e = self.crank_omega(y);
            let n_rpm = omega_e * 60.0 / TWO_PI;
            let p_max = if self.crank_p_max > 0.0 {
                self.crank_p_max
            } else {
                self.held.p_max_pa
            };
            let fmep = cr.friction.fmep_pa(
                n_rpm,
                p_max,
                self.held.q_fuel_kg,
                self.held.t_oil_k,
                &self.held.friction_wear,
            );
            let tq_ind: f64 = self.cyl_tq_sigs.iter().map(|&s| self.signals[s]).sum();
            let tq = CrankTorques {
                ind: tq_ind,
                fric: cr
                    .crank
                    .friction_torque_n_m(self.crank_v_d_m3, fmep, omega_e),
                acc: cr.crank.accessory_torque_n_m(self.held.p_acc_w, omega_e),
                load: self.held.load_torque_n_m,
            };
            let (domega, powers) = cr.crank.rate(omega_e, &tq, self.held.load.inertia_kg_m2());
            if cr.mode == CrankMode::Free
                && let Some(off) = self.layout.crank_off
            {
                if self.held.cylinder_tick.is_some() {
                    let comp = self.cylinders.first().map_or(0, |c| c.comp);
                    self.reject(comp, "cylinder_tick", 1.0, dydt);
                    return;
                }
                dydt[off] = domega;
            }
            if let Some(ct) = self.held.cylinder_tick {
                // The crank-angle crankshaft carries the crank (speed held here).
                self.signals[cr.sig_tq_brake] = ct.tq_brake_n_m;
                self.slots[cr.w_fric] = ct.fric_w;
                self.slots[cr.w_acc] = ct.acc_w;
                self.slots[cr.w_load] = ct.load_w;
            } else {
                self.signals[cr.sig_tq_brake] = cr.crank.brake_torque_n_m(&tq);
                self.slots[cr.w_fric] = powers[1];
                self.slots[cr.w_acc] = powers[2];
                self.slots[cr.w_load] = powers[3];
            }
            if let Some(off) = self.layout.phase_off {
                dydt[off] = omega_e;
            }
        }
    }

    /// Stage 4: the actuators and the ledger.
    fn eval_actuators_ledger(&mut self, y: &[f64], dydt: &mut [f64]) {
        for (a, act) in self.actuators.iter().enumerate() {
            let x = y[self.layout.actuators_off + a];
            let cmd = self.held.commands[a].clamp(act.x_min, act.x_max);
            dydt[self.layout.actuators_off + a] = (cmd - x) / act.tau_s;
            self.signals[self.actuator_sig0 + a] = x;
        }
        for j in 0..self.layout.n_ledger {
            dydt[self.layout.ledger(j)] = self.slots[j];
        }
    }

    /// Decodes control volume `i` from state vector `y` using initial guess `t_guess_k`.
    pub(crate) fn volume_point_at(&self, i: usize, y: &[f64], t_guess_k: f64) -> Option<GasPoint> {
        let state = esim_plant::VolumeState {
            m_kg: y[self.layout.volume_m(i)],
            m_b_kg: y[self.layout.volume_mb(i)],
            u_j: y[self.layout.volume_u(i)],
        };
        self.volumes[i].point(&self.gas, &state, t_guess_k).ok()
    }

    /// The gas-to-wall heat of the walled volumes, booked after the edges (stage 2b).
    /// `self.w_abs[i]` sums `|mdot|` over every incident edge (inflows and outflows), so
    /// the single-pass through-flow is `0.5 * self.w_abs[i]`.
    fn eval_walls(&mut self) {
        for i in 0..self.walls.len() {
            if let Some(wl) = self.walls[i] {
                let t_gas = self.points[i].t_k;
                let q = wl
                    .wall
                    .q_gas_to_wall_w(0.5 * self.w_abs[i], t_gas, self.held.t_wall_k);
                self.heat(wl.slot, Node::volume(i), q);
            }
        }
    }
}

/// The region code of a compressor operating point, for the `region` signal.
fn region_code(region: esim_plant::CompressorRegion) -> f64 {
    match region {
        esim_plant::CompressorRegion::Reverse => 0.0,
        esim_plant::CompressorRegion::Unstable => 1.0,
        esim_plant::CompressorRegion::Ellipse => 2.0,
        esim_plant::CompressorRegion::BeyondChoke => 3.0,
        esim_plant::CompressorRegion::SurgeLinear => 4.0,
        esim_plant::CompressorRegion::AboveMapSpeed => 5.0,
    }
}

impl OdeSystem for AirPath {
    fn dim(&self) -> usize {
        self.layout.dim
    }

    /// The ledger slots: the last block of the layout, written by stage 4 and read by no
    /// derivative (design document section 6.2).
    fn passive_tail(&self) -> usize {
        self.layout.n_ledger
    }

    /// Characteristic physical scales per state component so mixed-unit Newton norms
    /// and finite-difference perturbations weight mass (kg), energy (J), flows (kg/s),
    /// speeds (rad/s) and actuators consistently across any volume size.
    fn state_scale(&self, i: usize) -> f64 {
        let l = &self.layout;
        if i < 3 * l.n_volumes {
            let v = self.volumes[i / 3].v_m3();
            return if i % 3 == 2 {
                (1.0e3 * v).clamp(1.0e-6, 1.0)
            } else {
                v.clamp(1.0e-9, 1.0)
            };
        }
        if i >= l.comp_flows_off && i < l.comp_flows_off + l.n_comp_flows {
            return 0.1;
        }
        1.0
    }

    /// One evaluation of the right-hand side, in the four fixed stages of design
    /// document section 4.1.
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        self.clear_scratch();

        // Stage 1: unpack the nodes.
        if self.unpack_nodes(y, dydt) {
            return;
        }

        // Stage 2: the edges, in declaration order.
        for ei in 0..self.edges.len() {
            if self.eval_edge(ei, y, dydt) {
                return;
            }
        }
        // Stage 2b: the gas-to-wall heat of the walled volumes.
        self.eval_walls();

        // Stage 3: the mechanical side.
        self.eval_mechanical(y, dydt);

        // Stage 4: the actuators and the ledger.
        self.eval_actuators_ledger(y, dydt);

        // Pack the volume rates into `dydt` through the layout.
        for i in 0..self.volumes.len() {
            dydt[self.layout.volume_m(i)] = self.rates[i].m_kg_per_s;
            dydt[self.layout.volume_mb(i)] = self.rates[i].m_b_kg_per_s;
            dydt[self.layout.volume_u(i)] = self.rates[i].u_w;
        }

        // Audit mode: verify mass, burned-gas mass, and energy cancellation at this evaluation
        // (design document section 8.1).
        if self.audit {
            let mut mass_sum = 0.0;
            let mut burned_sum = 0.0;
            let mut energy_sum = 0.0;
            let mut energy_scale = 1.0_f64;
            for i in 0..self.volumes.len() {
                mass_sum += self.rates[i].m_kg_per_s;
                burned_sum += self.rates[i].m_b_kg_per_s;
                energy_sum += self.rates[i].u_w;
                energy_scale += self.rates[i].u_w.abs();
            }
            for j in 0..self.layout.n_ledger {
                let role = self.slot_roles[j];
                let s = self.slots[j];
                if role.m != 0 {
                    mass_sum += role.m as f64 * s;
                }
                if role.b != 0 {
                    burned_sum += role.b as f64 * s;
                }
                if role.e != 0 {
                    energy_sum += role.e as f64 * s;
                    energy_scale += s.abs();
                }
            }
            let rel_e = energy_sum.abs() / energy_scale;
            let worst = if !(mass_sum.is_finite() && burned_sum.is_finite() && rel_e.is_finite()) {
                f64::INFINITY
            } else {
                mass_sum.abs().max(burned_sum.abs()).max(rel_e)
            };
            self.audit_worst = if self.audit_worst.is_nan() {
                f64::INFINITY
            } else {
                self.audit_worst.max(worst)
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{REGULATOR_ROUNDING, regulator_ramp};

    /// The regulator's travel is the linear force balance between the rounded stops, shut
    /// below them and fully open above, with value and slope continuous at every joint:
    /// a wastegate that opened with a jump or a kink would stall the steady solver.
    #[test]
    fn regulator_ramp_is_linear_between_rounded_stops() {
        let w = REGULATOR_ROUNDING;
        assert_eq!(regulator_ramp(-w), 0.0);
        assert_eq!(regulator_ramp(0.5), 0.5);
        assert_eq!(regulator_ramp(1.0 + w), 1.0);
        let h = 1e-7;
        for z in [-w, w, 1.0 - w, 1.0 + w] {
            let (a, b) = (regulator_ramp(z - h), regulator_ramp(z + h));
            assert!((a - b).abs() < 3.0 * h, "value jump at {z}");
            let slope = |x: f64| (regulator_ramp(x + h) - regulator_ramp(x - h)) / (2.0 * h);
            assert!(
                (slope(z - 10.0 * h) - slope(z + 10.0 * h)).abs() < 1e-4,
                "kink at {z}"
            );
        }
    }
}
