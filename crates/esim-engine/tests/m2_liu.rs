//! M2 model reproduction: LiU Diesel 2 assembled from the project's components with
//! LiU's parameters, compared with the reference port `esim-liu` in steady state and
//! over the step schedule of its trajectory fixture (`docs/reports/m2-liu-diesel2.md`).

mod common;

use esim_engine::{
    AreaLaw, BoundaryKind, ColdSide, CrankMode, HeldInputs, InitialState, IntegrationSettings,
    Plant, PlantSpec, Simulation, SteadyGuess, steady_state,
};
use esim_flow::{FlowLaw, GasState, Orifice};
use esim_liu::{Inputs, LiuDiesel2, Params, evaluate};
use esim_plant::turbo::Causality;
use esim_plant::{
    Arrangement, Compressor, CompressorMap, CompressorScale, Crankshaft, DesignPoint,
    EllipseCompressor, EllipseParams, FilmConductance, Fouling, Friction, HeatExchanger,
    IsentropicModel, LiuPolynomial, MapReference, NozzleTurbine, QuadraticEfficiency, Shaft, Side,
    Turbine, TurbineEfficiency, TurbineMap, TurbineScale, WallNode,
};
use esim_solve::linalg::LuFactors;
use esim_solve::{OdeSystem, Rk4};
use std::f64::consts::PI;

/// How the project model treats the turbomachines' isentropic states.
#[derive(Clone, Copy, PartialEq)]
enum Props {
    /// Equal entropy with the `esim-thermo` mixtures (the project's physics).
    Variable,
    /// LiU's constant `c_p` and `γ` per machine.
    Constant,
}

/// The LiU compressor in forward mode.
fn compressor(p: &Params, props: Props) -> Compressor {
    let c = &p.comp;
    let params = EllipseParams {
        w_corr_max_kg_per_s: c.wc_max_map,
        pi_max: c.pi_max_map,
        omega_corr_max_rad_per_s: c.nc_max_map * std::f64::consts::TAU / 60.0,
        c_wch: c.c_wch,
        c_pich: c.c_pich,
        c_wzs: c.c_wzs,
        c_pizs: c.c_pizs,
        c_cur: c.c_cur,
        gamma_surge: c.gamma_pi_cs,
        k_reverse_t: 2.0,
        k_reverse_0: 0.3,
        x_sw: 0.99,
        u_cap: 0.95,
        delta_h_max_j_per_kg: c.delta_h_max,
        c_b: c.c_b,
        c_a: c.c_a,
        c_loss: c.c_loss,
        rho_ref_kg_per_m3: c.rho1,
        d2_m: c.d_2,
    };
    Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference: MapReference {
            p_ref_pa: c.p_ref,
            t_ref_k: c.t_ref,
            r_map_j_per_kg_k: None,
        },
        scale: CompressorScale::unity(),
        causality: Causality::Forward,
        isentropic: match props {
            Props::Variable => IsentropicModel::VariableProperties,
            Props::Constant => IsentropicModel::ConstantProperties {
                cp_j_per_kg_k: c.cp_air,
                gamma: c.gamma_air,
            },
        },
    }
}

/// The LiU turbine: nozzle flow, the LiU quadratic efficiency (Form Q).
fn turbine(p: &Params, props: Props) -> Turbine {
    let t = &p.turb;
    let omega_floor = 0.01 * p.comp.nc_max_map * std::f64::consts::TAU / 60.0;
    Turbine {
        map: TurbineMap::Nozzle(
            NozzleTurbine::new(
                t.k0[0] / 1000.0,
                t.k0[1] / 1000.0,
                t.k1[0],
                t.k1[1],
                t.k2[0],
                t.k2[1],
                t.k2[2],
                0.99,
            )
            .unwrap(),
        ),
        efficiency: TurbineEfficiency::Quadratic(
            QuadraticEfficiency::new(
                t.c_eta0,
                t.c_eta1,
                t.c_eta2,
                t.c_max0,
                t.c_max1,
                t.c_bsr0,
                t.c_bsr1,
                t.c_bsr2,
                omega_floor,
            )
            .unwrap(),
        ),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: t.r_t,
        scale: TurbineScale::unity(),
        isentropic: match props {
            Props::Variable => IsentropicModel::VariableProperties,
            Props::Constant => IsentropicModel::ConstantProperties {
                cp_j_per_kg_k: p.c_pe,
                gamma: p.gamma_e,
            },
        },
    }
}

/// LiU's ideal charge air cooler: the gas leaves at the cold inlet temperature `T_im`.
fn ideal_cooler() -> HeatExchanger {
    HeatExchanger::from_design(
        Arrangement::Crossflow { mixed: Side::Cold },
        &DesignPoint {
            eps: 1.0 - 1.0e-9,
            c_hot_w_per_k: 1.0e3,
            c_cold_w_per_k: 1.0e15,
            mdot_hot_ref_kg_per_s: 1.0,
            mdot_cold_ref_kg_per_s: 1.0e9,
        },
        0.5,
        (0.0, 0.0),
    )
    .unwrap()
}

/// LiU's exhaust manifold heat loss `c_emh` (W/K) to ambient, as a constant-conductance
/// wall held at `T_amb`.
fn manifold_wall(p: &Params) -> WallNode {
    WallNode {
        c_j_per_k: 1.0e3,
        gas_side: FilmConductance {
            ha_ref_w_per_k: p.c_emh,
            mdot_ref_kg_per_s: 1.0,
            exponent: 0.0,
        },
        ha_out_w_per_k: 0.0,
        emissivity: 0.0,
        area_out_m2: 0.0,
    }
}

/// Actuator time constant standing in for LiU's direct inputs (s).
const TAU_ACT_S: f64 = 1.0e-3;

/// One build of the project model: the turbomachines' property handling and the
/// coefficients of the throttle, the wastegate and the manifold heat loss.
#[derive(Clone, Copy)]
struct Variant {
    props: Props,
    /// Flow law of throttle and wastegate.
    flow_law: FlowLaw,
    /// Throttle effective area `C_d A` at full opening (m^2).
    cda_thr_m2: f64,
    /// Wastegate effective area `C_d A` at full opening (m^2).
    cda_wg_m2: f64,
    /// Exhaust manifold gas-to-ambient conductance (W/K).
    ha_em_w_per_k: f64,
    /// Flow area of the charge air cooler restriction (m^2).
    a_cac_m2: f64,
}

impl Variant {
    /// LiU's coefficients with the given property handling: Ohata flow law, LiU's
    /// discharge coefficients, and the manifold conductance that keeps LiU's number of
    /// transfer units `c_emh / (c_pe W)` with the project's exhaust `c_p` (at
    /// [`T_CP_EM_K`], burned fraction [`F_CP_EM`]) in place of LiU's `c_pe`.
    fn liu(p: &Params, props: Props) -> Self {
        let cp = common::m2_gas().cp_j_per_kg_k(T_CP_EM_K, F_CP_EM);
        Self {
            props,
            flow_law: FlowLaw::Ohata,
            cda_thr_m2: p.throttle.cd * p.throttle.a,
            cda_wg_m2: p.wastegate.cd * p.wastegate.a,
            ha_em_w_per_k: p.c_emh * cp / p.c_pe,
            a_cac_m2: A_CAC_M2,
        }
    }
}

/// Volume of the charge air cooler outlet `cac`, taken from LiU's `V_c` (m^3).
const V_CAC_M3: f64 = 1.0e-3;

/// Flow area of the charge air cooler restriction `cooler` (`c → cac`) (m^2), large enough that
/// its pressure drop stays below 0.3 kPa, 0.08 % of `p_c` (LiU has none).
const A_CAC_M2: f64 = 0.05;

/// LiU Diesel 2 from project components: ambient → compressor → volume `c` → LiU's
/// ideal charge air cooler (outlet at `T_cac`) → volume `cac` → throttle (outlet at
/// `T_im`) → volume `im` → cylinders → volume `em` with LiU's manifold heat loss →
/// turbine and wastegate in parallel to ambient; one shaft; engine speed imposed; LiU
/// friction polynomial. `c` and `cac` share LiU's `V_c`. Held: ambient, the coolers'
/// cold sides at `T_cac` and `T_im`, manifold wall at `T_amb`.
fn liu_plant(v: &Variant, integration: IntegrationSettings) -> Plant {
    let p = common::liu();
    let g = common::m2_gas();
    let mut wall = manifold_wall(&p);
    wall.gas_side.ha_ref_w_per_k = v.ha_em_w_per_k;
    let mut spec = PlantSpec::new(g);
    spec.boundary("amb", BoundaryKind::Ambient);
    spec.volume("c", p.v_c - V_CAC_M3);
    spec.volume("cac", V_CAC_M3);
    spec.volume("im", p.v_im);
    spec.volume_wall("em", p.v_em, wall);
    spec.compressor("comp", "amb", "c", "tc", compressor(&p, v.props));
    spec.restriction("cooler", "c", "cac", v.a_cac_m2, 1.0, PI_LIN);
    spec.restriction_cooler(
        "cooler",
        ideal_cooler(),
        ColdSide::Ambient,
        Fouling::default(),
    );
    spec.restriction("thr", "cac", "im", v.cda_thr_m2, 1.0, PI_LIN);
    spec.restriction_actuator("thr", "thr_act", AreaLaw::LinearThroughZero);
    spec.restriction_flow_law("thr", v.flow_law);
    spec.restriction_cooler("thr", ideal_cooler(), ColdSide::Ambient, Fouling::default());
    spec.cylinders("cyl", "im", "em", common::m2_bank(&p, g));
    spec.turbine("turb", "em", "amb", "tc", turbine(&p, v.props));
    spec.restriction("wg", "em", "amb", v.cda_wg_m2, 1.0, PI_LIN);
    spec.restriction_actuator("wg", "wg_act", AreaLaw::LinearThroughZero);
    spec.restriction_flow_law("wg", v.flow_law);
    spec.actuator("thr_act", TAU_ACT_S, 0.0, 1.0);
    spec.actuator("wg_act", TAU_ACT_S, 0.0, 1.0);
    spec.shaft("tc", Shaft::new(p.j_tc, 0.0).unwrap(), p.constr.x_max[3]);
    spec.crank(
        CrankMode::Speed,
        Crankshaft {
            j_kg_m2: 1.0,
            omega_eps_rad_per_s: 2.0,
        },
        Friction::liu(LiuPolynomial {
            c_f0_pa: p.c_fric[0],
            c_f1_pa_per_rpm: p.c_fric[1],
            c_f2_pa_per_kg: p.c_fric[2] * 1.0e6,
            c_f3_pa_per_kg_rpm: p.c_fric[3] * 1.0e6,
        }),
        p.constr.n_ice_max * PI / 30.0,
    );
    spec.integration(integration);
    let mut plant = spec.build().unwrap();
    let amb = common::gp(&g, p.p_amb, p.t_amb, 0.0);
    let held = plant.air.held_mut();
    held.boundaries[0] = amb;
    held.t_amb_k = p.t_amb;
    held.t_wall_k = p.t_amb;
    for (cooler, t_k) in held.coolers.iter_mut().zip([p.t_cac, p.t_im]) {
        cooler.mdot_kg_per_s = 1.0e9;
        cooler.cp_j_per_kg_k = 1.0e3;
        cooler.t_k = t_k;
    }
    plant
}

/// Exhaust temperature at which the manifold conductance mapping evaluates `c_p` (K),
/// mid-range of LiU's exhaust manifold temperatures.
const T_CP_EM_K: f64 = 700.0;

/// Burned fraction at which the manifold conductance mapping evaluates `c_p`.
const F_CP_EM: f64 = 0.35;

/// Linearization pressure ratio of the throttle and wastegate orifices.
const PI_LIN: f64 = 0.99;

/// One operating point: inputs and engine speed.
#[derive(Clone, Copy, Debug)]
struct Op {
    u_f_mg: f64,
    u_thr: f64,
    u_wg: f64,
    n_rpm: f64,
}

impl Op {
    fn inputs(&self) -> Inputs {
        Inputs {
            u_f_mg_per_cycle: self.u_f_mg,
            u_thr: self.u_thr,
            u_wg: self.u_wg,
        }
    }
}

/// Writes the operating point into the held inputs: fuel per cylinder and cycle, engine
/// speed, throttle and wastegate commands.
fn hold_op(held: &mut HeldInputs, op: &Op) {
    held.q_fuel_kg = op.u_f_mg * 1.0e-6;
    held.omega_e_rad_per_s = op.n_rpm * PI / 30.0;
    held.commands[0] = op.u_thr;
    held.commands[1] = op.u_wg;
}

/// Burned fraction of the exhaust at equivalence ratio `phi` and stoichiometric
/// air–fuel ratio `afs`.
fn burned_fraction(phi: f64, afs: f64) -> f64 {
    phi.min(1.0) * (1.0 + 1.0 / afs) / (1.0 + phi.min(1.0) / afs)
}

/// The compared quantities of one point.
#[derive(Clone, Copy, Debug)]
struct Point {
    p_c: f64,
    p_im: f64,
    p_em: f64,
    w_tc: f64,
    w_c: f64,
    m_ice: f64,
    t_em: f64,
}

/// Names of the compared quantities, in [`Point::arr`] order.
const NAMES: [&str; 7] = ["p_c", "p_im", "p_em", "w_tc", "W_c", "M_ice", "T_em"];

impl Point {
    fn arr(&self) -> [f64; 7] {
        [
            self.p_c, self.p_im, self.p_em, self.w_tc, self.w_c, self.m_ice, self.t_em,
        ]
    }

    /// Relative differences of `self` against the reference `liu`.
    fn rel(&self, liu: &Point) -> [f64; 7] {
        let (a, b) = (self.arr(), liu.arr());
        std::array::from_fn(|i| (a[i] - b[i]) / b[i])
    }
}

fn liu_point(x: &[f64; 4], op: &Op, p: &Params) -> Point {
    let s = evaluate(x, &op.inputs(), op.n_rpm, p).signals;
    Point {
        p_c: x[0],
        p_im: x[1],
        p_em: x[2],
        w_tc: x[3],
        w_c: s.w_c,
        m_ice: s.m_ice,
        t_em: s.t_em,
    }
}

/// LiU steady state: RK4 at 1 ms from `x0` for `t_s`, then Newton on `dx = 0` with a
/// finite-difference Jacobian. `None` when the run leaves the model's domain or the
/// Newton iteration does not settle to `|dx_i| ≤ 1e-9 x_i` per second.
fn liu_steady(x0: [f64; 4], op: &Op, p: &Params, t_s: f64) -> Option<[f64; 4]> {
    let mut sys = LiuDiesel2 {
        params: p.clone(),
        inputs: op.inputs(),
        n_ice_rpm: op.n_rpm,
    };
    let mut rk = Rk4::new(4);
    let mut y = x0;
    let steps = (t_s / 1.0e-3).round() as usize;
    for k in 0..steps {
        rk.step(&mut sys, k as f64 * 1.0e-3, &mut y, 1.0e-3);
        if !y.iter().all(|v| v.is_finite() && *v > 0.0) {
            return None;
        }
    }
    let mut f = [0.0; 4];
    for _ in 0..30 {
        sys.rhs(0.0, &y, &mut f);
        if !f.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut jac = [0.0; 16];
        for j in 0..4 {
            let mut yp = y;
            let h = 1.0e-6 * y[j];
            yp[j] += h;
            let mut fp = [0.0; 4];
            sys.rhs(0.0, &yp, &mut fp);
            for (i, (a, b)) in fp.iter().zip(&f).enumerate() {
                jac[4 * i + j] = (a - b) / h;
            }
        }
        let mut dx = f.map(|v| -v);
        LuFactors::factor(&jac, 4).ok()?.solve(&mut dx);
        let mut small = true;
        for (yi, d) in y.iter_mut().zip(dx) {
            *yi += d;
            small &= d.abs() <= 1.0e-12 * yi.abs();
        }
        if small {
            break;
        }
    }
    sys.rhs(0.0, &y, &mut f);
    let ok = y
        .iter()
        .zip(&f)
        .all(|(yi, fi)| *yi > 0.0 && (fi / yi).abs() < 1.0e-9);
    ok.then_some(y)
}

/// The project model's state guess from a LiU state: volume pressures, LiU's
/// temperatures and the exhaust burned fraction, shaft speed.
fn volumes_from_liu(x: &[f64; 4], op: &Op, p: &Params) -> Vec<(f64, f64, f64)> {
    let s = evaluate(x, &op.inputs(), op.n_rpm, p).signals;
    vec![
        (x[0], s.t_c, 0.0),
        (x[0], p.t_cac, 0.0),
        (x[1], p.t_im, 0.0),
        (x[2], s.t_em, burned_fraction(s.phi, p.a_fs)),
    ]
}

/// The project model's steady state, from LiU's steady state as the guess.
fn project_steady(plant: &mut Plant, op: &Op, liu_x: &[f64; 4], p: &Params) -> Option<Point> {
    hold_op(plant.air.held_mut(), op);
    let guess = SteadyGuess {
        volumes: Some(volumes_from_liu(liu_x, op, p)),
        comp_flows: None,
        shaft_omegas: Some(vec![liu_x[3]]),
        crank_omega: None,
        thermal: None,
    };
    let res = steady_state(plant, Some(&guess), 200).ok()?;
    if !res.converged {
        return None;
    }
    let air = &plant.air;
    let sig = |n: &str| res.signals[air.signal_index(n).unwrap()];
    Some(Point {
        p_c: sig("c.p_pa"),
        p_im: sig("im.p_pa"),
        p_em: sig("em.p_pa"),
        w_tc: res.y_f[air.layout().shaft_omega(0)],
        w_c: sig("comp.mdot_kg_per_s"),
        m_ice: sig("crank.tq_brake_n_m"),
        t_em: sig("em.t_k"),
    })
}

/// The flow-equivalent variant at a LiU steady state `x`: effective areas that
/// make the project's isentropic orifice pass LiU's Ohata-function throttle and
/// wastegate flows at the LiU states (with the project's upstream temperature and
/// properties), and the manifold conductance that removes LiU's manifold heat loss
/// with the project's exhaust enthalpy.
fn equivalent_variant(x: &[f64; 4], op: &Op, p: &Params, props: Props) -> Variant {
    let g = common::m2_gas();
    let s = evaluate(x, &op.inputs(), op.n_rpm, p).signals;
    let gs = |p_pa: f64, t_k: f64, f: f64| GasState {
        p_pa,
        t_k,
        r_j_per_kg_k: g.r_j_per_kg_k(f),
        gamma: g.gamma(t_k, f),
    };
    let orifice_flow = |area: f64, cd: f64, up: &GasState, down: &GasState| {
        Orifice::new(area, cd)
            .unwrap()
            .with_pi_lin(PI_LIN)
            .unwrap()
            .with_flow_law(FlowLaw::Ohata)
            .mass_flow_kg_per_s(up, down)
    };
    let w_thr = orifice_flow(
        p.throttle.a * op.u_thr,
        p.throttle.cd,
        &gs(x[0], p.t_cac, 0.0),
        &gs(x[1], p.t_im, 0.0),
    );
    let f_e = burned_fraction(s.phi, p.a_fs);
    let cda_wg_m2 = p.wastegate.cd * p.wastegate.a;
    let cda_wg_m2 = if op.u_wg > 0.0 {
        let w = orifice_flow(
            p.wastegate.a * op.u_wg,
            p.wastegate.cd,
            &gs(x[2], s.t_em, f_e),
            &gs(p.p_amb, p.t_amb, f_e),
        );
        cda_wg_m2 * s.w_wg / w
    } else {
        cda_wg_m2
    };
    let w_e = s.w_cyl + s.w_f;
    let q_em = w_e * (g.h_j_per_kg(s.t_e, f_e) - g.h_j_per_kg(s.t_em, f_e));
    Variant {
        props,
        flow_law: FlowLaw::Ohata,
        cda_thr_m2: p.throttle.cd * p.throttle.a * s.w_thr / w_thr,
        cda_wg_m2,
        ha_em_w_per_k: q_em / (s.t_em - p.t_amb),
        a_cac_m2: A_CAC_M2,
    }
}

/// The cylinder design's comparison points D, A, B, C, throttle open, wastegate closed.
const DABC: [(&str, Op); 4] = [
    (
        "D",
        Op {
            u_f_mg: 40.0,
            u_thr: 1.0,
            u_wg: 0.0,
            n_rpm: 800.0,
        },
    ),
    (
        "A",
        Op {
            u_f_mg: 100.0,
            u_thr: 1.0,
            u_wg: 0.0,
            n_rpm: 1200.0,
        },
    ),
    (
        "B",
        Op {
            u_f_mg: 150.0,
            u_thr: 1.0,
            u_wg: 0.0,
            n_rpm: 1500.0,
        },
    ),
    (
        "C",
        Op {
            u_f_mg: 200.0,
            u_thr: 1.0,
            u_wg: 0.0,
            n_rpm: 1800.0,
        },
    ),
];

/// The start state of LiU's trajectory fixture.
const X0: [f64; 4] = [1.6e5, 1.55e5, 1.8e5, 6000.0];

/// Mean and maximum absolute relative difference per quantity.
fn stats(rels: &[[f64; 7]]) -> ([f64; 7], [f64; 7]) {
    let n = rels.len() as f64;
    let mean = std::array::from_fn(|i| rels.iter().map(|r| r[i].abs()).sum::<f64>() / n);
    let max = std::array::from_fn(|i| rels.iter().map(|r| r[i].abs()).fold(0.0, f64::max));
    (mean, max)
}

fn fmt_pct(v: &[f64; 7]) -> String {
    v.iter()
        .zip(NAMES)
        .map(|(x, n)| format!("{n} {:+.3}%", 100.0 * x))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The operating inputs of `points.csv` (`u_f`, `u_thr`, `u_wg`, `N_ice`) with the row's
/// state as the start of LiU's integration.
fn grid_rows() -> Vec<(Op, [f64; 4])> {
    let text = include_str!("../../esim-liu/tests/fixtures/points.csv");
    text.lines()
        .skip(1)
        .map(|line| {
            let v: Vec<f64> = line
                .split(',')
                .take(8)
                .map(|s| s.parse().unwrap())
                .collect();
            (
                Op {
                    u_f_mg: v[4],
                    u_thr: v[5],
                    u_wg: v[6],
                    n_rpm: v[7],
                },
                [v[0], v[1], v[2], v[3]],
            )
        })
        .collect()
}

/// LiU's steady state is inside the model's valid region: states within the parameter
/// file's bounds and every one of the 13 constraints satisfied (non-positive).
fn liu_valid(x: &[f64; 4], op: &Op, p: &Params) -> bool {
    let out = evaluate(x, &op.inputs(), op.n_rpm, p);
    (0..4).all(|i| x[i] >= p.constr.x_min[i] && x[i] <= p.constr.x_max[i])
        && out.constraints.iter().all(|c| *c <= 0.0)
}

/// Rows of LiU's trajectory fixture: `t`, state `[p_c, p_im, p_em, w_tc]`, inputs and
/// engine speed.
fn trajectory_rows() -> Vec<(f64, [f64; 4], Op)> {
    include_str!("../../esim-liu/tests/fixtures/trajectory.csv")
        .lines()
        .skip(1)
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
            (
                v[0],
                [v[1], v[2], v[3], v[4]],
                Op {
                    u_f_mg: v[5],
                    u_thr: v[6],
                    u_wg: v[7],
                    n_rpm: v[8],
                },
            )
        })
        .collect()
}

/// The fixture's input schedule at time `t_s`: fuel 100 → 180 mg at 2 s, wastegate
/// 0.3 → 0.1 at 5 s, throttle 1 → 0.6 at 7 s, speed 1200 → 1500 rpm at 8 s.
fn schedule(t_s: f64) -> Op {
    Op {
        u_f_mg: if t_s >= 2.0 { 180.0 } else { 100.0 },
        u_thr: if t_s >= 7.0 { 0.6 } else { 1.0 },
        u_wg: if t_s >= 5.0 { 0.1 } else { 0.3 },
        n_rpm: if t_s >= 8.0 { 1500.0 } else { 1200.0 },
    }
}

/// The project model run through the fixture's schedule from the fixture's start
/// state, sampled every 10 ms like the fixture (1001 samples over 10 s). The held inputs
/// of each 1 ms tick are the schedule at the tick start, as in the fixture's RK4 run.
fn project_trajectory(v: &Variant) -> Vec<Point> {
    let p = common::liu();
    let mut plant = liu_plant(v, IntegrationSettings::default());
    let op0 = schedule(0.0);
    hold_op(plant.air.held_mut(), &op0);
    let initial = InitialState {
        volumes: volumes_from_liu(&X0, &op0, &p),
        comp_flows: Vec::new(),
        shaft_omegas: vec![X0[3]],
        crank_omega: None,
        crank_phase: Some(0.0),
        actuators: None,
        thermal: None,
    };
    let mut sim = Simulation::new(plant, &initial, 10_001).unwrap();
    let idx = |n: &str| sim.air().signal_index(n).unwrap();
    let (i_pc, i_pim, i_pem, i_wc, i_tq, i_tem) = (
        idx("c.p_pa"),
        idx("im.p_pa"),
        idx("em.p_pa"),
        idx("comp.mdot_kg_per_s"),
        idx("crank.tq_brake_n_m"),
        idx("em.t_k"),
    );
    let k_tc = sim.air().layout().shaft_omega(0);
    let mut out = Vec::with_capacity(1001);
    for k in 0..=10_000u64 {
        hold_op(sim.held_mut(), &schedule(k as f64 * 1.0e-3));
        let w_tc = sim.state().0[k_tc];
        sim.step().unwrap();
        // `signals()` holds the signals at the start of the step just taken, `t_k`,
        // evaluated with this tick's held inputs; `w_tc` is the state at `t_k`.
        if k % 10 == 0 {
            let s = sim.signals();
            out.push(Point {
                p_c: s[i_pc],
                p_im: s[i_pim],
                p_em: s[i_pem],
                w_tc,
                w_c: s[i_wc],
                m_ice: s[i_tq],
                t_em: s[i_tem],
            });
        }
    }
    out
}

/// LiU's trajectory: the fixture's states with LiU's signals at the fixture's inputs.
fn liu_trajectory(p: &Params) -> Vec<Point> {
    trajectory_rows()
        .iter()
        .map(|(_, x, op)| liu_point(x, op, p))
        .collect()
}

/// Valid LiU steady states on every `stride`-th row of the `points.csv` inputs: LiU
/// integrated 5 s from the row's state, then Newton, kept when inside the model's
/// valid region ([`liu_valid`]).
fn liu_grid(p: &Params, stride: usize) -> Vec<(usize, Op, [f64; 4])> {
    grid_rows()
        .into_iter()
        .enumerate()
        .step_by(stride)
        .filter_map(|(k, (op, x0))| {
            let x = liu_steady(x0, &op, p, 5.0)?;
            liu_valid(&x, &op, p).then_some((k, op, x))
        })
        .collect()
}

/// The authors' mean relative error of intake manifold pressure against measurement
/// (dataset E) [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.7].
const AUTHORS_P_IM: f64 = 0.0189;

/// The authors' mean relative error of torque against measurement
/// [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.7].
const AUTHORS_M_ICE: f64 = 0.0181;

/// Index of `p_im` and `M_ice` in [`NAMES`].
const I_PIM: usize = 1;
const I_MICE: usize = 5;

/// D, A, B, C: the project model's steady states (the project's steady solver from LiU's
/// steady state, converged to its physical residual) agree with LiU's (RK4 for 20 s
/// from the fixture's start state, then Newton to `|dx| ≤ 1e-9 x` per second) within
/// the tolerances below, set at about 1.3 times the measured differences. The largest
/// measured: `p_c` 0.44 %, `p_im` 0.48 %, `p_em` 0.41 %, `ω_tc` 0.72 %, `W_c` 0.50 %,
/// `M_ice` 0.10 %, `T_em` 0.91 %; all far inside the authors' 1.89 % and 1.81 %. The
/// charge air cooler restriction, absent in LiU, drops at most 235 Pa (point C).
#[test]
fn dabc_steady_states_agree_with_liu() {
    let p = common::liu();
    let tol = [0.006, 0.0065, 0.0055, 0.0095, 0.0065, 0.0015, 0.012];
    let v = Variant::liu(&p, Props::Variable);
    println!("manifold conductance {:.2} W/K", v.ha_em_w_per_k);
    let mut plant = liu_plant(&v, IntegrationSettings::default());
    for (name, op) in DABC {
        let x = liu_steady(X0, &op, &p, 20.0).unwrap();
        let l = liu_point(&x, &op, &p);
        let m = project_steady(&mut plant, &op, &x, &p).unwrap();
        let r = m.rel(&l);
        println!("{name}: LiU {:?}", l.arr());
        println!("{name}: rel  {}", fmt_pct(&r));
        for i in 0..7 {
            assert!(
                r[i].abs() <= tol[i],
                "{name}: {} differs by {:.4} %",
                NAMES[i],
                100.0 * r[i]
            );
        }
        let s = plant.air.signals();
        let sig = |n: &str| s[plant.air.signal_index(n).unwrap()];
        let dp = sig("c.p_pa") - sig("cac.p_pa");
        println!("{name}: cooler drop {dp:.1} Pa");
        assert!(dp.abs() < 300.0, "{name}: cooler drop {dp} Pa");
    }
}

/// The operating range: the inputs of every second row of `points.csv` (fuel 20–250 mg,
/// throttle 0.05–1, wastegate 0–1, 600–2200 rpm) where LiU has a steady state inside its
/// valid region (states within the parameter file's bounds, all 13 constraints met).
/// The project's steady solver converges at every one of them, and the mean relative
/// differences of `p_im` (0.30 % measured) and torque (0.09 % measured) are well inside
/// the authors' 1.89 % and 1.81 %. Mean and maximum per quantity are bounded at about
/// 1.3 times the measured values (330 points: means 0.32, 0.31, 0.22, 0.57, 0.30,
/// 0.09, 0.67 %; maxima 1.31, 1.27, 0.89, 2.92, 1.25, 1.27, 3.40 %; on all 647 valid
/// rows the maxima of `ω_tc` and `T_em` are 4.79 and 5.35 %). The largest
/// `ω_tc` and `T_em` differences sit at low exhaust flow, where the manifold heat-loss
/// form matters (see [`manifold_heat_loss_form_explains_low_flow_exhaust_temperature`]).
#[test]
fn grid_steady_states_within_authors_error() {
    let p = common::liu();
    let grid = liu_grid(&p, 2);
    let mut plant = liu_plant(
        &Variant::liu(&p, Props::Variable),
        IntegrationSettings::default(),
    );
    let rels: Vec<[f64; 7]> = grid
        .iter()
        .map(|(k, op, x)| {
            let l = liu_point(x, op, &p);
            project_steady(&mut plant, op, x, &p)
                .unwrap_or_else(|| panic!("row {k}: no steady state"))
                .rel(&l)
        })
        .collect();
    let (mean, max) = stats(&rels);
    println!("points {}", rels.len());
    println!("mean {}", fmt_pct(&mean));
    println!("max  {}", fmt_pct(&max));
    assert!(rels.len() >= 300, "only {} valid points", rels.len());
    assert!(mean[I_PIM] <= AUTHORS_P_IM && mean[I_MICE] <= AUTHORS_M_ICE);
    let mean_tol = [0.004, 0.004, 0.003, 0.0075, 0.004, 0.0012, 0.009];
    let max_tol = [0.017, 0.017, 0.012, 0.038, 0.017, 0.017, 0.045];
    for i in 0..7 {
        assert!(
            mean[i] <= mean_tol[i],
            "mean {} {:.4} %",
            NAMES[i],
            100.0 * mean[i]
        );
        assert!(
            max[i] <= max_tol[i],
            "max {} {:.4} %",
            NAMES[i],
            100.0 * max[i]
        );
    }
}

/// Cause 1, the flow function. LiU's throttle and wastegate use Ohata's flow function,
/// about `1/√2` of the isentropic one near `Π = 1` and 0.79 of it choked, and LiU's
/// discharge coefficients are fitted with it. With the project's default isentropic law
/// and LiU's coefficients, the wastegate passes 27–41 % more flow: at grid points with
/// the wastegate at least half open, the mean `ω_tc` difference exceeds 8 % and `p_em`
/// 3 % (measured 10.6 % and 3.9 %), against below 1.5 % and 1 % with the Ohata law.
#[test]
fn flow_law_explains_wastegate_differences() {
    let p = common::liu();
    let grid: Vec<_> = liu_grid(&p, 8)
        .into_iter()
        .filter(|(_, op, _)| op.u_wg >= 0.5)
        .collect();
    assert!(grid.len() >= 10);
    let ohata = Variant::liu(&p, Props::Variable);
    let isentropic = Variant {
        flow_law: FlowLaw::Isentropic,
        ..ohata
    };
    let mut means = Vec::new();
    for v in [ohata, isentropic] {
        let mut plant = liu_plant(&v, IntegrationSettings::default());
        let rels: Vec<[f64; 7]> = grid
            .iter()
            .map(|(_, op, x)| {
                project_steady(&mut plant, op, x, &p)
                    .unwrap()
                    .rel(&liu_point(x, op, &p))
            })
            .collect();
        let (mean, _) = stats(&rels);
        println!("{:?} mean {}", v.flow_law, fmt_pct(&mean));
        means.push(mean);
    }
    assert!(means[0][3] < 0.015 && means[0][2] < 0.01);
    assert!(means[1][3] > 0.08 && means[1][2] > 0.03);
}

/// Cause 2, turbomachine properties. With the throttle, wastegate and manifold
/// coefficients replaced by per-point equivalents (that pass LiU's flows and remove
/// LiU's manifold heat at LiU's states with the project's gas), the remaining
/// difference at D, A, B, C is the compressor's and turbine's isentropic states:
/// variable properties leave up to 0.53 % in the pressures and flows; forcing LiU’s
/// constant `c_p` and `γ` per machine shrinks every quantity to below 0.1 % (measured
/// 0.035 %), the rest being the gas constants (LiU: 287 and 286 J/(kg K)).
#[test]
fn constant_properties_isolate_turbomachine_property_difference() {
    let p = common::liu();
    let (mut var_max, mut const_max) = (0.0_f64, 0.0_f64);
    for (name, op) in DABC {
        let x = liu_steady(X0, &op, &p, 20.0).unwrap();
        let l = liu_point(&x, &op, &p);
        for props in [Props::Variable, Props::Constant] {
            let v = equivalent_variant(&x, &op, &p, props);
            let mut plant = liu_plant(&v, IntegrationSettings::default());
            let r = project_steady(&mut plant, &op, &x, &p).unwrap().rel(&l);
            let worst = r.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
            println!("{name} {:?}: {}", props == Props::Constant, fmt_pct(&r));
            if props == Props::Variable {
                var_max = var_max.max(worst);
            } else {
                const_max = const_max.max(worst);
            }
        }
    }
    assert!(const_max < 0.001, "constant properties leave {const_max}");
    assert!(
        var_max > 3.0 * const_max && var_max > 0.004,
        "variable properties {var_max}"
    );
}

/// Cause 3, the manifold heat-loss form. LiU cools the exhaust as plug flow,
/// `T_em − T_amb = (T_e − T_amb) exp(−NTU)` [src:liu-ekberg-2018-sne-open-mvem-hd-diesel
/// p.5]; the project's walled volume is well mixed, `1/(1 + NTU)`. At high `NTU`, low
/// exhaust flow, the volume loses less heat: at grid row 35 (972 rpm, throttle 0.12) the
/// project's `T_em` is 5.3 % above LiU's and `ω_tc` 4.8 %. With the per-point
/// equivalent conductance that removes LiU's heat at LiU's state, both fall below 0.5 %.
#[test]
fn manifold_heat_loss_form_explains_low_flow_exhaust_temperature() {
    let p = common::liu();
    let (op, x0) = grid_rows()[35];
    let x = liu_steady(x0, &op, &p, 5.0).unwrap();
    assert!(liu_valid(&x, &op, &p));
    let l = liu_point(&x, &op, &p);
    let mut plant = liu_plant(
        &Variant::liu(&p, Props::Variable),
        IntegrationSettings::default(),
    );
    let r = project_steady(&mut plant, &op, &x, &p).unwrap().rel(&l);
    let mut plant = liu_plant(
        &equivalent_variant(&x, &op, &p, Props::Variable),
        IntegrationSettings::default(),
    );
    let r_eq = project_steady(&mut plant, &op, &x, &p).unwrap().rel(&l);
    println!("mapped     {}", fmt_pct(&r));
    println!("equivalent {}", fmt_pct(&r_eq));
    assert!(r[6] > 0.04 && r[3] > 0.03);
    assert!(r_eq[6].abs() < 0.005 && r_eq[3].abs() < 0.005);
}

/// Step response of one quantity over one step: the last value before the next step,
/// the time to 63.2 % of the change to it, and the signed peak excursion from the value
/// at the step relative to that value (a dip or an overshoot).
#[derive(Debug)]
struct StepResponse {
    y_end: f64,
    t63_s: f64,
    peak_rel: f64,
}

/// The response of `y` (10 ms samples from 0 s) to the step at `t_step_s`, up to the
/// sample before `t_end_s`.
fn step_response(y: &[f64], t_step_s: f64, t_end_s: f64) -> StepResponse {
    let (i0, i1) = (
        (t_step_s / 0.01).round() as usize,
        (t_end_s / 0.01).round() as usize - 1,
    );
    let (y0, y_end) = (y[i0], y[i1]);
    let d = y_end - y0;
    let i63 = (i0..=i1).find(|&i| (y[i] - y0) / d >= 0.632).unwrap();
    let peak_rel = (i0..=i1)
        .map(|i| (y[i] - y0) / y0)
        .fold(0.0_f64, |a, b| if b.abs() > a.abs() { b } else { a });
    StepResponse {
        y_end,
        t63_s: (i63 - i0) as f64 * 0.01,
        peak_rel,
    }
}

/// The steps of the fixture's schedule: name, step time, end of its segment (s).
const STEPS: [(&str, f64, f64); 4] = [
    ("fuel 100 -> 180 mg", 2.0, 5.0),
    ("wastegate 0.3 -> 0.1", 5.0, 7.0),
    ("throttle 1 -> 0.6", 7.0, 8.0),
    ("speed 1200 -> 1500 rpm", 8.0, 10.0),
];

/// The fixture's schedule (fuel, wastegate, throttle and speed steps over 10 s from
/// the fixture's start state) through both models, the project's on its tick loop
/// (SDIRK3, 1 ms). Over the 1001 samples the mean relative differences are `p_im`
/// 0.67 % and torque 0.20 % (measured), inside the authors' 1.89 % and 1.81 %; every
/// quantity's mean is bounded at about 1.3 times its measured value. Per step, for
/// `p_im`, `p_em` and `ω_tc`: the end-of-segment value within 1.5 % and the peak
/// excursion within 1 % of the starting value. Where the end value moves by more than
/// 5 % (turbo-driven responses of `p_im` and `ω_tc`), the time to 63 % agrees within
/// 15 %; `p_em` is left out of that, as its response is a fast jump followed by the
/// turbo-driven rise, and 63 % falls on the knee between them.
#[test]
fn trajectory_step_responses_agree_with_liu() {
    let p = common::liu();
    let liu = liu_trajectory(&p);
    let prj = project_trajectory(&Variant::liu(&p, Props::Variable));
    let rels: Vec<[f64; 7]> = prj.iter().zip(&liu).map(|(a, b)| a.rel(b)).collect();
    let (mean, max) = stats(&rels);
    println!("mean {}", fmt_pct(&mean));
    println!("max  {}", fmt_pct(&max));
    assert!(mean[I_PIM] <= AUTHORS_P_IM && mean[I_MICE] <= AUTHORS_M_ICE);
    let mean_tol = [0.009, 0.009, 0.006, 0.009, 0.0065, 0.0026, 0.011];
    for i in 0..7 {
        assert!(
            mean[i] <= mean_tol[i],
            "mean {} {:.4} %",
            NAMES[i],
            100.0 * mean[i]
        );
    }
    for (name, t0, t1) in STEPS {
        for (q, i) in [("p_im", 1), ("p_em", 2), ("w_tc", 3)] {
            let ys = |pts: &[Point]| pts.iter().map(|pt| pt.arr()[i]).collect::<Vec<f64>>();
            let (y_liu, y_prj) = (ys(&liu), ys(&prj));
            let a = step_response(&y_liu, t0, t1);
            let b = step_response(&y_prj, t0, t1);
            println!("{name} {q}: LiU {a:?}\n{name} {q}: prj {b:?}");
            assert!(
                ((b.y_end - a.y_end) / a.y_end).abs() <= 0.015,
                "{name} {q}: final value"
            );
            assert!((b.peak_rel - a.peak_rel).abs() <= 0.01, "{name} {q}: peak");
            let i0 = (t0 / 0.01).round() as usize;
            if q != "p_em" && ((a.y_end - y_liu[i0]) / y_liu[i0]).abs() > 0.05 {
                let dt = (b.t63_s - a.t63_s).abs();
                assert!(
                    dt <= 0.15 * a.t63_s,
                    "{name} {q}: t63 {} vs {}",
                    b.t63_s,
                    a.t63_s
                );
            }
        }
    }
}

/// Cause 4, energy-conserving volumes. LiU's exhaust manifold temperature is
/// algebraic: it jumps with the fuel step at 2 s (from 737 K to 1049 K). The
/// project's exhaust manifold stores the gas's internal energy, so its temperature
/// follows with the volume's residence time (about 40 ms at 0.18 kg/s): at the step
/// sample the difference is about 30 %; 0.5 s later it is below 1.5 %. The pressure
/// dynamics are the same mass balances, so `p_im` and `p_em` stay within 2 % and 9 %
/// throughout (measured 1.7 % and 8.2 %, the latter in the first samples after the
/// speed step, where the em temperature lags in the same way).
#[test]
fn exhaust_manifold_energy_storage_lags_liu_quasi_static_temperature() {
    let p = common::liu();
    let liu = liu_trajectory(&p);
    let prj = project_trajectory(&Variant::liu(&p, Props::Variable));
    let rel_t = |i: usize| (prj[i].t_em - liu[i].t_em) / liu[i].t_em;
    println!(
        "T_em at 2.00 s: LiU {:.1} K, project {:.1} K",
        liu[200].t_em, prj[200].t_em
    );
    println!(
        "T_em at 2.50 s: LiU {:.1} K, project {:.1} K",
        liu[250].t_em, prj[250].t_em
    );
    assert!(rel_t(200) < -0.2);
    assert!(rel_t(250).abs() < 0.015);
    // The project's temperature reaches 63 % of its rise within 0.1 s.
    let (t0, t1) = (prj[200].t_em, prj[230].t_em);
    let peak = prj[200..250].iter().map(|pt| pt.t_em).fold(0.0, f64::max);
    let i63 = (200..250)
        .find(|&i| (prj[i].t_em - t0) / (peak - t0) >= 0.632)
        .unwrap();
    println!(
        "T_em 63 % after {} ms; at 2.30 s {:.1} K",
        (i63 - 200) * 10,
        t1
    );
    assert!(i63 - 200 <= 10);
    let rels: Vec<[f64; 7]> = prj.iter().zip(&liu).map(|(a, b)| a.rel(b)).collect();
    let (_, max) = stats(&rels);
    assert!(max[1] < 0.02 && max[2] < 0.09);
}

/// A charge air cooler restriction four times the reproduction's area (0.2 m²) into the
/// 1 L `cac` volume runs the whole step schedule at the default Newton budget (8
/// iterations). The first tick starts with `c` and `cac` at one pressure, on the kink
/// where the restriction's upstream side switches; the Jacobian formed there is off by
/// the jump in carried enthalpy, and halving alone kept that Jacobian at every level and
/// ended the run (M2 open issue). The integrator now re-forms the Jacobian at its
/// iterate. The larger core only removes most of a pressure drop of at most 0.3 kPa, so
/// the trajectory stays within 0.1 % of the 0.05 m² run in every quantity on average.
#[test]
fn stiff_cooler_restriction_runs_the_step_schedule() {
    let p = common::liu();
    let base = Variant::liu(&p, Props::Variable);
    let stiff = Variant {
        a_cac_m2: 4.0 * A_CAC_M2,
        ..base
    };
    let ref_run = project_trajectory(&base);
    let stiff_run = project_trajectory(&stiff);
    let rels: Vec<[f64; 7]> = stiff_run
        .iter()
        .zip(&ref_run)
        .map(|(a, b)| a.rel(b))
        .collect();
    let (mean, max) = stats(&rels);
    println!("0.2 vs 0.05 m2 mean {}", fmt_pct(&mean));
    println!("0.2 vs 0.05 m2 max  {}", fmt_pct(&max));
    for i in 0..7 {
        assert!(
            mean[i] < 0.001,
            "mean {} {:.4} %",
            NAMES[i],
            100.0 * mean[i]
        );
    }
}
