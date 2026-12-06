//! Rigs shared by the engine tests (design document section 12): the two-volume rig of
//! A1–A5, the flow-through rig of A6, an actuator rig for A11 and the full conservation
//! rig with every component kind. Written against the public API under the crate name,
//! so the crate's own unit tests include it too.

#![allow(dead_code)]

use esim_engine::{AreaLaw, BoundaryKind, ColdSide, CrankMode, InitialState, Plant, PlantSpec};
use esim_liu::Params;
use esim_plant::turbo::Causality;
use esim_plant::{
    Arrangement, ChenFlynn, CombustionEfficiency, Compressor, CompressorMap, CompressorScale,
    Crankshaft, CubicEfficiency, CylinderBank, CylinderParams, DesignPoint, EllipseCompressor,
    EllipseParams, ExhaustClosure, Fan, FilmConductance, Fouling, Friction, FuelData, GasPoint,
    Geometry, HeatExchanger, IndicatedEfficiency, IsentropicModel, Load, MapReference,
    NozzleTurbine, PeakPressure, Pumping, Shaft, Side, ThermalNetworkParams, Thermostat, Turbine,
    TurbineEfficiency, TurbineMap, TurbineScale, ViscosityCorrection, VolumetricEfficiency,
    WallNode, Walther, WaterPump,
};
use esim_thermo::{DryAir, Fuel, WorkingGas};

/// The CH1.8 working gas of the design's rigs: dry air burning fuel C H_1.8.
pub fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// A gas point at pressure (Pa), temperature (K) and burned fraction.
pub fn gp(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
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

/// An initial condition with only volumes (no machines, crank or thermal network).
pub fn volumes_only(volumes: Vec<(f64, f64, f64)>) -> InitialState {
    InitialState {
        volumes,
        comp_flows: Vec::new(),
        shaft_omegas: Vec::new(),
        crank_omega: None,
        crank_phase: None,
        actuators: None,
        thermal: None,
    }
}

/// Volume A of the two-volume rig (m^3).
pub const V_A_M3: f64 = 2.0e-3;

/// The two-volume rig of design document section 12.1: volume A (2 L, 300 kPa, 300 K,
/// f = 0), volume B (`v_b_m3`, 100 kPa, 300 K, f = 0.3), restriction A–B (1e-5 m^2,
/// C_d = 0.8), adiabatic rigid volumes, no boundaries.
pub fn two_volume_rig(v_b_m3: f64) -> (Plant, InitialState) {
    let mut spec = PlantSpec::new(gas());
    spec.volume("a", V_A_M3);
    spec.volume("b", v_b_m3);
    spec.restriction("r_ab", "a", "b", 1.0e-5, 0.8, 0.99);
    let plant = spec.build().unwrap();
    (
        plant,
        volumes_only(vec![(300.0e3, 300.0, 0.0), (100.0e3, 300.0, 0.3)]),
    )
}

/// The flow-through rig of design document section 12.2 (A6): boundary 200 kPa, 300 K
/// → restriction (1e-5 m^2, C_d = 0.8) → 1 L volume → identical restriction →
/// boundary 100 kPa, 300 K. The held boundary points are written.
pub fn flow_through_rig() -> Plant {
    let g = gas();
    let mut spec = PlantSpec::new(g);
    spec.boundary("hi", BoundaryKind::Prescribed);
    spec.boundary("lo", BoundaryKind::Prescribed);
    spec.volume("v", 1.0e-3);
    spec.restriction("r1", "hi", "v", 1.0e-5, 0.8, 0.99);
    spec.restriction("r2", "v", "lo", 1.0e-5, 0.8, 0.99);
    let mut plant = spec.build().unwrap();
    let held = plant.air.held_mut();
    held.boundaries[0] = gp(&g, 200.0e3, 300.0, 0.0);
    held.boundaries[1] = gp(&g, 100.0e3, 300.0, 0.0);
    plant
}

/// The actuator rig of A11 (design document section 12.3): boundary 200 kPa → a
/// restriction whose area an actuator (`τ_a` = 20 ms, limits [0, 1]) scales → 1 L
/// volume → restriction → boundary 100 kPa.
pub fn actuator_rig() -> Plant {
    let g = gas();
    let mut spec = PlantSpec::new(g);
    spec.boundary("hi", BoundaryKind::Prescribed);
    spec.boundary("lo", BoundaryKind::Prescribed);
    spec.volume("v", 1.0e-3);
    spec.restriction("thr", "hi", "v", 1.0e-5, 0.8, 0.99);
    spec.restriction("out", "v", "lo", 1.0e-5, 0.8, 0.99);
    spec.restriction_actuator(
        "thr",
        "act",
        AreaLaw::Linear {
            s_min: 0.1,
            s_max: 1.0,
        },
    );
    spec.actuator("act", 0.020, 0.0, 1.0);
    let mut plant = spec.build().unwrap();
    let held = plant.air.held_mut();
    held.boundaries[0] = gp(&g, 200.0e3, 300.0, 0.0);
    held.boundaries[1] = gp(&g, 100.0e3, 300.0, 0.0);
    plant
}

/// The LiU Diesel 2 parameter file.
pub fn liu() -> Params {
    Params::from_json(include_str!(
        "../../../esim-liu/tests/fixtures/ice_param.json"
    ))
    .unwrap()
}

/// The M2 working gas: dry air burning C H_1.938484182653 (`afr_s` = 14.7).
pub fn m2_gas() -> WorkingGas {
    WorkingGas::new(
        DryAir::standard().mixture(),
        &Fuel::new(1.938484182653, 0.0).unwrap(),
    )
    .unwrap()
}

/// The LiU compressor in forward mode.
fn liu_compressor(p: &Params) -> Compressor {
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
        isentropic: IsentropicModel::VariableProperties,
    }
}

/// The LiU nozzle turbine.
fn liu_turbine(p: &Params) -> Turbine {
    let nt = NozzleTurbine::new(
        p.turb.k0[0] / 1000.0,
        p.turb.k0[1] / 1000.0,
        p.turb.k1[0],
        p.turb.k1[1],
        p.turb.k2[0],
        p.turb.k2[1],
        p.turb.k2[2],
        0.99,
    )
    .unwrap();
    Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::ZeroEndCubic(
            CubicEfficiency::new(0.75, -0.01, 0.0, 0.60, 0.06, 0.0, 1.8).unwrap(),
        ),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: p.turb.r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::VariableProperties,
    }
}

/// The M2 cylinder bank: LiU's displacement, volumetric efficiency, indicated
/// efficiency, pumping and ideal-cycle exhaust closure.
pub fn m2_bank(p: &Params, g: WorkingGas) -> CylinderBank {
    let stroke = 0.160;
    let bore = libm::sqrt(4.0 * p.v_d / (6.0 * std::f64::consts::PI * stroke));
    let params = CylinderParams {
        geometry: Geometry {
            bore_m: bore,
            stroke_m: stroke,
            rod_m: 0.200,
            n_cyl: 6,
            r_c: p.r_c,
        },
        fuel: FuelData {
            lhv_j_per_kg: p.q_hv,
            cp_liquid_j_per_kg_k: 2000.0,
            rho_ref_kg_per_m3: 852.147,
            t_rho_ref_k: 288.71,
            beta_per_k: 8.0e-4,
        },
        vol: VolumetricEfficiency {
            c_v: [p.eta_vol, 0.0, 0.0],
            residual_correction: false,
            dt_charge_k: 0.0,
        },
        comb: CombustionEfficiency::Complete,
        ind: IndicatedEfficiency {
            c_gamma: p.c_gamma,
            c_n: [p.c_inj[0], 0.0, 0.0],
            c_q1: [p.c_inj[1], p.c_inj[2]],
            c_q2: [p.c_inj[3], p.c_inj[4], p.c_inj[5]],
            k_theta_per_deg2: 0.0,
        },
        pump: Pumping {
            c_p0_pa: p.c_pmep[0],
            c_p1: p.c_pmep[1],
            c_i: 0.0,
            c_e: 0.0,
        },
        peak: PeakPressure {
            n_c: 1.35,
            x_cv: 0.15,
        },
        exhaust: ExhaustClosure::LiuIdealCycle {
            eta_sc: p.eta_sc,
            gamma_a: p.gamma_air,
            cp_a_j_per_kg_k: p.c_pa,
        },
        lambda_smoke: p.constr.lambda_min,
        omega_eps_rad_per_s: 2.0,
        injection_lag: false,
    };
    CylinderBank::new(params, g).unwrap()
}

/// The thermal network of the Deere worked example, coolant-enthalpy state.
fn thermal_params(g: &WorkingGas) -> ThermalNetworkParams {
    let cp_air = g.cp_j_per_kg_k(298.15, 0.0);
    let rho_amb_ref = 99000.0 / (g.r_j_per_kg_k(0.0) * 298.15);
    let mdot_cool_ref = 207.0 / 60000.0 * 1016.0;
    let radiator = HeatExchanger::from_design(
        Arrangement::Crossflow { mixed: Side::Hot },
        &DesignPoint {
            eps: 0.33462,
            c_hot_w_per_k: 12990.0,
            c_cold_w_per_k: 2428.0,
            mdot_hot_ref_kg_per_s: mdot_cool_ref,
            mdot_cold_ref_kg_per_s: 2428.0 / cp_air,
        },
        0.15,
        (0.8, 0.8),
    )
    .unwrap();
    ThermalNetworkParams {
        c_metal_j_per_k: 154.7e3,
        c_coolant_j_per_k: 63.7e3,
        c_oil_j_per_k: 22.1e3,
        c_wall_j_per_k: 5.0e3,
        g_mc_w_per_k: 961.0,
        g_mo_w_per_k: 50.0,
        g_oc_w_per_k: 806.0,
        g_sa_w_per_k: 20.6,
        emissivity: 0.6,
        area_engine_m2: 4.11,
        x_pc: 0.1,
        x_fo: 0.5,
        coolant: esim_plant::Coolant::new(50.0).unwrap(),
        coolant_volume_m3: 17.0e-3,
        coolant_enthalpy_state: true,
        radiator,
        cp_air_j_per_kg_k: cp_air,
        fan: Fan {
            p_ref_w: 5.2e3,
            n_ref_rpm: 1800.0,
            vdot_ref_m3_per_s: 2.08,
            rho_ref_kg_per_m3: rho_amb_ref,
            drive_ratio: 1.0,
        },
        pump: WaterPump {
            mdot_ref_kg_per_s: mdot_cool_ref,
            n_ref_rpm: 2200.0,
            p_ref_w: 0.69e3,
        },
        thermostat: Thermostat {
            t_open_k: 355.15,
            t_full_k: 368.15,
            hysteresis_k: 2.0,
            leak_fraction: 0.02,
            tau_wax_s: 10.0,
        },
        wall: exhaust_wall(),
        manifold_to_coolant: false,
    }
}

/// The exhaust manifold wall node of the Deere worked example.
fn exhaust_wall() -> WallNode {
    WallNode {
        c_j_per_k: 5.0e3,
        gas_side: FilmConductance {
            ha_ref_w_per_k: 21.1,
            mdot_ref_kg_per_s: 0.166,
            exponent: 0.8,
        },
        ha_out_w_per_k: 0.75,
        emissivity: 0.6,
        area_out_m2: 0.15,
    }
}

/// The charge air cooler core.
fn cac(g: &WorkingGas) -> HeatExchanger {
    let cp_air = g.cp_j_per_kg_k(298.15, 0.0);
    HeatExchanger::from_design(
        Arrangement::Crossflow { mixed: Side::Cold },
        &DesignPoint {
            eps: 0.6924,
            c_hot_w_per_k: 162.1,
            c_cold_w_per_k: 2428.0,
            mdot_hot_ref_kg_per_s: 0.16003,
            mdot_cold_ref_kg_per_s: 2428.0 / cp_air,
        },
        0.5,
        (0.8, 0.8),
    )
    .unwrap()
}

/// Load torque of the full rig before the step (N m).
pub const LOAD_LOW_N_M: f64 = 700.0;
/// Load torque of the full rig after the step (N m).
pub const LOAD_HIGH_N_M: f64 = 900.0;

/// The full conservation rig: ambient boundary → forward compressor → volume `c` →
/// charge air cooler (a restriction with a coolant-cooled exchanger) → intake volume
/// `im` → cylinder bank → exhaust volume `em` (with a wall) → turbine and an
/// actuator-driven wastegate in parallel to the ambient boundary; one turbocharger
/// shaft with bearing friction; a free crankshaft with friction, accessories and a
/// torque-controlled dynamometer; the thermal network. LiU Diesel 2 machines and
/// cylinder bank near its operating point A (1200 rpm, 100 mg), the Deere thermal
/// network. The held inputs are written; the returned initial state is near point A.
pub fn full_rig(integration: esim_engine::IntegrationSettings) -> (Plant, InitialState) {
    let p = liu();
    let g = m2_gas();
    let tau = std::f64::consts::TAU;
    let mut spec = PlantSpec::new(g);
    spec.boundary("amb", BoundaryKind::Ambient);
    spec.volume("c", p.v_c);
    spec.volume("im", p.v_im);
    spec.volume_wall("em", p.v_em, exhaust_wall());
    spec.compressor("comp", "amb", "c", "tc", liu_compressor(&p));
    spec.restriction("cac", "c", "im", 2.0e-3, 0.8, 0.99);
    spec.restriction_cooler("cac", cac(&g), ColdSide::Coolant, Fouling::default());
    spec.cylinders("cyl", "im", "em", m2_bank(&p, g));
    spec.turbine("turb", "em", "amb", "tc", liu_turbine(&p));
    spec.restriction("wg", "em", "amb", 2.0e-4, 0.8, 0.99);
    spec.restriction_actuator("wg", "wg_act", AreaLaw::LinearThroughZero);
    spec.actuator("wg_act", 0.05, 0.0, 1.0);
    spec.shaft("tc", Shaft::new(3.5e-4, 1.0e-6).unwrap(), 20_000.0);
    spec.crank(
        CrankMode::Free,
        Crankshaft {
            j_kg_m2: 3.0,
            omega_eps_rad_per_s: 2.0,
        },
        Friction::new(
            ChenFlynn::torino_slopes(0.160),
            ViscosityCorrection {
                oil: Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 373.15).unwrap(),
                t_ref_k: 373.15,
                exponent: 0.3,
            },
        ),
        2400.0 * tau / 60.0,
    );
    spec.thermal(thermal_params(&g));
    spec.integration(integration);
    spec.sensor_location("imt", "cac.t_out_k");
    let mut plant = spec.build().unwrap();

    let amb = gp(&g, p.p_amb, p.t_amb, 0.0);
    let held = plant.air.held_mut();
    held.boundaries[0] = amb;
    held.t_amb_k = amb.t_k;
    held.rho_amb_kg_per_m3 = amb.rho_kg_per_m3;
    held.s_fan = 1.0;
    held.load = Load::DynoTorque { j_kg_m2: 2.0 };
    held.load_torque_n_m = LOAD_LOW_N_M;
    held.q_fuel_kg = 100.0e-6;
    held.p_acc_w = 2.0e3;
    held.p_water_pump_w = 0.5e3;
    held.commands[0] = 0.1;
    held.coolers[0].mdot_kg_per_s = 1.0;
    held.coolers[0].cp_j_per_kg_k = 3600.0;

    let initial = InitialState {
        volumes: vec![
            (180.0e3, 340.0, 0.0),
            (175.0e3, 310.0, 0.0),
            (190.0e3, 850.0, 0.6),
        ],
        comp_flows: Vec::new(),
        shaft_omegas: vec![8000.0],
        crank_omega: Some(1200.0 * tau / 60.0),
        crank_phase: Some(0.0),
        actuators: None,
        thermal: Some([365.0, 358.0, 370.0, 357.0, 520.0]),
    };
    (plant, initial)
}
