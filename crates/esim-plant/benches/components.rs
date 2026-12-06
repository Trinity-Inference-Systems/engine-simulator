//! Per-call cost of the functions a plant right-hand side calls.
//!
//! Every entry times one right-hand-side evaluation of a component at a fixed,
//! representative operating point and reports nanoseconds per call. The turbomachinery
//! entries use the variable-property isentropic model, the default of the new parameter
//! sets; the table compressor is the LiU beta-line table built from the parametric model;
//! the thermal network runs in the coolant-enthalpy state. Run with `cargo bench`.

use std::hint::black_box;
use std::time::{Duration, Instant};

use esim_flow::Orifice;
use esim_liu::Params;
use esim_plant::turbo::{Causality, CompressorTableData, TableCompressor};
use esim_plant::{
    Arrangement, ChenFlynn, Compressor, CompressorMap, CompressorScale, ControlVolume, Coolant,
    CubicEfficiency, DesignPoint, EllipseCompressor, EllipseParams, Fan, FilmConductance, Fouling,
    Friction, FrictionWear, GasPoint, HeatExchanger, Inlet, IsentropicModel, LedgerPowers,
    MapReference, NozzleTurbine, Side, ThermalInputs, ThermalNetwork, ThermalNetworkParams,
    ThermalState, ThermalWear, Thermostat, Turbine, TurbineEfficiency, TurbineMap, TurbineScale,
    ViscosityCorrection, VolumeState, WallNode, Walther, WaterPump, cool_stream,
    restriction_stream,
};
use esim_solve::OdeSystem;
use esim_thermo::{DryAir, Fuel, WorkingGas};

/// Times `f` over enough calls to fill `target`, then prints nanoseconds per call.
/// Each call's result passes through `black_box`, so nothing is optimised away.
fn measure(name: &str, target: Duration, mut f: impl FnMut() -> f64) {
    // Warm-up: stabilise caches and the loop.
    let mut sink = 0.0;
    for _ in 0..128 {
        sink += black_box(f());
    }
    // Probe the per-call cost to size the timed loop.
    const PROBE: usize = 512;
    let t0 = Instant::now();
    for _ in 0..PROBE {
        sink += black_box(f());
    }
    let per_call = t0.elapsed().as_nanos() as f64 / PROBE as f64;
    let iters = ((target.as_nanos() as f64 / per_call.max(1.0)) as usize).clamp(PROBE, 50_000_000);
    let t0 = Instant::now();
    for _ in 0..iters {
        sink += black_box(f());
    }
    let elapsed = t0.elapsed().as_nanos() as f64;
    println!("{name:42}{:>10.1} ns/call", elapsed / iters as f64);
    black_box(sink);
}

/// The working gas of every entry: dry air burning C H_1.8.
fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// A gas point at (p, T, f), built directly from the gas properties.
fn gas_point(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
    let r_j_per_kg_k = gas.r_j_per_kg_k(f);
    GasPoint {
        p_pa,
        t_k,
        f,
        r_j_per_kg_k,
        cp_j_per_kg_k: gas.cp_j_per_kg_k(t_k, f),
        gamma: gas.gamma(t_k, f),
        h_j_per_kg: gas.h_j_per_kg(t_k, f),
        rho_kg_per_m3: p_pa / (r_j_per_kg_k * t_k),
    }
}

/// The LiU Diesel 2 compressor parameters and map reference.
fn liu_ellipse(p: &Params) -> (EllipseParams, MapReference) {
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
    let reference = MapReference {
        p_ref_pa: c.p_ref,
        t_ref_k: c.t_ref,
        r_map_j_per_kg_k: None,
    };
    (params, reference)
}

/// The LiU beta-line table: 12 speed lines × 21 beta nodes sampled from the parametric
/// model, as in the component tests.
fn liu_table(p: &Params) -> TableCompressor {
    let (params, _) = liu_ellipse(p);
    let m = EllipseCompressor::new(&params).unwrap();
    let omax = params.omega_corr_max_rad_per_s;
    let c_l = m.c_loss_coeff();
    let n_speeds = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1];
    let n_beta = 21;
    let speed_lines: Vec<f64> = n_speeds.iter().map(|&n| n * omax).collect();
    let beta: Vec<f64> = (0..n_beta).map(|j| j as f64 / 20.0).collect();
    let mut w_corr = vec![vec![0.0; n_beta]; n_speeds.len()];
    let mut pi = vec![vec![0.0; n_beta]; n_speeds.len()];
    let mut delta_h = vec![vec![0.0; n_beta]; n_speeds.len()];
    let pi_c0 = m.speed_functions(1.0).pi_c0;
    for (i, &n) in n_speeds.iter().enumerate() {
        let sf = m.speed_functions(n);
        let omega_corr = n * omax;
        for (j, &b) in beta.iter().enumerate() {
            let phi = b * std::f64::consts::FRAC_PI_2;
            let x = libm::pow(phi.sin(), 2.0 / sf.cur);
            let y = libm::pow(phi.cos(), 2.0 / sf.cur);
            let w = sf.w_zs_kg_per_s + x * (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s);
            let pr = sf.pi_ch + y * (sf.pi_zs - sf.pi_ch);
            w_corr[i][j] = w;
            pi[i][j] = pr;
            if omega_corr > 0.0 && w > 0.0 {
                let (e, _) = m.euler_work(w, omega_corr);
                delta_h[i][j] = (1.0 + c_l * omega_corr / w) * e;
            }
        }
    }
    TableCompressor::new(&CompressorTableData {
        speed_lines_rad_per_s: speed_lines,
        beta,
        w_corr,
        pi,
        delta_h,
        omega_corr_max_rad_per_s: omax,
        pi_c0,
        k0: params.k_reverse_0,
        kt: params.k_reverse_t,
        gamma_surge: params.gamma_surge,
        u_cap: params.u_cap,
        w_corr_max: params.w_corr_max_kg_per_s,
        pi_max: params.pi_max,
    })
    .unwrap()
}

/// The Deere charge air cooler design point of the component tests.
fn deere_cac(gas: &WorkingGas) -> HeatExchanger {
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let design = DesignPoint {
        eps: 0.6924,
        c_hot_w_per_k: 162.1,
        c_cold_w_per_k: 2428.0,
        mdot_hot_ref_kg_per_s: 0.16003,
        mdot_cold_ref_kg_per_s: 2428.0 / cp_air,
    };
    HeatExchanger::from_design(
        Arrangement::Crossflow { mixed: Side::Cold },
        &design,
        0.5,
        (0.8, 0.8),
    )
    .unwrap()
}

/// The Deere radiator of the component tests.
fn deere_radiator(gas: &WorkingGas) -> HeatExchanger {
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let mdot_cool_ref = 207.0 / 60000.0 * 1016.0;
    let design = DesignPoint {
        eps: 0.33462,
        c_hot_w_per_k: 12990.0,
        c_cold_w_per_k: 2428.0,
        mdot_hot_ref_kg_per_s: mdot_cool_ref,
        mdot_cold_ref_kg_per_s: 2428.0 / cp_air,
    };
    HeatExchanger::from_design(
        Arrangement::Crossflow { mixed: Side::Hot },
        &design,
        0.15,
        (0.8, 0.8),
    )
    .unwrap()
}

/// The Deere worked thermal network of the component tests, in the coolant-enthalpy
/// state, with the rated inputs.
fn deere_network(gas: &WorkingGas) -> ThermalNetwork {
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let rho_amb_ref = 99000.0 / (gas.r_j_per_kg_k(0.0) * 298.15);
    let params = ThermalNetworkParams {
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
        coolant: Coolant::new(50.0).unwrap(),
        coolant_volume_m3: 17.0e-3,
        coolant_enthalpy_state: true,
        radiator: deere_radiator(gas),
        cp_air_j_per_kg_k: cp_air,
        fan: Fan {
            p_ref_w: 5.2e3,
            n_ref_rpm: 1800.0,
            vdot_ref_m3_per_s: 2.08,
            rho_ref_kg_per_m3: rho_amb_ref,
            drive_ratio: 1.0,
        },
        pump: WaterPump {
            mdot_ref_kg_per_s: 207.0 / 60000.0 * 1016.0,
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
        wall: WallNode {
            c_j_per_k: 5.0e3,
            gas_side: FilmConductance {
                ha_ref_w_per_k: 21.1,
                mdot_ref_kg_per_s: 0.166,
                exponent: 0.8,
            },
            ha_out_w_per_k: 0.75,
            emissivity: 0.6,
            area_out_m2: 0.15,
        },
        manifold_to_coolant: false,
    };
    let mut net = ThermalNetwork::new(&params).unwrap();
    net.set_inputs(&ThermalInputs {
        n_rpm: 2200.0,
        t_amb_k: 298.15,
        rho_amb_kg_per_m3: rho_amb_ref,
        s_fan: 1.0,
        ram_air_m3_per_s: 0.0,
        ledger: LedgerPowers {
            q_wall_w: 32.5e3,
            p_friction_w: 17.67e3,
            p_water_pump_w: 0.69e3,
            q_egr_w: 0.0,
            q_gas_to_wall_w: 2000.0,
            q_cac_to_air_w: 14.3e3,
            p_bearing_friction_w: 0.0,
        },
    });
    net.set_wear(&ThermalWear::default());
    net
}

/// Everything the timed closures need, built once.
struct Setup {
    gas: WorkingGas,
    cv: ControlVolume,
    cv_state: VolumeState,
    orifice: Orifice,
    point_a: GasPoint,
    point_b: GasPoint,
    comp_forward: Compressor,
    comp_backward: Compressor,
    comp_table: Compressor,
    comp_inlet: GasPoint,
    comp_outlet: GasPoint,
    omega_comp: f64,
    mdot_state: f64,
    turb: Turbine,
    turb_inlet: GasPoint,
    turb_outlet: GasPoint,
    omega_turb: f64,
    hx: HeatExchanger,
    cool_upstream: GasPoint,
    cool_mdot: f64,
    cool_cold: Inlet,
    fouling: Fouling,
    thermal: ThermalNetwork,
    thermal_y: [f64; 5],
    thermal_dydt: [f64; 5],
    friction: Friction,
    wear: FrictionWear,
    tg_t_k: f64,
    tg_f: f64,
    tg_u_j_per_kg: f64,
}

fn setup() -> Setup {
    let gas = gas();
    let liu = Params::from_json(include_str!("../../esim-liu/tests/fixtures/ice_param.json"))
        .expect("valid LiU parameter fixture");
    let (ellipse, reference) = liu_ellipse(&liu);
    let map = CompressorMap::Ellipse(EllipseCompressor::new(&ellipse).unwrap());
    let comp_forward = Compressor {
        map: map.clone(),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Forward,
        isentropic: IsentropicModel::VariableProperties,
    };
    let comp_backward = Compressor {
        map,
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 1.5e-3,
            duct_length_m: 0.12,
        },
        isentropic: IsentropicModel::VariableProperties,
    };
    let comp_table = Compressor {
        map: CompressorMap::Table(liu_table(&liu)),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 1.5e-3,
            duct_length_m: 0.12,
        },
        isentropic: IsentropicModel::VariableProperties,
    };
    let comp_inlet = gas_point(&gas, 1.15e5, 310.0, 0.0);
    let comp_outlet = gas_point(&gas, 1.55e5, 350.0, 0.0);

    let nt = NozzleTurbine::new(
        liu.turb.k0[0] / 1000.0,
        liu.turb.k0[1] / 1000.0,
        liu.turb.k1[0],
        liu.turb.k1[1],
        liu.turb.k2[0],
        liu.turb.k2[1],
        liu.turb.k2[2],
        0.99,
    )
    .unwrap();
    let eff = CubicEfficiency::new(0.75, -0.01, 0.0, 0.60, 0.06, 0.0, 1.8).unwrap();
    let turb = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::ZeroEndCubic(eff),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: liu.turb.r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::VariableProperties,
    };
    let turb_inlet = gas_point(&gas, 2.1e5, 820.0, 0.45);
    let turb_outlet = gas_point(&gas, 1.15e5, 640.0, 0.45);

    let hx = deere_cac(&gas);
    let cool_upstream = gas_point(&gas, 2.2e5, 460.0, 0.0);
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let cool_cold = Inlet {
        mdot_kg_per_s: 2428.0 / cp_air,
        c_w_per_k: 2428.0,
        t_k: 305.0,
    };

    let mut thermal = deere_network(&gas);
    let state = ThermalState {
        t_metal_k: 375.0,
        t_coolant_k: 368.0,
        t_oil_k: 380.0,
        t_wax_k: 369.0,
        t_exhaust_wall_k: 520.0,
    };
    let thermal_y = thermal.state_from(&state);
    thermal.commit_step(&thermal_y);
    let thermal_dydt = [0.0; 5];

    let friction = Friction::new(
        ChenFlynn::torino_slopes(0.127),
        ViscosityCorrection {
            oil: Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 373.15).unwrap(),
            t_ref_k: 373.15,
            exponent: 0.3,
        },
    );

    let cv = ControlVolume::new(2.0e-3).unwrap();
    let cv_state = cv.state(&gas, 1.9e5, 520.0, 0.25).unwrap();

    Setup {
        gas,
        cv,
        cv_state,
        orifice: Orifice::new(1.0e-4, 0.85).unwrap(),
        point_a: gas_point(&gas, 1.35e5, 320.0, 0.0),
        point_b: gas_point(&gas, 1.02e5, 300.0, 0.0),
        comp_forward,
        comp_backward,
        comp_table,
        comp_inlet,
        comp_outlet,
        omega_comp: 55000.0 * std::f64::consts::TAU / 60.0,
        mdot_state: 0.28,
        turb,
        turb_inlet,
        turb_outlet,
        omega_turb: 55000.0 * std::f64::consts::TAU / 60.0,
        hx,
        cool_upstream,
        cool_mdot: 0.16,
        cool_cold,
        fouling: Fouling::default(),
        thermal,
        thermal_y,
        thermal_dydt,
        friction,
        wear: FrictionWear::default(),
        tg_t_k: 850.0,
        tg_f: 0.35,
        tg_u_j_per_kg: gas.u_j_per_kg(850.0, 0.35),
    }
}

fn main() {
    let mut s = setup();
    let target = Duration::from_millis(200);

    measure("ControlVolume::point", target, || {
        let r =
            s.cv.point(&s.gas, black_box(&s.cv_state), black_box(500.0))
                .unwrap();
        r.p_pa + r.t_k + r.cp_j_per_kg_k
    });

    measure("restriction_stream", target, || {
        let st = restriction_stream(
            black_box(&s.orifice),
            black_box(&s.point_a),
            black_box(&s.point_b),
        );
        st.mdot_kg_per_s + st.h_j_per_kg
    });

    measure("compressor forward (Ellipse)", target, || {
        let out = s
            .comp_forward
            .evaluate(
                &s.gas,
                black_box(&s.comp_inlet),
                black_box(&s.comp_outlet),
                black_box(s.omega_comp),
                black_box(0.0),
            )
            .unwrap();
        out.power_w + out.torque_n_m + out.point.e_j_per_kg
    });

    measure("compressor backward (Ellipse)", target, || {
        let out = s
            .comp_backward
            .evaluate(
                &s.gas,
                black_box(&s.comp_inlet),
                black_box(&s.comp_outlet),
                black_box(s.omega_comp),
                black_box(s.mdot_state),
            )
            .unwrap();
        out.power_w + out.torque_n_m + out.dmdot_dt_kg_per_s2
    });

    measure("compressor backward (table)", target, || {
        let out = s
            .comp_table
            .evaluate(
                &s.gas,
                black_box(&s.comp_inlet),
                black_box(&s.comp_outlet),
                black_box(s.omega_comp),
                black_box(s.mdot_state),
            )
            .unwrap();
        out.power_w + out.torque_n_m + out.dmdot_dt_kg_per_s2
    });

    measure("nozzle turbine", target, || {
        let out = s
            .turb
            .evaluate(
                &s.gas,
                black_box(&s.turb_inlet),
                black_box(&s.turb_outlet),
                black_box(s.omega_turb),
                black_box(0.0),
            )
            .unwrap();
        out.power_w + out.torque_n_m + out.eta
    });

    measure("cool_stream", target, || {
        let out = cool_stream(
            black_box(&s.hx),
            &s.gas,
            black_box(&s.cool_upstream),
            black_box(s.cool_mdot),
            black_box(&s.cool_cold),
            black_box(&s.fouling),
        );
        out.q_w + out.stream.h_j_per_kg
    });

    measure("thermal network rhs", target, || {
        s.thermal
            .rhs(black_box(0.0), black_box(&s.thermal_y), &mut s.thermal_dydt);
        s.thermal_dydt.iter().sum()
    });

    measure("friction fmep_pa", target, || {
        s.friction.fmep_pa(
            black_box(2200.0),
            black_box(1.7e7),
            black_box(0.0),
            black_box(383.15),
            black_box(&s.wear),
        )
    });

    measure("WorkingGas::cp", target, || {
        s.gas.cp_j_per_kg_k(black_box(s.tg_t_k), black_box(s.tg_f))
    });

    measure("WorkingGas::h", target, || {
        s.gas.h_j_per_kg(black_box(s.tg_t_k), black_box(s.tg_f))
    });

    measure("WorkingGas::u", target, || {
        s.gas.u_j_per_kg(black_box(s.tg_t_k), black_box(s.tg_f))
    });

    measure("WorkingGas::gamma", target, || {
        s.gas.gamma(black_box(s.tg_t_k), black_box(s.tg_f))
    });

    measure("WorkingGas::temperature_from_u", target, || {
        s.gas
            .temperature_from_u(
                black_box(s.tg_u_j_per_kg),
                black_box(s.tg_f),
                black_box(800.0),
            )
            .unwrap()
    });
}
