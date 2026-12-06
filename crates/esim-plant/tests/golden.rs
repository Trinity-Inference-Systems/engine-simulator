//! Golden-output regression for the right-hand-side functions the component benchmark
//! times. Each test evaluates one function at fixed inputs and compares the f64 bit
//! patterns with the values stored below; the bit patterns were generated from the code
//! before the component-cost optimisations, so the optimisations must keep every result
//! bit-identical.

use esim_flow::Orifice;
use esim_liu::Params;
use esim_plant::turbo::{Causality, TableCompressor};
use esim_plant::{
    Arrangement, ChenFlynn, Compressor, CompressorMap, CompressorRegion, CompressorScale,
    ControlVolume, CubicEfficiency, DesignPoint, EllipseCompressor, EllipseParams, Fan,
    FilmConductance, Fouling, Friction, FrictionWear, GasPoint, HeatExchanger, Inlet,
    IsentropicModel, LedgerPowers, MapReference, NozzleTurbine, Side, ThermalInputs,
    ThermalNetwork, ThermalNetworkParams, ThermalState, ThermalWear, Thermostat, Turbine,
    TurbineEfficiency, TurbineMap, TurbineScale, ViscosityCorrection, WallNode, Walther, WaterPump,
    cool_stream, restriction_stream,
};
use esim_solve::OdeSystem;
use esim_thermo::{DryAir, Fuel, WorkingGas};

// ---------------------------------------------------------------------------
// Stored bit patterns (f64::to_bits), generated from the pre-optimisation code.
// ---------------------------------------------------------------------------

// ControlVolume::point, low state (1.9e5 Pa, 520 K, f = 0.25), guess 500 K.
const CV_LO_P_PA: u64 = 0x4107318000000001;
const CV_LO_T_K: u64 = 0x4080400000000000;
const CV_LO_F: u64 = 0x3fd0000000000000;
const CV_LO_R: u64 = 0x4071ec509f60e518;
const CV_LO_CP: u64 = 0x40907b5c91c12d57;
const CV_LO_GAMMA: u64 = 0x3ff5f94c289e065b;
const CV_LO_H: u64 = 0x4113394e35353694;
const CV_LO_RHO: u64 = 0x3ff462e03a0a4088;
// ControlVolume::point, high state (1.4e5 Pa, 780 K, f = 0.6), guess 700 K.
const CV_HI_P_PA: u64 = 0x410116fffffffffe;
const CV_HI_T_K: u64 = 0x40885ffffffffffd;
const CV_HI_F: u64 = 0x3fe3333333333333;
const CV_HI_R: u64 = 0x4071e66331d9ddac;
const CV_HI_CP: u64 = 0x409207ee645a59d3;
const CV_HI_GAMMA: u64 = 0x3ff54822df81ebee;
const CV_HI_H: u64 = 0x4122a2dd644b2cff;
const CV_HI_RHO: u64 = 0x3fe40df2f144219d;

// restriction_stream, subsonic pair.
const RS_SUB_MDOT: u64 = 0x3f974afb35ce2717;
const RS_SUB_H: u64 = 0x40fa405e85bfd579;
const RS_SUB_F: u64 = 0x0000000000000000;
// restriction_stream, choked pair with burned gas on both sides.
const RS_CH_OK_MDOT: u64 = 0x3f9c78d000d98947;
const RS_CH_OK_H: u64 = 0x41187b7c1f01b59e;
const RS_CH_OK_F: u64 = 0x3fd3333333333333;
// restriction_stream, equal pressures.
const RS_ZERO_MDOT: u64 = 0x0000000000000000;
const RS_ZERO_H: u64 = 0x41070febe5e8149b;
const RS_ZERO_F: u64 = 0x3fb999999999999a;

// Compressor forward (Ellipse, variable properties).
const CF_MDOT: u64 = 0x3fd48f46c1179823;
const CF_H: u64 = 0x40f7cc358c2a9ac1;
const CF_F: u64 = 0x0000000000000000;
const CF_POWER: u64 = 0x40c879ee15afa666;
const CF_SHARE: u64 = 0x3feffffff9afd14d;
const CF_TORQUE: u64 = 0x40016817a2cd7e45;
const CF_DMDOT_DT: u64 = 0x0000000000000000;
const CF_T_OUT: u64 = 0x4075cc08c6c796f7;
const CF_ETA: u64 = 0x3fe6be07e80c41f5;
const CF_PI: u64 = 0x3ff590b21642c859;
const CF_W_CORR: u64 = 0x3fd2a0dcd93a20dc;
const CF_DPI_DW: u64 = 0xc003b99942bc78df;
const CF_E: u64 = 0x40e0f094190e24e9;
const CF_E_PER_SPEED: u64 = 0x4018c86f1ca2e512;
// Compressor backward (Ellipse, variable properties).
const CB_MDOT: u64 = 0x3fd1eb851eb851ec;
const CB_H: u64 = 0x40f7cc358c2a9ac1;
const CB_F: u64 = 0x0000000000000000;
const CB_POWER: u64 = 0x40c7ae04b217b406;
const CB_SHARE: u64 = 0x3feffffff7b09c93;
const CB_TORQUE: u64 = 0x4000d713fbbcf16a;
const CB_DMDOT_DT: u64 = 0x405cd6a75dce9167;
const CB_T_OUT: u64 = 0x4076100ce006b147;
const CB_ETA: u64 = 0x3fe47d3b0e52cafe;
const CB_PI: u64 = 0x3ff6d9625d65e41a;
const CB_W_CORR: u64 = 0x3fd03c95a0ea34f0;
const CB_DPI_DW: u64 = 0xbffdadf65188a544;
const CB_E: u64 = 0x40e2a3ed7c71c929;
const CB_E_PER_SPEED: u64 = 0x401b455a128e74cf;
// Compressor backward (table map).
const CT_MDOT: u64 = 0x3fd1eb851eb851ec;
const CT_H: u64 = 0x40f7cc358c2a9ac1;
const CT_F: u64 = 0x0000000000000000;
const CT_POWER: u64 = 0x40c7ac3dd2f250d7;
const CT_SHARE: u64 = 0x3feffffff7b09c93;
const CT_TORQUE: u64 = 0x4000d5d07eef2299;
const CT_DMDOT_DT: u64 = 0x405cf45d89ae5600;
const CT_T_OUT: u64 = 0x40760fd95f8c418e;
const CT_ETA: u64 = 0x3fe47ec4c116f847;
const CT_PI: u64 = 0x3ff6dab5013b7efa;
const CT_W_CORR: u64 = 0x3fd03c95a0ea34f0;
const CT_DPI_DW: u64 = 0xbffdb102adeb8591;
const CT_E: u64 = 0x40e3fa339542c191;
const CT_E_PER_SPEED: u64 = 0x401d3a19990be580;

// Nozzle turbine.
const TN_MDOT: u64 = 0x3fd592b515755ea6;
const TN_H: u64 = 0x4123db148fd9c425;
const TN_F: u64 = 0x3fdccccccccccccd;
const TN_POWER: u64 = 0x40deb54e047649ae;
const TN_TORQUE: u64 = 0x4015d6a997cb35af;
const TN_ETA: u64 = 0x3fe6bc5f1c2432bd;
const TN_BSR: u64 = 0x3fdf4a68602d4dc2;
const TN_T_OUT: u64 = 0x4087106e60a512a4;

// cool_stream (charge air cooler point).
const CS_MDOT: u64 = 0x3fc47ae147ae147b;
const CS_H: u64 = 0x41012fc38aebb2dd;
const CS_F: u64 = 0x0000000000000000;
const CS_Q: u64 = 0x40d0fdac6e749abf;
// cool_stream at zero flow.
const CS0_H: u64 = 0x410e75f24136cbc2;
const CS0_F: u64 = 0x0000000000000000;

// Thermal network right-hand side (coolant-enthalpy state).
const TH_0: u64 = 0x3fc77817c018942f;
const TH_1: u64 = 0xc0e543fb72e3639e;
const TH_2: u64 = 0x3fb90e398c416cbf;
const TH_3: u64 = 0xbfb999999999999a;
const TH_4: u64 = 0x3fd335d4b81cfebb;

// Friction FMEP, bare and with the low-speed floor.
const FR_BARE: u64 = 0x4107e8c3a556bd25;
const FR_FLOOR: u64 = 0x4104c46a87c1d31f;

// WorkingGas properties at (850 K, 0.35), (400 K, 0.0) and (1400 K, 0.8).
const WG1_CP: u64 = 0x4091eddd2295316d;
const WG1_H: u64 = 0x4124c597bc580564;
const WG1_U: u64 = 0x411aabee6df04760;
const WG1_GAMMA: u64 = 0x3ff5540c305754c7;
const WG1_T_FROM_U: u64 = 0x408a900000000000;
const WG2_CP: u64 = 0x408fbb2e7c077036;
const WG2_H: u64 = 0x4106fdfe11d3992c;
const WG2_U: u64 = 0x40f1f4209bcff419;
const WG2_GAMMA: u64 = 0x3ff64e280f7841ba;
const WG2_T_FROM_U: u64 = 0x4079000000000000;
const WG3_CP: u64 = 0x40947fe8be1c42c7;
const WG3_H: u64 = 0x4135478656e30b5d;
const WG3_U: u64 = 0x412e54df9d7ae718;
const WG3_GAMMA: u64 = 0x3ff476c0b563d9fa;
const WG3_T_FROM_U: u64 = 0x4095e00000000000;

// ---------------------------------------------------------------------------
// Fixed setups, shared by the check tests and the dump.
// ---------------------------------------------------------------------------

/// The working gas of every check: dry air burning C H_1.8.
fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// A gas point at (p, T, f), built directly from the gas properties.
fn gp(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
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

/// The LiU Diesel 2 parameter file.
fn liu() -> Params {
    Params::from_json(include_str!("../../esim-liu/tests/fixtures/ice_param.json")).unwrap()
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

/// The forward-mode compressor at the benchmark operating point.
fn compressor_forward(gas: &WorkingGas) -> (Compressor, GasPoint, GasPoint, f64) {
    let (ellipse, reference) = liu_ellipse(&liu());
    let comp = Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&ellipse).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Forward,
        isentropic: IsentropicModel::VariableProperties,
    };
    (
        comp,
        gp(gas, 1.15e5, 310.0, 0.0),
        gp(gas, 1.55e5, 350.0, 0.0),
        55000.0 * std::f64::consts::TAU / 60.0,
    )
}

/// The backward-mode compressor at the benchmark operating point.
fn compressor_backward(gas: &WorkingGas) -> (Compressor, GasPoint, GasPoint, f64, f64) {
    let (ellipse, reference) = liu_ellipse(&liu());
    let comp = Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&ellipse).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 1.5e-3,
            duct_length_m: 0.12,
        },
        isentropic: IsentropicModel::VariableProperties,
    };
    (
        comp,
        gp(gas, 1.15e5, 310.0, 0.0),
        gp(gas, 1.55e5, 350.0, 0.0),
        55000.0 * std::f64::consts::TAU / 60.0,
        0.28,
    )
}

/// The table-map compressor at the benchmark operating point: the LiU beta-line table
/// sampled from the parametric model.
fn compressor_table(gas: &WorkingGas) -> (Compressor, GasPoint, GasPoint, f64, f64) {
    let p = liu();
    let (ellipse, reference) = liu_ellipse(&p);
    let m = EllipseCompressor::new(&ellipse).unwrap();
    let omax = ellipse.omega_corr_max_rad_per_s;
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
    let table = TableCompressor::new(&esim_plant::CompressorTableData {
        speed_lines_rad_per_s: speed_lines,
        beta,
        w_corr,
        pi,
        delta_h,
        omega_corr_max_rad_per_s: omax,
        pi_c0,
        k0: ellipse.k_reverse_0,
        kt: ellipse.k_reverse_t,
        gamma_surge: ellipse.gamma_surge,
        u_cap: ellipse.u_cap,
        w_corr_max: ellipse.w_corr_max_kg_per_s,
        pi_max: ellipse.pi_max,
    })
    .unwrap();
    let comp = Compressor {
        map: CompressorMap::Table(table),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 1.5e-3,
            duct_length_m: 0.12,
        },
        isentropic: IsentropicModel::VariableProperties,
    };
    (
        comp,
        gp(gas, 1.15e5, 310.0, 0.0),
        gp(gas, 1.55e5, 350.0, 0.0),
        55000.0 * std::f64::consts::TAU / 60.0,
        0.28,
    )
}

/// The nozzle turbine at the benchmark operating point.
fn turbine(gas: &WorkingGas) -> (Turbine, GasPoint, GasPoint, f64) {
    let p = liu();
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
    let eff = CubicEfficiency::new(0.75, -0.01, 0.0, 0.60, 0.06, 0.0, 1.8).unwrap();
    let turb = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::ZeroEndCubic(eff),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: p.turb.r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::VariableProperties,
    };
    (
        turb,
        gp(gas, 2.1e5, 820.0, 0.45),
        gp(gas, 1.15e5, 640.0, 0.45),
        55000.0 * std::f64::consts::TAU / 60.0,
    )
}

/// The Deere charge air cooler of the component tests.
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

/// The Deere worked thermal network in the coolant-enthalpy state, with the rated
/// inputs and the committed thermostat play state of the benchmark setup.
fn deere_network(gas: &WorkingGas) -> (ThermalNetwork, [f64; 5]) {
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let rho_amb_ref = 99000.0 / (gas.r_j_per_kg_k(0.0) * 298.15);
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
    let y = net.state_from(&ThermalState {
        t_metal_k: 375.0,
        t_coolant_k: 368.0,
        t_oil_k: 380.0,
        t_wax_k: 369.0,
        t_exhaust_wall_k: 520.0,
    });
    net.commit_step(&y);
    (net, y)
}

/// The friction model of the benchmark setup.
fn friction() -> Friction {
    Friction::new(
        ChenFlynn::torino_slopes(0.127),
        ViscosityCorrection {
            oil: Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 373.15).unwrap(),
            t_ref_k: 373.15,
            exponent: 0.3,
        },
    )
}

// ---------------------------------------------------------------------------
// Checks.
// ---------------------------------------------------------------------------

/// The control-volume inversion reproduces its bit patterns at a manifold-like and an
/// exhaust-like state.
#[test]
fn golden_control_volume_point() {
    let gas = gas();
    let cv = ControlVolume::new(2.0e-3).unwrap();
    for (s, guess, p_pa, t_k, f, r, cp, gamma, h, rho) in [
        (
            cv.state(&gas, 1.9e5, 520.0, 0.25).unwrap(),
            500.0,
            CV_LO_P_PA,
            CV_LO_T_K,
            CV_LO_F,
            CV_LO_R,
            CV_LO_CP,
            CV_LO_GAMMA,
            CV_LO_H,
            CV_LO_RHO,
        ),
        (
            cv.state(&gas, 1.4e5, 780.0, 0.6).unwrap(),
            700.0,
            CV_HI_P_PA,
            CV_HI_T_K,
            CV_HI_F,
            CV_HI_R,
            CV_HI_CP,
            CV_HI_GAMMA,
            CV_HI_H,
            CV_HI_RHO,
        ),
    ] {
        let pt = cv.point(&gas, &s, guess).unwrap();
        assert_eq!(pt.p_pa.to_bits(), p_pa);
        assert_eq!(pt.t_k.to_bits(), t_k);
        assert_eq!(pt.f.to_bits(), f);
        assert_eq!(pt.r_j_per_kg_k.to_bits(), r);
        assert_eq!(pt.cp_j_per_kg_k.to_bits(), cp);
        assert_eq!(pt.gamma.to_bits(), gamma);
        assert_eq!(pt.h_j_per_kg.to_bits(), h);
        assert_eq!(pt.rho_kg_per_m3.to_bits(), rho);
    }
}

/// The restriction stream reproduces its bit patterns subsonic, choked and at equal
/// pressures.
#[test]
fn golden_restriction_stream() {
    let gas = gas();
    let orifice = Orifice::new(1.0e-4, 0.85).unwrap();
    let a = gp(&gas, 1.35e5, 320.0, 0.0);
    let b = gp(&gas, 1.02e5, 300.0, 0.0);
    let s = restriction_stream(&orifice, &a, &b);
    assert_eq!(s.mdot_kg_per_s.to_bits(), RS_SUB_MDOT);
    assert_eq!(s.h_j_per_kg.to_bits(), RS_SUB_H);
    assert_eq!(s.f.to_bits(), RS_SUB_F);

    let a = gp(&gas, 2.0e5, 600.0, 0.3);
    let b = gp(&gas, 1.0e5, 450.0, 0.1);
    let s = restriction_stream(&orifice, &a, &b);
    assert_eq!(s.mdot_kg_per_s.to_bits(), RS_CH_OK_MDOT);
    assert_eq!(s.h_j_per_kg.to_bits(), RS_CH_OK_H);
    assert_eq!(s.f.to_bits(), RS_CH_OK_F);

    let p = gp(&gas, 1.2e5, 400.0, 0.1);
    let s = restriction_stream(&orifice, &p, &p);
    assert_eq!(s.mdot_kg_per_s.to_bits(), RS_ZERO_MDOT);
    assert_eq!(s.h_j_per_kg.to_bits(), RS_ZERO_H);
    assert_eq!(s.f.to_bits(), RS_ZERO_F);
}

/// The forward-mode parametric compressor reproduces its bit patterns.
#[test]
fn golden_compressor_forward() {
    let gas = gas();
    let (comp, inlet, outlet, omega) = compressor_forward(&gas);
    let out = comp.evaluate(&gas, &inlet, &outlet, omega, 0.0).unwrap();
    assert_eq!(out.stream.mdot_kg_per_s.to_bits(), CF_MDOT);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), CF_H);
    assert_eq!(out.stream.f.to_bits(), CF_F);
    assert_eq!(out.power_w.to_bits(), CF_POWER);
    assert_eq!(out.outlet_power_share.to_bits(), CF_SHARE);
    assert_eq!(out.torque_n_m.to_bits(), CF_TORQUE);
    assert_eq!(out.dmdot_dt_kg_per_s2.to_bits(), CF_DMDOT_DT);
    assert_eq!(out.t_out_k.to_bits(), CF_T_OUT);
    assert_eq!(out.eta_is.to_bits(), CF_ETA);
    assert_eq!(out.point.pi.to_bits(), CF_PI);
    assert_eq!(out.point.w_corr_kg_per_s.to_bits(), CF_W_CORR);
    assert_eq!(out.point.dpi_dw_s_per_kg.to_bits(), CF_DPI_DW);
    assert_eq!(out.point.e_j_per_kg.to_bits(), CF_E);
    assert_eq!(out.point.e_per_speed.to_bits(), CF_E_PER_SPEED);
    assert_eq!(out.point.region, CompressorRegion::Ellipse);
}

/// The backward-mode parametric compressor reproduces its bit patterns.
#[test]
fn golden_compressor_backward() {
    let gas = gas();
    let (comp, inlet, outlet, omega, mdot) = compressor_backward(&gas);
    let out = comp.evaluate(&gas, &inlet, &outlet, omega, mdot).unwrap();
    assert_eq!(out.stream.mdot_kg_per_s.to_bits(), CB_MDOT);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), CB_H);
    assert_eq!(out.stream.f.to_bits(), CB_F);
    assert_eq!(out.power_w.to_bits(), CB_POWER);
    assert_eq!(out.outlet_power_share.to_bits(), CB_SHARE);
    assert_eq!(out.torque_n_m.to_bits(), CB_TORQUE);
    assert_eq!(out.dmdot_dt_kg_per_s2.to_bits(), CB_DMDOT_DT);
    assert_eq!(out.t_out_k.to_bits(), CB_T_OUT);
    assert_eq!(out.eta_is.to_bits(), CB_ETA);
    assert_eq!(out.point.pi.to_bits(), CB_PI);
    assert_eq!(out.point.w_corr_kg_per_s.to_bits(), CB_W_CORR);
    assert_eq!(out.point.dpi_dw_s_per_kg.to_bits(), CB_DPI_DW);
    assert_eq!(out.point.e_j_per_kg.to_bits(), CB_E);
    assert_eq!(out.point.e_per_speed.to_bits(), CB_E_PER_SPEED);
    assert_eq!(out.point.region, CompressorRegion::Ellipse);
}

/// The table compressor reproduces its bit patterns.
#[test]
fn golden_table_compressor() {
    let gas = gas();
    let (comp, inlet, outlet, omega, mdot) = compressor_table(&gas);
    let out = comp.evaluate(&gas, &inlet, &outlet, omega, mdot).unwrap();
    assert_eq!(out.stream.mdot_kg_per_s.to_bits(), CT_MDOT);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), CT_H);
    assert_eq!(out.stream.f.to_bits(), CT_F);
    assert_eq!(out.power_w.to_bits(), CT_POWER);
    assert_eq!(out.outlet_power_share.to_bits(), CT_SHARE);
    assert_eq!(out.torque_n_m.to_bits(), CT_TORQUE);
    assert_eq!(out.dmdot_dt_kg_per_s2.to_bits(), CT_DMDOT_DT);
    assert_eq!(out.t_out_k.to_bits(), CT_T_OUT);
    assert_eq!(out.eta_is.to_bits(), CT_ETA);
    assert_eq!(out.point.pi.to_bits(), CT_PI);
    assert_eq!(out.point.w_corr_kg_per_s.to_bits(), CT_W_CORR);
    assert_eq!(out.point.dpi_dw_s_per_kg.to_bits(), CT_DPI_DW);
    assert_eq!(out.point.e_j_per_kg.to_bits(), CT_E);
    assert_eq!(out.point.e_per_speed.to_bits(), CT_E_PER_SPEED);
    assert_eq!(out.point.region, CompressorRegion::Ellipse);
}

/// The nozzle turbine reproduces its bit patterns.
#[test]
fn golden_nozzle_turbine() {
    let gas = gas();
    let (turb, inlet, outlet, omega) = turbine(&gas);
    let out = turb.evaluate(&gas, &inlet, &outlet, omega, 0.0).unwrap();
    assert_eq!(out.stream.mdot_kg_per_s.to_bits(), TN_MDOT);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), TN_H);
    assert_eq!(out.stream.f.to_bits(), TN_F);
    assert_eq!(out.power_w.to_bits(), TN_POWER);
    assert_eq!(out.torque_n_m.to_bits(), TN_TORQUE);
    assert_eq!(out.eta.to_bits(), TN_ETA);
    assert_eq!(out.bsr.to_bits(), TN_BSR);
    assert_eq!(out.t_out_k.to_bits(), TN_T_OUT);
}

/// The cooler duty reproduces its bit patterns at the charge-air-cooler point and at
/// zero flow.
#[test]
fn golden_cool_stream() {
    let gas = gas();
    let hx = deere_cac(&gas);
    let cp_air = gas.cp_j_per_kg_k(298.15, 0.0);
    let upstream = gp(&gas, 2.2e5, 460.0, 0.0);
    let cold = Inlet {
        mdot_kg_per_s: 2428.0 / cp_air,
        c_w_per_k: 2428.0,
        t_k: 305.0,
    };
    let fouling = Fouling::default();
    let out = cool_stream(&hx, &gas, &upstream, 0.16, &cold, &fouling);
    assert_eq!(out.stream.mdot_kg_per_s.to_bits(), CS_MDOT);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), CS_H);
    assert_eq!(out.stream.f.to_bits(), CS_F);
    assert_eq!(out.q_w.to_bits(), CS_Q);

    let out = cool_stream(&hx, &gas, &upstream, 0.0, &cold, &fouling);
    assert_eq!(out.stream.mdot_kg_per_s, 0.0);
    assert_eq!(out.stream.h_j_per_kg.to_bits(), CS0_H);
    assert_eq!(out.stream.f.to_bits(), CS0_F);
    assert_eq!(out.q_w, 0.0);
}

/// The thermal network right-hand side reproduces its bit patterns in the
/// coolant-enthalpy state.
#[test]
fn golden_thermal_rhs() {
    let gas = gas();
    let (mut net, y) = deere_network(&gas);
    let mut dydt = [0.0; 5];
    net.rhs(0.0, &y, &mut dydt);
    let bits = dydt.map(f64::to_bits);
    assert_eq!(
        bits,
        [TH_0, TH_1, TH_2, TH_3, TH_4],
        "got: [{:#018x}, {:#018x}, {:#018x}, {:#018x}, {:#018x}]",
        bits[0],
        bits[1],
        bits[2],
        bits[3],
        bits[4]
    );
}

/// The friction FMEP reproduces its bit patterns bare and with the low-speed floor.
#[test]
fn golden_friction_fmep() {
    let fr = friction();
    let wear = FrictionWear::default();
    assert_eq!(
        fr.fmep_pa(2200.0, 1.7e7, 0.0, 383.15, &wear).to_bits(),
        FR_BARE
    );
    let fr = fr.with_low_speed_floor(5.0e4, 1.0e4).unwrap();
    assert_eq!(
        fr.fmep_pa(300.0, 1.7e7, 0.0, 333.15, &wear).to_bits(),
        FR_FLOOR
    );
}

/// The working-gas properties reproduce their bit patterns at three (T, f) points,
/// including the temperature inversion from internal energy.
#[test]
fn golden_working_gas() {
    let gas = gas();
    for ((t_k, f), cp, h, u, gamma, t_from_u) in [
        ((850.0, 0.35), WG1_CP, WG1_H, WG1_U, WG1_GAMMA, WG1_T_FROM_U),
        ((400.0, 0.0), WG2_CP, WG2_H, WG2_U, WG2_GAMMA, WG2_T_FROM_U),
        ((1400.0, 0.8), WG3_CP, WG3_H, WG3_U, WG3_GAMMA, WG3_T_FROM_U),
    ] {
        assert_eq!(gas.cp_j_per_kg_k(t_k, f).to_bits(), cp);
        assert_eq!(gas.h_j_per_kg(t_k, f).to_bits(), h);
        assert_eq!(gas.u_j_per_kg(t_k, f).to_bits(), u);
        assert_eq!(gas.gamma(t_k, f).to_bits(), gamma);
        let u_j_per_kg = gas.u_j_per_kg(t_k, f);
        assert_eq!(
            gas.temperature_from_u(u_j_per_kg, f, 600.0)
                .unwrap()
                .to_bits(),
            t_from_u
        );
    }
}
