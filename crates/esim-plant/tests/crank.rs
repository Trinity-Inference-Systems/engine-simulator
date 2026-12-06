//! Physics tests of the crankshaft and the load models: the spin-down with the smooth
//! standstill factor, the kinetic-energy closure, the propeller law, the speed-controlled
//! dynamometer, the constant-power load and the injection lag. These are the design
//! document's "Verification: crankshaft and loads" tests M1–M6. J = 1.29 kg m^2 unless
//! stated (K15).

use std::f64::consts::PI;

use esim_plant::{
    CombustionEfficiency, CrankTorques, Crankshaft, CylinderBank, CylinderParams, CylinderWear,
    ExhaustClosure, FuelData, Geometry, IndicatedEfficiency, Load, LoadInputs, PeakPressure,
    Pumping, VolumetricEfficiency, WallHeat,
};
use esim_solve::{OdeSystem, Rk4};
use esim_thermo::{DryAir, Fuel, WorkingGas};

/// Engine inertia (kg m^2), K15.
const J: f64 = 1.29;

/// Deere 4045HF285 displacement (m^3): 4 cylinders, 106 × 127 mm.
const V_D: f64 = 4.0 * PI / 4.0 * 0.106 * 0.106 * 0.127;

/// The CH1.8 working gas, for the bank M6 needs.
fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// Integrate `sys` from `y0` with RK4 at fixed step `h` to `t_end`.
fn integrate(sys: &mut impl OdeSystem, y0: &[f64], t_end: f64, h: f64) -> Vec<f64> {
    let mut y = y0.to_vec();
    let mut rk = Rk4::new(sys.dim());
    let mut t = 0.0;
    let steps = (t_end / h).round() as usize;
    for _ in 0..steps {
        rk.step(sys, t, &mut y, h);
        t += h;
    }
    y
}

/// M1: constant friction torque 50 N·m and nothing else spins the crank down from
/// 100 rad/s. With `s(ω) = tanh(ω/ω_ε)` the deceleration is linear while `s = 1` (to
/// 1e-26 by the end of the first second): ω(1 s) = 100 − 50/1.29 = 61.240310 rad/s.
/// The torque vanishes smoothly at standstill, so the crank stops near 2.58 s and never
/// reverses: ω ≥ −1e-9 after 5 s.
#[test]
fn m1_spin_down() {
    let crank = Crankshaft {
        j_kg_m2: J,
        omega_eps_rad_per_s: 2.0,
    };
    // FMEP chosen so that the friction torque is 50 N·m at s(ω) = 1.
    let fmep = 50.0 * 4.0 * PI / V_D;

    struct SpinDown {
        crank: Crankshaft,
        fmep: f64,
    }
    impl OdeSystem for SpinDown {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let omega = y[0];
            let tq = CrankTorques {
                ind: 0.0,
                fric: self.crank.friction_torque_n_m(V_D, self.fmep, omega),
                acc: 0.0,
                load: 0.0,
            };
            let (dw, _) = self.crank.rate(omega, &tq, 0.0);
            dydt[0] = dw;
        }
    }

    let h: f64 = 1.0e-4;
    let steps = (5.0 / h).round() as usize;
    let i1 = (1.0 / h).round() as usize;
    let i258 = (2.58 / h).round() as usize;
    let mut sys = SpinDown { crank, fmep };
    let mut rk = Rk4::new(1);
    let mut y = [100.0];
    let mut t = 0.0;
    let mut y_min = f64::INFINITY;
    let mut w1 = 0.0;
    let mut w258 = 0.0;
    for i in 0..steps {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
        y_min = y_min.min(y[0]);
        if i + 1 == i1 {
            w1 = y[0];
        }
        if i + 1 == i258 {
            w258 = y[0];
        }
    }
    let w5 = y[0];

    assert!(
        (w1 - 61.240310).abs() < 1.0e-6,
        "M1: ω(1 s) = {w1}, expected 61.240310"
    );
    assert!(
        w258 < 1.5,
        "M1: ω(2.58 s) = {w258}, expected stopped (< 1.5 rad/s)"
    );
    assert!(y_min >= -1.0e-9, "M1: crank reversed, min ω = {y_min}");
    assert!(
        (-1.0e-9..1.0e-6).contains(&w5),
        "M1: ω(5 s) = {w5}, expected stopped in [-1e-9, 1e-6)"
    );
}

/// M2: the kinetic energy ½ J (ω₁² − ω₀²) equals the integrated ledger powers
/// w_ind − w_fric − w_acc − w_load. The run has all four torques nonzero: a constant
/// indicated torque, the smooth friction, the smooth accessory torque and a constant
/// load. The work is a second state of the same RK4 system, so the closure is checked
/// on the integrator's own stages.
#[test]
fn m2_kinetic_energy_closure() {
    let crank = Crankshaft {
        j_kg_m2: J,
        omega_eps_rad_per_s: 2.0,
    };
    let fmep = 50.0 * 4.0 * PI / V_D;
    let p_acc = 2000.0;
    let tq_ind = 350.0;
    let tq_load = 40.0;

    struct CrankRun {
        crank: Crankshaft,
        fmep: f64,
        p_acc: f64,
        tq_ind: f64,
        tq_load: f64,
    }
    impl OdeSystem for CrankRun {
        fn dim(&self) -> usize {
            2
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let omega = y[0];
            let tq = CrankTorques {
                ind: self.tq_ind,
                fric: self.crank.friction_torque_n_m(V_D, self.fmep, omega),
                acc: self.crank.accessory_torque_n_m(self.p_acc, omega),
                load: self.tq_load,
            };
            let (dw, w) = self.crank.rate(omega, &tq, 0.0);
            dydt[0] = dw;
            dydt[1] = w[0] - w[1] - w[2] - w[3];
        }
    }

    let omega0 = 50.0;
    let y = integrate(
        &mut CrankRun {
            crank,
            fmep,
            p_acc,
            tq_ind,
            tq_load,
        },
        &[omega0, 0.0],
        2.0,
        1.0e-4,
    );
    let ke = 0.5 * J * (y[0] * y[0] - omega0 * omega0);
    let rel = (ke - y[1]).abs() / y[1].abs();
    assert!(
        rel < 1.0e-10,
        "M2: ΔKE = {ke}, integrated work = {}, rel {rel:e}",
        y[1]
    );
}

/// M3: the propeller law. k = 373/230.38346² = 0.00702759 N·m s², constant brake torque
/// 200 N·m from rest: ω(t) = ω* tanh(t/τ_p) with ω* = Tq_b/k = 168.698756 rad/s and
/// τ_p = J/(k ω*) = 1.088107 s; ω(1 s) = 122.380307 rad/s, reproduced by RK4 at 1 ms
/// to 1e-8 relative.
#[test]
fn m3_propeller_law() {
    let k = 373.0 / 230.38346f64.powi(2);
    assert!(
        (k - 0.00702759).abs() < 5.0e-9,
        "M3: k = {k}, expected 0.00702759"
    );
    let tq_b = 200.0;
    let omega_star = (tq_b / k).sqrt();
    let tau_p = J / (k * omega_star);
    assert!(
        (omega_star - 168.698755).abs() < 5.0e-7,
        "M3: ω* = {omega_star}, expected 168.698755"
    );
    assert!(
        (tau_p - 1.088107).abs() < 5.0e-7,
        "M3: τ_p = {tau_p}, expected 1.088107"
    );

    let u = LoadInputs {
        omega_set: 0.0,
        tq_cmd_n_m: 0.0,
        p_el_w: 0.0,
        grade_rad: 0.0,
    };

    struct PropRun {
        crank: Crankshaft,
        load: Load,
        u: LoadInputs,
        tq_b: f64,
    }
    impl OdeSystem for PropRun {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let omega = y[0];
            let (tq_load, _) = self.load.torque(omega, 0.0, &self.u, 1.2);
            let tq = CrankTorques {
                ind: self.tq_b,
                fric: 0.0,
                acc: 0.0,
                load: tq_load,
            };
            let (dw, _) = self.crank.rate(omega, &tq, self.load.inertia_kg_m2());
            dydt[0] = dw;
        }
    }

    let prop = || Load::PowerLaw {
        exponent: 3.0,
        tq_ref_n_m: 373.0,
        omega_ref: 230.38346,
        j_kg_m2: 0.0,
    };
    let crank = || Crankshaft {
        j_kg_m2: J,
        omega_eps_rad_per_s: 2.0,
    };

    let y1 = integrate(
        &mut PropRun {
            crank: crank(),
            load: prop(),
            u,
            tq_b,
        },
        &[0.0],
        1.0,
        1.0e-3,
    );
    let rel = (y1[0] - 122.380307).abs() / 122.380307;
    assert!(
        rel < 1.0e-8,
        "M3: ω(1 s) = {}, expected 122.380307, rel {rel:e}",
        y1[0]
    );

    // The analytic solution ω(1) = ω* tanh(1/τ_p).
    let e2t = libm::exp(2.0 / tau_p);
    let w1_analytic = omega_star * (e2t - 1.0) / (e2t + 1.0);
    assert!(
        (y1[0] - w1_analytic).abs() / w1_analytic < 1.0e-8,
        "M3: RK4 ω(1) = {} vs analytic {w1_analytic}",
        y1[0]
    );

    // Long run: ω → ω*.
    let y20 = integrate(
        &mut PropRun {
            crank: crank(),
            load: prop(),
            u: LoadInputs {
                omega_set: 0.0,
                tq_cmd_n_m: 0.0,
                p_el_w: 0.0,
                grade_rad: 0.0,
            },
            tq_b,
        },
        &[0.0],
        20.0,
        1.0e-3,
    );
    assert!(
        (y20[0] - omega_star).abs() / omega_star < 1.0e-9,
        "M3: ω(20 s) = {}, expected ω* = {omega_star}",
        y20[0]
    );
}

/// M4: the speed-controlled dynamometer. With K_p = 20 N·m s/rad, K_i = 100 N·m/rad and
/// no saturation, the closed-loop poles are −7.751938 ± 4.174546 i s⁻¹; a 100 N·m step
/// in the brake torque at ω_set settles to |ω − ω_set| < 1e-6 rad/s within 3 s and
/// Tq_load → Tq_b.
#[test]
fn m4_dynamometer_speed_control() {
    // The poles of J λ² + K_p λ + K_i = 0.
    let (k_p, k_i) = (20.0, 100.0);
    let re = -k_p / (2.0 * J);
    let im = (4.0 * J * k_i - k_p * k_p).sqrt() / (2.0 * J);
    assert!(
        (re + 7.751938).abs() < 5.0e-7,
        "M4: pole real part {re}, expected -7.751938"
    );
    assert!(
        (im - 4.174546).abs() < 5.0e-7,
        "M4: pole imaginary part {im}, expected 4.174546"
    );

    let omega_set = 100.0;
    let tq_b = 100.0;
    let u = LoadInputs {
        omega_set,
        tq_cmd_n_m: 0.0,
        p_el_w: 0.0,
        grade_rad: 0.0,
    };

    struct DynoRun {
        crank: Crankshaft,
        load: Load,
        u: LoadInputs,
        tq_b: f64,
    }
    impl OdeSystem for DynoRun {
        fn dim(&self) -> usize {
            2
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let omega = y[0];
            let xi = y[1];
            let (tq_load, dxi) = self.load.torque(omega, xi, &self.u, 1.2);
            let tq = CrankTorques {
                ind: self.tq_b,
                fric: 0.0,
                acc: 0.0,
                load: tq_load,
            };
            let (dw, _) = self.crank.rate(omega, &tq, self.load.inertia_kg_m2());
            dydt[0] = dw;
            dydt[1] = dxi;
        }
    }

    let dyno = Load::DynoSpeed {
        k_p,
        k_i,
        tau_aw_s: 1.0,
        tq_max_n_m: 1.0e9, // no saturation in practice
        absorbing: false,
        j_kg_m2: 0.0,
    };
    let y = integrate(
        &mut DynoRun {
            crank: Crankshaft {
                j_kg_m2: J,
                omega_eps_rad_per_s: 2.0,
            },
            load: dyno,
            u,
            tq_b,
        },
        &[omega_set, 0.0],
        3.0,
        1.0e-4,
    );
    let dw = (y[0] - omega_set).abs();
    assert!(
        dw < 1.0e-6,
        "M4: |ω − ω_set| = {dw:e} at 3 s, expected < 1e-6"
    );
    // Tq_load → Tq_b: at the settled state Tq_load = K_i ξ with ξ = Tq_b/K_i.
    let (tq_load, _) = dyno.torque(y[0], y[1], &u, 1.2);
    assert!(
        (tq_load - tq_b).abs() < 1.0e-3,
        "M4: Tq_load = {tq_load}, expected {tq_b}"
    );
}

/// M5: the constant electrical power load. P_el = 50 kW at η_gen = 0.95: the steady
/// Tq_load ω = P_el/η_gen = 52 631.58 W above 50 rad/s, within ω_ε²/ω² relative
/// (the smooth standstill factor of the generator torque).
#[test]
fn m5_constant_power() {
    let p_el: f64 = 50.0e3;
    let eta_gen = 0.95;
    let limit = p_el / eta_gen;
    assert!(
        (limit - 52.63158e3).abs() < 5.0,
        "M5: P_el/η_gen = {limit}, expected 52 631.58"
    );
    let load = Load::ConstantPower {
        eta_gen,
        j_kg_m2: 0.0,
    };
    let u = LoadInputs {
        omega_set: 0.0,
        tq_cmd_n_m: 0.0,
        p_el_w: p_el,
        grade_rad: 0.0,
    };
    for omega in [50.0, 100.0, 200.0] {
        let (tq, _) = load.torque(omega, 0.0, &u, 1.2);
        let p = tq * omega;
        let tol = limit * 4.0 / (omega * omega) + 1.0e-9 * limit;
        assert!(
            (p - limit).abs() <= tol,
            "M5: at ω = {omega}: Tq ω = {p}, limit {limit}, tol {tol}"
        );
    }
}

/// M6: the injection lag. A step in the fuel command at 800 rpm with z = 4 reaches
/// 63.2 % of the step after τ_inj = 60/(n z) = 18.75 ms (first-order lag, K16); with
/// the lag disabled the rate is zero.
#[test]
fn m6_injection_lag() {
    let mut params = CylinderParams {
        geometry: Geometry {
            bore_m: 0.106,
            stroke_m: 0.127,
            rod_m: 0.180,
            n_cyl: 4,
            r_c: 19.0,
        },
        fuel: FuelData {
            lhv_j_per_kg: 42.64e6,
            cp_liquid_j_per_kg_k: 2000.0,
            rho_ref_kg_per_m3: 0.853 * 999.0,
            t_rho_ref_k: 288.71,
            beta_per_k: 8.0e-4,
        },
        vol: VolumetricEfficiency {
            c_v: [0.829411, 0.0, 0.0],
            residual_correction: true,
            dt_charge_k: 15.0,
        },
        comb: CombustionEfficiency::Smoke {
            a_c: 0.05,
            b_c: 0.12,
            p: 20.0,
        },
        ind: IndicatedEfficiency {
            c_gamma: [
                1.2997635278144442,
                -0.13097926548408556,
                0.035986986357334015,
            ],
            c_n: [0.9, 0.0, 0.0],
            c_q1: [0.0, 0.0],
            c_q2: [0.0, 0.0, 0.0],
            k_theta_per_deg2: 1.0e-3,
        },
        pump: Pumping {
            c_p0_pa: 0.0,
            c_p1: 1.0,
            c_i: 325.253,
            c_e: 203.912,
        },
        peak: PeakPressure {
            n_c: 1.35,
            x_cv: 0.15,
        },
        exhaust: ExhaustClosure::EnergyBalance(WallHeat {
            ha_ref_w_per_k: 49.5138,
            mdot_ref_kg_per_s: 0.165583,
            exponent: 0.8,
            theta_g: 0.7,
        }),
        lambda_smoke: 1.3,
        omega_eps_rad_per_s: 2.0,
        injection_lag: true,
    };
    let wear = CylinderWear::default();
    let g = gas();

    let bank = CylinderBank::new(params, g).unwrap();
    assert!(
        bank.fuel_rate(100.0e-6, 0.0, 800.0, &wear) > 0.0,
        "M6: rate must be positive with the lag enabled"
    );

    params.injection_lag = false;
    let bank_off = CylinderBank::new(params, g).unwrap();
    assert_eq!(
        bank_off.fuel_rate(100.0e-6, 0.0, 800.0, &wear),
        0.0,
        "M6: rate must be zero with the lag disabled"
    );

    let q_cmd = 100.0e-6;
    let tau: f64 = 60.0 / (800.0 * 4.0);
    assert!(
        (tau - 0.01875).abs() < 1.0e-14,
        "M6: τ_inj = {tau}, expected 18.75 ms"
    );

    struct Lag {
        bank: CylinderBank,
        q_cmd: f64,
        n: f64,
        wear: CylinderWear,
    }
    impl OdeSystem for Lag {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            dydt[0] = self.bank.fuel_rate(self.q_cmd, y[0], self.n, &self.wear);
        }
    }

    let y = integrate(
        &mut Lag {
            bank,
            q_cmd,
            n: 800.0,
            wear,
        },
        &[0.0],
        tau,
        tau / 2000.0,
    );
    let frac = y[0] / q_cmd;
    assert!(
        (frac - 0.632).abs() < 5.0e-4,
        "M6: q(τ)/step = {frac}, expected 63.2 %"
    );
}
