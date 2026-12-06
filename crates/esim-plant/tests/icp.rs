//! The injection control pressure system: the backward-Euler step solves its own equation,
//! the regulator inverse holds the pressure it was computed for, the relief valve caps
//! the rail when the regulator closes, and the injector driver's fuel follows the true
//! over the measured pressure.

use esim_plant::{IcpError, IcpParams, delivered_fuel_kg};

/// A DT 466-sized system: 0.5 L of oil, 1.2 GPa, 3 cm^3 per pump revolution at 1.2
/// times crank speed, relief at 32 MPa, intensifier ratio 7.1, nozzle opening 28 MPa.
fn params() -> IcpParams {
    IcpParams {
        v_m3: 0.5e-3,
        bulk_modulus_pa: 1.2e9,
        d_pump_m3: 3.0e-6,
        pump_ratio: 1.2,
        p_leak_zero_pa: 2.0e8,
        eta_mech: 0.85,
        a_ipr_m2: 2.0e-6,
        cd: 0.7,
        rho_oil_kg_per_m3: 870.0,
        p_lin_pa: 1.0e5,
        p_relief_pa: 3.2e7,
        p_relief_span_pa: 2.0e6,
        a_relief_m2: 2.0e-6,
        intensification: 7.1,
        vop_pa: 2.8e7,
    }
    .validated()
    .unwrap()
}

const OMEGA: f64 = 2300.0 * std::f64::consts::PI / 30.0;

/// The returned pressure satisfies `p − p0 = Δt β/V (Q_pump − Q_ipr − Q_rel − Q_inj)` at
/// that pressure to rounding.
#[test]
fn step_solves_backward_euler() {
    let p = params();
    let (p0, dt, u, q_inj) = (1.0e7, 1.0e-3, 0.8, 5.0e-5);
    let f = p.step(p0, dt, OMEGA, u, q_inj).unwrap();
    let net = f.q_pump_m3_per_s - f.q_ipr_m3_per_s - f.q_relief_m3_per_s - f.q_inj_m3_per_s;
    let r = f.p_pa - p0 - dt * p.bulk_modulus_pa / p.v_m3 * net;
    assert!(r.abs() < 1e-6 * f.p_pa, "residual {r} Pa at {} Pa", f.p_pa);
    assert!(f.p_pa > p0, "net inflow raises the pressure");
}

/// Held at the duty the inverse gives for 23 MPa, the rail settles at 23 MPa.
#[test]
fn steady_duty_holds_its_pressure() {
    let p = params();
    let q_inj = 7.1 * 0.0096 / 840.0;
    let u = p.steady_duty(2.3e7, OMEGA, q_inj);
    assert!((0.0..1.0).contains(&u), "duty {u}");
    let mut x = 5.0e6;
    for _ in 0..5000 {
        x = p.step(x, 1.0e-3, OMEGA, u, q_inj).unwrap().p_pa;
    }
    assert!((x - 2.3e7).abs() < 1.0, "settled at {x} Pa");
}

/// With the regulator fully closed the relief valve caps the rail inside its span, and
/// the drive power is the geometric delivery times the pressure over the efficiency.
#[test]
fn relief_caps_a_closed_regulator() {
    let p = params();
    let mut x = 2.0e7;
    let mut f = p.step(x, 1.0e-3, OMEGA, 1.0, 0.0).unwrap();
    for _ in 0..5000 {
        f = p.step(x, 1.0e-3, OMEGA, 1.0, 0.0).unwrap();
        x = f.p_pa;
    }
    assert!(
        x > p.p_relief_pa && x < p.p_relief_pa + p.p_relief_span_pa,
        "{x} Pa"
    );
    let geo = p.d_pump_m3 * p.pump_ratio * OMEGA / (2.0 * std::f64::consts::PI);
    assert!((f.p_drive_w - geo * x / p.eta_mech).abs() < 1e-9 * f.p_drive_w);
}

/// A stopped pump with the spill open drains the rail to the sump and no further.
#[test]
fn rail_drains_to_the_sump() {
    let p = params();
    let mut x = 5.0e6;
    for _ in 0..2000 {
        x = p.step(x, 1.0e-3, 0.0, 0.0, 0.0).unwrap().p_pa;
    }
    assert!((0.0..1.0e3).contains(&x), "{x} Pa");
}

/// Fuel scales with the square root of true over measured ICP, and stops below the
/// nozzle opening pressure over the intensifier ratio.
#[test]
fn delivered_fuel_follows_the_pressure_ratio() {
    let p = params();
    let q = 100.0e-6;
    assert_eq!(delivered_fuel_kg(&p, q, 2.3e7, 2.3e7), q);
    let biased = delivered_fuel_kg(&p, q, 2.3e7, 0.9 * 2.3e7);
    assert!((biased / q - (1.0f64 / 0.9).sqrt()).abs() < 1e-12);
    assert_eq!(delivered_fuel_kg(&p, q, 3.9e6, 3.9e6), 0.0);
    assert!(delivered_fuel_kg(&p, q, 4.0e6, 4.0e6) > 0.0);
}

/// A non-finite input is rejected rather than integrated.
#[test]
fn step_rejects_non_finite_input() {
    assert_eq!(
        params().step(1.0e7, 1.0e-3, f64::NAN, 0.5, 0.0),
        Err(IcpError::InvalidInput)
    );
}
