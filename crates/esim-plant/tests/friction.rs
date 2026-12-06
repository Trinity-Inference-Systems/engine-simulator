//! Physics tests of the oil and friction side: the Walther fit against the Plus-50 II
//! points and the design document's viscosity table, the `nu_100` degradation hook,
//! the Chen–Flynn calibration round trip, the brake-torque bookkeeping, the smooth
//! low-speed floor, and the LiU Diesel 2 polynomial friction variant. These are the
//! design document's "Verification: oil and friction" tests 19–22 and its
//! "Verification: coolant properties and friction variants" tests 25–26.

use std::f64::consts::PI;

use libm::pow;

use esim_liu::{Inputs, Params, evaluate as liu_evaluate};
use esim_plant::{
    ChenFlynn, Friction, FrictionError, FrictionWear, LiuPolynomial, MotoringPoint,
    ViscosityCorrection, Walther, brake_torque_nm, omega_rad_per_s, power_from_mep_w,
};

/// Plus-50 II 15W-40: 128 cSt at 40 °C and 15.6 cSt at 100 °C [src:deere-plus-50-ii-
/// product-specification-sheet p.1].
fn plus50() -> Walther {
    Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 373.15).unwrap()
}

/// The design document's viscosity table for Plus-50 II 15W-40: temperature in °C and
/// kinematic viscosity in cSt.
const TABLE: [(f64, f64); 10] = [
    (-20.0, 13552.0),
    (0.0, 1774.6),
    (20.0, 396.40),
    (40.0, 128.00),
    (60.0, 53.582),
    (80.0, 27.016),
    (90.0, 20.235),
    (100.0, 15.600),
    (110.0, 12.331),
    (120.0, 9.961),
];

/// Design-doc test 19: the Walther fit. The fit reproduces 128 and 15.6 cSt at 40 and
/// 100 °C to 1e-12 relative; the design document's table to 1e-4 relative. The
/// cal/(g K) to J/(kg K) conversion factor is tested against the figure's pure-water
/// anchor of 1.0038 cal/(g K) at 0 °C.
#[test]
fn walther_fit() {
    let oil = plus50();
    // The derived constants of the document.
    assert!(
        (oil.a - 8.21247).abs() < 1.0e-4,
        "A = {} , doc 8.21247",
        oil.a
    );
    assert!(
        (oil.b - 3.16068).abs() < 1.0e-4,
        "B = {} , doc 3.16068",
        oil.b
    );
    // The two fit points, to 1e-12 relative.
    let nu40 = oil.nu_m2_per_s(313.15);
    assert!(
        (nu40 - 128.0e-6).abs() <= 1.0e-12 * 128.0e-6,
        "nu(40 C) = {nu40} m^2/s"
    );
    let nu100 = oil.nu_m2_per_s(373.15);
    assert!(
        (nu100 - 15.6e-6).abs() <= 1.0e-12 * 15.6e-6,
        "nu(100 C) = {nu100} m^2/s"
    );
    // The table, to 1e-4 relative.
    for &(t_c, nu_cst) in &TABLE {
        let nu = oil.nu_m2_per_s(t_c + 273.15) * 1.0e6;
        let rel = (nu - nu_cst).abs() / nu_cst;
        assert!(
            rel < 1.0e-4,
            "nu({} C) = {nu} cSt, table {nu_cst} cSt, rel {rel:e}",
            t_c
        );
    }
    // The conversion factor against the figure's pure-water anchor.
    let water_0c = esim_plant::JOULES_PER_CALORIE_GRAM_KELVIN * 1.0038;
    assert!(
        (water_0c - 4202.7).abs() < 0.05,
        "water cp at 0 C = {water_0c} J/(kg K), expected ~4202.7"
    );
    // Invalid inputs are rejected.
    assert!(Walther::from_two_points(-1.0e-6, 313.15, 15.6e-6, 373.15).is_err());
    assert!(Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 313.15).is_err());
    assert!(Walther::from_two_points(128.0e-6, -1.0, 15.6e-6, 373.15).is_err());
    assert!(
        Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, f64::NAN).is_err(),
        "NaN temperature"
    );
}

/// Design-doc test 20: the viscosity hook. Setting `nu_100` = 15.6e-6 m^2/s via (D3)
/// reproduces the fresh curve to 1e-12; raising it by 10 % raises `nu` at 100 °C by
/// exactly 10 % and keeps the slope `B`.
#[test]
fn viscosity_hook() {
    let oil = plus50();
    // Same nu_100: the fresh curve is reproduced.
    let same = oil.with_nu_100(15.6e-6).unwrap();
    for &(t_c, _) in &TABLE {
        let t = t_c + 273.15;
        let rel = (same.nu_m2_per_s(t) - oil.nu_m2_per_s(t)).abs() / oil.nu_m2_per_s(t);
        assert!(rel <= 1.0e-12, "nu({} C) differs by {rel:e}", t_c);
    }
    // 10 % thicker at 100 °C: exactly 10 % more at 373.15 K, same slope.
    let thicker = oil.with_nu_100(15.6e-6 * 1.1).unwrap();
    let nu100 = thicker.nu_m2_per_s(373.15);
    assert!(
        (nu100 - 15.6e-6 * 1.1).abs() <= 1.0e-12 * 15.6e-6 * 1.1,
        "nu(100 C) = {nu100}, expected {}",
        15.6e-6 * 1.1
    );
    assert_eq!(thicker.b, oil.b);
    // Invalid viscosity is rejected.
    assert!(oil.with_nu_100(-1.0e-6).is_err());
    assert!(oil.with_nu_100(f64::NAN).is_err());
}

/// Design-doc test 21: the friction calibration round trip. Calibrating `a0` on
/// 13 kW at 2200 rpm reproduces 13 kW to 1e-9 at `T_o = T_o,ref`; FMEP rises
/// monotonically with `p_max` and falls with `T_o`; the factor is 1.880 at 40 °C
/// against 100 °C oil (`n_v` = 0.3). The worked example of the document: the Deere
/// 4045TF285 at 13 kW, `a0` = 0.1649 bar, fired FMEP 2.1499 bar at `p_max` = 150 bar,
/// 17.67 kW, 17.0 % of brake plus friction power.
#[test]
fn friction_calibration_round_trip() {
    let model = ChenFlynn::torino_slopes(0.127);
    // The transferred slopes of the document (A37).
    assert_eq!(model.a_p, 0.00584);
    assert!(
        (model.a_c_pa_s_per_m - 14591.0).abs() < 1.0,
        "a_c = {} , doc 14 591",
        model.a_c_pa_s_per_m
    );
    assert!(
        (model.a_cc_pa_s2_per_m2 + 288.15).abs() < 0.1,
        "a_cc = {} , doc -288.15",
        model.a_cc_pa_s2_per_m2
    );
    let viscosity = ViscosityCorrection {
        oil: plus50(),
        t_ref_k: 373.15,
        exponent: 0.3,
    };
    // The viscosity factor at 40 °C against 100 °C oil.
    let factor40 = viscosity.factor(313.15);
    assert!(
        (factor40 - 1.880).abs() < 2.0e-3,
        "factor(40 C) = {factor40}, doc 1.880"
    );
    assert!((viscosity.factor(373.15) - 1.0).abs() < 1.0e-12);

    let mut fr = Friction::new(model, viscosity);
    // The document's motoring point: 13 kW at 2200 rpm, placeholder polytropic
    // p_max,mot = 0.99 bar * 19^1.35 = 52.72 bar, no published PMEP or accessories.
    let p_max_mot = 0.99e5 * pow(19.0, 1.35);
    let point = MotoringPoint {
        n_rpm: 2200.0,
        p_motoring_w: 13.0e3,
        p_accessories_w: 0.0,
        pmep_pa: 0.0,
        p_max_pa: p_max_mot,
        v_d_m3: 4.4830e-3,
    };
    fr.calibrate_a0(&point).unwrap();
    // The document's a0 = 0.1649 bar (rounded to four digits).
    assert!(
        (fr.model().unwrap().a0_pa - 16.49e3).abs() < 30.0,
        "a0 = {} Pa, doc 0.1649 bar",
        fr.model().unwrap().a0_pa
    );
    // Round trip: the calibrated model reproduces 13 kW at T_o = T_o,ref to 1e-9.
    let fmep = fr.fmep_pa(2200.0, p_max_mot, 0.0, 373.15, &FrictionWear::default());
    let p_mot =
        power_from_mep_w(fmep + point.pmep_pa, point.v_d_m3, 2200.0) + point.p_accessories_w;
    assert!(
        (p_mot - 13.0e3).abs() <= 1.0e-9 * 13.0e3,
        "round-trip power = {p_mot} W"
    );
    // FMEP rises monotonically with p_max and falls with T_o.
    let wear = FrictionWear::default();
    let f_low = fr.fmep_pa(2200.0, p_max_mot, 0.0, 373.15, &wear);
    let f_high = fr.fmep_pa(2200.0, 2.0 * p_max_mot, 0.0, 373.15, &wear);
    assert!(f_high > f_low, "FMEP not increasing in p_max");
    let f_cold = fr.fmep_pa(2200.0, p_max_mot, 0.0, 313.15, &wear);
    assert!(f_cold > f_low, "FMEP not decreasing in T_o");
    // The wear hooks act as documented.
    let worn = FrictionWear {
        k_wear: 1.2,
        d_fmep_pa: 5.0e3,
        ..FrictionWear::default()
    };
    let f_worn = fr.fmep_pa(2200.0, p_max_mot, 0.0, 373.15, &worn);
    assert!(
        (f_worn - (1.2 * f_low + 5.0e3)).abs() < 1.0e-9 * f_worn,
        "worn FMEP = {f_worn}"
    );
    // The document's fired point: p_max = 150 bar gives 2.1499 bar, 17.67 kW, and
    // 17.0 % of brake plus friction power.
    let f_fired = fr.fmep_pa(2200.0, 150.0e5, 0.0, 373.15, &wear);
    assert!(
        (f_fired - 2.1499e5).abs() < 100.0,
        "fired FMEP = {} Pa, doc 2.1499 bar",
        f_fired
    );
    let p_fric = power_from_mep_w(f_fired, 4.4830e-3, 2200.0);
    assert!(
        (p_fric - 17.67e3).abs() < 20.0,
        "fired friction power = {p_fric} W, doc 17.67 kW"
    );
    let share = p_fric / (86.0e3 + p_fric);
    assert!(
        (share - 0.170).abs() < 3.0e-3,
        "friction share = {share}, doc 17.0 %"
    );
    // Invalid calibration inputs are rejected.
    let mut bad = Friction::new(model, viscosity);
    let mut point = point;
    point.n_rpm = 0.0;
    assert_eq!(
        bad.calibrate_a0(&point),
        Err(FrictionError::InvalidSpeed(0.0))
    );
    point.n_rpm = 2200.0;
    point.v_d_m3 = -1.0;
    assert!(bad.calibrate_a0(&point).is_err());
    point.v_d_m3 = 4.4830e-3;
    point.p_max_pa = -1.0;
    assert!(bad.calibrate_a0(&point).is_err());
    point.p_max_pa = p_max_mot;
    point.p_motoring_w = f64::NAN;
    assert!(bad.calibrate_a0(&point).is_err());
}

/// Design-doc test 22: the torque bookkeeping. For a speed and load sweep,
/// `P_ind - P_pump - P_fric - sum(P_acc) = T_brake * omega` to rounding.
#[test]
fn torque_bookkeeping() {
    let mut fr = Friction::new(
        ChenFlynn::torino_slopes(0.127),
        ViscosityCorrection {
            oil: plus50(),
            t_ref_k: 373.15,
            exponent: 0.3,
        },
    );
    let point = MotoringPoint {
        n_rpm: 2200.0,
        p_motoring_w: 13.0e3,
        p_accessories_w: 0.0,
        pmep_pa: 0.0,
        p_max_pa: 0.99e5 * pow(19.0, 1.35),
        v_d_m3: 4.4830e-3,
    };
    fr.calibrate_a0(&point).unwrap();
    let wear = FrictionWear::default();
    let v_d = 4.4830e-3;
    let pmep = 30.0e3;
    let sum_t_acc = 400.0; // N*m of accessory torque

    for &n in &[800.0, 1500.0, 2200.0] {
        for &imep in &[0.6e6, 1.2e6, 1.8e6] {
            let p_ind = power_from_mep_w(imep, v_d, n);
            let p_pump = power_from_mep_w(pmep, v_d, n);
            let fmep = fr.fmep_pa(n, 150.0e5, 0.0, 373.15, &wear);
            let p_fric = power_from_mep_w(fmep, v_d, n);
            let t_brake = brake_torque_nm(v_d, imep, pmep, fmep, sum_t_acc);
            let omega = omega_rad_per_s(n);
            let lhs = p_ind - p_pump - p_fric - sum_t_acc * omega;
            let rhs = t_brake * omega;
            assert!(
                (lhs - rhs).abs() <= 1.0e-12 * p_ind.abs(),
                "n = {n}, IMEP = {imep}: {lhs} != {rhs}"
            );
        }
    }
}

/// Design-doc test 25: the low-speed floor (F7). The calibrated `a0` is negative, so
/// the motored polynomial goes negative below about 390 rpm; with the floor set the
/// result is `smax(fmep_raw, fmep_min)`: at the crossing of the raw model with the
/// floor the value is `fmep_min + eps/2` and the slope is continuous across it, the
/// floor holds at zero speed, far above the floor the result is the bare (F3) value,
/// and without the floor the behaviour is unchanged.
#[test]
fn low_speed_floor() {
    let mut model = ChenFlynn::torino_slopes(0.127);
    model.a0_pa = -0.53e5;
    let viscosity = ViscosityCorrection {
        oil: plus50(),
        t_ref_k: 373.15,
        exponent: 0.3,
    };
    let wear = FrictionWear::default();
    let bare = Friction::new(model, viscosity);
    let floored = bare.with_low_speed_floor(2000.0, 500.0).unwrap();
    assert_eq!(bare.low_speed_floor(), None);
    assert_eq!(floored.low_speed_floor(), Some((2000.0, 500.0)));
    let raw = |n: f64| bare.fmep_pa(n, 51.12e5, 0.0, 373.15, &wear);

    // The crossing of the raw model with the floor, by bisection.
    let mut lo = 0.0;
    let mut hi = 1000.0;
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if raw(mid) < 2000.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let n_star = 0.5 * (lo + hi);

    // Value: at the crossing the smooth max sits at fmep_min + eps/2.
    let at = floored.fmep_pa(n_star, 51.12e5, 0.0, 373.15, &wear);
    assert!((at - 2250.0).abs() < 1.0e-6, "crossing value {at}");
    // Slope: continuous across the crossing.
    let h = 1.0e-6;
    let s_lo = (at - floored.fmep_pa(n_star - h, 51.12e5, 0.0, 373.15, &wear)) / h;
    let s_hi = (floored.fmep_pa(n_star + h, 51.12e5, 0.0, 373.15, &wear) - at) / h;
    assert!(
        (s_lo - s_hi).abs() < 1.0e-3 * s_hi.abs() + 1.0e-6,
        "slope jump {s_lo} vs {s_hi}"
    );
    // The floor holds at zero speed, where the raw model is negative.
    assert!(raw(0.0) < 0.0);
    assert!(floored.fmep_pa(0.0, 51.12e5, 0.0, 373.15, &wear) >= 2000.0);
    // Far above the floor the result is the bare (F3) value.
    let high = floored.fmep_pa(2200.0, 155.0e5, 0.0, 373.15, &wear);
    let bare_high = bare.fmep_pa(2200.0, 155.0e5, 0.0, 373.15, &wear);
    assert!(
        (high - bare_high).abs() < 1.0,
        "far above floor {high} vs {bare_high}"
    );
    // Without the floor the model is the bare (F3) polynomial at the viscosity
    // factor of 1 for 100 °C oil.
    let c_m = 2.0 * 0.127 * 2200.0 / 60.0;
    let manual = -0.53e5
        + model.a_p * 155.0e5
        + model.a_c_pa_s_per_m * c_m
        + model.a_cc_pa_s2_per_m2 * c_m * c_m;
    assert!(
        (bare_high - manual).abs() < 1.0e-9 * manual,
        "bare {bare_high} vs manual {manual}"
    );
}

/// Design-doc test 26: the LiU Diesel 2 polynomial friction (F6), the M2
/// reproduction's friction variant. At the four M2 comparison points the variant's
/// FMEP and friction torque equal `esim_liu`'s signals to 1e-12 relative, and so does
/// [`Friction::liu`] of it, whatever the peak pressure and oil temperature; its wear
/// hooks scale and offset the polynomial, and it rejects the Chen–Flynn `a0`
/// calibration.
#[test]
fn liu_polynomial_friction() {
    let p =
        Params::from_json(include_str!("../../esim-liu/tests/fixtures/ice_param.json")).unwrap();
    let variant = LiuPolynomial {
        c_f0_pa: p.c_fric[0],
        c_f1_pa_per_rpm: p.c_fric[1],
        c_f2_pa_per_kg: p.c_fric[2] * 1.0e6,
        c_f3_pa_per_kg_rpm: p.c_fric[3] * 1.0e6,
    };
    // (name, n rpm, u_f mg/cycle, w_tc rad/s, p_c, p_im, p_em Pa) of the M2 points.
    let points = [
        ("D", 800.0, 40.0, 6000.0, 130416.0, 128000.0, 135000.0),
        ("A", 1200.0, 100.0, 8000.0, 180576.0, 175000.0, 190000.0),
        ("B", 1500.0, 150.0, 10000.0, 250800.0, 245000.0, 270000.0),
        ("C", 1800.0, 200.0, 12000.0, 351120.0, 345000.0, 380000.0),
    ];
    for (name, n, u_f, w_tc, p_c, p_im, p_em) in points {
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = liu_evaluate(&[p_c, p_im, p_em, w_tc], &u, n, &p).signals;
        let fmep = variant.fmep_pa(u_f * 1.0e-6, n);
        let m_fric = p.v_d / (4.0 * PI) * fmep;
        assert!(
            (fmep - s.fmep).abs() <= 1.0e-12 * s.fmep,
            "{name}: FMEP {fmep} vs LiU {}",
            s.fmep
        );
        assert!(
            (m_fric - s.m_fric).abs() <= 1.0e-12 * s.m_fric,
            "{name}: M_fric {m_fric} vs LiU {}",
            s.m_fric
        );
        let fr = Friction::liu(variant);
        for (p_max, t_oil) in [(0.0, 300.0), (150.0e5, 373.15)] {
            let f = fr.fmep_pa(n, p_max, u_f * 1.0e-6, t_oil, &FrictionWear::default());
            assert!(
                (f - s.fmep).abs() <= 1.0e-12 * s.fmep,
                "{name}: Friction::liu {f}"
            );
        }
        let worn = FrictionWear {
            k_wear: 1.2,
            d_fmep_pa: 5.0e3,
            ..FrictionWear::default()
        };
        let f_worn = fr.fmep_pa(n, 0.0, u_f * 1.0e-6, 300.0, &worn);
        assert!((f_worn - (1.2 * s.fmep + 5.0e3)).abs() <= 1.0e-9 * f_worn);
    }
    let mut fr = Friction::liu(variant);
    assert!(fr.model().is_none() && fr.liu_polynomial() == Some(&variant));
    let point = MotoringPoint {
        n_rpm: 2200.0,
        p_motoring_w: 30.0e3,
        p_accessories_w: 0.0,
        pmep_pa: 0.0,
        p_max_pa: 50.0e5,
        v_d_m3: p.v_d,
    };
    assert_eq!(fr.calibrate_a0(&point), Err(FrictionError::NotChenFlynn));
}
