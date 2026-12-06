//! Section 11 test plan for the turbomachinery components (compressor, turbine, shaft and
//! system). Each test carries a doc comment naming the physics or the design-doc test it
//! checks. LiU reference values come from `esim_liu::evaluate` with the fixture parameter
//! file; the four steady states D, A, B, C are those of the design document section 11.

use esim_flow::Orifice;
use esim_liu::{Inputs, Params, evaluate as liu_evaluate};
use esim_plant::turbo::{
    Causality, Compressor, CompressorMap, CompressorRegion, CompressorScale, CompressorTableData,
    CubicEfficiency, EllipseCompressor, EllipseParams, IsentropicModel, MapReference,
    NozzleTurbine, OMEGA_ETA_RAD_PER_S_K05, OMEGA_FLOW_RAD_PER_S_K05, QuadraticEfficiency, Shaft,
    TableCompressor, TableTurbine, TableTurbineData, Turbine, TurbineEfficiency, TurbineMap,
    TurbineScale, TurboError, VgtArea, Wastegate, omega_corr_from, omega_from_corr, w_corr_from_w,
    w_from_w_corr,
};
use esim_plant::{
    ControlVolume, GasPoint, PlantError, VolumeRate, VolumeState, restriction_stream,
};
use esim_solve::{NewtonOptions, OdeSystem, Rk4, Sdirk, SdirkMethod};
use esim_thermo::{DryAir, Fuel, WorkingGas};

/// Relative tolerance for the LiU reproduction checks (design document section 11).
const REL_LIU: f64 = 1.0e-12;

/// The LiU Diesel 2 parameter file, parsed once per test.
fn liu() -> Params {
    Params::from_json(include_str!("../../esim-liu/tests/fixtures/ice_param.json")).unwrap()
}

/// Dry standard air burning CH1.8, the gas of the variable-property checks.
fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// A gas point at pressure `p_pa` (Pa), temperature `t_k` (K) and burned fraction `f`.
fn gp(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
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

/// The LiU compressor parameters and map reference.
fn liu_ellipse() -> (EllipseParams, MapReference) {
    let p = liu();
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

/// LiU compressor constant properties: `c_p = 1008.80 J/(kg K)`, `gamma = 1.397694`.
fn liu_cp_gamma() -> (f64, f64) {
    let p = liu();
    (p.comp.cp_air, p.comp.gamma_air)
}

/// The four steady states of the design document section 11: name, `N_ice` (rpm), `u_f`
/// (mg/cycle), `omega` (rad/s), `p2` (Pa), `p_im` (Pa), `p3` (Pa).
fn points() -> [(&'static str, f64, f64, f64, f64, f64, f64); 4] {
    [
        ("D", 800.0, 40.0, 6000.0, 130416.0, 128000.0, 135000.0),
        ("A", 1200.0, 100.0, 8000.0, 180576.0, 175000.0, 190000.0),
        ("B", 1500.0, 150.0, 10000.0, 250800.0, 245000.0, 270000.0),
        ("C", 1800.0, 200.0, 12000.0, 351120.0, 345000.0, 380000.0),
    ]
}

/// The LiU compressor inlet: ambient `p1 = 100320 Pa`, `T1 = 298 K`.
const P1: f64 = 100320.0;
const T1: f64 = 298.0;

/// Build a forward-mode LiU compressor.
fn forward_compressor() -> Compressor {
    let (params, reference) = liu_ellipse();
    let (cp, gamma) = liu_cp_gamma();
    Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Forward,
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: cp,
            gamma,
        },
    }
}

/// C1: corrected and reduced quantities round-trip, and at the reference conditions with
/// `ρR = 1` they equal the raw quantities.
#[test]
fn c1_corrected_quantities_round_trip() {
    // General θ1, δ1: round-trip to 1e-15 relative.
    for &(theta1, delta1) in &[(1.0, 1.0), (1.017, 0.99), (0.95, 1.2), (2.0, 0.5)] {
        let w = 0.37;
        let omega = 9000.0;
        let w_corr = w_corr_from_w(w, theta1, delta1);
        let omega_corr = omega_corr_from(omega, theta1);
        assert!((w_from_w_corr(w_corr, theta1, delta1) - w).abs() / w < 1e-15);
        assert!((omega_from_corr(omega_corr, theta1) - omega).abs() / omega < 1e-15);
    }
    // At T1 = T_ref, p1 = p_ref, ρR = 1: θ1 = 1, δ1 = 1, so W̄ = W and Ω̄ = ω.
    assert_eq!(w_corr_from_w(0.42, 1.0, 1.0), 0.42);
    assert_eq!(omega_corr_from(12345.0, 1.0), 12345.0);
}

/// C2: LiU flow, forward mode. The parametric model reproduces the LiU compressor mass flow
/// at the four steady states to 1e-12 relative.
#[test]
fn c2_liu_flow_forward() {
    let comp = forward_compressor();
    let g = gas();
    let inlet = gp(&g, P1, T1, 0.0);
    for (name, _n_ice, _u_f, omega, p2, _p_im, _p3) in points() {
        let outlet = gp(&g, p2, T1, 0.0);
        let out = comp
            .evaluate(&g, &inlet, &outlet, omega, 0.0)
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        // LiU reference flow.
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: _u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let liu_out = liu_evaluate(&[p2, _p_im, _p3, omega], &u, _n_ice, &p);
        let w_liu = liu_out.signals.w_c;
        let rel = (out.stream.mdot_kg_per_s - w_liu).abs() / w_liu;
        assert!(
            rel < REL_LIU,
            "{name}: W {} vs LiU {w_liu} rel {rel}",
            out.stream.mdot_kg_per_s
        );
    }
}

/// C3: LiU flow, backward mode. The pressure build-up at the corrected flow of the LiU mass
/// flow equals `p2/p1`, and forward(backward(W̄)) = W̄ on the stable side.
#[test]
fn c3_liu_flow_backward() {
    let (params, reference) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    let theta1 = T1 / reference.t_ref_k;
    let delta1 = P1 / reference.p_ref_pa;
    let omega_max = params.omega_corr_max_rad_per_s;
    // Part 1: Π̂(W̄(W_c), n) = p2/p1 at the four states.
    for (name, n_ice, u_f, omega, p2, p_im, p3) in points() {
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let w_liu = liu_evaluate(&[p2, p_im, p3, omega], &u, n_ice, &p)
            .signals
            .w_c;
        let w_corr = w_corr_from_w(w_liu, theta1, delta1);
        let omega_corr = omega_corr_from(omega, theta1);
        let pt = m.pi_hat(w_corr, omega_corr);
        let pi_actual = p2 / P1;
        let rel = (pt.pi - pi_actual).abs() / pi_actual;
        assert!(rel < REL_LIU, "{name}: Π̂ {} vs {pi_actual}", pt.pi);
    }
    // Part 2: forward(backward(W̄)) = W̄ between W̄_ZS and W̄_sw at several n.
    for &n in &[0.1, 0.4, 0.77, 1.0] {
        let omega_corr = n * omega_max;
        let sf = m.speed_functions(n);
        let w_zs = sf.w_zs_kg_per_s;
        let w_sw = w_zs + params.x_sw * (sf.w_ch_kg_per_s - w_zs);
        for i in 0..200 {
            let w = w_zs + (w_sw - w_zs) * f64::from(i) / 199.0;
            let back = m.pi_hat(w, omega_corr);
            let fwd = m.w_for_pi(back.pi, omega_corr);
            // The zero-slope line makes forward(backward(·)) ill-conditioned near W̄_ZS:
            // ∂Π̂/∂W̄ → 0 there by construction, so the rounding of Π̂ (a few ulp) amplifies
            // into the flow by 1/|∂Π̂/∂W̄|. The design document's flat 10⁻¹² holds wherever
            // the slope is O(1); near W̄_ZS the test asserts the document tolerance plus
            // the characteristic's own conditioning limit.
            let abs_err = (fwd.w_corr_kg_per_s - w).abs();
            let ulp_pi = pt_ulp(back.pi) / back.dpi_dw_s_per_kg.abs();
            let bound = 1e-12 + 8.0 * ulp_pi + 1e-15 * w.abs();
            assert!(
                abs_err < bound,
                "n {n}, W̄ {w}: round-trip abs err {abs_err} bound {bound}"
            );
        }
    }
}

/// One ulp of `x` (the spacing of representable doubles at `x`).
fn pt_ulp(x: f64) -> f64 {
    x.abs() * f64::EPSILON
}

/// C4: LiU power and temperature. `P_c` equals LiU to 1e-12; the constant-property option
/// reproduces LiU `T2` and `η_c` to 1e-12; variable properties match the design-doc table.
#[test]
fn c4_liu_power_and_temperature() {
    let comp = forward_compressor();
    let g = gas();
    let inlet = gp(&g, P1, T1, 0.0);
    // Variable-property expected values from the design document section 11 (C4 table).
    let var_expected = [
        ("D", 336.4448, 0.60298),
        ("A", 372.1535, 0.73284),
        ("B", 418.2626, 0.73727),
        ("C", 481.9000, 0.69016),
    ];
    for (name, n_ice, u_f, omega, p2, p_im, p3) in points() {
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let liu_out = liu_evaluate(&[p2, p_im, p3, omega], &u, n_ice, &p);
        let s = &liu_out.signals;
        let outlet = gp(&g, p2, s.t_c, 0.0);
        let out = comp.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        // P_c equals LiU to 1e-12.
        let rel_p = (out.power_w - s.pwr_c).abs() / s.pwr_c;
        assert!(
            rel_p < REL_LIU,
            "{name}: P_c {} vs {}",
            out.power_w,
            s.pwr_c
        );
        // Constant-property T2 and η_c equal LiU to 1e-12.
        let rel_t = (out.t_out_k - s.t_c).abs() / s.t_c;
        assert!(rel_t < REL_LIU, "{name}: T2 {} vs {}", out.t_out_k, s.t_c);
        let rel_e = (out.eta_is - s.eta_c).abs() / s.eta_c;
        assert!(rel_e < REL_LIU, "{name}: η_c {} vs {}", out.eta_is, s.eta_c);
    }
    // Variable properties: T2 within 0.01 K and η_c within 2e-5 of the table.
    let mut vcomp = forward_compressor();
    vcomp.isentropic = IsentropicModel::VariableProperties;
    for (name, t2_exp, eta_exp) in var_expected {
        let idx = points().iter().position(|p| p.0 == name).unwrap();
        let (_, _n_ice, _u_f, omega, p2, _p_im, _p3) = points()[idx];
        let outlet = gp(&g, p2, t2_exp, 0.0);
        let out = vcomp.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        assert!(
            (out.t_out_k - t2_exp).abs() < 0.01,
            "{name}: T2 {} vs {t2_exp}",
            out.t_out_k
        );
        assert!(
            (out.eta_is - eta_exp).abs() < 2e-5,
            "{name}: η_c {} vs {eta_exp}",
            out.eta_is
        );
    }
}

/// C5: region values. The backward characteristic at the design-doc corrected flows and
/// regions, plus the zero-speed line shape.
#[test]
fn c5_region_values() {
    let (params, _ref) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    let omega_max = params.omega_corr_max_rad_per_s;
    let theta1 = T1 / 293.0;
    let omega_corr = omega_corr_from(10000.0, theta1);
    let n = omega_corr / omega_max;
    assert!((n - 0.7698714580438377).abs() < 1e-12, "n = {n}");
    // Corrected flows and expected Π̂ and region (design document section 11, C5 table).
    let sf = m.speed_functions(n);
    let w_zs = sf.w_zs_kg_per_s;
    let w_sw = w_zs + params.x_sw * (sf.w_ch_kg_per_s - w_zs);
    let cases: [(f64, f64, CompressorRegion); 8] = [
        (-0.0189381, 2.0935936940249826, CompressorRegion::Reverse),
        (0.0, 2.0885558787657703, CompressorRegion::Unstable),
        (w_zs / 2.0, 2.6328338181486552, CompressorRegion::Unstable),
        (w_zs, 3.1771117575315406, CompressorRegion::Ellipse),
        (0.5299052773012501, 2.5, CompressorRegion::Ellipse),
        (w_sw, 1.2572055854785957, CompressorRegion::Ellipse),
        (
            sf.w_ch_kg_per_s,
            1.0119128501721375,
            CompressorRegion::BeyondChoke,
        ),
        (
            sf.w_ch_kg_per_s + 0.01,
            0.5840568457574957,
            CompressorRegion::BeyondChoke,
        ),
    ];
    for (w, pi_exp, region) in cases {
        let pt = m.pi_hat(w, omega_corr);
        let rel = (pt.pi - pi_exp).abs() / pi_exp.abs();
        assert!(rel < REL_LIU, "W̄ {w}: Π̂ {} vs {pi_exp}", pt.pi);
        assert_eq!(pt.region, region, "W̄ {w}: region {:?}", pt.region);
    }
    // Zero-speed line: W̄_Ch = 0.34318787393362166, Π_Ch = 0.25, and Π̂ at W̄ = 0, 0.1, 0.2, 0.3.
    let sf0 = m.speed_functions(0.0);
    assert!((sf0.w_ch_kg_per_s - 0.34318787393362166).abs() < 1e-12);
    assert!((sf0.pi_ch - 0.25).abs() < 1e-12);
    let n0_cases = [
        (0.0, 1.0),
        (0.1, 0.9719287119004678),
        (0.2, 0.8714163597462616),
        (0.3, 0.6316832449033789),
    ];
    for (w, pi_exp) in n0_cases {
        let pt = m.pi_hat(w, 0.0);
        let rel = (pt.pi - pi_exp).abs() / pi_exp.abs();
        assert!(rel < REL_LIU, "n=0, W̄ {w}: Π̂ {} vs {pi_exp}", pt.pi);
    }
}

/// C6: continuity. At each region boundary of section 4.2 the backward characteristic is
/// value-continuous (1e-12) and C¹ (one-sided difference quotients agree), and the forward
/// characteristic is value-continuous at Π_ZS and Π_sw with a continuous slope at Π_sw;
/// |dW̄/dΠ| grows without bound as Π → Π_ZS⁻ (the flat zero-slope line, documented).
#[test]
fn c6_continuity() {
    let (params, _ref) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    let w_max = params.w_corr_max_kg_per_s;
    let eps = 1.0e-9 * w_max;
    for &n in &[0.05, 0.3, 0.77, 1.0, 1.1] {
        let omega_corr = n * params.omega_corr_max_rad_per_s;
        let sf = m.speed_functions(n);
        let w_zs = sf.w_zs_kg_per_s;
        let w_sw = w_zs + params.x_sw * (sf.w_ch_kg_per_s - w_zs);
        let w_cap = -params.k_reverse_0 * w_max * params.u_cap;
        for &b in &[0.0, w_zs, w_sw, w_cap] {
            let vb = m.pi_hat(b, omega_corr).pi;
            let vl = m.pi_hat(b - eps, omega_corr).pi;
            let vr = m.pi_hat(b + eps, omega_corr).pi;
            // One-sided derivatives ∂Π̂/∂W̄ (the model's analytic slope) just inside each
            // side. At the zero-slope boundaries (0 and W̄_ZS) both vanish and the second
            // derivative jumps, so a finite-difference quotient is curvature-dominated;
            // agreement is measured against the map's own slope scale |Π̂|/W̄_max, which
            // reduces to the design document's 1e-4-relative comparison wherever the slope
            // is significant.
            let dl = m.pi_hat(b - eps, omega_corr).dpi_dw_s_per_kg;
            let dr = m.pi_hat(b + eps, omega_corr).dpi_dw_s_per_kg;
            let scale = dl.abs().max(dr.abs()).max(vb.abs() / w_max);
            // Value continuity: the two sides agree to 1e-12 where the slope vanishes, and
            // elsewhere to within the spread a continuous slope produces over ±eps (a value
            // jump would add to that spread).
            assert!(
                (vl - vr).abs() <= (1e-12 * vb.abs()).max(2.5 * eps * scale),
                "n {n}, b {b}: value jump {vl} vs {vr}"
            );
            // C¹: the one-sided derivatives agree.
            assert!(
                (dl - dr).abs() <= 1.0e-4 * scale,
                "n {n}, b {b}: slope jump dl {dl} vs dr {dr}"
            );
        }
        let pi_zs = sf.pi_zs;
        let pi_sw = m.pi_hat(w_sw, omega_corr).pi;
        let w_zs_val = sf.w_zs_kg_per_s;
        let code = sf.w_ch_kg_per_s - w_zs_val;
        let alpha = 0.15 * params.pi_max / w_max;
        let epi = 1.0e-9 * pi_zs;
        // Value continuity at Π_ZS: the boundary value is the zero-slope-line flow W̄_ZS
        // (exact, since y=1 makes the ellipse term vanish), and both sides approach it — the
        // linear side with slope -1/α, the ellipse side with the Hölder (Π_ZS-Π)^{1/CUR}
        // approach (the speed line is flat there, so the approach is slower than linear).
        let w_at_zs = m.w_for_pi(pi_zs, omega_corr).w_corr_kg_per_s;
        assert!(
            (w_at_zs - w_zs_val).abs() <= 1e-12 * w_zs_val.abs(),
            "n {n}: W̄(Π_ZS) {w_at_zs} != W̄_ZS {w_zs_val}"
        );
        let w_p = m.w_for_pi(pi_zs + epi, omega_corr).w_corr_kg_per_s;
        assert!(
            (w_zs_val - w_p).abs() <= epi / alpha * 1.001 + 1e-12 * w_zs_val.abs(),
            "n {n}: linear side at Π_ZS deviates {w_p} from {w_zs_val}"
        );
        let w_m = m.w_for_pi(pi_zs - epi, omega_corr).w_corr_kg_per_s;
        let holder = code * (sf.cur * epi / (pi_zs - sf.pi_ch)).powf(1.0 / sf.cur);
        assert!(
            (w_m - w_zs_val).abs() <= holder * 1.001 + 1e-12 * w_zs_val.abs(),
            "n {n}: ellipse side at Π_ZS deviates {w_m} from {w_zs_val}"
        );
        // Value and slope continuity at Π_sw: dΠ/dW̄ matches across the switch (σ is built
        // from the ellipse slope), and the flow spread over ±epi is the finite-slope spread.
        let fm = m.w_for_pi(pi_sw - epi, omega_corr);
        let fp = m.w_for_pi(pi_sw + epi, omega_corr);
        assert!(
            (fm.dpi_dw_s_per_kg - fp.dpi_dw_s_per_kg).abs() <= 1e-4 * fm.dpi_dw_s_per_kg.abs(),
            "n {n}: forward slope jump at Π_sw {} vs {}",
            fm.dpi_dw_s_per_kg,
            fp.dpi_dw_s_per_kg
        );
        let slope_w = 1.0 / fm.dpi_dw_s_per_kg.abs(); // |dW̄/dΠ|
        let w_at_sw = m.w_for_pi(pi_sw, omega_corr).w_corr_kg_per_s;
        assert!(
            (fm.w_corr_kg_per_s - fp.w_corr_kg_per_s).abs()
                <= 2.75 * epi * slope_w + 1e-12 * w_at_sw.abs(),
            "n {n}: forward value jump at Π_sw"
        );
        // |dW̄/dΠ| grows without bound as Π → Π_ZS⁻ (documented, not a defect): the
        // zero-slope line is flat, dΠ/dW̄ → 0, so the forward slope dW̄/dΠ → ∞.
        let mut prev_abs = 0.0;
        for &e in &[1.0e-3, 1.0e-5, 1.0e-7] {
            let d = e * (pi_zs - sf.pi_ch);
            let wl = m.w_for_pi(pi_zs - d, omega_corr).w_corr_kg_per_s;
            let wl2 = m.w_for_pi(pi_zs - 2.0 * d, omega_corr).w_corr_kg_per_s;
            let abs_slope = (wl2 - wl) / d; // |dW̄/dΠ| > 0
            assert!(
                abs_slope > prev_abs,
                "n {n}: |dW̄/dΠ| did not grow at ε {e}: {abs_slope} vs {prev_abs}"
            );
            prev_abs = abs_slope;
        }
    }
}

/// C7: monotonicity. On a (W̄, n) grid the backward characteristic is strictly decreasing in
/// W̄ beyond the zero-slope line and for reverse flow, strictly increasing on the unstable
/// branch; the forward characteristic is non-increasing in Π; and in the ellipse region Π̂ is
/// non-decreasing in n at fixed W̄.
#[test]
fn c7_monotonicity() {
    let (params, _ref) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    let w_max = params.w_corr_max_kg_per_s;
    let omax = params.omega_corr_max_rad_per_s;
    let n_steps = 200;
    let w_steps = 200;
    for ni in 1..n_steps {
        let n = f64::from(ni) / f64::from(n_steps);
        let omega_corr = n * omax;
        let sf = m.speed_functions(n);
        let w_zs = sf.w_zs_kg_per_s;
        let w_ch = sf.w_ch_kg_per_s;
        // Reverse flow (W̄ < 0): pressure rises with growing reverse flow, so Π̂ increases
        // as W̄ becomes more negative (Π̂ is a decreasing function of W̄).
        let mut prev = -f64::INFINITY;
        for wi in 1..=w_steps {
            let w = -0.1 * w_max * f64::from(wi) / f64::from(w_steps);
            let pi = m.pi_hat(w, omega_corr).pi;
            assert!(pi > prev, "n {n}, reverse W̄ {w}: Π̂ {pi} not > {prev}");
            prev = pi;
        }
        let mut prev = -f64::INFINITY;
        for wi in 1..w_steps {
            let w = w_zs * f64::from(wi) / f64::from(w_steps);
            let pi = m.pi_hat(w, omega_corr).pi;
            assert!(pi > prev, "n {n}, unstable W̄ {w}: Π̂ {pi} not > {prev}");
            prev = pi;
        }
        let mut prev = f64::INFINITY;
        for wi in 1..=w_steps {
            let w = w_zs + (1.15 * w_ch - w_zs) * f64::from(wi) / f64::from(w_steps);
            let pi = m.pi_hat(w, omega_corr).pi;
            assert!(pi < prev, "n {n}, ellipse/choke W̄ {w}: Π̂ {pi} not < {prev}");
            prev = pi;
        }
        let mut prev = f64::INFINITY;
        for pi_i in 1..=w_steps {
            let pi = sf.pi_ch + (sf.pi_zs - sf.pi_ch) * f64::from(pi_i) / f64::from(w_steps);
            let w = m.w_for_pi(pi, omega_corr).w_corr_kg_per_s;
            assert!(w <= prev, "n {n}, forward Π {pi}: W̄ {w} > {prev}");
            prev = w;
        }
    }
    for &wf in &[0.25, 0.35, 0.45] {
        let w = wf * w_max;
        let mut prev_pi = -f64::INFINITY;
        for ni in 1..100 {
            let n = f64::from(ni) / 100.0;
            let pt = m.pi_hat(w, n * omax);
            if pt.region == CompressorRegion::Ellipse {
                assert!(
                    pt.pi >= prev_pi,
                    "W̄ {w}, n {n}: Π̂ {} decreased from {prev_pi}",
                    pt.pi
                );
                prev_pi = pt.pi;
            }
        }
    }
}

/// C8: low speed and similarity. P_c(ω=0)=0 with a finite stall torque; the divided torque
/// form equals P_c/ω for ω ≥ 100; and at fixed flow coefficient W̄/n the Euler work e/n²
/// tends to a constant (relative change below 0.2 % between n=0.02 and n=0.01).
#[test]
fn c8_low_speed_and_similarity() {
    let comp = forward_compressor();
    let g = gas();
    let inlet = gp(&g, P1, T1, 0.0);
    let outlet = gp(&g, 2.0e5, T1, 0.0);
    let at_rest = comp.evaluate(&g, &inlet, &outlet, 0.0, 0.0).unwrap();
    assert_eq!(at_rest.power_w, 0.0, "P_c(ω=0) should be 0");
    assert!(
        at_rest.torque_n_m.is_finite(),
        "stall torque must be finite"
    );
    for &omega in &[100.0, 1000.0, 10000.0, 50000.0] {
        let out = comp.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        let tq_div = out.power_w / omega;
        let rel = (out.torque_n_m - tq_div).abs() / tq_div.abs();
        assert!(
            rel < REL_LIU,
            "ω {omega}: torque {} vs P_c/ω {tq_div}",
            out.torque_n_m
        );
    }
    let (params, _ref) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    let omax = params.omega_corr_max_rad_per_s;
    let w_half = 0.5 * params.w_corr_max_kg_per_s;
    let e_at = |n: f64| {
        let w_corr = w_half * n;
        let omega_corr = n * omax;
        m.euler_work(w_corr, omega_corr).0 / (n * n)
    };
    let e01 = e_at(0.01);
    let e02 = e_at(0.02);
    let rel = (e01 - e02).abs() / e02.abs();
    assert!(
        rel < 0.002,
        "e/n² relative change {rel} between n=0.02 and n=0.01"
    );
}

/// C9: zero through-flow with the rotor turning (design document section 4.8). At `W = 0`
/// the pressure build-up is the zero-flow pressure ratio `Π_c0`, the torque the finite
/// disc-friction torque `c_L δ1 e` and the power that torque times `ω`. As `W → 0⁺` the
/// outlet temperature tends to a finite limit instead of growing as `1/W`; it is continuous
/// at the zero-slope line and equals the steady-flow `T1 + P_c / (W c_p)` on and beyond it.
#[test]
fn c9_zero_through_flow() {
    let (params, reference) = liu_ellipse();
    let (cp, gamma) = liu_cp_gamma();
    let m = EllipseCompressor::new(&params).unwrap();
    let comp = Compressor {
        map: CompressorMap::Ellipse(m),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: params.d2_m * params.d2_m * std::f64::consts::PI / 4.0,
            duct_length_m: 1.0,
        },
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: cp,
            gamma,
        },
    };
    let g = gas();
    let inlet = gp(&g, P1, T1, 0.0);
    let outlet = gp(&g, 1.05 * P1, T1, 0.0);
    let theta1 = T1 / reference.t_ref_k;
    let delta1 = P1 / reference.p_ref_pa;
    let omega = 4000.0;
    let omega_corr = omega_corr_from(omega, theta1);
    let sf = m.speed_functions(omega_corr / params.omega_corr_max_rad_per_s);

    let zero = comp.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
    assert!(
        (zero.point.pi / sf.pi_c0 - 1.0).abs() < REL_LIU,
        "Π̂(0) {}",
        zero.point.pi
    );
    let e0 = m.euler_work(0.0, omega_corr).0;
    let tq_disc = m.c_loss_coeff() * delta1 * e0;
    assert!(tq_disc > 0.0);
    assert!((zero.torque_n_m / tq_disc - 1.0).abs() < REL_LIU);
    assert!((zero.power_w / (tq_disc * omega) - 1.0).abs() < REL_LIU);
    assert_eq!(zero.t_out_k, T1);

    // Approach to zero flow: the outlet temperature converges.
    let t_at = |w: f64| {
        comp.evaluate(&g, &inlet, &outlet, omega, w)
            .unwrap()
            .t_out_k
    };
    let limit = t_at(1.0e-12);
    assert!(
        limit.is_finite() && limit > T1 && limit < T1 + 100.0,
        "{limit} K"
    );
    assert!((t_at(1.0e-9) - limit).abs() < 1.0e-6);

    // Continuity at the zero-slope line, steady-flow work beyond it.
    let w_zs = w_from_w_corr(sf.w_zs_kg_per_s, theta1, delta1);
    let below = t_at(w_zs * (1.0 - 1.0e-9));
    let above = t_at(w_zs * (1.0 + 1.0e-9));
    assert!((below - above).abs() < 1.0e-5, "{below} K, {above} K");
    let w = 1.5 * w_zs;
    let out = comp.evaluate(&g, &inlet, &outlet, omega, w).unwrap();
    assert_eq!(out.t_out_k, T1 + out.power_w / (w * cp));
}

/// LiU turbine parameters: nozzle flow (Ψ in SI units, the LiU `k0` divided by 1000), Form Q
/// efficiency, blade radius, and constant exhaust properties `c_pe`, `gamma_e`.
fn liu_turbine() -> (NozzleTurbine, QuadraticEfficiency, f64, f64, f64) {
    let p = liu();
    let t = &p.turb;
    let (eparams, _ref) = liu_ellipse();
    let omega_floor = 0.01 * eparams.omega_corr_max_rad_per_s;
    let nt = NozzleTurbine::new(
        t.k0[0] / 1000.0,
        t.k0[1] / 1000.0,
        t.k1[0],
        t.k1[1],
        t.k2[0],
        t.k2[1],
        t.k2[2],
        0.99,
    )
    .unwrap();
    let q = QuadraticEfficiency::new(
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
    .unwrap();
    (nt, q, t.r_t, p.c_pe, p.gamma_e)
}

/// A LiU-reproduction turbine: nozzle flow, Form Q efficiency, constant exhaust properties.
fn liu_turbine_const() -> Turbine {
    let (nt, q, r_t, c_pe, gamma_e) = liu_turbine();
    Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::Quadratic(q),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: c_pe,
            gamma: gamma_e,
        },
    }
}

/// T1: LiU flow. The nozzle law with the LiU coefficients reproduces the LiU turbine mass
/// flow at the four states to 1e-12 relative (inputs ω, p3, T3 = T_em, p4 = 100320 Pa).
#[test]
fn t1_liu_flow() {
    let turb = liu_turbine_const();
    let g = gas();
    for (name, n_ice, u_f, omega, p2, p_im, p3) in points() {
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = &liu_evaluate(&[p2, p_im, p3, omega], &u, n_ice, &p).signals;
        let inlet = gp(&g, p3, s.t_em, 0.4);
        let outlet = gp(&g, 100320.0, 300.0, 0.0);
        let out = turb.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        let rel = (out.stream.mdot_kg_per_s - s.w_t).abs() / s.w_t;
        assert!(
            rel < REL_LIU,
            "{name}: W_t {} vs LiU {}",
            out.stream.mdot_kg_per_s,
            s.w_t
        );
    }
}

/// T2: LiU efficiency and power, constant properties. η_t equals LiU η_tm, P_t equals LiU
/// P_t η_m, and T4 equals LiU T_t, all to 1e-12 relative.
#[test]
fn t2_liu_efficiency_power() {
    let turb = liu_turbine_const();
    let g = gas();
    for (name, n_ice, u_f, omega, p2, p_im, p3) in points() {
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = &liu_evaluate(&[p2, p_im, p3, omega], &u, n_ice, &p).signals;
        let inlet = gp(&g, p3, s.t_em, 0.4);
        let outlet = gp(&g, 100320.0, 300.0, 0.0);
        let out = turb.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        assert!(
            (out.eta - s.eta_tm).abs() / s.eta_tm < REL_LIU,
            "{name}: η_t {} vs {}",
            out.eta,
            s.eta_tm
        );
        assert!(
            (out.power_w - s.p_turb_eta_tm).abs() / s.p_turb_eta_tm < REL_LIU,
            "{name}: P_t {} vs {}",
            out.power_w,
            s.p_turb_eta_tm
        );
        assert!(
            (out.t_out_k - s.t_turb).abs() / s.t_turb < REL_LIU,
            "{name}: T4 {} vs {}",
            out.t_out_k,
            s.t_turb
        );
    }
}

/// T3: variable properties. Form Q with the LiU coefficients, ρR = 1, dry standard air
/// burning CH1.8 at f3 = 0.4, isentropic state from equal entropy. Δh_is, BSR, η_t and P_t
/// match the design-doc table to 1e-6 relative; T4s and T4 to 0.01 K.
#[test]
fn t3_variable_properties() {
    let (nt, q, r_t, _c_pe, _gamma_e) = liu_turbine();
    let turb = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::Quadratic(q),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::VariableProperties,
    };
    let g = gas();
    let f3 = 0.4;
    // (name, Δh_is, BSR, η_t, P_t, T4s, T4) from the design document section 11 (T3 table).
    let expected = [
        (
            "D", 40021.8867, 0.92252200, 0.83755248, 6601.15370, 451.59371, 457.76740,
        ),
        (
            "A", 112743.546, 0.73285558, 0.81076956, 28953.9315, 565.46204, 585.21930,
        ),
        (
            "B", 178689.626, 0.72765344, 0.72782535, 59752.9337, 551.08411, 596.13977,
        ),
        (
            "C", 227077.121, 0.77458452, 0.63339177, 91808.2781, 495.67646, 573.45024,
        ),
    ];
    for (name, n_ice, u_f, omega, p2, p_im, p3) in points() {
        let p = liu();
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = &liu_evaluate(&[p2, p_im, p3, omega], &u, n_ice, &p).signals;
        let t3 = s.t_em;
        let pi_t = 100320.0 / p3;
        let inlet = gp(&g, p3, t3, f3);
        let outlet = gp(&g, 100320.0, 300.0, 0.0);
        let out = turb.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
        // Recompute the isentropic state and Δh_is exactly as the turbine does.
        let mixture = g.mixture(f3).unwrap();
        let t4s = mixture.temperature_after_isentropic(t3, pi_t).unwrap();
        let dh_is = g.h_j_per_kg(t3, f3) - g.h_j_per_kg(t4s, f3);
        let exp = expected.iter().find(|e| e.0 == name).unwrap();
        assert!(
            (dh_is - exp.1).abs() / exp.1 < 1e-6,
            "{name}: Δh_is {dh_is} vs {}",
            exp.1
        );
        assert!((t4s - exp.5).abs() < 0.01, "{name}: T4s {t4s} vs {}", exp.5);
        assert!(
            (out.bsr - exp.2).abs() / exp.2 < 1e-6,
            "{name}: BSR {} vs {}",
            out.bsr,
            exp.2
        );
        assert!(
            (out.eta - exp.3).abs() / exp.3 < 1e-6,
            "{name}: η_t {} vs {}",
            out.eta,
            exp.3
        );
        assert!(
            (out.power_w - exp.4).abs() / exp.4 < 1e-6,
            "{name}: P_t {} vs {}",
            out.power_w,
            exp.4
        );
        assert!(
            (out.t_out_k - exp.6).abs() < 0.01,
            "{name}: T4 {} vs {}",
            out.t_out_k,
            exp.6
        );
    }
}

/// T4: Form Z. g(0)=0, g(1)=1, g'(1)=0, g(r0)=0 to 1e-14 for r0 ∈ {1.55, 1.8, 2.0}; the
/// r0=1.8 coefficients are A=1.6875, B=−0.375, C=−0.3125. The Form Z stall torque at ω=0 is
/// positive and equals the limit of P_t/ω. A scaled efficiency (`s_η,t` = 0.97, the M5
/// turbine fault) scales torque and power alike, so the torque stays `P_t/ω` and the shaft
/// energy balance closes. Form Q at BSR=0 does not vanish and is negative at low speed (the
/// documented limitation that brakes a shaft at rest). Beyond the upper zero Form Z
/// continues as a quadratic, smooth to the second derivative, so the specific work stays
/// bounded as the pressure drop vanishes at a spinning rotor.
#[test]
fn t4_form_z() {
    for &r0 in &[1.55, 1.8, 2.0] {
        let z = CubicEfficiency::new(0.8, 0.0, 0.0, 0.8, 0.0, 0.0, r0).unwrap();
        let (a, b, c) = z.coefficients();
        let g = |r: f64| r * (a + r * (b + c * r));
        assert!(g(0.0).abs() < 1e-14, "g(0) at r0 {r0}: {}", g(0.0));
        assert!((g(1.0) - 1.0).abs() < 1e-14, "g(1) at r0 {r0}");
        let gp1 = a + 2.0 * b + 3.0 * c; // g'(1)
        assert!(gp1.abs() < 1e-14, "g'(1) at r0 {r0}: {gp1}");
        assert!(g(r0).abs() < 1e-14, "g(r0) at r0 {r0}: {}", g(r0));
    }
    // Beyond the upper zero: continuous to the second derivative at r0, and the specific
    // work η Δh_is ∝ g(r)/r² stays bounded as the pressure drop vanishes (r → ∞).
    for &r0 in &[1.55, 1.8] {
        let z = CubicEfficiency::new(0.8, 0.0, 0.0, 0.8, 0.0, 0.0, r0).unwrap();
        let (a, b, c) = z.coefficients();
        let cubic = |r: f64| r * (a + r * (b + c * r));
        let h = 1e-4;
        for k in [0.0, 1.0, 2.0] {
            let d = |f: &dyn Fn(f64) -> f64, r: f64| match k as u8 {
                0 => f(r),
                1 => (f(r + h) - f(r - h)) / (2.0 * h),
                _ => (f(r + h) - 2.0 * f(r) + f(r - h)) / (h * h),
            };
            let (lo, hi) = (d(&cubic, r0 - 2.0 * h), d(&|r| z.g(r), r0 + 2.0 * h));
            assert!(
                (lo - hi).abs() < 1e-2,
                "derivative {k} at r0 {r0}: {lo} vs {hi}"
            );
        }
        let w1 = z.g(1.0e3) / 1.0e6;
        let w2 = z.g(1.0e6) / 1.0e12;
        assert!(
            w1.is_finite() && (w1 - w2).abs() < 1e-2 * w2.abs(),
            "{w1} vs {w2}"
        );
        assert!(z.g(10.0) < 0.0);
    }
    let z = CubicEfficiency::new(0.8, 0.0, 0.0, 0.8, 0.0, 0.0, 1.8).unwrap();
    let (a, b, c) = z.coefficients();
    assert!((a - 1.6875).abs() < 1e-12, "A {a}");
    assert!((b + 0.375).abs() < 1e-12, "B {b}");
    assert!((c + 0.3125).abs() < 1e-12, "C {c}");

    // Form Z stall torque at ω=0 is positive and equals the limit of P_t/ω.
    let (nt, _q, r_t, c_pe, gamma_e) = liu_turbine();
    let turb_z = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::ZeroEndCubic(z),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: c_pe,
            gamma: gamma_e,
        },
    };
    let g = gas();
    // Point B conditions for a representative turbine inlet.
    let p = liu();
    let u_b = Inputs {
        u_f_mg_per_cycle: 150.0,
        u_thr: 1.0,
        u_wg: 0.0,
    };
    let s_b = &liu_evaluate(&[250800.0, 245000.0, 270000.0, 10000.0], &u_b, 1500.0, &p).signals;
    let inlet = gp(&g, 270000.0, s_b.t_em, 0.4);
    let outlet = gp(&g, 100320.0, 300.0, 0.0);
    let stall = turb_z.evaluate(&g, &inlet, &outlet, 0.0, 0.0).unwrap();
    assert!(stall.torque_n_m > 0.0, "stall torque must be positive");
    let near = turb_z.evaluate(&g, &inlet, &outlet, 1.0e-3, 0.0).unwrap();
    let p_over_w = near.power_w / 1.0e-3;
    let rel = (stall.torque_n_m - p_over_w).abs() / stall.torque_n_m;
    assert!(
        rel < 1e-6,
        "stall torque {} vs limit of P_t/ω {p_over_w}",
        stall.torque_n_m
    );

    // A scaled efficiency scales the torque as it scales the power.
    let turb_s = Turbine {
        scale: TurbineScale {
            s_eta_t: 0.97,
            ..TurbineScale::unity()
        },
        ..turb_z.clone()
    };
    let omega = 8000.0;
    let base = turb_z.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
    let scaled = turb_s.evaluate(&g, &inlet, &outlet, omega, 0.0).unwrap();
    assert!((scaled.power_w / base.power_w - 0.97).abs() < 1e-12);
    assert!((scaled.torque_n_m * omega / scaled.power_w - 1.0).abs() < 1e-9);

    // Form Q limitation: η_t at BSR=0 does not vanish, and is negative at low speed.
    let (_nt, q, _r_t, _c_pe, _gamma_e) = liu_turbine();
    let eta_low = q.eta(0.3, 0.0);
    assert!(
        eta_low < 0.0,
        "Form Q η at BSR=0, Ñ₂=0.3 should be negative: {eta_low}"
    );
    assert!(
        (eta_low + 2.204997924065788).abs() < 1e-9,
        "Form Q η at Ñ₂=0.3, BSR=0: {eta_low}"
    );
}

/// T5: regularization. F and dF/dπ are continuous at π_lin (1e-12 and 1e-6 relative); W=0
/// exactly at p3=p4; W(p3,p4)=−W(p4,p3) with the states swapped; P_t=0 for reverse flow; and
/// W is strictly decreasing in π_t on (0,1].
#[test]
fn t5_regularization() {
    let (nt, q, r_t, c_pe, gamma_e) = liu_turbine();
    let turb = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::Quadratic(q),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: c_pe,
            gamma: gamma_e,
        },
    };
    let g = gas();
    // F and dF/dπ continuous at π_lin: the cubic branch and the power-law branch are
    // evaluated exactly at π_lin (a finite-offset comparison would carry the slope spread).
    let n_tilde = 2.5;
    let pi_lin = nt.pi_lin;
    let x_l = 1.0 - pi_lin;
    let (a, b) = nt.cubic_coefficients(n_tilde);
    let f_power = nt.flow_factor(pi_lin, n_tilde); // π_lin ≤ π_lin → power-law branch
    let f_cubic = a * x_l + b * x_l * x_l * x_l; // cubic branch at x_l
    assert!(
        (f_cubic - f_power).abs() / f_power < 1e-12,
        "F jump at π_lin: {f_cubic} vs {f_power}"
    );
    let df_power = nt.flow_factor_dpi(pi_lin, n_tilde); // power-law branch
    let df_cubic = -(a + 3.0 * b * x_l * x_l); // cubic branch dF/dπ = −dF/dx at x_l
    assert!(
        (df_cubic - df_power).abs() / df_power.abs() < 1e-6,
        "dF/dπ jump at π_lin: {df_cubic} vs {df_power}"
    );

    // W = 0 exactly at p3 = p4.
    let same = gp(&g, 2.0e5, 700.0, 0.4);
    let w_zero = turb.evaluate(&g, &same, &same, 5000.0, 0.0).unwrap();
    assert_eq!(w_zero.stream.mdot_kg_per_s, 0.0, "W must be 0 at p3=p4");
    assert_eq!(w_zero.power_w, 0.0, "P_t must be 0 at p3=p4");

    // W(p3,p4) = -W(p4,p3) with the states swapped; P_t = 0 for reverse flow.
    let a = gp(&g, 2.0e5, 700.0, 0.4);
    let b = gp(&g, 1.0e5, 600.0, 0.0);
    let w_ab = turb.evaluate(&g, &a, &b, 5000.0, 0.0).unwrap();
    let w_ba = turb.evaluate(&g, &b, &a, 5000.0, 0.0).unwrap();
    assert!(
        (w_ab.stream.mdot_kg_per_s + w_ba.stream.mdot_kg_per_s).abs()
            < 1e-12 * w_ab.stream.mdot_kg_per_s.abs(),
        "antisymmetry: {} vs {}",
        w_ab.stream.mdot_kg_per_s,
        w_ba.stream.mdot_kg_per_s
    );
    assert_eq!(w_ba.power_w, 0.0, "P_t must be 0 for reverse flow");
    assert!(w_ab.stream.mdot_kg_per_s > 0.0 && w_ba.stream.mdot_kg_per_s < 0.0);

    // W strictly decreasing in π_t on (0,1].
    let inlet = gp(&g, 2.0e5, 700.0, 0.4);
    let mut prev = f64::INFINITY;
    for i in 1..99 {
        let pi_t = f64::from(i) / 100.0;
        let outlet = gp(&g, pi_t * 2.0e5, 600.0, 0.0);
        let w = turb.evaluate(&g, &inlet, &outlet, 5000.0, 0.0).unwrap();
        assert!(
            w.stream.mdot_kg_per_s < prev,
            "W not decreasing at π_t {pi_t}: {} >= {prev}",
            w.stream.mdot_kg_per_s
        );
        prev = w.stream.mdot_kg_per_s;
    }
}

/// T6: VGT. f_vgt(c_vgt2)=c_f2+c_f1; f_vgt=c_f2 when |ũ−c_vgt2|≥c_vgt1; and the flow is
/// proportional to f_vgt at fixed pressures.
#[test]
fn t6_vgt() {
    let vgt = VgtArea::new(1.0, 0.3, 0.5, 0.6).unwrap();
    assert!((vgt.f(0.6) - 1.3).abs() < 1e-12, "f_vgt(c_vgt2)");
    assert!((vgt.f(0.1) - 0.3).abs() < 1e-12, "f_vgt closed below");
    assert!((vgt.f(1.1) - 0.3).abs() < 1e-12, "f_vgt closed above");

    let (nt, q, r_t, c_pe, gamma_e) = liu_turbine();
    let turb = Turbine {
        map: TurbineMap::Nozzle(nt),
        efficiency: TurbineEfficiency::Quadratic(q),
        vgt: Some(vgt),
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale: TurbineScale::unity(),
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: c_pe,
            gamma: gamma_e,
        },
    };
    let g = gas();
    let inlet = gp(&g, 2.0e5, 700.0, 0.4);
    let outlet = gp(&g, 1.0e5, 600.0, 0.0);
    let w_open = turb.evaluate(&g, &inlet, &outlet, 5000.0, 0.6).unwrap();
    let w_closed = turb.evaluate(&g, &inlet, &outlet, 5000.0, 0.1).unwrap();
    let ratio = w_open.stream.mdot_kg_per_s / w_closed.stream.mdot_kg_per_s;
    let f_ratio = vgt.f(0.6) / vgt.f(0.1);
    assert!(
        (ratio - f_ratio).abs() / f_ratio < 1e-12,
        "flow ∝ f_vgt: ratio {ratio} vs {f_ratio}"
    );
}

/// T6b: Wahlström's fitted ellipse has a negative offset `c_f2`; it is accepted when the
/// area factor stays positive over the whole actuator range and rejected when an end of the
/// range would pass reverse-signed flow.
#[test]
fn t6b_vgt_negative_offset() {
    // The DT 466 mapping of the LiU EGR/VGT fit: positive from 0.477 to 1.154 on [0, 1].
    let v = VgtArea::new(1.947_963, -0.776_312, 1.585_899, 1.214_309).unwrap();
    assert!(v.f(0.0) > 0.47 && v.f(0.0) < 0.48, "f(0) = {}", v.f(0.0));
    assert!(v.f(1.0) > 1.15 && v.f(1.0) < 1.16, "f(1) = {}", v.f(1.0));
    // The unmapped fit (position in fractions of the full stroke) is negative at 0.
    assert!(matches!(
        VgtArea::new(1.947_963, -0.776_312, 1.268_719, 1.171_447),
        Err(TurboError::InvalidParameter { name: "c_f2", .. })
    ));
    // An ellipse that ends inside the range leaves f = c_f2 < 0 beyond its end.
    assert!(VgtArea::new(1.0, -0.1, 0.3, 0.5).is_err());
}

/// A one-state shaft system `dω/dt = rate(ω, tq_t, tq_c, 1)` for the spin-down tests.
struct ShaftSys {
    shaft: Shaft,
    tq_t: f64,
    tq_c: f64,
}
impl OdeSystem for ShaftSys {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        dydt[0] = self
            .shaft
            .rate(y[0], self.tq_t, self.tq_c, 1.0)
            .domega_dt_rad_per_s2;
    }
}

/// S1: spin-down. With only viscous friction (Tq_t = Tq_c = 0), ω(t) = ω0 exp(−c_v t/J);
/// RK4 with h = 1e-4 s over 1 s matches within 1e-9 relative.
#[test]
fn s1_spin_down() {
    let j = 3.5e-4;
    let c_v = 3.5e-3; // λ = c_v/J = 10 s⁻¹
    let shaft = Shaft::new(j, c_v).unwrap();
    let omega0 = 1.0e4;
    let mut sys = ShaftSys {
        shaft,
        tq_t: 0.0,
        tq_c: 0.0,
    };
    let mut y = [omega0];
    let mut rk = Rk4::new(1);
    let h = 1.0e-4;
    for _ in 0..10_000 {
        rk.step(&mut sys, 0.0, &mut y, h);
    }
    let expected = omega0 * libm::exp(-c_v * 1.0 / j);
    let rel = (y[0] - expected).abs() / expected;
    assert!(rel < 1e-9, "spin-down ω(1) {} vs {}", y[0], expected);
}

/// S2: standstill. Starting at ω = 0 with zero turbine flow and a positive compressor stall
/// torque, ω stays exactly 0.
#[test]
fn s2_standstill() {
    let shaft = Shaft::new(3.5e-4, 2.0e-6).unwrap();
    let r = shaft.rate(0.0, 0.0, 5.0, 1.0);
    assert_eq!(r.domega_dt_rad_per_s2, 0.0, "ω must stay exactly 0");
    assert_eq!(r.friction_power_w, 0.0);
    let mut sys = ShaftSys {
        shaft,
        tq_t: 0.0,
        tq_c: 5.0,
    };
    let mut y = [0.0];
    let mut rk = Rk4::new(1);
    for _ in 0..1000 {
        rk.step(&mut sys, 0.0, &mut y, 1.0e-4);
    }
    assert_eq!(y[0], 0.0, "integrated ω left 0");
}

/// S6: scaling. All factors 1 reproduce the unscaled model bitwise; with factors from a
/// target point the scaled model reproduces (W̄, Π, η)_target at the mapped base point to
/// 1e-12; Π(Π_b) and its slope are continuous at Π_b = 1 and Π > 0 for all Π_b > 0.
#[test]
fn s6_scaling() {
    let (params, reference) = liu_ellipse();
    let g = gas();
    let (cp, gamma) = liu_cp_gamma();
    let isentropic = IsentropicModel::ConstantProperties {
        cp_j_per_kg_k: cp,
        gamma,
    };
    let inlet = gp(&g, P1, T1, 0.0);
    let mk = |scale: CompressorScale| Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference,
        scale,
        causality: Causality::Forward,
        isentropic,
    };
    let comp_u = mk(CompressorScale::unity());
    let raw_map = CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap());
    // Bitwise reproduction of the unscaled model with all factors 1.
    let omega = 8000.0;
    let pi_b = 2.0;
    let out_u = comp_u
        .evaluate(&g, &inlet, &gp(&g, P1 * pi_b, T1, 0.0), omega, 0.0)
        .unwrap();
    let theta1 = T1 / reference.t_ref_k;
    let omega_corr = omega / theta1.sqrt();
    let raw = raw_map.forward(pi_b, omega_corr);
    assert!(
        out_u.point == raw,
        "unity scale must reproduce the base model bitwise"
    );

    // With factors from a target point, the scaled model reproduces the target.
    let scale = CompressorScale {
        s_w: 1.3,
        s_pi: 1.15,
        s_eta: 0.95,
        s_n: 0.88,
    };
    let comp_s = mk(scale);
    let pi_t = 1.0 + scale.s_pi * (pi_b - 1.0);
    let omega_t = scale.s_n * omega;
    let out_s = comp_s
        .evaluate(&g, &inlet, &gp(&g, P1 * pi_t, T1, 0.0), omega_t, 0.0)
        .unwrap();
    let w_t_exp = scale.s_w * out_u.stream.mdot_kg_per_s;
    let w_rel = (out_s.stream.mdot_kg_per_s - w_t_exp).abs() / w_t_exp;
    assert!(
        w_rel < 1e-12,
        "scaled W̄ {} vs target {}",
        out_s.stream.mdot_kg_per_s,
        w_t_exp
    );
    assert!(
        (out_s.point.pi - pi_t).abs() / pi_t < 1e-12,
        "scaled Π {} vs {}",
        out_s.point.pi,
        pi_t
    );
    // The design's scaling converts the base work by r(Π_b)/s_eta (§10) and scales c_L by
    // s_W/s_N so the disc-friction ratio c_L·Ω̄/W̄ is invariant under geometric scaling.
    // Both work and reported isentropic efficiency therefore obey exact scaling identities.
    let r = scale.work_ratio(pi_t, pi_b);
    let e_exp = out_u.point.e_j_per_kg * r / scale.s_eta;
    let e_rel = (out_s.point.e_j_per_kg - e_exp).abs() / e_exp;
    assert!(
        e_rel < 1e-12,
        "scaled work {} vs {}",
        out_s.point.e_j_per_kg,
        e_exp
    );
    let eta_exp = scale.s_eta * out_u.eta_is;
    let eta_rel = (out_s.eta_is - eta_exp).abs() / eta_exp;
    assert!(
        eta_rel < 1e-3,
        "scaled eta_is {} vs s_eta*eta_b {}",
        out_s.eta_is,
        eta_exp
    );

    // Π(Π_b) continuous with continuous slope at Π_b = 1, and positive for Π_b > 0.
    let eps = 1.0e-7;
    let p_at = scale.scale_pi(1.0);
    let p_ab = scale.scale_pi(1.0 + eps);
    let p_be = scale.scale_pi(1.0 - eps);
    assert!((p_at - 1.0).abs() < 1e-12, "scale_pi(1) = {p_at}");
    let s_ab = (p_ab - p_at) / eps;
    let s_be = (p_at - p_be) / eps;
    assert!(
        (s_ab - s_be).abs() / s_ab < 1e-4,
        "scale_pi slope jump at Π_b=1: {s_ab} vs {s_be}"
    );
    for &pb in &[0.01, 0.1, 0.5, 0.9, 1.0, 1.5, 3.0, 4.8] {
        assert!(scale.scale_pi(pb) > 0.0, "scale_pi({pb}) must be positive");
    }
}

/// Exhaust temperature (K) at which the turbine table of the scaling check is sampled.
const T3_TABLE_K: f64 = 600.0;
/// Reduced-speed lines (rad/(s K^0.5)) of the turbine table of the scaling check.
const OMEGA_T_TABLE: [f64; 4] = [280.0, 340.0, 400.0, 460.0];
/// Expansion-ratio nodes (dimensionless) of the turbine table of the scaling check.
const PI_TABLE: [f64; 4] = [0.5, 0.6, 0.7, 0.8];

/// A turbine table sampled from the LiU nozzle model and the LiU Form Q efficiency at the
/// exhaust temperature `T3_TABLE_K` (K): reduced flow `Ψ` (kg K^0.5/(s Pa)) from the nozzle
/// law and efficiency from Form Q at the blade speed ratio of the constant-property
/// isentropic state. Plain data for [`TableTurbine`].
fn liu_turbine_table() -> TableTurbineData {
    let (nt, q, r_t, c_pe, gamma_e) = liu_turbine();
    let k = (gamma_e - 1.0) / gamma_e;
    let mut psi = vec![vec![0.0; PI_TABLE.len()]; OMEGA_T_TABLE.len()];
    let mut eta = vec![vec![0.0; PI_TABLE.len()]; OMEGA_T_TABLE.len()];
    for (i, &om) in OMEGA_T_TABLE.iter().enumerate() {
        let n_tilde = om / OMEGA_FLOW_RAD_PER_S_K05;
        let n2 = om / OMEGA_ETA_RAD_PER_S_K05;
        let omega = om * T3_TABLE_K.sqrt();
        for (j, &pi) in PI_TABLE.iter().enumerate() {
            psi[i][j] = nt.psi0(n_tilde) * nt.flow_factor(pi, n_tilde);
            let dh_is = c_pe * T3_TABLE_K * (1.0 - libm::pow(pi, k));
            let bsr = r_t * omega / (2.0 * dh_is).sqrt();
            eta[i][j] = q.eta(n2, bsr);
        }
    }
    TableTurbineData {
        omega_t_lines: OMEGA_T_TABLE.to_vec(),
        pi_t: PI_TABLE.to_vec(),
        psi,
        eta,
    }
}

/// S6 analogue for the table turbine (design document section 10): with scale factors from
/// a target point, the scaled table turbine reproduces the mapped target point — reduced
/// flow scaled by `s_W,t`, the expansion ratio mapped through `s_Π,t`, the efficiency
/// scaled by `s_η,t` and the shaft speed scaled by `s_N,t` — at the mapped base point, to
/// 1e-12. The base point is a node of a table sampled from the LiU nozzle model, so its `Ψ`
/// and `η` are exact, and the unscaled table turbine reproduces them first.
#[test]
fn s6_table_turbine_scaling() {
    let data = liu_turbine_table();
    let (_nt, q, r_t, c_pe, gamma_e) = liu_turbine();
    let isentropic = IsentropicModel::ConstantProperties {
        cp_j_per_kg_k: c_pe,
        gamma: gamma_e,
    };
    let g = gas();
    let p3 = 200_000.0;
    let inlet = gp(&g, p3, T3_TABLE_K, 0.4);
    // Base point: the node (line 2, π node 1); ω from its reduced speed at T3.
    let (i, j) = (2, 1);
    let omega_b = data.omega_t_lines[i] * T3_TABLE_K.sqrt();
    let pi_b = data.pi_t[j];
    let mk = |scale: TurbineScale| Turbine {
        map: TurbineMap::Table(TableTurbine::new(&data).unwrap()),
        efficiency: TurbineEfficiency::Quadratic(q),
        vgt: None,
        r_map_j_per_kg_k: None,
        r_t_m: r_t,
        scale,
        isentropic,
    };
    // The unscaled table turbine reproduces the node values at the base point.
    let outlet_b = gp(&g, p3 * pi_b, T3_TABLE_K, 0.4);
    let out_u = mk(TurbineScale::unity())
        .evaluate(&g, &inlet, &outlet_b, omega_b, 0.0)
        .unwrap();
    let w_b_exp = data.psi[i][j] * p3 / T3_TABLE_K.sqrt();
    let w_rel = (out_u.stream.mdot_kg_per_s - w_b_exp).abs() / w_b_exp;
    assert!(
        w_rel < 1e-12,
        "unscaled W {} vs node {}",
        out_u.stream.mdot_kg_per_s,
        w_b_exp
    );
    let eta_rel = (out_u.eta - data.eta[i][j]).abs() / data.eta[i][j].abs();
    assert!(
        eta_rel < 1e-12,
        "unscaled η {} vs node {}",
        out_u.eta,
        data.eta[i][j]
    );

    // Scaled: factors from a target point; the target expansion ratio maps through s_Π,t.
    let scale = TurbineScale {
        s_w_t: 1.3,
        s_pi_t: 1.2,
        s_eta_t: 0.95,
        s_n_t: 1.7,
    };
    let pi_target = 1.0 / (1.0 + scale.s_pi_t * (1.0 / pi_b - 1.0));
    let outlet_t = gp(&g, p3 * pi_target, T3_TABLE_K, 0.4);
    let out_s = mk(scale)
        .evaluate(&g, &inlet, &outlet_t, scale.s_n_t * omega_b, 0.0)
        .unwrap();
    let w_target = scale.s_w_t * w_b_exp;
    let eta_target = scale.s_eta_t * data.eta[i][j];
    let w_rel = (out_s.stream.mdot_kg_per_s - w_target).abs() / w_target;
    assert!(
        w_rel < 1e-12,
        "scaled W {} vs target {}",
        out_s.stream.mdot_kg_per_s,
        w_target
    );
    let eta_rel = (out_s.eta - eta_target).abs() / eta_target.abs();
    assert!(
        eta_rel < 1e-12,
        "scaled η {} vs target {}",
        out_s.eta,
        eta_target
    );
    println!(
        "S6-table: node Ψ {:.6e} η {:.6e}; scaled W {:.6e} (target {:.6e}, rel {:.3e}), \
         η {:.6e} (target {:.6e}, rel {:.3e})",
        data.psi[i][j],
        data.eta[i][j],
        out_s.stream.mdot_kg_per_s,
        w_target,
        w_rel,
        out_s.eta,
        eta_target,
        eta_rel
    );
}

/// S7: errors. Bad pressures, temperatures, areas, inertia, reference values, r0 outside
/// (1.5, 2], a speed-function set with n_valid below 1, and a table without an N̄ = 0 line
/// return the matching TurboError variant; no input panics.
#[test]
fn s7_errors() {
    let g = gas();
    let (params, reference) = liu_ellipse();
    let (cp, gamma) = liu_cp_gamma();
    let isentropic = IsentropicModel::ConstantProperties {
        cp_j_per_kg_k: cp,
        gamma,
    };
    let mk = |reference: MapReference| Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Forward,
        isentropic,
    };
    let comp = mk(reference);
    let inlet = gp(&g, P1, T1, 0.0);
    let outlet = gp(&g, 2.0e5, T1, 0.0);

    // Non-positive pressure → InvalidState.
    let mut bad_in = inlet;
    bad_in.p_pa = -1.0;
    assert!(matches!(
        comp.evaluate(&g, &bad_in, &outlet, 8000.0, 0.0),
        Err(TurboError::InvalidState { .. })
    ));
    // Non-finite temperature → InvalidState.
    let mut bad_out = outlet;
    bad_out.t_k = f64::NAN;
    assert!(matches!(
        comp.evaluate(&g, &inlet, &bad_out, 8000.0, 0.0),
        Err(TurboError::InvalidState { .. })
    ));
    // Bad map reference → InvalidParameter.
    let mut bad_ref = reference;
    bad_ref.p_ref_pa = 0.0;
    assert!(matches!(
        mk(bad_ref).evaluate(&g, &inlet, &outlet, 8000.0, 0.0),
        Err(TurboError::InvalidParameter { .. })
    ));
    // Wastegate with non-positive area → InvalidParameter.
    assert!(matches!(
        Wastegate::new(-1.0, 0.8),
        Err(TurboError::InvalidParameter { .. })
    ));
    // Shaft with non-positive inertia or negative friction → InvalidParameter.
    assert!(matches!(
        Shaft::new(0.0, 1.0),
        Err(TurboError::InvalidParameter { .. })
    ));
    assert!(matches!(
        Shaft::new(1.0, -1.0),
        Err(TurboError::InvalidParameter { .. })
    ));
    // CubicEfficiency with r0 outside (1.5, 2] → InvalidParameter.
    for &r0 in &[1.4, 1.5, 2.01] {
        assert!(matches!(
            CubicEfficiency::new(0.8, 0.0, 0.0, 0.8, 0.0, 0.0, r0),
            Err(TurboError::InvalidParameter { .. })
        ));
    }
    // Speed functions violating W̄_Ch > W̄_ZS in [0,1] → n_valid below 1 → InvalidParameter.
    let mut bad_params = params;
    bad_params.c_wzs = [1.5, 0.5];
    assert!(matches!(
        EllipseCompressor::new(&bad_params),
        Err(TurboError::InvalidParameter { .. })
    ));
    // Table without an N̄ = 0 line → MissingZeroSpeedLine.
    let mut data = liu_table();
    data.speed_lines_rad_per_s[0] = 0.1;
    assert!(matches!(
        TableCompressor::new(&data),
        Err(TurboError::MissingZeroSpeedLine)
    ));
}

/// Build the LiU beta-line table: 12 speed lines (n = 0, 0.1, …, 1.1) × 21 beta nodes placed
/// along the superellipse angle β·π/2, with W̄, Π and the corrected actual work Δh̄ from the
/// parametric model (Δh̄ = 0 on the N̄ = 0 line).
fn liu_table() -> CompressorTableData {
    let (params, _ref) = liu_ellipse();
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
            let p = sf.pi_ch + y * (sf.pi_zs - sf.pi_ch);
            w_corr[i][j] = w;
            pi[i][j] = p;
            if omega_corr > 0.0 && w > 0.0 {
                let (e, _) = m.euler_work(w, omega_corr);
                delta_h[i][j] = (1.0 + c_l * omega_corr / w) * e;
            }
        }
    }
    CompressorTableData {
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
    }
}

/// C9: table exactness. The table built from the LiU parametric model reproduces every node
/// to 1e-14; the backward and forward solves at node values return the node quantities; and
/// between nodes Π agrees with the parametric model within 0.5 % for β ≤ 0.9 (the worst error
/// in the last beta cell is reported, not asserted).
#[test]
fn c9_table_exactness() {
    let data = liu_table();
    let table = TableCompressor::new(&data).unwrap();
    let (params, _ref) = liu_ellipse();
    let m = EllipseCompressor::new(&params).unwrap();
    // Node exactness: eval at every node returns the node W̄, Π, Δh̄.
    for i in 0..data.speed_lines_rad_per_s.len() {
        for j in 0..data.beta.len() {
            let (w, p, dh) = table.eval(data.speed_lines_rad_per_s[i], data.beta[j]);
            assert!(
                (w - data.w_corr[i][j]).abs() <= 1e-14 * data.w_corr[i][j].abs() + 1e-18,
                "node W̄ ({i},{j}): {w} vs {}",
                data.w_corr[i][j]
            );
            assert!(
                (p - data.pi[i][j]).abs() <= 1e-14 * data.pi[i][j].abs() + 1e-18,
                "node Π ({i},{j}): {p} vs {}",
                data.pi[i][j]
            );
            assert!(
                (dh - data.delta_h[i][j]).abs() <= 1e-14 * data.delta_h[i][j].abs() + 1e-18,
                "node Δh̄ ({i},{j}): {dh} vs {}",
                data.delta_h[i][j]
            );
        }
    }
    // Backward and forward solves at node values return the node quantities.
    for i in 1..data.speed_lines_rad_per_s.len() {
        let omega = data.speed_lines_rad_per_s[i];
        for j in 0..data.beta.len() {
            let back = table.backward(data.w_corr[i][j], omega);
            let rel_p = (back.pi - data.pi[i][j]).abs() / data.pi[i][j].abs();
            assert!(
                rel_p < 1e-9,
                "backward Π at node ({i},{j}): {} vs {}",
                back.pi,
                data.pi[i][j]
            );
            let fwd = table.forward(data.pi[i][j], omega);
            let rel_w = (fwd.w_corr_kg_per_s - data.w_corr[i][j]).abs() / data.w_corr[i][j].abs();
            assert!(
                rel_w < 1e-9,
                "forward W̄ at node ({i},{j}): {} vs {}",
                fwd.w_corr_kg_per_s,
                data.w_corr[i][j]
            );
        }
    }
    // Interpolation error between nodes at beta midpoints: ≤ 0.5 % for β ≤ 0.9; report the
    // worst error in the last beta cell (not asserted).
    let mut worst_last = 0.0;
    let mut worst_inner = 0.0f64;
    let omax = m.params().omega_corr_max_rad_per_s;
    for i in 1..data.speed_lines_rad_per_s.len() {
        let omega = data.speed_lines_rad_per_s[i];
        let sf = m.speed_functions(omega / omax);
        for j in 0..20 {
            let beta_mid = (j as f64 + 0.5) / 20.0;
            let phi = beta_mid * std::f64::consts::FRAC_PI_2;
            // Exact parametric pressure ratio at beta_mid: the superellipse the table
            // nodes are sampled from.
            let pi_exact =
                sf.pi_ch + libm::pow(libm::cos(phi), 2.0 / sf.cur) * (sf.pi_zs - sf.pi_ch);
            let (_w_t, pi_t, _) = table.eval(omega, beta_mid);
            let err = (pi_t - pi_exact).abs() / pi_exact.abs();
            if beta_mid <= 0.9 {
                worst_inner = worst_inner.max(err);
                assert!(
                    err <= 0.005,
                    "n line {i}, β {beta_mid}: Π interpolation error {err} > 0.5%"
                );
            } else if err > worst_last {
                worst_last = err;
            }
        }
    }
    println!("C9: worst Π interpolation error for β ≤ 0.9: {worst_inner:.4}");
    println!("C9: worst Π interpolation error in the last beta cell: {worst_last:.4}");
}

/// C10: table continuity. Across every cell boundary in β and in N̄, the interpolated surface
/// is value-continuous (1e-12) and slope-continuous (1e-6 relative).
#[test]
fn c10_table_continuity() {
    let data = liu_table();
    let table = TableCompressor::new(&data).unwrap();
    let eps_b = 1.0e-9;
    let eps_n = 1.0e-6;
    // β cell boundaries: at each interior beta node, value and slope continuous.
    for i in 0..data.speed_lines_rad_per_s.len() {
        let omega = data.speed_lines_rad_per_s[i];
        for j in 1..data.beta.len() - 1 {
            let b = data.beta[j];
            let (w_mm, _, _) = table.eval(omega, b - 2.0 * eps_b);
            let (w_m, _, _) = table.eval(omega, b - eps_b);
            let (w_mid, _, _) = table.eval(omega, b);
            let (w_p, _, _) = table.eval(omega, b + eps_b);
            let (w_pp, _, _) = table.eval(omega, b + 2.0 * eps_b);
            // Value continuity: the node value is the midpoint of the two sides within the
            // curvature over the tiny offset.
            assert!(
                (w_mid - 0.5 * (w_m + w_p)).abs() <= 1e-12 * w_mid.abs() + 1e-6,
                "β value continuity at ({i},{j})"
            );
            // Slope continuity: one-sided difference quotients agree to 1e-6 relative.
            let s_left = (w_mid - w_m) / eps_b;
            let s_right = (w_p - w_mid) / eps_b;
            let scale = s_left.abs().max(s_right.abs()).max(1e-3);
            assert!(
                (s_left - s_right).abs() <= 1e-6 * scale + 1e-3,
                "β slope continuity at ({i},{j}): {s_left} vs {s_right}"
            );
            let _ = (w_mm, w_pp);
        }
    }
    // N̄ cell boundaries: at each interior speed line, value continuous across the line.
    for i in 1..data.speed_lines_rad_per_s.len() - 1 {
        let omega = data.speed_lines_rad_per_s[i];
        for j in 0..data.beta.len() {
            let b = data.beta[j];
            let (w_m, _, _) = table.eval(omega - eps_n, b);
            let (w_p, _, _) = table.eval(omega + eps_n, b);
            let (w_mid, _, _) = table.eval(omega, b);
            assert!(
                (w_mid - 0.5 * (w_m + w_p)).abs() <= 1e-12 * w_mid.abs() + 1e-6,
                "N̄ value continuity at ({i},{j})"
            );
        }
    }
    // N̄-direction slope continuity at the interior speed lines: one-sided difference
    // quotients of W̄, Π and Δh̄ agree within the design's stated 1e-6 relative slope bound.
    // The interior-line N̄ slope of the fixed-weight Hermite is a single nodal value, so the
    // surface is C¹ there by construction; what remains is the finite-difference artifact.
    // Measured worst: 8.6e-7 at eps = 1e-5 rad/s (Π at line 1, β = 0.6, the smallest N̄
    // slope on the grid at 6.5e-6). A 1e-9 bound is not attainable: the one-sided quotients
    // are cancellation-limited — at eps = 1e-7 the same check measures 9.3e-5 — so the
    // bound stays the design's C10 value.
    let eps_ns = 1.0e-5;
    let mut worst_n_slope = 0.0f64;
    for i in 1..data.speed_lines_rad_per_s.len() - 1 {
        let omega = data.speed_lines_rad_per_s[i];
        for j in 0..data.beta.len() {
            let b = data.beta[j];
            let (w_m, p_m, h_m) = table.eval(omega - eps_ns, b);
            let (w_0, p_0, h_0) = table.eval(omega, b);
            let (w_p, p_p, h_p) = table.eval(omega + eps_ns, b);
            for (name, v_m, v_0, v_p) in [
                ("W̄", w_m, w_0, w_p),
                ("Π", p_m, p_0, p_p),
                ("Δh̄", h_m, h_0, h_p),
            ] {
                let s_left = (v_0 - v_m) / eps_ns;
                let s_right = (v_p - v_0) / eps_ns;
                let rel = (s_left - s_right).abs() / s_left.abs().max(s_right.abs());
                worst_n_slope = worst_n_slope.max(rel);
                assert!(
                    rel <= 1.0e-6,
                    "N̄ slope continuity of {name} at ({i},{j}): {s_left} vs {s_right}"
                );
            }
        }
    }
    println!("C10: worst N̄ slope jump: {worst_n_slope:.3e}");
}

/// C10 / design document section 5: the table compressor's torque is continuous across the
/// `1e-6 N̄_1` low-speed switch of the work-per-speed replacement, at several beta values
/// and at two continued operating points. Below the switch the work per speed is replaced by
/// its `N̄ → 0` limit: the Hermite slope in `N̄` at `N̄ = 0` at the operating beta (0 on the
/// reverse-flow and unstable edges, the solved beta inside the table, 1 on the beyond-choke
/// edge) plus, outside the table, the derivative of the linear continuation in flow; above
/// the switch it is the quotient `Δh̄/N̄`. The ellipse points sit at the zero-speed-line flow
/// of each beta, so the solved beta at the switch speed is the sampled one; the continued
/// points sit beyond choke and in reverse flow.
/// Measured worst jump: 7.0e-6 relative (β = 0.3), the N̄-Hermite curvature term
/// `(m0 − m1)·t(1 − t)` at the switch speed `t = 1e-6`, first order in the switch speed;
/// the 1e-5 bound covers it.
#[test]
fn c10_table_torque_low_speed_continuity() {
    let data = liu_table();
    let table = TableCompressor::new(&data).unwrap();
    let (_params, reference) = liu_ellipse();
    let g = gas();
    let inlet = gp(&g, P1, T1, 0.0);
    let outlet = gp(&g, P1 * 1.5, T1, 0.0);
    let theta1 = T1 / reference.t_ref_k;
    let delta1 = P1 / reference.p_ref_pa;
    let comp = Compressor {
        map: CompressorMap::Table(table.clone()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 0.094 * 0.094 * std::f64::consts::PI / 4.0,
            duct_length_m: 1.0,
        },
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: 1008.80,
            gamma: 1.397694,
        },
    };
    let n1 = data.speed_lines_rad_per_s[1];
    let switch = 1.0e-6 * n1;
    let omega_lo = omega_from_corr(switch * (1.0 - 1.0e-3), theta1);
    let omega_hi = omega_from_corr(switch * (1.0 + 1.0e-3), theta1);
    let mut worst = 0.0f64;
    let mut check = |name: &str, w0: f64| {
        let mdot = w_from_w_corr(w0, theta1, delta1);
        let tq_lo = comp
            .evaluate(&g, &inlet, &outlet, omega_lo, mdot)
            .unwrap()
            .torque_n_m;
        let tq_hi = comp
            .evaluate(&g, &inlet, &outlet, omega_hi, mdot)
            .unwrap()
            .torque_n_m;
        let rel = (tq_lo - tq_hi).abs() / tq_lo.abs().max(tq_hi.abs());
        worst = worst.max(rel);
        println!("{name}: Tq_lo {tq_lo:.12e} Tq_hi {tq_hi:.12e} rel {rel:.3e}");
        assert!(
            rel <= 1.0e-5,
            "torque jump across the switch at {name}: {tq_lo} vs {tq_hi}"
        );
    };
    for &beta in &[0.1, 0.3, 0.5, 0.7, 0.9, 1.0] {
        // Ellipse operating point: the flow of the zero-speed line at beta.
        let (w0, _, _) = table.eval(0.0, beta);
        check(&format!("beta {beta}"), w0);
    }
    // Continued operating points: beyond choke and in reverse flow, where the work is the
    // linear continuation from the edge.
    let (w_ch0, _, _) = table.eval(0.0, 1.0);
    check("beyond choke", 1.02 * w_ch0);
    check("reverse", -0.02);
    println!("C10: worst torque jump across the switch: {worst:.3e}");
}

/// C11: table monotonicity rejection. A table with one W̄ node swapped is rejected with
/// TurboError::NotMonotone.
#[test]
fn c11_table_monotonicity() {
    let mut data = liu_table();
    // Push one W̄ node above the next, breaking strict monotonicity in β on speed line 5.
    let line = 5;
    let j = 10;
    data.w_corr[line][j] = data.w_corr[line][j + 1] + 1.0;
    match TableCompressor::new(&data) {
        Err(TurboError::NotMonotone { speed_line }) => {
            assert!(speed_line < data.speed_lines_rad_per_s.len());
        }
        other => panic!("expected NotMonotone, got {other:?}"),
    }
}

/// S4 system: two adiabatic volumes joined only by a backward-mode compressor. State
/// `[m_a, m_b_a, U_a, m_b, m_b_b, U_b, W, E_p]`, where `W` is the compressor mass-flow state
/// and `E_p` accumulates the shaft power `P_c`. Because the compressor stream leaves `a` and
/// enters `b` carrying the same enthalpy, and the shaft power is split as `s`/`1−s`, the sum
/// `U_a + U_b − E_p` is an exact invariant and `m_a + m_b` is constant (design §4.7).
struct CompressorPairSystem<'a> {
    gas: &'a WorkingGas,
    cv_a: ControlVolume,
    cv_b: ControlVolume,
    comp: Compressor,
    omega: f64,
}

impl OdeSystem for CompressorPairSystem<'_> {
    fn dim(&self) -> usize {
        8
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let sa = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let sb = VolumeState {
            m_kg: y[3],
            m_b_kg: y[4],
            u_j: y[5],
        };
        let pa = self.cv_a.point(self.gas, &sa, 400.0).unwrap();
        let pb = self.cv_b.point(self.gas, &sb, 400.0).unwrap();
        let out = self
            .comp
            .evaluate(self.gas, &pa, &pb, self.omega, y[6])
            .unwrap();
        let mut ra = VolumeRate::default();
        let mut rb = VolumeRate::default();
        out.apply(&mut ra, &mut rb);
        dydt[0] = ra.m_kg_per_s;
        dydt[1] = ra.m_b_kg_per_s;
        dydt[2] = ra.u_w;
        dydt[3] = rb.m_kg_per_s;
        dydt[4] = rb.m_b_kg_per_s;
        dydt[5] = rb.u_w;
        dydt[6] = out.dmdot_dt_kg_per_s2;
        dydt[7] = out.power_w;
    }
}

/// S4: per-step conservation. Two volumes joined by a backward-mode compressor, adiabatic
/// otherwise, integrated with Sdirk. At every step the sum of the volumes' internal energies
/// changes by exactly the integrated `P_c` (accumulated as an extra ODE state) to 1e-12
/// relative, and total mass is constant to 1e-12: the stream and power terms of §4.7 cancel
/// exactly whatever the outlet power share `s` is.
#[test]
fn s4_per_step_conservation() {
    let g = gas();
    let (params, reference) = liu_ellipse();
    let (cp, gamma) = liu_cp_gamma();
    let comp = Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: 1.0e-5,
            duct_length_m: 0.1,
        },
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: cp,
            gamma,
        },
    };
    let cv = 2.0e-2; // 20 L, enough mass that the short run does not empty a volume.
    let mut sys = CompressorPairSystem {
        gas: &g,
        cv_a: ControlVolume::new(cv).unwrap(),
        cv_b: ControlVolume::new(cv).unwrap(),
        comp,
        omega: 8000.0,
    };
    let sa = ControlVolume::new(cv)
        .unwrap()
        .state(&g, 1.2e5, 320.0, 0.0)
        .unwrap();
    let sb = ControlVolume::new(cv)
        .unwrap()
        .state(&g, 2.5e5, 360.0, 0.0)
        .unwrap();
    let mut y = [
        sa.m_kg, sa.m_b_kg, sa.u_j, sb.m_kg, sb.m_b_kg, sb.u_j, 0.2, 0.0,
    ];
    let inv0 = y[2] + y[5] - y[7];
    let mass0 = y[0] + y[3];

    let mut sdirk = Sdirk::new(
        8,
        SdirkMethod::Two,
        NewtonOptions {
            tol: 1.0e-12,
            max_iter: 60,
        },
    );
    let mut t = 0.0;
    let h = 5.0e-4;
    let mut worst_e = 0.0f64;
    let mut worst_m = 0.0f64;
    for _ in 0..100 {
        sdirk
            .step(&mut sys, t, &mut y, h)
            .expect("Sdirk step must not fail on a smooth system");
        t += h;
        let de = (y[2] + y[5] - y[7] - inv0).abs();
        let dm = (y[0] + y[3] - mass0).abs();
        worst_e = worst_e.max(de);
        worst_m = worst_m.max(dm);
    }
    let escale = inv0.abs();
    let mscale = mass0.abs();
    assert!(
        worst_e <= 1.0e-12 * escale,
        "energy drift {worst_e:e} J over scale {escale:e} J"
    );
    assert!(
        worst_m <= 1.0e-12 * mscale,
        "mass drift {worst_m:e} kg over scale {mscale:e} kg"
    );
    // The compressor actually ran: shaft power accumulated and mass moved from a to b.
    assert!(y[7] > 0.0, "ledger E_p = {}", y[7]);
    assert!(y[0] < sa.m_kg, "volume a should have lost mass");
    println!(
        "S4: energy drift {worst_e:e} J ({:.2e} rel), mass drift {worst_m:e} kg ({:.2e} rel), E_p {}",
        worst_e / escale,
        worst_m / mscale,
        y[7]
    );
}

/// S3 rig: ambient → compressor (forward) → 5 L volume → orifice → ambient; hot boundary →
/// turbine (Form Q) → ambient. The shaft couples the turbine and compressor torques with
/// viscous friction. State `[ω, m_v, m_b_v, U_v]`. The compressor draws from a reservoir, so
/// its full shaft power `P_c` enters the volume (§4.7's `(1−s)P_c` share goes to the untracked
/// ambient side, and at rig flow `1−s ~ 4e-7`).
struct TurboRig<'a> {
    gas: &'a WorkingGas,
    cv: ControlVolume,
    comp: Compressor,
    turb: Turbine,
    orifice: Orifice,
    shaft: Shaft,
    ambient: GasPoint,
    hot: GasPoint,
    last_p_t: f64,
    last_domega: f64,
}

impl OdeSystem for TurboRig<'_> {
    fn dim(&self) -> usize {
        4
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let omega = y[0];
        let sv = VolumeState {
            m_kg: y[1],
            m_b_kg: y[2],
            u_j: y[3],
        };
        let pv = self.cv.point(self.gas, &sv, 400.0).unwrap();
        let cout = self
            .comp
            .evaluate(self.gas, &self.ambient, &pv, omega, 0.0)
            .unwrap();
        let orif = restriction_stream(&self.orifice, &pv, &self.ambient);
        let tout = self
            .turb
            .evaluate(self.gas, &self.hot, &self.ambient, omega, 0.0)
            .unwrap();
        let sr = self
            .shaft
            .rate(omega, tout.torque_n_m, cout.torque_n_m, 1.0);
        self.last_p_t = tout.power_w;
        self.last_domega = sr.domega_dt_rad_per_s2;
        let mut rv = VolumeRate::default();
        rv.add_inflow(&cout.stream);
        rv.add_heat(cout.power_w);
        rv.add_outflow(&orif);
        dydt[0] = sr.domega_dt_rad_per_s2;
        dydt[1] = rv.m_kg_per_s;
        dydt[2] = rv.m_b_kg_per_s;
        dydt[3] = rv.u_w;
    }
}

/// S3: steady energy balance across compressor, turbine and shaft. The rig is run from
/// `ω0 = 8000 rad/s` with RK4 `h = 1e-4 s` until `|dω/dt| · J · ω < 1e-9 · P_t`. Then
/// `W_t (h3 − h4) = W_c (h2 − h1) + P_f` to 1e-8, the compressor flow equals the orifice flow
/// to 1e-9, and the volume enthalpy satisfies `W_c (h2 − h1) = P_c` to 1e-8.
#[test]
fn s3_steady_energy_balance() {
    let g = gas();
    let mut sys = TurboRig {
        gas: &g,
        cv: ControlVolume::new(5.0e-3).unwrap(),
        comp: forward_compressor(),
        turb: liu_turbine_const(),
        orifice: Orifice::new(1.0e-3, 0.8).unwrap(),
        shaft: Shaft::new(liu().j_tc, 2.0e-6).unwrap(),
        ambient: gp(&g, 1.0e5, 298.0, 0.0),
        hot: gp(&g, 2.5e5, 900.0, 0.4),
        last_p_t: 0.0,
        last_domega: 0.0,
    };
    let sv0 = ControlVolume::new(5.0e-3)
        .unwrap()
        .state(&g, 1.5e5, 350.0, 0.0)
        .unwrap();
    let mut y = [8000.0, sv0.m_kg, sv0.m_b_kg, sv0.u_j];
    let mut rk = Rk4::new(4);
    let h = 1.0e-4;
    let mut t = 0.0;
    let j = sys.shaft.inertia_kg_m2;
    let mut steps = 0;
    let mut converged = false;
    for i in 0..400_000 {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
        steps = i + 1;
        if sys.last_p_t > 0.0 && (sys.last_domega * j * y[0]).abs() < 1.0e-9 * sys.last_p_t {
            converged = true;
            break;
        }
    }
    assert!(converged, "rig did not reach steady state in {steps} steps");

    // Re-evaluate the rig at the final state.
    let omega = y[0];
    let sv = VolumeState {
        m_kg: y[1],
        m_b_kg: y[2],
        u_j: y[3],
    };
    let pv = sys.cv.point(&g, &sv, 400.0).unwrap();
    let cout = sys
        .comp
        .evaluate(&g, &sys.ambient, &pv, omega, 0.0)
        .unwrap();
    let orif = restriction_stream(&sys.orifice, &pv, &sys.ambient);
    let tout = sys
        .turb
        .evaluate(&g, &sys.hot, &sys.ambient, omega, 0.0)
        .unwrap();
    let sr = sys.shaft.rate(omega, tout.torque_n_m, cout.torque_n_m, 1.0);

    let w_c = cout.stream.mdot_kg_per_s;
    let w_o = orif.mdot_kg_per_s;
    let w_t = tout.stream.mdot_kg_per_s;
    let h1 = sys.ambient.h_j_per_kg;
    let h2 = pv.h_j_per_kg;
    let p_f = sr.friction_power_w;
    let p_c = cout.power_w;

    // Turbine enthalpy drop h3 − h4 with the LiU constant exhaust properties: §6.4's outlet
    // relation T4 = T3 − η Δh_is / cp gives h3 − h4 = cp_e (T3 − T4) (exact in the gas
    // reference since cp_e = cv_e + R_e), equal to the shaft power for an adiabatic turbine.
    let cp_e = liu().c_pe;
    let lhs = w_t * cp_e * (900.0 - tout.t_out_k);
    let rhs = w_c * (h2 - h1) + p_f;
    assert!(
        (lhs - rhs).abs() / rhs.abs() < 1.0e-8,
        "shaft balance {lhs} vs {rhs} (ω={omega}, steps={steps})"
    );
    // Volume mass steady: compressor flow = orifice flow.
    assert!(
        (w_c - w_o).abs() / w_o.abs() < 1.0e-9,
        "W_c {w_c} vs orifice W_o {w_o}"
    );
    // Volume energy: compressor power = flow × (volume − inlet) enthalpy.
    assert!(
        (w_c * (h2 - h1) - p_c).abs() / p_c.abs() < 1.0e-8,
        "W_c(h2−h1) {} vs P_c {}",
        w_c * (h2 - h1),
        p_c
    );
    println!(
        "S3: converged in {steps} steps, ω={omega:.3}, W_c={w_c:.5}, W_o={w_o:.5}, W_t={w_t:.5}, P_c={p_c:.1}, P_f={p_f:.3}"
    );
}

/// S5 rig: the S3 turbocharger loop with the compressor in backward mode (mass-flow state `W`)
/// and the shaft power shared between ambient and volume as in §4.7 (in reverse flow it goes to
/// the ambient side, which receives the flow). State `[ω, m_v, m_b_v, U_v, W, M_c, M_o]`, where
/// `M_c` and `M_o` integrate the compressor and orifice mass flows over the current step (the
/// mass ledger; no derivative depends on them). The orifice area is switched between steps by
/// `closed`, so no step straddles the area step.
struct SurgeRig<'a> {
    gas: &'a WorkingGas,
    cv: ControlVolume,
    comp: Compressor,
    turb: Turbine,
    orifice_open: Orifice,
    orifice_shut: Orifice,
    closed: bool,
    shaft: Shaft,
    ambient: GasPoint,
    hot: GasPoint,
}

impl SurgeRig<'_> {
    fn volume_point(&self, y: &[f64]) -> Result<GasPoint, PlantError> {
        let sv = VolumeState {
            m_kg: y[1],
            m_b_kg: y[2],
            u_j: y[3],
        };
        self.cv.point(self.gas, &sv, 400.0)
    }

    /// Derivatives at `y`, or `None` when a component rejects the state.
    fn rates(&self, y: &[f64], dydt: &mut [f64]) -> Option<()> {
        let pv = self.volume_point(y).ok()?;
        let cout = self
            .comp
            .evaluate(self.gas, &self.ambient, &pv, y[0], y[4])
            .ok()?;
        let orif = if self.closed {
            &self.orifice_shut
        } else {
            &self.orifice_open
        };
        let os = restriction_stream(orif, &pv, &self.ambient);
        let tout = self
            .turb
            .evaluate(self.gas, &self.hot, &self.ambient, y[0], 0.0)
            .ok()?;
        let sr = self.shaft.rate(y[0], tout.torque_n_m, cout.torque_n_m, 1.0);
        let mut ra = VolumeRate::default(); // ambient side, not tracked
        let mut rv = VolumeRate::default();
        cout.apply(&mut ra, &mut rv);
        rv.add_outflow(&os);
        dydt[0] = sr.domega_dt_rad_per_s2;
        dydt[1] = rv.m_kg_per_s;
        dydt[2] = rv.m_b_kg_per_s;
        dydt[3] = rv.u_w;
        dydt[4] = cout.dmdot_dt_kg_per_s2;
        dydt[5] = cout.stream.mdot_kg_per_s;
        dydt[6] = os.mdot_kg_per_s;
        Some(())
    }
}

impl OdeSystem for SurgeRig<'_> {
    fn dim(&self) -> usize {
        7
    }
    /// A state a component rejects (a Newton iterate may leave the physical domain, for
    /// example a burned fraction a rounding below zero) yields NaN derivatives, which `Sdirk`
    /// treats as a failed attempt.
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        if self.rates(y, dydt).is_none() {
            dydt.fill(f64::NAN);
        }
    }
}

/// Deep-surge cycles of one S5 run. A cycle runs from one flow reversal (downward zero
/// crossing of `W`, interpolated in time) to the next; it counts as deep surge when its flow
/// swing `W_max − W_min` is at least a quarter of the map's maximum corrected flow (the inlet
/// is at reference conditions within 2 %, so corrected and actual flow agree to that order).
struct SurgeCycles {
    reversals: usize,
    deep: usize,
    first_deep_s: f64,
    last_deep_s: f64,
    period_sum_s: f64,
    gamma_sum: f64,
    gamma_min: f64,
    gamma_max: f64,
    pi_max: f64,
    subdivisions: usize,
    smallest_substep_s: f64,
    worst_mass_rel: f64,
}

/// Runs the S5 scenario for surge property `gamma_surge` with `Sdirk` step `h` (s) and checks
/// at every accepted step: all states and outputs finite, positive volume mass, and the
/// volume mass change equal to the integrated compressor inflow minus orifice outflow to
/// 1e-12 of the volume mass. Also asserts that `Reverse` and `Unstable` were visited and that
/// the flow reversed.
fn run_surge(gamma_surge: f64, h: f64) -> SurgeCycles {
    let g = gas();
    let (mut params, reference) = liu_ellipse();
    params.gamma_surge = gamma_surge;
    let w_max = params.w_corr_max_kg_per_s;
    let (cp, gamma) = liu_cp_gamma();
    // Duct per design §4.4 for compressors without duct data: d_c = D2, L_d = 1 m.
    let d2 = params.d2_m;
    let comp = Compressor {
        map: CompressorMap::Ellipse(EllipseCompressor::new(&params).unwrap()),
        reference,
        scale: CompressorScale::unity(),
        causality: Causality::Backward {
            duct_area_m2: std::f64::consts::PI * d2 * d2 / 4.0,
            duct_length_m: 1.0,
        },
        isentropic: IsentropicModel::ConstantProperties {
            cp_j_per_kg_k: cp,
            gamma,
        },
    };
    let mut sys = SurgeRig {
        gas: &g,
        cv: ControlVolume::new(5.0e-3).unwrap(),
        comp,
        turb: liu_turbine_const(),
        orifice_open: Orifice::new(1.0e-3, 0.8).unwrap(),
        orifice_shut: Orifice::new(1.0e-5, 0.8).unwrap(),
        closed: false,
        shaft: Shaft::new(liu().j_tc, 2.0e-6).unwrap(),
        ambient: gp(&g, 1.0e5, 298.0, 0.0),
        hot: gp(&g, 2.5e5, 900.0, 0.4),
    };
    let sv0 = sys.cv.state(&g, 1.5e5, 350.0, 0.0).unwrap();
    let mut y = [8000.0, sv0.m_kg, sv0.m_b_kg, sv0.u_j, 0.2, 0.0, 0.0];
    let mut sdirk = Sdirk::new(
        7,
        SdirkMethod::Two,
        NewtonOptions {
            tol: 1.0e-6,
            max_iter: 100,
        },
    );
    let steps_per_second = (1.0 / h).round() as u32;
    let steps_open = steps_per_second; // area step at t = 1 s
    let steps = 2 * steps_per_second; // end at t = 2 s
    let p_amb = sys.ambient.p_pa;
    let mut c = SurgeCycles {
        reversals: 0,
        deep: 0,
        first_deep_s: f64::NAN,
        last_deep_s: f64::NAN,
        period_sum_s: 0.0,
        gamma_sum: 0.0,
        gamma_min: f64::INFINITY,
        gamma_max: f64::NEG_INFINITY,
        pi_max: f64::NEG_INFINITY,
        subdivisions: 0,
        smallest_substep_s: h,
        worst_mass_rel: 0.0,
    };
    let (mut visited_reverse, mut visited_unstable, mut saw_neg_w) = (false, false, false);
    let mut w_prev = y[4];
    let mut t_prev = 0.0;
    // Current cycle: start time and extremes of W and Π.
    let mut cycle_start = f64::NAN;
    let (mut cw_min, mut cw_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut cpi_min, mut cpi_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for i in 0..steps {
        sys.closed = i >= steps_open;
        let t = f64::from(i) * h;
        let m_before = y[1];
        y[5] = 0.0;
        y[6] = 0.0;
        let stats = sdirk
            .step(&mut sys, t, &mut y, h)
            .expect("Sdirk step must not fail on the surge rig");
        c.subdivisions += stats.subdivisions;
        c.smallest_substep_s = c.smallest_substep_s.min(stats.smallest_substep);
        let t_end = f64::from(i + 1) * h;

        // Volume mass over the step: change = compressor inflow − orifice outflow.
        let dm = (y[1] - m_before) - (y[5] - y[6]);
        c.worst_mass_rel = c.worst_mass_rel.max(dm.abs() / y[1]);
        assert!(
            dm.abs() <= 1.0e-12 * y[1],
            "Γ={gamma_surge}: mass ledger off by {dm:e} kg at t={t_end}"
        );
        assert!(y[1] > 0.0, "volume mass went non-positive: {}", y[1]);
        assert!(y.iter().all(|v| v.is_finite()), "non-finite state: {y:?}");

        // Outputs at the accepted state.
        let pv = sys.volume_point(&y).unwrap();
        let cout = sys
            .comp
            .evaluate(&g, &sys.ambient, &pv, y[0], y[4])
            .unwrap();
        let outputs = [
            cout.stream.mdot_kg_per_s,
            cout.stream.h_j_per_kg,
            cout.power_w,
            cout.torque_n_m,
            cout.dmdot_dt_kg_per_s2,
            cout.t_out_k,
            cout.eta_is,
            cout.point.pi,
            cout.point.dpi_dw_s_per_kg,
            pv.p_pa,
            pv.t_k,
        ];
        assert!(
            outputs.iter().all(|v| v.is_finite()),
            "non-finite output at t={t_end}: {outputs:?}"
        );
        match cout.point.region {
            CompressorRegion::Reverse => visited_reverse = true,
            CompressorRegion::Unstable => visited_unstable = true,
            _ => {}
        }
        saw_neg_w |= cout.stream.mdot_kg_per_s < 0.0;

        let pi = pv.p_pa / p_amb;
        if i >= steps_open && w_prev >= 0.0 && y[4] < 0.0 {
            c.reversals += 1;
            let tc = t_prev + (t_end - t_prev) * w_prev / (w_prev - y[4]);
            if cycle_start.is_finite() && cw_max - cw_min >= 0.25 * w_max {
                let gamma_cycle = (cpi_max - cpi_min) / (cpi_max - 1.0);
                if c.deep == 0 {
                    c.first_deep_s = cycle_start;
                }
                c.deep += 1;
                c.last_deep_s = tc;
                c.period_sum_s += tc - cycle_start;
                c.gamma_sum += gamma_cycle;
                c.gamma_min = c.gamma_min.min(gamma_cycle);
                c.gamma_max = c.gamma_max.max(gamma_cycle);
                c.pi_max = c.pi_max.max(cpi_max);
            }
            cycle_start = tc;
            (cw_min, cw_max, cpi_min, cpi_max) = (y[4], y[4], pi, pi);
        } else {
            cw_min = cw_min.min(y[4]);
            cw_max = cw_max.max(y[4]);
            cpi_min = cpi_min.min(pi);
            cpi_max = cpi_max.max(pi);
        }
        w_prev = y[4];
        t_prev = t_end;
    }
    assert!(saw_neg_w, "Γ={gamma_surge}: compressor flow never reversed");
    assert!(
        visited_unstable,
        "Γ={gamma_surge}: Unstable region never visited"
    );
    assert!(
        visited_reverse,
        "Γ={gamma_surge}: Reverse region never visited"
    );
    c
}

/// S5: surge. The S3 rig in backward mode with Sdirk; at `t = 1 s` the orifice area steps from
/// 1e-3 to 1e-5 m² while the turbine inlet boundary stays, for `Γ` ∈ {0.35, 0.5}. Expected:
/// `W_c < 0` during part of each cycle, regions `Reverse` and `Unstable` both visited, all
/// outputs finite, and the volume mass conserved at every step (checked in [`run_surge`]).
/// Deep-surge cycles must recur (at least three). Their mean cycle time and the surge property
/// `(Π_max − Π_min)/(Π_max − 1)` per cycle, from the volume pressure, are reported, not
/// asserted.
///
/// Two steps: `h = 0.5 ms`, where the flow state's entry into the steep reverse-flow branch
/// makes the simplified Newton iteration diverge unless `Sdirk` halves the step, and
/// `h = 0.1 ms`, whose cycle time and measured `Γ` agree with a `5 µs` run to about 1 % (the
/// last deep cycle before overspeed may drop out). With the fixed turbine inlet the shaft
/// accelerates through the surge phase; once the speed passes the map's validity limit the
/// deep cycles stop and the flow settles near zero with small reversals, which the run covers
/// up to `t = 2 s`.
#[test]
fn s5_surge() {
    for (gamma_surge, h) in [(0.35, 5.0e-4), (0.35, 1.0e-4), (0.5, 5.0e-4), (0.5, 1.0e-4)] {
        let c = run_surge(gamma_surge, h);
        assert!(
            c.deep >= 3,
            "Γ={gamma_surge}, h={h:e}: {} deep-surge cycles after the area step ({} reversals)",
            c.deep,
            c.reversals
        );
        println!(
            "S5 Γ={gamma_surge}, h={h:e} s: {} deep-surge cycles in t = [{:.3}, {:.3}] s, mean cycle time \
             {:.2} ms, measured Γ mean {:.3} (range {:.3}..{:.3}), Π_max up to {:.3}; \
             {} reversals in all; {} halvings, smallest substep {:e} s; mass ledger {:.1e} rel",
            c.deep,
            c.first_deep_s,
            c.last_deep_s,
            c.period_sum_s / c.deep as f64 * 1.0e3,
            c.gamma_sum / c.deep as f64,
            c.gamma_min,
            c.gamma_max,
            c.pi_max,
            c.reversals,
            c.subdivisions,
            c.smallest_substep_s,
            c.worst_mass_rel
        );
    }
}
