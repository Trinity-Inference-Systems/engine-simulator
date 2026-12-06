//! Physics tests of the heat exchanger core: the effectiveness closed forms against
//! hand values, limits and monotonicity, the NTU inversion round trip, the gas
//! enthalpy form of (G1)–(G4), energy conservation across a cooler with the heat
//! ledger, zero and reversed flow, fouling, the Deere charge air cooler rated point,
//! and the pressure-drop area of (P1). These are the design document's "Verification:
//! heat exchanger core" tests 1–9.

use esim_flow::Orifice;
use esim_plant::{
    Arrangement, ControlVolume, DesignPoint, Fouling, GasPoint, HeatExchanger, Inlet, Side,
    VolumeRate, VolumeState, cool_stream, effective_area_from_dp, effectiveness,
    gas_capacity_rate_w_per_k, ntu_for_effectiveness, restriction_stream,
};
use esim_solve::{NewtonOptions, OdeSystem, Rk4, Sdirk, SdirkMethod};
use esim_thermo::{DryAir, Fuel, WorkingGas};

/// Standard dry air burning diesel C H_1.8 O_0: the working gas of every test.
fn working_gas() -> WorkingGas {
    let air = DryAir::standard().mixture();
    let fuel = Fuel::new(1.8, 0.0).unwrap();
    WorkingGas::new(air, &fuel).unwrap()
}

/// A constant gas point at (p, T, f), built directly from the gas properties.
fn constant_point(gas: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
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

/// The charge air cooler of the Deere 4045HF285, built from the document's calibrated
/// design point: design effectiveness 0.6924, hot capacity rate 162.1 W/K, cooling-air
/// capacity rate 2428 W/K ((46.4 + 14.3) kW / 25 K, A2), hot-side share 0.5 (A6),
/// turbulent exponents 0.8, crossflow with the cooling air mixed (A3).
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

/// Design-doc test 1: the effectiveness closed forms (E0)–(E4) against hand values
/// computed from the formulas, absolute tolerance 1e-6.
#[test]
fn effectiveness_closed_forms() {
    let tol = 1.0e-6;
    // Parallel (E1), Example 3.5: NTU 1.5, R 0.5.
    let e1 = effectiveness(&Arrangement::ParallelFlow, 1.5, 0.5, Side::Cold);
    assert!((e1 - 0.596401).abs() < tol, "E1 = {e1}");
    // Counterflow (E2).
    let e2a = effectiveness(&Arrangement::Counterflow, 1.0, 0.5, Side::Cold);
    assert!((e2a - 0.564733).abs() < tol, "E2(1, 0.5) = {e2a}");
    let e2b = effectiveness(&Arrangement::Counterflow, 2.0, 0.5, Side::Cold);
    assert!((e2b - 0.774600).abs() < tol, "E2(2, 0.5) = {e2b}");
    // Counterflow balanced (E2'): NTU 3, R 1.
    let e2c = effectiveness(&Arrangement::Counterflow, 3.0, 1.0, Side::Cold);
    assert!((e2c - 0.75).abs() < tol, "E2'(3, 1) = {e2c}");
    // Crossflow, C_max mixed (E3): mixed side Hot, C_min side Cold.
    let e3 = effectiveness(
        &Arrangement::Crossflow { mixed: Side::Hot },
        1.0,
        0.5,
        Side::Cold,
    );
    assert!((e3 - 0.541969).abs() < tol, "E3 = {e3}");
    // Crossflow, C_min mixed (E4): mixed side Cold, C_min side Cold.
    let e4 = effectiveness(
        &Arrangement::Crossflow { mixed: Side::Cold },
        1.0,
        0.5,
        Side::Cold,
    );
    assert!((e4 - 0.544764).abs() < tol, "E4 = {e4}");
    // (E3) and (E4) agree at R = 1.
    let e3r1 = effectiveness(
        &Arrangement::Crossflow { mixed: Side::Hot },
        1.0,
        1.0,
        Side::Cold,
    );
    let e4r1 = effectiveness(
        &Arrangement::Crossflow { mixed: Side::Cold },
        1.0,
        1.0,
        Side::Cold,
    );
    assert!((e3r1 - 0.468536).abs() < tol, "E3(R=1) = {e3r1}");
    assert!((e4r1 - 0.468536).abs() < tol, "E4(R=1) = {e4r1}");
    assert!((e3r1 - e4r1).abs() < 1.0e-12, "E3 and E4 disagree at R=1");
    // Any form at R -> 0: (E0) = 1 - e^-1.
    let one_minus_e_inv = 1.0 - 1.0 / std::f64::consts::E;
    for arrangement in [
        Arrangement::ParallelFlow,
        Arrangement::Counterflow,
        Arrangement::Crossflow { mixed: Side::Hot },
        Arrangement::Crossflow { mixed: Side::Cold },
    ] {
        let e0 = effectiveness(&arrangement, 1.0, 1.0e-12, Side::Cold);
        assert!((e0 - one_minus_e_inv).abs() < tol, "E0 = {e0}");
        assert!((e0 - 0.632121).abs() < tol, "E0 vs doc = {e0}");
    }
}

/// Design-doc test 2: limits and monotonicity of every form: `eps(0, R) = 0`; `eps`
/// strictly increasing in NTU and non-increasing in R; `eps < 1`; the `NTU -> infinity`
/// limits of parallel and counterflow; and the continuity of (E2) across the balanced
/// switch at `|1 - R| = 1e-9` (relative jump below 1e-8).
#[test]
fn limits_and_monotonicity() {
    let arrangements = [
        Arrangement::ParallelFlow,
        Arrangement::Counterflow,
        Arrangement::Crossflow { mixed: Side::Hot },
        Arrangement::Crossflow { mixed: Side::Cold },
    ];
    for arr in &arrangements {
        for r in [0.1, 0.5, 0.9, 1.0] {
            // eps(0, R) = 0.
            assert_eq!(effectiveness(arr, 0.0, r, Side::Cold), 0.0);
            // Strictly increasing in NTU.
            let mut prev = 0.0;
            for &ntu in &[0.01, 0.1, 1.0, 10.0] {
                let e = effectiveness(arr, ntu, r, Side::Cold);
                assert!(e > prev, "{arr:?} not increasing at NTU {ntu}, R {r}");
                assert!(e < 1.0, "{arr:?} eps >= 1 at NTU {ntu}, R {r}");
                prev = e;
            }
            // Non-increasing in R at fixed NTU.
            let mut prev = f64::MAX;
            for &rr in &[0.1, 0.5, 0.9, 1.0] {
                let e = effectiveness(arr, 1.0, rr, Side::Cold);
                assert!(e <= prev, "{arr:?} increasing in R at {rr}");
                prev = e;
            }
        }
        // NTU -> infinity limits.
        let e_par = effectiveness(&Arrangement::ParallelFlow, 1.0e6, 0.5, Side::Cold);
        assert!(
            (e_par - 1.0 / 1.5).abs() < 1.0e-9,
            "parallel limit = {e_par}, expected {}",
            1.0 / 1.5
        );
        let e_cf = effectiveness(&Arrangement::Counterflow, 1.0e6, 0.5, Side::Cold);
        assert!(e_cf > 1.0 - 1.0e-9, "counterflow limit = {e_cf}");
    }
    // Continuity of (E2) across |1 - R| = 1e-9: the balanced form (E2') and the
    // general form agree to within a relative jump of 1e-8.
    let below = effectiveness(
        &Arrangement::Counterflow,
        3.0,
        1.0 - 1.000001e-9,
        Side::Cold,
    );
    let above = effectiveness(
        &Arrangement::Counterflow,
        3.0,
        1.0 - 0.999999e-9,
        Side::Cold,
    );
    let jump = (below - above).abs() / below;
    assert!(jump < 1.0e-8, "E2 switch jump = {jump:e}");
}

/// Design-doc test 3: the NTU inversion round trip: `NTU(eps(NTU, R), R)` recovers
/// `NTU` to 1e-10 relative for NTU in [0.01, 10] and R in {0, 0.1, 0.5, 0.9, 1},
/// each form. Exception: parallel flow with R >= 0.9 at NTU = 10 is ill-conditioned
/// in f64 — eps there lies within 2e-9 of its NTU -> infinity limit 1/(1+R), and no
/// root find on the stored eps can do better than ~3e-9 relative; that corner is
/// checked at 1e-8 instead.
#[test]
fn ntu_inversion_round_trip() {
    let forms = [
        (Arrangement::ParallelFlow, Side::Cold),
        (Arrangement::Counterflow, Side::Cold),
        (Arrangement::Crossflow { mixed: Side::Hot }, Side::Cold),
        (Arrangement::Crossflow { mixed: Side::Cold }, Side::Cold),
    ];
    for (arr, side) in &forms {
        for &r in &[0.0_f64, 0.1, 0.5, 0.9, 1.0] {
            for &ntu in &[0.01, 0.1, 1.0, 10.0] {
                let eps = effectiveness(arr, ntu, r.max(1.0e-12), *side);
                let got = ntu_for_effectiveness(arr, eps, r, *side).unwrap();
                let rel = (got - ntu).abs() / ntu;
                let ill_conditioned =
                    matches!(arr, Arrangement::ParallelFlow) && r >= 0.9 && ntu == 10.0;
                let tol = if ill_conditioned { 1.0e-8 } else { 1.0e-10 };
                assert!(
                    rel < tol,
                    "{arr:?} R={r} NTU={ntu}: got {got}, rel error {rel:e}"
                );
            }
        }
    }
    // An unreachable target is rejected, and eps = 0 gives NTU = 0.
    assert!(ntu_for_effectiveness(&Arrangement::ParallelFlow, 1.0, 0.5, Side::Cold).is_err());
    assert_eq!(
        ntu_for_effectiveness(&Arrangement::Counterflow, 0.0, 0.5, Side::Cold).unwrap(),
        0.0
    );
}

/// Design-doc test 4: the gas enthalpy form. With eps = 1 the outlet enthalpy equals
/// `h(298.15 K)` to rounding, whatever `cp(T)` does in between; with eps = 0.5
/// (counterflow, R = 1, NTU = 1, where (E2') gives exactly 0.5) the duty equals
/// `0.5 * |mdot| * [h(425.55) - h(298.15)]` exactly.
#[test]
fn gas_enthalpy_form() {
    let gas = working_gas();
    let t_in_k = 425.55;
    let t_other_k = 298.15;
    let mdot = 0.16003;
    let h_in = gas.h_j_per_kg(t_in_k, 0.0);
    let h_other = gas.h_j_per_kg(t_other_k, 0.0);
    let c_hot = gas_capacity_rate_w_per_k(&gas, mdot, t_in_k, t_other_k, 0.0);
    let pt = constant_point(&gas, 2.0e5, t_in_k, 0.0);

    // eps = 1: a design effectiveness of 1 - 1e-16 inverts (E0) to NTU = 36.8, where
    // exp(-NTU) underflows the eps difference and eps evaluates to 1 - 1.1e-16.
    let design = DesignPoint {
        eps: 1.0 - 1.0e-16,
        c_hot_w_per_k: c_hot,
        c_cold_w_per_k: 1.0e14 * c_hot,
        mdot_hot_ref_kg_per_s: mdot,
        mdot_cold_ref_kg_per_s: 1.0,
    };
    let hx =
        HeatExchanger::from_design(Arrangement::Counterflow, &design, 0.5, (0.8, 0.8)).unwrap();
    let cold = Inlet {
        mdot_kg_per_s: 1.0,
        c_w_per_k: 1.0e14 * c_hot,
        t_k: t_other_k,
    };
    let cooled = cool_stream(&hx, &gas, &pt, mdot, &cold, &Fouling::default());
    let h_out = cooled.stream.h_j_per_kg;
    assert!(
        (h_out - h_other).abs() <= 1.0e-12 * h_other.abs(),
        "eps=1 outlet h = {h_out}, expected {}",
        h_other
    );
    assert!(
        (cooled.q_w - mdot * (h_in - h_other)).abs() <= 1.0e-12 * mdot * (h_in - h_other),
        "eps=1 duty = {}",
        cooled.q_w
    );

    // eps = 0.5: balanced counterflow at NTU = 1, where (E2') is exactly NTU/(1+NTU).
    let cp_air = gas.cp_j_per_kg_k(t_other_k, 0.0);
    let design = DesignPoint {
        eps: 0.5,
        c_hot_w_per_k: c_hot,
        c_cold_w_per_k: c_hot,
        mdot_hot_ref_kg_per_s: mdot,
        mdot_cold_ref_kg_per_s: c_hot / cp_air,
    };
    let hx =
        HeatExchanger::from_design(Arrangement::Counterflow, &design, 0.5, (0.8, 0.8)).unwrap();
    let cold = Inlet {
        mdot_kg_per_s: c_hot / cp_air,
        c_w_per_k: c_hot,
        t_k: t_other_k,
    };
    let cooled = cool_stream(&hx, &gas, &pt, mdot, &cold, &Fouling::default());
    let q_expected = 0.5 * mdot * (h_in - h_other);
    assert!(
        (cooled.q_w - q_expected).abs() <= 1.0e-12 * q_expected,
        "eps=0.5 duty = {}, expected {q_expected}",
        cooled.q_w
    );
    // The outlet stream keeps mdot and f, with h reduced by Q/|mdot| (G4).
    assert_eq!(cooled.stream.mdot_kg_per_s, mdot);
    assert_eq!(cooled.stream.f, 0.0);
    assert!(
        (cooled.stream.h_j_per_kg - (h_in - cooled.q_w / mdot)).abs() <= 1.0e-12 * h_in.abs(),
        "G4 enthalpy"
    );
}

/// Two control volumes joined by an orifice carrying a cooler, each also connected to
/// a constant reservoir; the state is
/// `[m1, mb1, U1, m2, mb2, U2, E_ledger, E_flow]`. `E_ledger` integrates the cooler
/// duty and `E_flow` the enthalpy the streams take out to the reservoirs, so
/// `U1 + U2 + E_ledger + E_flow` is a linear invariant of the exact system.
struct CoolerPairSystem<'a> {
    gas: &'a WorkingGas,
    cv_up: ControlVolume,
    cv_down: ControlVolume,
    orifice_link: Orifice,
    orifice_hot: Orifice,
    orifice_cold: Orifice,
    res_hot: GasPoint,
    res_cold: GasPoint,
    hx: HeatExchanger,
    cold_inlet: Inlet,
}

impl OdeSystem for CoolerPairSystem<'_> {
    fn dim(&self) -> usize {
        8
    }

    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let s1 = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let s2 = VolumeState {
            m_kg: y[3],
            m_b_kg: y[4],
            u_j: y[5],
        };
        let pt1 = self.cv_up.point(self.gas, &s1, 400.0).unwrap();
        let pt2 = self.cv_down.point(self.gas, &s2, 400.0).unwrap();
        let mut r1 = VolumeRate::default();
        let mut r2 = VolumeRate::default();
        // Reservoir connections: outflow convention handles both directions.
        let sh = restriction_stream(&self.orifice_hot, &pt1, &self.res_hot);
        r1.add_outflow(&sh);
        let sc = restriction_stream(&self.orifice_cold, &pt2, &self.res_cold);
        r2.add_outflow(&sc);
        // The cooler acts on the stream leaving the upstream volume; the destination
        // receives the cooled enthalpy.
        let link = restriction_stream(&self.orifice_link, &pt1, &pt2);
        let cooled = if link.mdot_kg_per_s >= 0.0 {
            let c = cool_stream(
                &self.hx,
                self.gas,
                &pt1,
                link.mdot_kg_per_s,
                &self.cold_inlet,
                &Fouling::default(),
            );
            r1.add_outflow(&link);
            r2.add_inflow(&c.stream);
            c
        } else {
            let c = cool_stream(
                &self.hx,
                self.gas,
                &pt2,
                link.mdot_kg_per_s,
                &self.cold_inlet,
                &Fouling::default(),
            );
            r1.add_outflow(&c.stream);
            r2.add_inflow(&link);
            c
        };
        dydt[0] = r1.m_kg_per_s;
        dydt[1] = r1.m_b_kg_per_s;
        dydt[2] = r1.u_w;
        dydt[3] = r2.m_kg_per_s;
        dydt[4] = r2.m_b_kg_per_s;
        dydt[5] = r2.u_w;
        dydt[6] = cooled.q_w;
        dydt[7] = sh.mdot_kg_per_s * sh.h_j_per_kg + sc.mdot_kg_per_s * sc.h_j_per_kg;
    }
}

/// Design-doc test 5: energy conservation across the cooler. Compressor outlet volume
/// -> cooler -> intake manifold volume, adiabatic otherwise, integrated with Sdirk and
/// with Rk4: `U_total(t) + E_ledger(t) - U_total(0)` equals the enthalpy brought in
/// minus taken out, to rounding, at every step.
#[test]
fn energy_conservation_across_cooler() {
    let gas = working_gas();
    let cv_up = ControlVolume::new(2.0e-3).unwrap();
    let cv_down = ControlVolume::new(2.0e-3).unwrap();
    let mut sys = CoolerPairSystem {
        gas: &gas,
        cv_up,
        cv_down,
        orifice_link: Orifice::new(3.0e-6, 0.85).unwrap(),
        orifice_hot: Orifice::new(1.0e-5, 0.85).unwrap(),
        orifice_cold: Orifice::new(1.0e-5, 0.85).unwrap(),
        res_hot: constant_point(&gas, 2.5e5, 450.0, 0.3),
        res_cold: constant_point(&gas, 1.5e5, 320.0, 0.2),
        hx: deere_cac(&gas),
        cold_inlet: Inlet {
            mdot_kg_per_s: 0.5,
            c_w_per_k: 0.5 * gas.cp_j_per_kg_k(298.15, 0.0),
            t_k: 298.15,
        },
    };
    let s1 = cv_up.state(&gas, 2.2e5, 425.55, 0.5).unwrap();
    let s2 = cv_down.state(&gas, 1.8e5, 350.0, 0.4).unwrap();
    let mut y = [
        s1.m_kg, s1.m_b_kg, s1.u_j, s2.m_kg, s2.m_b_kg, s2.u_j, 0.0, 0.0,
    ];
    let invariant0 = y[2] + y[5] + y[6] + y[7];

    // Rk4: check the invariant at every step.
    let mut rk = Rk4::new(8);
    let mut worst_rk = 0.0_f64;
    let mut t = 0.0;
    let h = 1.0e-3;
    for _ in 0..2000 {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
        let drift = (y[2] + y[5] + y[6] + y[7] - invariant0).abs();
        worst_rk = worst_rk.max(drift);
    }
    // Sdirk, same system and step.
    let mut sdirk = Sdirk::new(
        8,
        SdirkMethod::Two,
        NewtonOptions {
            tol: 1.0e-10,
            max_iter: 50,
        },
    );
    let mut y2 = y;
    let mut worst_sd = 0.0_f64;
    t = 0.0;
    for _ in 0..2000 {
        sdirk
            .step(&mut sys, t, &mut y2, h)
            .expect("Sdirk step must not fail on a smooth system");
        t += h;
        let drift = (y2[2] + y2[5] + y2[6] + y2[7] - invariant0).abs();
        worst_sd = worst_sd.max(drift);
    }
    // The invariant is a linear combination with constant coefficients, so both
    // Runge-Kutta families preserve it to the rounding of each step; the drift over
    // 2000 steps stays below 1e-11 of the energy scale (~2e3 J).
    let scale = invariant0.abs();
    assert!(
        worst_rk <= 1.0e-11 * scale,
        "Rk4 drift {worst_rk:e} J over scale {scale:e} J"
    );
    assert!(
        worst_sd <= 1.0e-11 * scale,
        "Sdirk drift {worst_sd:e} J over scale {scale:e} J"
    );
    println!("cooler conservation: Rk4 drift {worst_rk:e} J, Sdirk drift {worst_sd:e} J");
    // The cooler actually ran: the ledger accumulated a positive duty and the gas
    // enthalpy moved.
    assert!(y[6] > 0.0, "ledger duty = {}", y[6]);
}

/// Design-doc test 6: zero and reversed flow. `Q = 0` at `mdot = 0`; `Q(mdot)`
/// continuous through `mdot = 0` (|Q| below 1e-6 W at |mdot| = 1e-12 kg/s); reversing
/// the pressure difference swaps the stream's origin and keeps `Q` finite and with the
/// sign of `T_h,in - T_c,in`.
#[test]
fn zero_and_reversed_flow() {
    let gas = working_gas();
    let hx = deere_cac(&gas);
    let c_cold = 2428.0;
    let cold = Inlet {
        mdot_kg_per_s: c_cold / gas.cp_j_per_kg_k(298.15, 0.0),
        c_w_per_k: c_cold,
        t_k: 298.15,
    };
    let pt_hot = constant_point(&gas, 2.0e5, 425.55, 0.5);

    // Zero flow: Q = 0 exactly.
    let zero = cool_stream(&hx, &gas, &pt_hot, 0.0, &cold, &Fouling::default());
    assert_eq!(zero.q_w, 0.0);
    assert_eq!(zero.stream.mdot_kg_per_s, 0.0);
    assert_eq!(zero.stream.h_j_per_kg, pt_hot.h_j_per_kg);

    // Tiny flow: |Q| below 1e-6 W at |mdot| = 1e-12 kg/s from both sides. The duty
    // passes continuously through zero: as |mdot| -> 0, NTU -> infinity and eps -> 1,
    // so Q ~ |mdot| c_p_bar dT grows linearly; at 1e-9 kg/s it stays below 1e-3 W and
    // tracks 1000 x the 1e-12 value.
    let q_tiny = cool_stream(&hx, &gas, &pt_hot, 1.0e-12, &cold, &Fouling::default());
    let q_tiny_rev = cool_stream(&hx, &gas, &pt_hot, -1.0e-12, &cold, &Fouling::default());
    assert!(
        q_tiny.q_w.abs() < 1.0e-6,
        "|Q| = {} W at mdot = 1e-12",
        q_tiny.q_w.abs()
    );
    assert!(q_tiny_rev.q_w.abs() < 1.0e-6);
    let q_small = cool_stream(&hx, &gas, &pt_hot, 1.0e-9, &cold, &Fouling::default());
    let q_small_rev = cool_stream(&hx, &gas, &pt_hot, -1.0e-9, &cold, &Fouling::default());
    assert!(
        q_small.q_w.abs() < 1.0e-3,
        "|Q| = {} W at mdot = 1e-9",
        q_small.q_w.abs()
    );
    assert!(q_small_rev.q_w.abs() < 1.0e-3);
    assert!(
        (q_small.q_w - 1.0e3 * q_tiny.q_w).abs() < 0.05 * q_small.q_w.abs(),
        "Q not linear through zero: {} vs {}",
        q_small.q_w,
        1.0e3 * q_tiny.q_w
    );

    // Reversing the pressure difference swaps the stream's origin.
    let orifice = Orifice::new(1.0e-5, 0.85).unwrap();
    let pt_a = constant_point(&gas, 2.0e5, 425.55, 0.5);
    let pt_b = constant_point(&gas, 1.5e5, 350.0, 0.4);
    let forward = restriction_stream(&orifice, &pt_a, &pt_b);
    assert!(forward.mdot_kg_per_s > 0.0);
    assert_eq!(forward.h_j_per_kg, pt_a.h_j_per_kg);
    assert_eq!(forward.f, pt_a.f);
    let backward = restriction_stream(&orifice, &pt_b, &pt_a);
    assert!(backward.mdot_kg_per_s < 0.0);
    assert_eq!(backward.h_j_per_kg, pt_a.h_j_per_kg);
    assert_eq!(backward.f, pt_a.f);

    // Q keeps the sign of T_h,in - T_c,in: hot gas cools (Q > 0), cold gas heats
    // (Q < 0), both finite.
    let q_hot = cool_stream(
        &hx,
        &gas,
        &pt_a,
        forward.mdot_kg_per_s,
        &cold,
        &Fouling::default(),
    );
    assert!(q_hot.q_w > 0.0, "hot gas duty = {}", q_hot.q_w);
    let pt_cold_gas = constant_point(&gas, 2.0e5, 300.0, 0.0);
    let warm_cold = Inlet {
        mdot_kg_per_s: cold.mdot_kg_per_s,
        c_w_per_k: cold.c_w_per_k,
        t_k: 400.0,
    };
    let q_cold = cool_stream(
        &hx,
        &gas,
        &pt_cold_gas,
        0.16,
        &warm_cold,
        &Fouling::default(),
    );
    assert!(q_cold.q_w < 0.0, "cold gas duty = {}", q_cold.q_w);
    assert!(q_cold.q_w.is_finite());
}

/// Design-doc test 7: fouling. Adding a total `R_f = 1/UA_clean` halves `UA`;
/// `R_f = 0` reproduces the clean value bit-for-bit.
#[test]
fn fouling_halves_ua() {
    let gas = working_gas();
    let hx = deere_cac(&gas);
    let mdot = 0.16003;
    let c_cold = 2428.0;
    let clean = hx.ua_w_per_k(
        mdot,
        c_cold / gas.cp_j_per_kg_k(298.15, 0.0),
        &Fouling::default(),
    );
    assert!(clean > 0.0);
    // Bit-for-bit at zero fouling.
    let zero = hx.ua_w_per_k(
        mdot,
        c_cold / gas.cp_j_per_kg_k(298.15, 0.0),
        &Fouling {
            r_hot_k_per_w: 0.0,
            r_cold_k_per_w: 0.0,
        },
    );
    assert_eq!(zero, clean);
    // Total fouling of 1/UA_clean halves UA.
    let fouled = hx.ua_w_per_k(
        mdot,
        c_cold / gas.cp_j_per_kg_k(298.15, 0.0),
        &Fouling {
            r_hot_k_per_w: 0.5 / clean,
            r_cold_k_per_w: 0.5 / clean,
        },
    );
    assert!(
        (fouled - 0.5 * clean).abs() <= 1.0e-12 * clean,
        "fouled UA = {fouled}, clean = {clean}"
    );
}

/// Design-doc test 8: the charge air cooler at the Deere 4045HF285 rated point. With
/// the calibrated parameters: `Q = 14.30 kW +-0.01`, outlet 64.19 C; at 0.5 and 0.25
/// of the rated charge flow, `eps = 0.82333` and `0.90669` (+-1e-5, with the
/// cooling-air capacity rate constant).
///
/// The document's calibration chain uses C_h = 162.1 W/K, the secant capacity rate to
/// the design outlet temperature, while the runtime (G2) secant to the cooling-air
/// inlet gives 161.74 W/K, 0.22 % lower; the rated (H1) checks below evaluate at the
/// calibrated capacity rate and the runtime `cool_stream` path at a tolerance that
/// covers the difference. The document's outlet 64.19 C comes from the published
/// 14.3 kW through a constant cp; the model's own duty (14.3026 kW) through the gas
/// enthalpy table gives 64.18 C, so the outlet is checked at +-0.02 K.
#[test]
fn charge_air_cooler_deere_rated_point() {
    let gas = working_gas();
    let hx = deere_cac(&gas);
    let t_in_k = 425.55; // 152.4 C compressor outlet
    let t_c_k = 298.15; // 25 C ambient
    let mdot = 0.16003; // kg/s
    let c_hot = 162.1; // calibrated hot capacity rate (W/K)
    let c_cold = 2428.0; // (46.4 + 14.3) kW / 25 K, A2
    let mdot_cold = c_cold / gas.cp_j_per_kg_k(t_c_k, 0.0);

    // The gas model reproduces the document's derived design numbers.
    let c_hot_gas = gas_capacity_rate_w_per_k(&gas, mdot, t_in_k, t_c_k, 0.0);
    assert!(
        (c_hot_gas - c_hot).abs() < 0.5,
        "runtime C_h = {c_hot_gas} W/K, calibrated {c_hot}"
    );
    let h_in = gas.h_j_per_kg(t_in_k, 0.0);
    let t_out_doc = gas
        .temperature_from_h(h_in - 14.3e3 / mdot, 0.0, 340.0)
        .unwrap();
    assert!(
        (t_out_doc - 337.34).abs() < 0.02,
        "gas-model outlet from 14.3 kW = {t_out_doc} K, doc 337.34 K (64.19 C)"
    );

    // Calibrated conductance: UA_ref from inverting (E3) at the design point.
    let ua_ref = hx.ua_w_per_k(mdot, mdot_cold, &Fouling::default());
    assert!(
        (ua_ref - 200.08).abs() < 0.1,
        "UA_ref = {ua_ref} W/K, doc 200.08"
    );

    // Rated duty at the calibrated capacity rate, (H1): Q = 14.30 kW +-0.01.
    let cold = Inlet {
        mdot_kg_per_s: mdot_cold,
        c_w_per_k: c_cold,
        t_k: t_c_k,
    };
    let hot = Inlet {
        mdot_kg_per_s: mdot,
        c_w_per_k: c_hot,
        t_k: t_in_k,
    };
    let q = hx.duty_w(&hot, &cold, &Fouling::default());
    assert!((q - 14.3e3).abs() < 0.01e3, "rated Q = {q} W, doc 14.30 kW");
    // The effectiveness at the rated point is the design effectiveness.
    let eps_rated = q / (c_hot * (t_in_k - t_c_k));
    assert!(
        (eps_rated - 0.6924).abs() < 1.0e-5,
        "rated eps = {eps_rated}, doc 0.6924"
    );
    // Outlet through the gas enthalpy table, (G4).
    let h_out = h_in - q / mdot;
    let t_out = gas.temperature_from_h(h_out, 0.0, 340.0).unwrap();
    assert!(
        (t_out - 337.34).abs() < 0.02,
        "rated outlet = {t_out} K, doc 337.34 K (64.19 C)"
    );
    // The runtime path: cool_stream evaluates C_h with the (G2) secant to the
    // cooling-air inlet, 0.22 % below the calibrated capacity rate.
    let pt = constant_point(&gas, 1.9e5, t_in_k, 0.0);
    let cooled = cool_stream(&hx, &gas, &pt, mdot, &cold, &Fouling::default());
    assert!(
        (cooled.q_w - 14.3e3).abs() < 0.02e3,
        "cool_stream Q = {} W, doc 14.30 kW",
        cooled.q_w
    );
    assert_eq!(cooled.stream.mdot_kg_per_s, mdot);
    assert_eq!(cooled.stream.f, 0.0);

    // Off-design: 0.5 and 0.25 of the rated charge flow, cooling air unchanged,
    // calibrated capacity rates scaled with the flow.
    let expected = [
        (0.5_f64, 145.98_f64, 0.82333_f64, 8.50_f64),
        (0.25, 99.26, 0.90669, 4.68),
    ];
    for (frac, ua_doc, eps_doc, q_doc_kw) in expected {
        let mdot_f = frac * mdot;
        let c_f = frac * c_hot;
        let ua_f = hx.ua_w_per_k(mdot_f, mdot_cold, &Fouling::default());
        assert!(
            (ua_f - ua_doc).abs() < 0.05,
            "UA at {frac} = {ua_f}, doc {ua_doc}"
        );
        let hot_f = Inlet {
            mdot_kg_per_s: mdot_f,
            c_w_per_k: c_f,
            t_k: t_in_k,
        };
        let q_f = hx.duty_w(&hot_f, &cold, &Fouling::default());
        let eps_f = q_f / (c_f * (t_in_k - t_c_k));
        assert!(
            (eps_f - eps_doc).abs() < 1.0e-5,
            "eps at {frac} = {eps_f}, doc {eps_doc}"
        );
        assert!(
            (q_f - q_doc_kw * 1.0e3).abs() < 0.01e3,
            "Q at {frac} = {q_f} W, doc {} kW",
            q_doc_kw
        );
    }
}

/// Design-doc test 9: the pressure-drop area (P1) reproduces `dp_ref` at `mdot_ref`
/// to 1e-9 relative through the orifice model.
#[test]
fn pressure_drop_area() {
    let gas = working_gas();
    let dp_ref_pa = 13.0e3; // air.cac.pressure_drop.max at rated flow (A9)
    let p_down_pa = 1.9e5;
    let t_up_k = 425.55;
    let mdot_ref = 0.16003;
    let a_eff = effective_area_from_dp(mdot_ref, dp_ref_pa, p_down_pa, t_up_k, &gas, 0.0).unwrap();
    assert!(a_eff > 0.0 && a_eff.is_finite(), "A_eff = {a_eff}");
    let orifice = Orifice::new(a_eff, 1.0).unwrap();
    let r_j_per_kg_k = gas.r_j_per_kg_k(0.0);
    let gamma = gas.gamma(t_up_k, 0.0);
    let up = esim_flow::GasState {
        p_pa: p_down_pa + dp_ref_pa,
        t_k: t_up_k,
        r_j_per_kg_k,
        gamma,
    };
    let down = esim_flow::GasState {
        p_pa: p_down_pa,
        t_k: t_up_k,
        r_j_per_kg_k,
        gamma,
    };
    let mdot = orifice.mass_flow_kg_per_s(&up, &down);
    assert!(
        (mdot - mdot_ref).abs() <= 1.0e-9 * mdot_ref,
        "mdot = {mdot}, expected {mdot_ref}"
    );
    // Invalid inputs are rejected.
    assert!(effective_area_from_dp(-1.0, dp_ref_pa, p_down_pa, t_up_k, &gas, 0.0).is_err());
    assert!(effective_area_from_dp(mdot_ref, -1.0, p_down_pa, t_up_k, &gas, 0.0).is_err());
    assert!(effective_area_from_dp(mdot_ref, dp_ref_pa, -1.0, t_up_k, &gas, 0.0).is_err());
    assert!(effective_area_from_dp(mdot_ref, dp_ref_pa, p_down_pa, -1.0, &gas, 0.0).is_err());
}

/// Film conductance is exact at `|mdot| = mdot_ref`, zero at `mdot = 0`, even under flow
/// reversal, C¹ across `FILM_FLOW_EPS`, and has a bounded one-sided derivative at zero flow.
#[test]
fn film_conductance_is_smooth_across_zero_flow() {
    let f = esim_plant::FilmConductance {
        ha_ref_w_per_k: 250.0,
        mdot_ref_kg_per_s: 0.2,
        exponent: 0.8,
    };
    assert_eq!(f.ha_w_per_k(0.0), 0.0);
    assert!((f.ha_w_per_k(0.2) - 250.0).abs() < 1e-12);
    assert!((f.ha_w_per_k(-0.2) - 250.0).abs() < 1e-12);
    let h = 1.0e-10;
    let slope0 = (f.ha_w_per_k(h) - f.ha_w_per_k(0.0)) / h;
    let expected0 = (250.0 / 0.2) * (2.0 - 0.8) * esim_plant::FILM_FLOW_EPS.powf(0.8 - 1.0);
    assert!(
        (slope0 - expected0).abs() < 1e-2 * expected0,
        "slope0 = {slope0}, expected {expected0}"
    );
    // C¹ continuity across the transition r = FILM_FLOW_EPS.
    let m_eps = 0.2 * esim_plant::FILM_FLOW_EPS;
    let dm = 1.0e-9;
    let d_left = (f.ha_w_per_k(m_eps) - f.ha_w_per_k(m_eps - dm)) / dm;
    let d_right = (f.ha_w_per_k(m_eps + dm) - f.ha_w_per_k(m_eps)) / dm;
    assert!(
        (d_left - d_right).abs() < 1e-3 * d_right,
        "C1 kink at FILM_FLOW_EPS: left={d_left} right={d_right}"
    );
}
