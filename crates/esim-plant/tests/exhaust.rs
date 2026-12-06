//! Physics tests of the exhaust side: the well-mixed volume's steady state against
//! the LiU plug-flow form, the flow-through segment against an isothermal solid, and
//! the wall energy balance with a closed outer surface. These are the design
//! document's "Verification: exhaust side" tests 10–12.

use esim_flow::Orifice;
use esim_plant::{
    ControlVolume, FilmConductance, GasPoint, Stream, VolumeRate, VolumeState, WallNode,
    gas_capacity_rate_w_per_k, restriction_stream, segment_stream,
};
use esim_solve::{OdeSystem, Rk4};
use esim_thermo::{DryAir, Fuel, WorkingGas};
use libm::{exp, pow};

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

/// Steady temperature of a well-mixed volume with constant inflow at `t_in_k`, wall
/// at `t_w_k` and gas-to-wall conductance `ha_w_per_k`: the root of
/// `mdot (h_in - h(T)) = ha (T - t_w)` on `[t_w, t_in]`, by bisection.
fn steady_mixing_temperature(
    gas: &WorkingGas,
    mdot_kg_per_s: f64,
    h_in_j_per_kg: f64,
    t_in_k: f64,
    ha_w_per_k: f64,
    t_w_k: f64,
) -> f64 {
    let mut lo = t_w_k;
    let mut hi = t_in_k;
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        let g =
            mdot_kg_per_s * (h_in_j_per_kg - gas.h_j_per_kg(mid, 0.0)) - ha_w_per_k * (mid - t_w_k);
        if g > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Design-doc test 10: the well-mixed volume against the LiU form. Steady state with
/// `T_w` fixed: `(T_out - T_w)/(T_in - T_w) = 1/(1 + NTU)`; at `NTU = 0.1`, 0.909091
/// against `exp(-0.1) = 0.904837`.
///
/// The ratio identity is the constant-`cp` reduction of the steady energy balance; at
/// `NTU = 0.1` it is checked at a small temperature difference (1e-4 K above the
/// wall), where the gas model's `cp` is constant to within the 1e-9 tolerance and the
/// floating-point resolution of the ratio still allows it. The balance itself is
/// checked exactly, and a dynamic integration of a well-mixed volume confirms the
/// algebraic steady state at a moderate temperature difference.
#[test]
fn well_mixed_volume_against_liu_form() {
    let gas = working_gas();
    let mdot = 0.166; // rated exhaust flow, kg/s

    // The film law of (W1), exactly.
    let wall = WallNode {
        c_j_per_k: 5.0e3,
        gas_side: FilmConductance {
            ha_ref_w_per_k: 21.1,
            mdot_ref_kg_per_s: 0.166,
            exponent: 0.8,
        },
        ha_out_w_per_k: 9.3,
        emissivity: 0.6,
        area_out_m2: 0.15,
    };
    let q_ref = wall.q_gas_to_wall_w(mdot, 750.0, 350.0);
    assert!(
        (q_ref - 21.1 * (750.0 - 350.0)).abs() <= 1.0e-12 * q_ref,
        "film law at reference flow: {q_ref}"
    );
    let q_half = wall.q_gas_to_wall_w(0.5 * mdot, 750.0, 350.0);
    let expected_half = 21.1 * pow(0.5, 0.8) * (750.0 - 350.0);
    assert!(
        (q_half - expected_half).abs() <= 1.0e-12 * expected_half,
        "film law at half flow: {q_half} vs {expected_half}"
    );

    // Steady state at NTU = 0.1 with a 1e-4 K temperature difference: the ratio
    // (T_out - T_w)/(T_in - T_w) equals 1/(1 + NTU) to 1e-9.
    let t_w = 210.0;
    let dt = 1.0e-4;
    let t_in = t_w + dt;
    let h_in = gas.h_j_per_kg(t_in, 0.0);
    let h_w = gas.h_j_per_kg(t_w, 0.0);
    let c_bar = gas_capacity_rate_w_per_k(&gas, mdot, t_in, t_w, 0.0);
    let ha = 0.1 * c_bar; // NTU = ha / (mdot c_bar) = 0.1 exactly
    let t_ss = steady_mixing_temperature(&gas, mdot, h_in, t_in, ha, t_w);
    let ratio = (t_ss - t_w) / dt;
    let ntu = ha / c_bar;
    assert!((ntu - 0.1).abs() < 1.0e-15, "NTU = {ntu}, expected 0.1");
    assert!(
        (ratio - 1.0 / (1.0 + ntu)).abs() < 1.0e-9,
        "ratio = {ratio}, expected {}",
        1.0 / 1.1
    );
    // The exact steady balance at the solved temperature.
    let residual = mdot * (h_in - gas.h_j_per_kg(t_ss, 0.0)) - ha * (t_ss - t_w);
    assert!(
        residual.abs() < 1.0e-9 * mdot * (h_in - h_w),
        "steady balance residual = {residual:e} W"
    );

    // The document's comparison at NTU = 0.1: the well-mixed form gives 0.909091 of
    // the inlet excess, the LiU plug-flow form exp(-0.1) = 0.904837.
    assert!((1.0_f64 / 1.1 - 0.909091).abs() < 1.0e-6);
    assert!((exp(-0.1) - 0.904837).abs() < 1.0e-6);

    // A dynamic well-mixed volume at a moderate difference (750 K in, 350 K wall)
    // settles on the algebraic steady state, and the balance holds there.
    let t_in_mid = 750.0;
    let t_w_mid = 350.0;
    let h_in_mid = gas.h_j_per_kg(t_in_mid, 0.0);
    let c_mid = gas_capacity_rate_w_per_k(&gas, mdot, t_in_mid, t_w_mid, 0.0);
    let ha_mid = 0.1 * c_mid;
    let t_ss_mid = steady_mixing_temperature(&gas, mdot, h_in_mid, t_in_mid, ha_mid, t_w_mid);
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let s0 = cv.state(&gas, 2.0e5, 400.0, 0.0).unwrap();
    let mut sys = MixingVolume {
        gas: &gas,
        cv,
        mdot_kg_per_s: mdot,
        h_in_j_per_kg: h_in_mid,
        ha_w_per_k: ha_mid,
        t_w_k: t_w_mid,
        t_guess: 400.0,
    };
    let mut y = [s0.m_kg, s0.m_b_kg, s0.u_j];
    let mut rk = Rk4::new(3);
    let mut t = 0.0;
    let h = 1.0e-5;
    for _ in 0..20_000 {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
    }
    let pt = cv
        .point(
            &gas,
            &VolumeState {
                m_kg: y[0],
                m_b_kg: y[1],
                u_j: y[2],
            },
            400.0,
        )
        .unwrap();
    assert!(
        (pt.t_k - t_ss_mid).abs() < 1.0e-5,
        "integrated steady state = {} K, algebraic {t_ss_mid} K",
        pt.t_k
    );
    let balance = mdot * (h_in_mid - pt.h_j_per_kg) - ha_mid * (pt.t_k - t_w_mid);
    assert!(
        balance.abs() < 1.0e-9 * mdot * c_mid * (t_in_mid - t_w_mid),
        "balance at steady state = {balance:e} W"
    );
}

/// One well-mixed control volume with a constant inflow at fixed enthalpy and an
/// equal outflow, losing heat to a fixed-temperature wall; the state is
/// `[m, m_b, U]`.
struct MixingVolume<'a> {
    gas: &'a WorkingGas,
    cv: ControlVolume,
    mdot_kg_per_s: f64,
    h_in_j_per_kg: f64,
    ha_w_per_k: f64,
    t_w_k: f64,
    t_guess: f64,
}

impl OdeSystem for MixingVolume<'_> {
    fn dim(&self) -> usize {
        3
    }

    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let s = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let pt = self.cv.point(self.gas, &s, self.t_guess).unwrap();
        let mut rate = VolumeRate::default();
        rate.add_inflow(&Stream {
            mdot_kg_per_s: self.mdot_kg_per_s,
            h_j_per_kg: self.h_in_j_per_kg,
            f: 0.0,
        });
        rate.add_outflow(&Stream::from_point(self.mdot_kg_per_s, &pt));
        let q_gw = self.ha_w_per_k * (pt.t_k - self.t_w_k);
        rate.add_heat(-q_gw);
        dydt[0] = rate.m_kg_per_s;
        dydt[1] = rate.m_b_kg_per_s;
        dydt[2] = rate.u_w;
    }
}

/// Design-doc test 11: the flow-through segment. (W4) with `T_s` fixed: the outlet
/// enthalpy gives exactly `T_out = T_s + (T_in - T_s) e^(-NTU)` for constant `cp`.
///
/// The enthalpy identity `h_out = h(T_s) + e^(-NTU) (h(T_in) - h(T_s))` is exact for
/// any `cp` and is checked at a moderate temperature difference; the temperature form
/// is the constant-`cp` reduction and is checked at a 1e-5 K difference, where the
/// gas model's `cp` is constant to within the tolerance.
#[test]
fn flow_through_segment() {
    let gas = working_gas();
    let mdot = 0.16003;
    let t_in = 425.55;
    let t_s = 298.15;
    let ha = 20.0;
    let pt = constant_point(&gas, 1.9e5, t_in, 0.0);
    let h_in = pt.h_j_per_kg;
    let h_s = gas.h_j_per_kg(t_s, 0.0);
    let c = gas_capacity_rate_w_per_k(&gas, mdot, t_in, t_s, 0.0);
    let ntu = ha / c;

    let cooled = segment_stream(&gas, &pt, mdot, ha, t_s);
    // The duty is (1 - e^-NTU) times the gas enthalpy difference to the solid.
    let q_expected = (1.0 - exp(-ntu)) * mdot * (h_in - h_s);
    assert!(
        (cooled.q_w - q_expected).abs() <= 1.0e-12 * q_expected,
        "segment duty = {} W, expected {q_expected}",
        cooled.q_w
    );
    // The outlet enthalpy identity, exact for any cp.
    let h_out_expected = h_s + exp(-ntu) * (h_in - h_s);
    assert!(
        (cooled.stream.h_j_per_kg - h_out_expected).abs() <= 1.0e-12 * (h_out_expected - h_s),
        "outlet h = {} J/kg, expected {h_out_expected}",
        cooled.stream.h_j_per_kg
    );
    assert_eq!(cooled.stream.mdot_kg_per_s, mdot);
    assert_eq!(cooled.stream.f, 0.0);

    // The temperature form at a 1e-5 K difference, where cp is constant to within
    // the tolerance: T_out = T_s + (T_in - T_s) e^(-NTU).
    let t_s2 = 400.0;
    let dt = 1.0e-5;
    let pt2 = constant_point(&gas, 1.9e5, t_s2 + dt, 0.0);
    let c2 = gas_capacity_rate_w_per_k(&gas, mdot, t_s2 + dt, t_s2, 0.0);
    let ha2 = 0.1 * c2; // NTU = 0.1
    let cooled2 = segment_stream(&gas, &pt2, mdot, ha2, t_s2);
    let t_out = gas
        .temperature_from_h(cooled2.stream.h_j_per_kg, 0.0, t_s2)
        .unwrap();
    let t_out_expected = t_s2 + dt * exp(-0.1);
    assert!(
        (t_out - t_out_expected).abs() < 1.0e-10,
        "segment outlet = {t_out} K, expected {t_out_expected} K"
    );

    // Zero flow leaves the stream unchanged.
    let zero = segment_stream(&gas, &pt, 0.0, ha, t_s);
    assert_eq!(zero.q_w, 0.0);
    assert_eq!(zero.stream.h_j_per_kg, h_in);
}

/// A control volume exchanging gas with a constant reservoir, with a lumped wall node
/// and a closed outer surface; the state is `[m, m_b, U, T_w, E_flow]`.
struct WallVolumeSystem<'a> {
    gas: &'a WorkingGas,
    cv: ControlVolume,
    orifice: Orifice,
    reservoir: GasPoint,
    wall: WallNode,
    t_guess: f64,
}

impl OdeSystem for WallVolumeSystem<'_> {
    fn dim(&self) -> usize {
        5
    }

    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let s = VolumeState {
            m_kg: y[0],
            m_b_kg: y[1],
            u_j: y[2],
        };
        let pt = self.cv.point(self.gas, &s, self.t_guess).unwrap();
        let stream = restriction_stream(&self.orifice, &pt, &self.reservoir);
        let mut rate = VolumeRate::default();
        rate.add_outflow(&stream);
        // (W1)–(W2) with a closed outer surface: (hA)_o = 0 and eps_r = 0.
        let q_gw = self
            .wall
            .q_gas_to_wall_w(stream.mdot_kg_per_s, pt.t_k, y[3]);
        rate.add_heat(-q_gw);
        dydt[0] = rate.m_kg_per_s;
        dydt[1] = rate.m_b_kg_per_s;
        dydt[2] = rate.u_w;
        dydt[3] = q_gw / self.wall.c_j_per_k;
        dydt[4] = stream.mdot_kg_per_s * stream.h_j_per_kg;
    }
}

/// Design-doc test 12: the wall energy. Manifold volume plus wall node, closed outer
/// surface (`(hA)_o = 0`, `eps_r = 0`): `U_gas + C_w T_w` changes only by the stream
/// enthalpies, to rounding.
#[test]
fn wall_energy_conservation() {
    let gas = working_gas();
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let mut sys = WallVolumeSystem {
        gas: &gas,
        cv,
        orifice: Orifice::new(1.0e-5, 0.85).unwrap(),
        reservoir: constant_point(&gas, 2.0e5, 500.0, 0.2),
        wall: WallNode {
            c_j_per_k: 5.0e3,
            gas_side: FilmConductance {
                ha_ref_w_per_k: 21.1,
                mdot_ref_kg_per_s: 0.166,
                exponent: 0.8,
            },
            ha_out_w_per_k: 0.0,
            emissivity: 0.0,
            area_out_m2: 0.15,
        },
        t_guess: 400.0,
    };
    let s0 = cv.state(&gas, 1.5e5, 400.0, 0.3).unwrap();
    let mut y = [s0.m_kg, s0.m_b_kg, s0.u_j, 350.0, 0.0];
    let invariant0 = y[2] + 5.0e3 * y[3] + y[4];
    let mut rk = Rk4::new(5);
    let mut worst = 0.0_f64;
    let mut t = 0.0;
    let h = 1.0e-3;
    for _ in 0..2000 {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
        let drift = (y[2] + 5.0e3 * y[3] + y[4] - invariant0).abs();
        worst = worst.max(drift);
    }
    // U_gas + C_w T_w changes only by the stream enthalpies: with E_flow
    // accumulating the enthalpy the stream carries out, U + C_w T_w + E_flow is a
    // linear invariant, preserved to the rounding of each step (drift over 2000
    // steps below 1e-10 of the ~1e3 J energy scale).
    assert!(
        worst <= 1.0e-10 * invariant0.abs(),
        "wall energy drift {worst:e} J"
    );
    println!("wall energy drift: {worst:e} J");
    // Sanity: the wall warmed from the hot gas (the outer surface is closed).
    assert!(y[3] > 350.0, "wall temperature = {}", y[3]);
}
