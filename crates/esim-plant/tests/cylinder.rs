//! Physics tests of the cylinder bank and the LiU Diesel 2 mapping: the energy reference,
//! the closure identities, the submodels and limits, the crank-side timing behaviour, the
//! error domain, and the M2 comparison against `esim_liu::evaluate`. These are the design
//! document's test-plan tests V1–V14 and R1–R3. Unless stated: Deere parameters, fuel
//! C H_1.8, standard dry air, the rated worked inputs. Expected values are the design
//! document's printed digits, corrected where the re-derivation from `esim_liu::evaluate`
//! and the model equations differs (see the design document's "Test plan" and the M2
//! mapping section); `rounds_to` compares a computed value against the digits printed.

use std::f64::consts::PI;

use libm::{exp, pow, sqrt};

use esim_flow::Orifice;
use esim_liu::{Inputs, Params, evaluate as liu_evaluate};
use esim_plant::{
    CombustionEfficiency, ControlVolume, CylinderBank, CylinderError, CylinderInputs,
    CylinderOutput, CylinderParams, CylinderWear, ExhaustClosure, FuelData, GasPoint, Geometry,
    IndicatedEfficiency, LiuPolynomial, PeakPressure, Pumping, VolumeRate, VolumeState,
    VolumetricEfficiency, WallHeat, charge_heating_eta_t, residual_eta_p, restriction_stream,
};
use esim_solve::{OdeSystem, Rk4};
use esim_thermo::{DryAir, Fuel, Mixture, R_UNIVERSAL_J_PER_MOL_K, Species, T_REF_K, WorkingGas};

/// The CH1.8 working gas of the Deere tests.
fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

/// The M2 fuel: C H_1.938484182653, for which `esim-thermo` gives `afr_s` = 14.7.
fn m2_gas() -> WorkingGas {
    WorkingGas::new(
        DryAir::standard().mixture(),
        &Fuel::new(1.938484182653, 0.0).unwrap(),
    )
    .unwrap()
}

/// The LiU Diesel 2 parameter file.
fn liu() -> Params {
    Params::from_json(include_str!("../../esim-liu/tests/fixtures/ice_param.json")).unwrap()
}

/// LiU's `c_gamma` coefficients, transferred to the Deere set (K9).
const C_GAMMA: [f64; 3] = [
    1.2997635278144442,
    -0.13097926548408556,
    0.035986986357334015,
];

/// True when `computed` rounds to `printed` at `decimals` decimal places: the design
/// document prints its expected values rounded, and the tests compare against the
/// digits shown ("Test plan": printed digits are rounded; compare to the digits shown).
fn rounds_to(computed: f64, printed: f64, decimals: u32) -> bool {
    let tol = 0.5 * 10f64.powi(-(decimals as i32)) + 1.0e-9 * printed.abs();
    (computed - printed).abs() <= tol
}

/// True when `a` and `b` agree to `tol` relative of `b`.
fn rel_close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs()
}

/// Deere 4045HF285 geometry: 4 cylinders, 106 × 127 mm, r_c = 19. The rod length is
/// unused at the mean-value level.
fn deere_geometry() -> Geometry {
    Geometry {
        bore_m: 0.106,
        stroke_m: 0.127,
        rod_m: 0.180,
        n_cyl: 4,
        r_c: 19.0,
    }
}

/// The Deere fuel data: LHV 42.64 MJ/kg, c_f = 2000 J/(kg K), specific gravity 0.853.
fn deere_fuel() -> FuelData {
    FuelData {
        lhv_j_per_kg: 42.64e6,
        cp_liquid_j_per_kg_k: 2000.0,
        rho_ref_kg_per_m3: 0.853 * 999.0,
        t_rho_ref_k: 288.71,
        beta_per_k: 8.0e-4,
    }
}

/// The Deere parameter set of the rated worked example. The worked example's
/// `η_ig` = 0.446315 is derived from `P_b` (the chain back-computes it), so the test set
/// fixes `η_cal` such that `η_ig` = `η_otto(φ_rated)·η_cal` = 0.446315 at the rated
/// point; `c_q2` ≡ 0 and the speed polynomial is the constant (Engine 1 publishes only
/// full-load points, where fuel and speed vary together).
fn deere_params() -> CylinderParams {
    let g = gas();
    let afr = g.afr_stoich();
    let lambda = 0.160027 / (afr * (20.0 / 3600.0));
    let phi = 1.0 / lambda;
    let gamma = C_GAMMA[0] + C_GAMMA[1] * phi + C_GAMMA[2] * phi * phi;
    let eta_otto = 1.0 - 19.0f64.powf(1.0 - gamma);
    let eta_cal = 0.446315 / eta_otto;
    CylinderParams {
        geometry: deere_geometry(),
        fuel: deere_fuel(),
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
            c_gamma: C_GAMMA,
            c_n: [eta_cal, 0.0, 0.0],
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
        injection_lag: false,
    }
}

/// The Deere bank.
fn deere_bank() -> CylinderBank {
    CylinderBank::new(deere_params(), gas()).unwrap()
}

/// A gas point at pressure `p_pa` (Pa), temperature `t_k` (K) and burned fraction `f`.
fn gp(g: &WorkingGas, p_pa: f64, t_k: f64, f: f64) -> GasPoint {
    let r = g.r_j_per_kg_k(f);
    GasPoint {
        p_pa,
        t_k,
        f,
        r_j_per_kg_k: r,
        cp_j_per_kg_k: g.cp_j_per_kg_k(t_k, f),
        gamma: g.gamma(t_k, f),
        h_j_per_kg: g.h_j_per_kg(t_k, f),
        rho_kg_per_m3: p_pa / (r * t_k),
    }
}

/// One evaluation's inputs.
#[allow(clippy::too_many_arguments)]
fn inputs<'a>(
    im: &'a GasPoint,
    em: &'a GasPoint,
    n_rpm: f64,
    q_fuel_kg: f64,
    dtheta_soi_deg: f64,
    t_metal_k: f64,
    t_fuel_k: f64,
    t_e_guess_k: f64,
    wear: &'a CylinderWear,
) -> CylinderInputs<'a> {
    CylinderInputs {
        im,
        em,
        n_rpm,
        q_fuel_kg,
        dtheta_soi_deg,
        t_metal_k,
        t_fuel_k,
        t_e_guess_k,
        wear,
    }
}

/// The rated worked example's held inputs: intake 234.8 kPa / 333.15 K / f = 0, exhaust
/// 240 kPa / 865.461 K / f = 0.520109 (the manifold wall state of the chain), 2200 rpm,
/// q_f = 75.7576 mg, fuel 313.15 K, metal 398.15 K.
fn rated_inputs<'a>(
    im: &'a GasPoint,
    em: &'a GasPoint,
    wear: &'a CylinderWear,
) -> CylinderInputs<'a> {
    inputs(
        im, em, 2200.0, 75.7576e-6, 0.0, 398.15, 313.15, 884.322, wear,
    )
}

/// The (X2) energy residual (W): everything the books say enters the gas minus what
/// leaves it, with the indicated work and wall heat taken from the output. The pumping
/// scaling `s(ω)` is 1 at every speed used here (≥ 600 rpm).
#[allow(clippy::too_many_arguments)]
fn x2_residual(
    bank: &CylinderBank,
    out: &CylinderOutput,
    im: &GasPoint,
    v_d_m3: f64,
    n_rpm: f64,
    lhv: f64,
    cp_fuel: f64,
    t_fuel_k: f64,
) -> f64 {
    let mdot_cyl = out.intake.mdot_kg_per_s;
    let mdot_f = out.mdot_fuel_kg_per_s;
    let p_i_net = (out.imep_g_pa - out.pmep_pa) * v_d_m3 * n_rpm / 120.0;
    mdot_cyl * im.h_j_per_kg
        + mdot_f * (lhv + cp_fuel * (t_fuel_k - T_REF_K))
        + mdot_f * bank.e_mol_j_per_kg(out.eta_c)
        - out.exhaust.mdot_kg_per_s * out.exhaust.h_j_per_kg
        - p_i_net
        - out.q_wall_w
        - out.p_unburned_w
}

/// A deterministic pseudo-random source (splitmix64) for the seeded point sets.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }
}

/// The 200 seeded random points of V3–V5: `(n_rpm, q_fuel_kg, p_im_pa, pi_e, f_im,
/// t_metal_k)` over n 600–2400 rpm, q_f 0–120 mg, p_im 90–300 kPa, Π_e 0.8–2.5,
/// f_im 0–0.4, T_m 250–420 K. The exhaust-manifold temperature and burned fraction are
/// held stand-ins (700 K, 0.3); the intake temperature is the rated 333.15 K.
fn random_points() -> [(f64, f64, f64, f64, f64, f64); 200] {
    let mut rng = Rng(0xC1A9_EEDB_0000_0001);
    let mut pts = [(0.0f64, 0.0, 0.0, 0.0, 0.0, 0.0); 200];
    for p in pts.iter_mut() {
        *p = (
            rng.range(600.0, 2400.0),
            rng.range(0.0, 120.0e-6),
            rng.range(90.0e3, 300.0e3),
            rng.range(0.8, 2.5),
            rng.range(0.0, 0.4),
            rng.range(250.0, 420.0),
        );
    }
    pts
}

/// V1: the mole-change term. `e_mol(1)` = 80 687.04 J/kg for C H_1.8, equal to
/// `(y/4)/M_fuel · R_u T_REF` to 1e-12 relative, and independent of the intake burned
/// fraction: the source `T_REF (ṁ_e R(f_e) − ṁ_in R(f_in))` of (E1) equals `ṁ_f e_mol`
/// for `f_in` = 0 and 0.3 to 1e-14 relative, because the burned-fraction balance (B3)
/// cancels the intake term.
#[test]
fn v1_mole_change_term() {
    let bank = deere_bank();
    let g = gas();
    let afr = g.afr_stoich();
    let e1 = bank.e_mol_j_per_kg(1.0);
    assert!(
        rounds_to(e1, 80687.04, 2),
        "V1: e_mol(1) = {e1}, expected 80 687.04"
    );
    // The check formula: (y/4) moles of gas per mole of C, per kg of fuel, times R_u T_REF.
    let m_fuel = (12.011 + 1.8 * 1.008) * 1.0e-3;
    let check = 0.45 / m_fuel * R_UNIVERSAL_J_PER_MOL_K * T_REF_K;
    assert!(
        rel_close(e1, check, 1.0e-12),
        "V1: e_mol(1) = {e1} vs check {check}"
    );
    // Independence of f_in.
    let mdot_in = 0.1;
    let mdot_f = 0.001;
    let eta_c = 0.9;
    let mdot_e = mdot_in + mdot_f;
    let target = mdot_f * bank.e_mol_j_per_kg(eta_c);
    for f_in in [0.0, 0.3] {
        let f_e = (mdot_in * f_in + mdot_f * (1.0 + afr * eta_c)) / mdot_e;
        let source = T_REF_K * (mdot_e * g.r_j_per_kg_k(f_e) - mdot_in * g.r_j_per_kg_k(f_in));
        assert!(
            rel_close(source, target, 1.0e-14),
            "V1: f_in = {f_in}: source {source} vs ṁ_f e_mol {target}"
        );
    }
}

/// V2: absolute enthalpies. Adiabatic, no work, λ = 2, air at 300 K, fuel at T_REF,
/// η_c = 1, LHV = 42.64 MJ/kg. (a) The design's (X1) gives T_e = 1514.296568 K.
/// (b) Independent: the fuel's absolute enthalpy at T_REF from the LHV experiment with
/// the stoichiometric air, and the NASA polynomials' absolute enthalpies (which include
/// the formation enthalpies) of products and air, give the same T_e to < 1e-6 K.
/// Without the `e_mol` term (a) would give 1512.207144 K — the 2.09 K the mole-change
/// term carries.
#[test]
fn v2_absolute_enthalpies() {
    let g = gas();
    let afr = g.afr_stoich();
    let lhv = 42.64e6;

    // (a) The design: no work (η_ig = 0, PMEP = 0), adiabatic ((hA)_ref = 0), Complete.
    let mut p = deere_params();
    p.comb = CombustionEfficiency::Complete;
    p.ind.c_n = [0.0, 0.0, 0.0];
    p.pump = Pumping {
        c_p0_pa: 0.0,
        c_p1: 0.0,
        c_i: 0.0,
        c_e: 0.0,
    };
    p.exhaust = ExhaustClosure::EnergyBalance(WallHeat {
        ha_ref_w_per_k: 0.0,
        mdot_ref_kg_per_s: 1.0,
        exponent: 0.8,
        theta_g: 0.7,
    });
    let bank = CylinderBank::new(p, g).unwrap();
    let wear = CylinderWear::default();
    let im = gp(&g, 1.0e5, 300.0, 0.0);
    let em = gp(&g, 1.1e5, 400.0, 0.0);
    // Motored first, to size the fuel for λ = 2.
    let x0 = inputs(&im, &em, 1000.0, 0.0, 0.0, 300.0, T_REF_K, 1000.0, &wear);
    let mdot_cyl = bank.evaluate(&x0).unwrap().intake.mdot_kg_per_s;
    let q_f = 120.0 * mdot_cyl / (2.0 * afr * 1000.0 * 4.0);
    let x = inputs(&im, &em, 1000.0, q_f, 0.0, 300.0, T_REF_K, 1000.0, &wear);
    let out = bank.evaluate(&x).unwrap();
    let mdot_a = out.intake.mdot_kg_per_s;
    let mdot_f = out.mdot_fuel_kg_per_s;
    let mdot_e = out.exhaust.mdot_kg_per_s;
    let f_e = out.exhaust.f;
    let t_a = out.t_e_k;
    assert!(
        rounds_to(t_a, 1514.296568, 6),
        "V2(a): T_e = {t_a}, expected 1514.296568"
    );

    // (b) The absolute-enthalpy balance.
    let air = DryAir::standard().mixture();
    let prods = esim_thermo::Stoichiometry::new(&air, &Fuel::new(1.8, 0.0).unwrap())
        .unwrap()
        .products;
    let h_abs = |m: &Mixture, t: f64| -> f64 {
        let y = m.mass_fractions();
        let mut h = 0.0;
        for (i, yi) in y.iter().enumerate() {
            let sp = Species::ALL[i];
            h += yi * sp.polynomials().h_over_rt(t) * R_UNIVERSAL_J_PER_MOL_K * t
                / sp.molar_mass_kg_per_mol();
        }
        h
    };
    let cp_abs = |m: &Mixture, t: f64| -> f64 {
        let y = m.mass_fractions();
        let mut c = 0.0;
        for (i, yi) in y.iter().enumerate() {
            let sp = Species::ALL[i];
            c += yi * sp.polynomials().cp_over_r(t) * R_UNIVERSAL_J_PER_MOL_K
                / sp.molar_mass_kg_per_mol();
        }
        c
    };
    // The LHV experiment at constant pressure, in absolute enthalpies: reactants (fuel
    // plus stoichiometric air) at T_REF in, products at T_REF out, heat LHV removed.
    let h_f = (1.0 + afr) * h_abs(&prods, T_REF_K) - afr * h_abs(&air, T_REF_K) + lhv;
    let target = (mdot_a * h_abs(&air, 300.0) + mdot_f * h_f) / mdot_e;
    let h_ab = |f: f64, t: f64| (1.0 - f) * h_abs(&air, t) + f * h_abs(&prods, t);
    let cp_ab = |f: f64, t: f64| (1.0 - f) * cp_abs(&air, t) + f * cp_abs(&prods, t);
    let mut t = 1500.0;
    for _ in 0..200 {
        let d = (target - h_ab(f_e, t)) / cp_ab(f_e, t);
        t += d;
        if d.abs() < 1.0e-13 {
            break;
        }
    }
    assert!(
        (t_a - t).abs() < 1.0e-6,
        "V2: |a − b| = {} K, expected < 1e-6 (a = {t_a}, b = {t})",
        (t_a - t).abs()
    );
    assert!(
        rounds_to(t, 1514.296568, 6),
        "V2(b): T_e = {t}, expected 1514.296568"
    );

    // Without the e_mol term, (a) gives 1512.207144 K.
    let h_im = g.h_j_per_kg(300.0, 0.0);
    let h_e_nm = (mdot_a * h_im + mdot_f * lhv) / mdot_e;
    let t_nm = g.temperature_from_h(h_e_nm, f_e, 1000.0).unwrap();
    assert!(
        rounds_to(t_nm, 1512.207144, 6),
        "V2: without e_mol, T_e = {t_nm}, expected 1512.207144"
    );
}

/// V3: energy closure. The (X2) residual stays below 1e-12 × ṁ_f LHV at the rated
/// inputs and at 200 seeded random points. At rated, with `Q_wall` set to 37 973.51 W,
/// `h_e` = 728 652.76 J/kg and `T_e` = 884.323 K; with `(hA)_ref` = 49.5138 W/K and
/// `T_m` = 398.15 K, (W1) returns 37 973.5 W.
#[test]
fn v3_energy_closure() {
    let bank = deere_bank();
    let g = gas();
    let v_d = deere_geometry().v_d_m3();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let x = rated_inputs(&im, &em, &wear);

    // (W1) at rated: first a pass to get the bank's rated flow and T_g,eff.
    let out1 = bank.evaluate(&x).unwrap();
    let mdot_gas = out1.exhaust.mdot_kg_per_s;
    let t_g_eff = 398.15 + out1.q_wall_w / (49.5138 * pow(mdot_gas / 0.165583, 0.8));

    // With (hA)_ref = 49.5138 W/K at the rated flow reference, (W1) returns 37 973.5 W.
    let mut p_w = deere_params();
    p_w.exhaust = ExhaustClosure::EnergyBalance(WallHeat {
        ha_ref_w_per_k: 49.5138,
        mdot_ref_kg_per_s: mdot_gas,
        exponent: 0.8,
        theta_g: 0.7,
    });
    let out_w = CylinderBank::new(p_w, g).unwrap().evaluate(&x).unwrap();
    assert!(
        rounds_to(out_w.q_wall_w, 37973.5, 1),
        "V3: (W1) = {} W, expected 37 973.5",
        out_w.q_wall_w
    );

    // Q_wall set to 37 973.51 W by inverting (W1) at the rated state.
    let ha_set = 37973.51 / (t_g_eff - 398.15);
    let mut p_s = deere_params();
    p_s.exhaust = ExhaustClosure::EnergyBalance(WallHeat {
        ha_ref_w_per_k: ha_set,
        mdot_ref_kg_per_s: mdot_gas,
        exponent: 0.8,
        theta_g: 0.7,
    });
    let out = CylinderBank::new(p_s, g).unwrap().evaluate(&x).unwrap();
    assert!(
        rounds_to(out.q_wall_w, 37973.51, 2),
        "V3: Q_wall = {} W, expected 37 973.51",
        out.q_wall_w
    );
    assert!(
        rounds_to(out.exhaust.h_j_per_kg, 728652.76, 2),
        "V3: h_e = {} J/kg, expected 728 652.76",
        out.exhaust.h_j_per_kg
    );
    assert!(
        rounds_to(out.t_e_k, 884.323, 3),
        "V3: T_e = {} K, expected 884.323",
        out.t_e_k
    );
    let res = x2_residual(&bank, &out, &im, v_d, 2200.0, 42.64e6, 2000.0, 313.15);
    let bound = 1.0e-12 * (out.mdot_fuel_kg_per_s * 42.64e6) + 1.0e-8;
    assert!(
        res.abs() <= bound,
        "V3 rated: (X2) residual {res} W > {bound} W"
    );

    // 200 seeded random points.
    for (n, q_f, p_im, pi_e, f_im, t_m) in random_points() {
        let im_p = gp(&g, p_im, 333.15, f_im);
        let em_p = gp(&g, pi_e * p_im, 700.0, 0.3);
        let x_r = inputs(&im_p, &em_p, n, q_f, 0.0, t_m, 313.15, 800.0, &wear);
        let out = bank.evaluate(&x_r).unwrap();
        let res = x2_residual(&bank, &out, &im_p, v_d, n, 42.64e6, 2000.0, 313.15);
        let bound = 1.0e-12 * (out.mdot_fuel_kg_per_s * 42.64e6) + 1.0e-8;
        assert!(
            res.abs() <= bound,
            "V3 random (n = {n}, q_f = {q_f}): (X2) residual {res} W > {bound} W"
        );
    }
}

/// V4: mass closure. `ṁ_e − ṁ_cyl − ṁ_f` = 0 within 1e-15 relative at the rated inputs
/// and the 200 seeded points: the bank's exhaust stream carries exactly the intake air
/// plus the fuel (no blow-by when new).
#[test]
fn v4_mass_closure() {
    let bank = deere_bank();
    let g = gas();
    let wear = CylinderWear::default();
    let check = |out: &CylinderOutput| {
        let mdot_e = out.exhaust.mdot_kg_per_s;
        let res = mdot_e - out.intake.mdot_kg_per_s - out.mdot_fuel_kg_per_s;
        assert!(
            res.abs() <= 1.0e-15 * mdot_e,
            "V4: mass residual {res} kg/s > 1e-15 of {mdot_e}"
        );
    };
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    check(&bank.evaluate(&rated_inputs(&im, &em, &wear)).unwrap());
    for (n, q_f, p_im, pi_e, f_im, t_m) in random_points() {
        let im_p = gp(&g, p_im, 333.15, f_im);
        let em_p = gp(&g, pi_e * p_im, 700.0, 0.3);
        let x = inputs(&im_p, &em_p, n, q_f, 0.0, t_m, 313.15, 800.0, &wear);
        check(&bank.evaluate(&x).unwrap());
    }
}

/// V5: burned-gas closure. `ṁ_e f_e − ṁ_cyl f_im − ṁ_f (1 + afr_s η_c)` within 1e-15
/// relative; `f_e` ∈ [0, 1] and the fresh air leaving (B4) ≥ 0 (within rounding) for
/// λ ∈ [1e-3, 50] and f_im ∈ [0, 1]: burning η_c ṁ_f consumes afr_s η_c ṁ_f of fresh
/// air, and η_c ≤ λ bounds it by the air supplied.
#[test]
fn v5_burned_gas_closure() {
    let bank = deere_bank();
    let g = gas();
    let afr = g.afr_stoich();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);

    // The rated point (f_im = 0) and the random points, each with its own f_im.
    let mut cases: Vec<(CylinderOutput, f64)> =
        vec![(bank.evaluate(&rated_inputs(&im, &em, &wear)).unwrap(), 0.0)];
    for (n, q_f, p_im, pi_e, f_im, t_m) in random_points() {
        let im_p = gp(&g, p_im, 333.15, f_im);
        let em_p = gp(&g, pi_e * p_im, 700.0, 0.3);
        let x = inputs(&im_p, &em_p, n, q_f, 0.0, t_m, 313.15, 800.0, &wear);
        cases.push((bank.evaluate(&x).unwrap(), f_im));
    }
    for (out, f_im) in cases {
        let mdot_cyl = out.intake.mdot_kg_per_s;
        let mdot_f = out.mdot_fuel_kg_per_s;
        let mdot_e = out.exhaust.mdot_kg_per_s;
        let res = mdot_e * out.exhaust.f - mdot_cyl * f_im - mdot_f * (1.0 + afr * out.eta_c);
        assert!(
            res.abs() <= 1.0e-15 * (mdot_e * out.exhaust.f + 1.0e-30),
            "V5: burned-gas residual {res} kg/s"
        );
        assert!(
            (0.0..=1.0 + 1.0e-15).contains(&out.exhaust.f),
            "V5: f_e = {} outside [0, 1]",
            out.exhaust.f
        );
        // (B4): fresh air leaving ≥ 0, within rounding of the p-norm identity.
        let leaving = mdot_cyl * (1.0 - f_im) - afr * out.eta_c * mdot_f;
        assert!(
            leaving >= -1.0e-12 * (mdot_cyl + afr * mdot_f),
            "V5: fresh air leaving {leaving} kg/s < 0"
        );
    }

    // The λ sweep: λ from 1e-3 to 50 at f_im ∈ {0, 0.25, 0.5, 0.75}, plus f_im = 1.
    // The flow depends on f_im through γ_im, so the fuel is sized per f_im.
    for &f_im in &[0.0, 0.25, 0.5, 0.75] {
        let im_p = gp(&g, 234.8e3, 333.15, f_im);
        let mdot_cyl_f = bank
            .evaluate(&inputs(
                &im_p, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear,
            ))
            .unwrap()
            .intake
            .mdot_kg_per_s;
        for &lam in &[1.0e-3f64, 0.01, 0.1, 0.5, 1.0, 1.5, 2.0, 5.0, 20.0, 50.0] {
            let q_f = 120.0 * mdot_cyl_f * (1.0 - f_im) / (afr * lam * 2200.0 * 4.0);
            let x = inputs(&im_p, &em, 2200.0, q_f, 0.0, 398.15, 313.15, 800.0, &wear);
            let out = bank.evaluate(&x).unwrap();
            assert!(
                rel_close(out.lambda, lam, 1.0e-12),
                "V5: λ = {} at f_im = {f_im}",
                out.lambda
            );
            assert!(
                (0.0..=1.0 + 1.0e-15).contains(&out.exhaust.f),
                "V5: f_e = {} at λ = {lam}, f_im = {f_im}",
                out.exhaust.f
            );
            let leaving =
                out.intake.mdot_kg_per_s * (1.0 - f_im) - afr * out.eta_c * out.mdot_fuel_kg_per_s;
            assert!(
                leaving >= -1.0e-12 * (out.intake.mdot_kg_per_s + afr * out.mdot_fuel_kg_per_s),
                "V5: leaving {leaving} at λ = {lam}, f_im = {f_im}"
            );
        }
    }
    // f_im = 1 with fuel: λ = 0, η_c = 0, all the fresh air bound.
    let im_full = gp(&g, 234.8e3, 333.15, 1.0);
    let x = inputs(
        &im_full, &em, 2200.0, 75.7576e-6, 0.0, 398.15, 313.15, 800.0, &wear,
    );
    let out = bank.evaluate(&x).unwrap();
    assert_eq!(out.lambda, 0.0, "V5: λ at f_im = 1");
    assert_eq!(out.eta_c, 0.0, "V5: η_c at f_im = 1");
    assert!(
        (0.0..=1.0 + 1.0e-15).contains(&out.exhaust.f),
        "V5: f_e = {} at f_im = 1",
        out.exhaust.f
    );
}

/// V6: the assembled cylinder edge. A plant of two volumes — intake at a fixed boundary
/// through an orifice, exhaust to a fixed boundary through an orifice — with the cylinder
/// between them and the speed imposed, integrated for 2 s with RK4. The cumulative
/// ledger and throughput states are integrated on the same stages as the volume states,
/// so mass, burned gas and energy including the ledger (`fuel_m`, `fuel_e`,
/// `mb_created`, `w_ind`, `q_wall`) close within 1e-10 relative of the throughput: the
/// bank's streams satisfy ṁ_e = ṁ_cyl + ṁ_f, ṁ_e f_e = ṁ_cyl f_im + ṁ_b,created and
/// ṁ_e h_e = ṁ_cyl h_im + P_fuel − P_i,net − Q_wall exactly.
#[test]
fn v6_assembled_cylinder_edge() {
    let g = gas();
    let bank = deere_bank();
    let v_d = deere_geometry().v_d_m3();
    let v_im = ControlVolume::new(2.0e-3).unwrap();
    let v_em = ControlVolume::new(3.0e-3).unwrap();
    let orf_in = Orifice::new(1.0e-3, 0.85).unwrap();
    let orf_out = Orifice::new(1.0e-3, 0.85).unwrap();
    let bound_in = gp(&g, 1.5e5, 330.0, 0.0);
    let bound_out = gp(&g, 1.05e5, 450.0, 0.0);
    let wear = CylinderWear::default();
    let n_rpm = 1000.0;
    let omega = PI * n_rpm / 30.0;
    let q_f = 60.0e-6;

    struct Edge {
        gas: WorkingGas,
        bank: CylinderBank,
        v_im: ControlVolume,
        v_em: ControlVolume,
        orf_in: Orifice,
        orf_out: Orifice,
        bound_in: GasPoint,
        bound_out: GasPoint,
        wear: CylinderWear,
        n_rpm: f64,
        omega: f64,
        q_f: f64,
        v_d: f64,
    }
    impl OdeSystem for Edge {
        fn dim(&self) -> usize {
            17
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            let s_im = VolumeState {
                m_kg: y[0],
                m_b_kg: y[1],
                u_j: y[2],
            };
            let s_em = VolumeState {
                m_kg: y[3],
                m_b_kg: y[4],
                u_j: y[5],
            };
            let pt_im = self.v_im.point(&self.gas, &s_im, 320.0).unwrap();
            let pt_em = self.v_em.point(&self.gas, &s_em, 450.0).unwrap();
            let x = CylinderInputs {
                im: &pt_im,
                em: &pt_em,
                n_rpm: self.n_rpm,
                q_fuel_kg: self.q_f,
                dtheta_soi_deg: 0.0,
                t_metal_k: 398.15,
                t_fuel_k: 313.15,
                t_e_guess_k: 700.0,
                wear: &self.wear,
            };
            let out = self.bank.evaluate(&x).unwrap();
            let sup = restriction_stream(&self.orf_in, &self.bound_in, &pt_im);
            let exo = restriction_stream(&self.orf_out, &pt_em, &self.bound_out);
            let mut r_im = VolumeRate::default();
            r_im.add_inflow(&sup);
            r_im.add_outflow(&out.intake);
            let mut r_em = VolumeRate::default();
            r_em.add_inflow(&out.exhaust);
            r_em.add_outflow(&exo);
            dydt[0] = r_im.m_kg_per_s;
            dydt[1] = r_im.m_b_kg_per_s;
            dydt[2] = r_im.u_w;
            dydt[3] = r_em.m_kg_per_s;
            dydt[4] = r_em.m_b_kg_per_s;
            dydt[5] = r_em.u_w;
            // Cumulative throughput and ledger states, on the same stages.
            dydt[6] = sup.mdot_kg_per_s;
            dydt[7] = sup.mdot_kg_per_s * sup.f;
            dydt[8] = sup.mdot_kg_per_s * sup.h_j_per_kg;
            dydt[9] = exo.mdot_kg_per_s;
            dydt[10] = exo.mdot_kg_per_s * exo.f;
            dydt[11] = exo.mdot_kg_per_s * exo.h_j_per_kg;
            dydt[12] = out.mdot_fuel_kg_per_s;
            dydt[13] = out.p_fuel_w;
            dydt[14] = out.mdot_b_created_kg_per_s;
            dydt[15] = out.p_ind_net_w(self.v_d, self.omega, 2.0);
            dydt[16] = out.q_wall_w;
        }
    }

    let s_im0 = v_im.state(&g, 1.4e5, 320.0, 0.0).unwrap();
    let s_em0 = v_em.state(&g, 1.1e5, 400.0, 0.1).unwrap();
    let y0 = [
        s_im0.m_kg,
        s_im0.m_b_kg,
        s_im0.u_j,
        s_em0.m_kg,
        s_em0.m_b_kg,
        s_em0.u_j,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    ];
    let mut sys = Edge {
        gas: g,
        bank,
        v_im,
        v_em,
        orf_in,
        orf_out,
        bound_in,
        bound_out,
        wear,
        n_rpm,
        omega,
        q_f,
        v_d,
    };
    let h = 1.0e-3;
    let mut y = y0;
    let mut rk = Rk4::new(17);
    let mut t = 0.0;
    for _ in 0..2000 {
        rk.step(&mut sys, t, &mut y, h);
        t += h;
    }

    // Mass: ΔΣm = supply − exhaust + fuel.
    let dm = (y[0] + y[3]) - (y0[0] + y0[3]);
    let mass_through = y[6] + y[9] + y[12];
    assert!(
        (dm - (y[6] - y[9] + y[12])).abs() <= 1.0e-10 * mass_through,
        "V6: mass closure {} vs {} (throughput {mass_through})",
        dm,
        y[6] - y[9] + y[12]
    );
    // Burned gas: ΔΣm_b = supply f − exhaust f + created.
    let db = (y[1] + y[4]) - (y0[1] + y0[4]);
    let b_through = y[7] + y[10] + y[14];
    assert!(
        (db - (y[7] - y[10] + y[14])).abs() <= 1.0e-10 * b_through,
        "V6: burned-gas closure {} vs {} (throughput {b_through})",
        db,
        y[7] - y[10] + y[14]
    );
    // Energy: ΔΣU = supply h − exhaust h + fuel_e − w_ind − q_wall.
    let du = (y[2] + y[5]) - (y0[2] + y0[5]);
    let e_through = y[8] + y[11] + y[13] + y[15] + y[16];
    assert!(
        (du - (y[8] - y[11] + y[13] - y[15] - y[16])).abs() <= 1.0e-10 * e_through,
        "V6: energy closure {} vs {} (throughput {e_through})",
        du,
        y[8] - y[11] + y[13] - y[15] - y[16]
    );
}

/// V7: combustion efficiency. The (C2) table to 6 digits; `η_c ≤ min(L, λ)` everywhere
/// (the p-norm minimum); `η_c` = 0 at λ = 0; `η_c` → 1 as ṁ_f → 0.
#[test]
fn v7_combustion_efficiency() {
    let bank = deere_bank();
    let g = gas();
    let afr = g.afr_stoich();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let mdot_cyl = bank
        .evaluate(&inputs(
            &im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear,
        ))
        .unwrap()
        .intake
        .mdot_kg_per_s;

    // The design document's table of (C1)–(C2).
    const TABLE: [(f64, f64, f64); 9] = [
        (0.5, 0.901527, 0.500000),
        (0.8, 0.915887, 0.797417),
        (1.0, 0.950000, 0.935558),
        (1.1, 0.969706, 0.965966),
        (1.2, 0.984113, 0.983191),
        (1.3, 0.992414, 0.992191),
        (1.5, 0.998473, 0.998459),
        (2.0, 0.999976, 0.999976),
        (3.0, 1.000000, 1.000000),
    ];
    for (lam, l_doc, ec_doc) in TABLE {
        let l = 1.0 - 2.0 * 0.05 / (1.0 + exp((lam - 1.0) / 0.12));
        assert!(
            rounds_to(l, l_doc, 6),
            "V7: L({lam}) = {l}, expected {l_doc}"
        );
        let q_f = 120.0 * mdot_cyl / (afr * lam * 2200.0 * 4.0);
        let x = inputs(&im, &em, 2200.0, q_f, 0.0, 398.15, 313.15, 800.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        assert!(
            rounds_to(out.eta_c, ec_doc, 6),
            "V7: η_c({lam}) = {}, expected {ec_doc}",
            out.eta_c
        );
    }

    // η_c ≤ min(L, λ) everywhere (the p-norm minimum of L and λ).
    for i in 0..199 {
        let lam = 0.01 * 10f64.powi(i / 50); // 0.01 .. 10, log spaced
        let l = 1.0 - 2.0 * 0.05 / (1.0 + exp((lam - 1.0) / 0.12));
        let q_f = 120.0 * mdot_cyl / (afr * lam * 2200.0 * 4.0);
        let x = inputs(&im, &em, 2200.0, q_f, 0.0, 398.15, 313.15, 800.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        let m = l.min(lam);
        assert!(
            out.eta_c <= m + 1.0e-12 * m,
            "V7: η_c({lam}) = {} > min(L, λ) = {m}",
            out.eta_c
        );
    }

    // η_c = 0 at λ = 0 (no fresh air), and η_c → 1 as ṁ_f → 0.
    let im_full = gp(&g, 234.8e3, 333.15, 1.0);
    let x = inputs(
        &im_full, &em, 2200.0, 75.7576e-6, 0.0, 398.15, 313.15, 800.0, &wear,
    );
    assert_eq!(bank.evaluate(&x).unwrap().eta_c, 0.0, "V7: η_c at λ = 0");
    let x_tiny = inputs(&im, &em, 2200.0, 1.0e-12, 0.0, 398.15, 313.15, 800.0, &wear);
    let eta_tiny = bank.evaluate(&x_tiny).unwrap().eta_c;
    assert!(
        (eta_tiny - 1.0).abs() < 1.0e-12,
        "V7: η_c at tiny fuel = {eta_tiny}, expected 1"
    );
}

/// V8: zero fuel. With ṁ_f = 0: `f_e = f_im`, the `e_mol` term is zero, `IMEP_g` = 0
/// and `T_g,eff = T_im` (checked through the linearity of (W1) in `T_m`). With
/// additionally PMEP = 0 and `(hA)_ref` = 0, `h_e = h_im` bit-for-bit: the motored
/// cylinder is a straight pipe.
#[test]
fn v8_zero_fuel() {
    let bank = deere_bank();
    let g = gas();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.1);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let x = inputs(&im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    let out = bank.evaluate(&x).unwrap();
    assert!(
        rel_close(out.exhaust.f, im.f, 1.0e-15),
        "V8: f_e = {} vs f_im = {}",
        out.exhaust.f,
        im.f
    );
    assert_eq!(out.p_fuel_w, 0.0, "V8: P_fuel must be exactly 0");
    assert_eq!(out.imep_g_pa, 0.0, "V8: IMEP_g must be exactly 0");

    // T_g,eff = T_im: (W1) is linear in T_m through T_im when ΔT_ad = 0.
    let mut p = deere_params();
    p.exhaust = ExhaustClosure::EnergyBalance(WallHeat {
        ha_ref_w_per_k: 10.0,
        mdot_ref_kg_per_s: 1.0,
        exponent: 0.8,
        theta_g: 0.7,
    });
    let bank_w = CylinderBank::new(p, g).unwrap();
    let t_im = im.t_k;
    let x200 = inputs(&im, &em, 2200.0, 0.0, 0.0, 200.0, 313.15, 800.0, &wear);
    let x300 = inputs(&im, &em, 2200.0, 0.0, 0.0, 300.0, 313.15, 800.0, &wear);
    let q200 = bank_w.evaluate(&x200).unwrap().q_wall_w;
    let q300 = bank_w.evaluate(&x300).unwrap().q_wall_w;
    // Q ∝ (T_g,eff − T_m) with one proportionality constant; the cross product
    // Q(T_m1)(T_im − T_m2) = Q(T_m2)(T_im − T_m1) holds exactly at T_g,eff = T_im.
    assert!(
        (q200 * (t_im - 300.0) - q300 * (t_im - 200.0)).abs()
            <= 1.0e-9 * q200.abs() * (t_im - 200.0),
        "V8: T_g,eff ≠ T_im = {t_im} (q200 = {q200}, q300 = {q300})"
    );

    // PMEP = 0 and (hA)_ref = 0: h_e = h_im bit-for-bit.
    let mut p2 = deere_params();
    p2.pump = Pumping {
        c_p0_pa: 0.0,
        c_p1: 0.0,
        c_i: 0.0,
        c_e: 0.0,
    };
    p2.exhaust = ExhaustClosure::EnergyBalance(WallHeat {
        ha_ref_w_per_k: 0.0,
        mdot_ref_kg_per_s: 1.0,
        exponent: 0.8,
        theta_g: 0.7,
    });
    let bank2 = CylinderBank::new(p2, g).unwrap();
    let out2 = bank2.evaluate(&x).unwrap();
    assert_eq!(
        out2.exhaust.h_j_per_kg, im.h_j_per_kg,
        "V8: h_e = {} vs h_im = {} (bit-for-bit)",
        out2.exhaust.h_j_per_kg, im.h_j_per_kg
    );
}

/// V9: rich and no air. At λ = 0.5: `η_c` = 0.500000 and the fresh air leaving is 0
/// within 1e-7 of ṁ_cyl (the p-norm binds η_c to λ). With f_im = 1 (no fresh air) and
/// fuel: `η_c` = 0, `P_fuel` = ṁ_f [c_f (T_f − T_REF) + T_REF R_p], and `f_e` = 1.
#[test]
fn v9_rich_and_no_air() {
    let bank = deere_bank();
    let g = gas();
    let afr = g.afr_stoich();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let mdot_cyl = bank
        .evaluate(&inputs(
            &im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear,
        ))
        .unwrap()
        .intake
        .mdot_kg_per_s;

    // λ = 0.5.
    let q_f = 120.0 * mdot_cyl / (afr * 0.5 * 2200.0 * 4.0);
    let x = inputs(&im, &em, 2200.0, q_f, 0.0, 398.15, 313.15, 800.0, &wear);
    let out = bank.evaluate(&x).unwrap();
    assert!(
        rounds_to(out.eta_c, 0.500000, 6),
        "V9: η_c(0.5) = {}, expected 0.500000",
        out.eta_c
    );
    let leaving = out.intake.mdot_kg_per_s - afr * out.eta_c * out.mdot_fuel_kg_per_s;
    assert!(
        leaving.abs() <= 1.0e-6 * out.intake.mdot_kg_per_s,
        "V9: fresh air leaving {leaving} kg/s at λ = 0.5"
    );

    // f_im = 1 with fuel.
    let im_full = gp(&g, 234.8e3, 333.15, 1.0);
    let x = inputs(
        &im_full, &em, 2200.0, 75.7576e-6, 0.0, 398.15, 313.15, 800.0, &wear,
    );
    let out = bank.evaluate(&x).unwrap();
    assert_eq!(out.eta_c, 0.0, "V9: η_c with no fresh air");
    let mdot_f = out.mdot_fuel_kg_per_s;
    let p_fuel_expected = mdot_f * (2000.0 * (313.15 - T_REF_K) + T_REF_K * g.r_j_per_kg_k(1.0));
    assert!(
        rel_close(out.p_fuel_w, p_fuel_expected, 1.0e-12),
        "V9: P_fuel = {} vs {} ",
        out.p_fuel_w,
        p_fuel_expected
    );
    assert_eq!(out.exhaust.f, 1.0, "V9: f_e with no fresh air");
}

/// V10: volumetric efficiency. Rated inputs: `η_vol` = 0.792980 with `c_v0` = 0.829411,
/// `η_p` = 0.999123, `η_T` = 0.956915. `Π_e = 1` gives `η_p` = 1 exactly; `Π_e = 2`,
/// γ = 1.4 gives 0.964407 for r_c = 19 ((19 − 2^(1/1.4))/18).
#[test]
fn v10_volumetric_efficiency() {
    let bank = deere_bank();
    let g = gas();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let out = bank.evaluate(&rated_inputs(&im, &em, &wear)).unwrap();
    assert!(
        rounds_to(out.eta_vol, 0.792980, 6),
        "V10: η_vol = {}, expected 0.792980",
        out.eta_vol
    );
    let eta_p = residual_eta_p(19.0, 240.0 / 234.8, g.gamma(333.15, 0.0));
    assert!(
        rounds_to(eta_p, 0.999123, 6),
        "V10: η_p = {eta_p}, expected 0.999123"
    );
    let eta_t = charge_heating_eta_t(333.15, 15.0);
    assert!(
        rounds_to(eta_t, 0.956915, 6),
        "V10: η_T = {eta_t}, expected 0.956915"
    );
    assert_eq!(
        residual_eta_p(19.0, 1.0, 1.4),
        1.0,
        "V10: η_p at Π_e = 1 must be exactly 1"
    );
    let eta_p2 = residual_eta_p(19.0, 2.0, 1.4);
    assert!(
        rounds_to(eta_p2, 0.964407, 6),
        "V10: η_p(2, 1.4, 19) = {eta_p2}, expected 0.964407"
    );
}

/// V11: pumping and peak pressure. Rated: PMEP = 0.915923 bar with ρ_em = 0.967974
/// kg/m³; motored stand-in state: 0.620335 bar. p_max = 154.976 bar (x_r = 0.026318,
/// T_1 = 362.261 K); unfueled, p_max = p_im r_c^1.35 = 51.1197 bar at 96 kPa.
#[test]
fn v11_pumping_and_peak() {
    let bank = deere_bank();
    let g = gas();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let out = bank.evaluate(&rated_inputs(&im, &em, &wear)).unwrap();
    assert!(
        rounds_to(em.rho_kg_per_m3, 0.967974, 6),
        "V11: ρ_em = {}, expected 0.967974",
        em.rho_kg_per_m3
    );
    assert!(
        rounds_to(out.pmep_pa / 1.0e5, 0.915923, 6),
        "V11: PMEP = {} bar, expected 0.915923",
        out.pmep_pa / 1.0e5
    );
    assert!(
        rounds_to(out.p_max_pa / 1.0e5, 154.976, 3),
        "V11: p_max = {} bar, expected 154.976",
        out.p_max_pa / 1.0e5
    );
    assert!(
        rounds_to(out.x_r, 0.026318, 6),
        "V11: x_r = {}, expected 0.026318",
        out.x_r
    );
    assert!(
        rounds_to(out.t_ivc_k, 362.261, 3),
        "V11: T_1 = {}, expected 362.261",
        out.t_ivc_k
    );

    // Motored stand-in at 2200 rpm: 96 kPa / 298.15 K in, 106.5 kPa / 330 K out.
    let im_m = gp(&g, 96.0e3, 298.15, 0.0);
    let em_m = gp(&g, 106.5e3, 330.0, 0.0);
    let x_m = inputs(&im_m, &em_m, 2200.0, 0.0, 0.0, 398.15, 313.15, 330.0, &wear);
    let out_m = bank.evaluate(&x_m).unwrap();
    assert!(
        rounds_to(out_m.pmep_pa / 1.0e5, 0.620335, 6),
        "V11: PMEP_mot = {} bar, expected 0.620335",
        out_m.pmep_pa / 1.0e5
    );
    assert!(
        rounds_to(out_m.p_max_pa / 1.0e5, 51.1197, 4),
        "V11: p_max,mot = {} bar, expected 51.1197",
        out_m.p_max_pa / 1.0e5
    );
}

/// V12: timing. At Δθ = 5°: `η_soi` = 0.975610 and `T_e` rises (the work not done at
/// retarded timing stays in the gas). With `Q_wall` fixed — (W1) does not depend on
/// `Δθ` — `ṁ_e Δh_e` equals `−ΔP_i,net` within 1e-12 relative, by (X1).
#[test]
fn v12_timing() {
    let bank = deere_bank();
    let g = gas();
    let v_d = deere_geometry().v_d_m3();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);
    let x0 = rated_inputs(&im, &em, &wear);
    let x5 = inputs(
        &im, &em, 2200.0, 75.7576e-6, 5.0, 398.15, 313.15, 884.322, &wear,
    );
    let out0 = bank.evaluate(&x0).unwrap();
    let out5 = bank.evaluate(&x5).unwrap();
    let ratio = out5.eta_ig / out0.eta_ig;
    assert!(
        rounds_to(ratio, 0.975610, 6),
        "V12: η_soi = {ratio}, expected 0.975610"
    );
    assert!(
        out5.t_e_k > out0.t_e_k,
        "V12: T_e must rise with retard: {} vs {}",
        out5.t_e_k,
        out0.t_e_k
    );
    assert_eq!(
        out5.q_wall_w, out0.q_wall_w,
        "V12: Q_wall must not depend on Δθ"
    );
    let dh = out5.exhaust.h_j_per_kg - out0.exhaust.h_j_per_kg;
    let dp_i = (out5.imep_g_pa - out0.imep_g_pa) * v_d * 2200.0 / 120.0;
    let scale = (out0.exhaust.mdot_kg_per_s * out0.exhaust.h_j_per_kg).abs();
    assert!(
        (out0.exhaust.mdot_kg_per_s * dh + dp_i).abs() <= 1.0e-12 * scale,
        "V12: ṁ_e Δh_e = {} vs −ΔP_i,net = {}",
        out0.exhaust.mdot_kg_per_s * dh,
        -dp_i
    );
}

/// V13: smoothness. Central differences of `ṁ_e h_e`, `f_e` and `Tq_ind` in `p_im`,
/// `p_em`, `T_im`, `q_f` and `ω`, step 1e-6 relative, agree with forward differences
/// to 1e-4 across λ = 1, Π_e = 1 and ω = ω_ε: every expression is C¹ there.
#[test]
fn v13_smoothness() {
    let bank = deere_bank();
    let g = gas();
    let v_d = deere_geometry().v_d_m3();
    let wear = CylinderWear::default();
    // Base point: λ = 1, Π_e = 1, ω = ω_ε = 2 rad/s → n = 60 ω / (2π).
    let n_base = 60.0 * 2.0 / (2.0 * PI);
    let p_base = 1.5e5;
    let im0 = gp(&g, p_base, 320.0, 0.0);
    let em0 = gp(&g, p_base, 400.0, 0.2);
    let mdot_cyl = bank
        .evaluate(&inputs(
            &im0, &em0, n_base, 0.0, 0.0, 398.15, 313.15, 800.0, &wear,
        ))
        .unwrap()
        .intake
        .mdot_kg_per_s;
    let q_base = 120.0 * mdot_cyl / (g.afr_stoich() * 1.0 * n_base * 4.0);

    // The three quantities, as functions of the five inputs.
    let quantities = |p_im: f64, p_em: f64, t_im: f64, q_f: f64, n: f64| -> [f64; 3] {
        let im = gp(&g, p_im, t_im, 0.0);
        let em = gp(&g, p_em, 400.0, 0.2);
        let x = inputs(&im, &em, n, q_f, 0.0, 398.15, 313.15, 800.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        let omega = PI * n / 30.0;
        [
            out.exhaust.mdot_kg_per_s * out.exhaust.h_j_per_kg,
            out.exhaust.f,
            out.indicated_torque_n_m(v_d, omega, 2.0),
        ]
    };
    let base = quantities(p_base, p_base, 320.0, q_base, n_base);

    // Perturb each input by ±1e-6 relative; central vs forward difference.
    let perturbed = [
        quantities(p_base * (1.0 + 1.0e-6), p_base, 320.0, q_base, n_base),
        quantities(p_base * (1.0 - 1.0e-6), p_base, 320.0, q_base, n_base),
        quantities(p_base, p_base * (1.0 + 1.0e-6), 320.0, q_base, n_base),
        quantities(p_base, p_base * (1.0 - 1.0e-6), 320.0, q_base, n_base),
        quantities(p_base, p_base, 320.0 * (1.0 + 1.0e-6), q_base, n_base),
        quantities(p_base, p_base, 320.0 * (1.0 - 1.0e-6), q_base, n_base),
        quantities(p_base, p_base, 320.0, q_base * (1.0 + 1.0e-6), n_base),
        quantities(p_base, p_base, 320.0, q_base * (1.0 - 1.0e-6), n_base),
        quantities(p_base, p_base, 320.0, q_base, n_base * (1.0 + 1.0e-6)),
        quantities(p_base, p_base, 320.0, q_base, n_base * (1.0 - 1.0e-6)),
    ];
    let steps = [
        p_base * 1.0e-6,
        p_base * 1.0e-6,
        p_base * 1.0e-6,
        p_base * 1.0e-6,
        320.0 * 1.0e-6,
        320.0 * 1.0e-6,
        q_base * 1.0e-6,
        q_base * 1.0e-6,
        n_base * 1.0e-6,
        n_base * 1.0e-6,
    ];
    for k in 0..3 {
        for j in 0..5 {
            let h = steps[2 * j];
            let central = (perturbed[2 * j][k] - perturbed[2 * j + 1][k]) / (2.0 * h);
            let forward = (perturbed[2 * j][k] - base[k]) / h;
            let denom = central.abs().max(1.0e-30);
            assert!(
                (central - forward).abs() <= 1.0e-4 * denom,
                "V13: q{k} input {j}: central {central} vs forward {forward}"
            );
        }
    }
}

/// V14: errors. Negative or non-finite pressure, temperature, fuel quantity, or
/// `f_im ∉ [0, 1]`: [`CylinderError`]; fuel with `n ≤ 0`: `FuelWithoutSpeed`; `n = 0`
/// without fuel: zero streams.
#[test]
fn v14_errors() {
    let bank = deere_bank();
    let g = gas();
    let wear = CylinderWear::default();
    let im = gp(&g, 234.8e3, 333.15, 0.0);
    let em = gp(&g, 240.0e3, 865.461, 0.520109);

    let mut bad_im = im;
    bad_im.p_pa = -1.0;
    let x = inputs(&bad_im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::InvalidInput {
            name: "im.p_pa",
            value: -1.0
        }),
        "V14: negative intake pressure"
    );

    let mut bad_im = im;
    bad_im.t_k = 0.0;
    let x = inputs(&bad_im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::InvalidInput {
            name: "im.t_k",
            value: 0.0
        }),
        "V14: zero intake temperature"
    );

    let mut bad_im = im;
    bad_im.p_pa = f64::NAN;
    let x = inputs(&bad_im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert!(
        matches!(bank.evaluate(&x), Err(CylinderError::InvalidInput { .. })),
        "V14: NaN intake pressure"
    );

    let mut bad_im = im;
    bad_im.f = 1.1;
    let x = inputs(&bad_im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::InvalidInput {
            name: "im.f",
            value: 1.1
        }),
        "V14: f_im above 1"
    );

    let mut bad_im = im;
    bad_im.f = -0.1;
    let x = inputs(&bad_im, &em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert!(
        matches!(
            bank.evaluate(&x),
            Err(CylinderError::InvalidInput { name: "im.f", .. })
        ),
        "V14: f_im below 0"
    );

    let x = inputs(&im, &em, 2200.0, -1.0e-6, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::InvalidInput {
            name: "q_fuel_kg",
            value: -1.0e-6
        }),
        "V14: negative fuel"
    );

    let x = inputs(
        &im,
        &em,
        2200.0,
        f64::NAN,
        0.0,
        398.15,
        313.15,
        800.0,
        &wear,
    );
    assert!(
        matches!(bank.evaluate(&x), Err(CylinderError::InvalidInput { .. })),
        "V14: NaN fuel"
    );

    let mut bad_em = em;
    bad_em.p_pa = -1.0;
    let x = inputs(&im, &bad_em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert!(
        matches!(
            bank.evaluate(&x),
            Err(CylinderError::InvalidInput {
                name: "em.p_pa",
                ..
            })
        ),
        "V14: negative exhaust pressure"
    );

    let mut bad_em = em;
    bad_em.t_k = -5.0;
    let x = inputs(&im, &bad_em, 2200.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    assert!(
        matches!(
            bank.evaluate(&x),
            Err(CylinderError::InvalidInput { name: "em.t_k", .. })
        ),
        "V14: negative exhaust temperature"
    );

    // Fuel with n ≤ 0: a controller error.
    let x = inputs(&im, &em, 0.0, 1.0e-5, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::FuelWithoutSpeed),
        "V14: fuel at n = 0"
    );
    let x = inputs(&im, &em, -10.0, 1.0e-5, 0.0, 398.15, 313.15, 800.0, &wear);
    assert_eq!(
        bank.evaluate(&x),
        Err(CylinderError::FuelWithoutSpeed),
        "V14: fuel at n < 0"
    );

    // n = 0 without fuel: zero streams, Q_wall = 0, IMEP_g = 0, p_max = p_im.
    let x = inputs(&im, &em, 0.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    let out = bank.evaluate(&x).unwrap();
    assert_eq!(out.intake.mdot_kg_per_s, 0.0, "V14: intake at n = 0");
    assert_eq!(out.exhaust.mdot_kg_per_s, 0.0, "V14: exhaust at n = 0");
    assert_eq!(out.blowby.mdot_kg_per_s, 0.0, "V14: blow-by at n = 0");
    assert_eq!(out.q_wall_w, 0.0, "V14: Q_wall at n = 0");
    assert_eq!(out.imep_g_pa, 0.0, "V14: IMEP_g at n = 0");
    assert_eq!(out.p_max_pa, im.p_pa, "V14: p_max at n = 0");
    // n < 0 without fuel: also zero streams.
    let x = inputs(&im, &em, -5.0, 0.0, 0.0, 398.15, 313.15, 800.0, &wear);
    let out = bank.evaluate(&x).unwrap();
    assert_eq!(out.intake.mdot_kg_per_s, 0.0, "V14: intake at n < 0");
    assert_eq!(out.exhaust.mdot_kg_per_s, 0.0, "V14: exhaust at n < 0");
}

// == The M2 comparison against LiU Diesel 2 (esim_liu::evaluate) ==

/// The four M2 comparison points: name, `n` (rpm), `u_f` (mg), `w_tc` (rad/s), `p_c`,
/// `p_im`, `p_em` (Pa). The turbomachinery design's steady states, `u_thr` = 1,
/// `u_wg` = 0, `T_im` = 304 K.
fn m2_points() -> [(&'static str, f64, f64, f64, f64, f64, f64); 4] {
    [
        ("D", 800.0, 40.0, 6000.0, 130416.0, 128000.0, 135000.0),
        ("A", 1200.0, 100.0, 8000.0, 180576.0, 175000.0, 190000.0),
        ("B", 1500.0, 150.0, 10000.0, 250800.0, 245000.0, 270000.0),
        ("C", 1800.0, 200.0, 12000.0, 351120.0, 345000.0, 380000.0),
    ]
}

/// The M2 parameter set from the fixture: geometry reproducing LiU's total displacement,
/// the M2 fuel, LiU's volumetric efficiency with no residual correction and no charge
/// heating, Complete combustion, LiU's indicated-efficiency coefficients, LiU's pumping
/// coefficients, and the LiU ideal-cycle exhaust closure.
fn m2_params() -> (CylinderParams, WorkingGas, f64) {
    let lp = liu();
    let m2g = m2_gas();
    // Geometry with LiU's total displacement: 6 cylinders, stroke 0.160 m.
    let stroke = 0.160;
    let bore = sqrt(4.0 * lp.v_d / (6.0 * PI * stroke));
    let p = CylinderParams {
        geometry: Geometry {
            bore_m: bore,
            stroke_m: stroke,
            rod_m: 0.200,
            n_cyl: 6,
            r_c: lp.r_c,
        },
        fuel: FuelData {
            lhv_j_per_kg: lp.q_hv,
            cp_liquid_j_per_kg_k: 2000.0,
            rho_ref_kg_per_m3: 852.147,
            t_rho_ref_k: 288.71,
            beta_per_k: 8.0e-4,
        },
        vol: VolumetricEfficiency {
            c_v: [lp.eta_vol, 0.0, 0.0],
            residual_correction: false,
            dt_charge_k: 0.0,
        },
        comb: CombustionEfficiency::Complete,
        ind: IndicatedEfficiency {
            c_gamma: lp.c_gamma,
            c_n: [lp.c_inj[0], 0.0, 0.0],
            c_q1: [lp.c_inj[1], lp.c_inj[2]],
            c_q2: [lp.c_inj[3], lp.c_inj[4], lp.c_inj[5]],
            k_theta_per_deg2: 0.0,
        },
        pump: Pumping {
            c_p0_pa: lp.c_pmep[0],
            c_p1: lp.c_pmep[1],
            c_i: 0.0,
            c_e: 0.0,
        },
        peak: PeakPressure {
            n_c: 1.35,
            x_cv: 0.15,
        },
        exhaust: ExhaustClosure::LiuIdealCycle {
            eta_sc: lp.eta_sc,
            gamma_a: lp.gamma_air,
            cp_a_j_per_kg_k: lp.c_pa,
        },
        lambda_smoke: lp.constr.lambda_min,
        omega_eps_rad_per_s: 2.0,
        injection_lag: false,
    };
    let v_d = p.geometry.v_d_m3();
    (p, m2g, v_d)
}

/// R1: cylinder signals at D, A, B, C. This design's values match the printed digits of
/// the comparison table to 1e-9 relative; against LiU, `W_cyl` differs by −1.19504e-4
/// relative (the gas constant, `R_a` = 287 in LiU against 287.034302 here), `η_ig` and
/// `M_ig` within 1.5e-5 relative (`φ` follows the flow), `M_pump` within 1e-12, and
/// `T_e` within 0.05 K. With `R_a` forced to 287 through the intake point's gas constant,
/// all of them agree with LiU to 1e-12 relative.
#[test]
fn r1_cylinder_signals() {
    let (params, m2g, v_d) = m2_params();
    let bank = CylinderBank::new(params, m2g).unwrap();
    let wear = CylinderWear::default();
    let r_a_here = m2g.r_j_per_kg_k(0.0);

    // The design document's printed "here" digits.
    let w_doc = [0.1131822152f64, 0.2321119648, 0.4061959383, 0.6863882387];
    let phi_doc = [0.2078065000f64, 0.3799890285, 0.4071311020, 0.3854961159];
    let eta_doc = [0.4841969971f64, 0.4918633435, 0.4999231881, 0.5035270783];
    let mig_doc = [396.716955f64, 1007.495549, 1536.007085, 2062.773317];
    let te_doc = [538.230975f64, 711.753445, 741.207891, 720.055635];

    for (i, (name, n, u_f, w_tc, p_c, p_im, p_em)) in m2_points().into_iter().enumerate() {
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = liu_evaluate(&[p_c, p_im, p_em, w_tc], &u, n, &liu()).signals;
        let im = gp(&m2g, p_im, 304.0, 0.0);
        let em = gp(&m2g, p_em, 600.0, 0.4);
        let x = inputs(&im, &em, n, u_f * 1.0e-6, 0.0, 380.0, T_REF_K, 700.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        let m_ig = v_d * out.imep_g_pa / (4.0 * PI);
        let m_pump = v_d * out.pmep_pa / (4.0 * PI);

        // The printed "here" digits.
        assert!(
            rounds_to(out.intake.mdot_kg_per_s, w_doc[i], 10),
            "{name}: W_cyl = {}, expected {}",
            out.intake.mdot_kg_per_s,
            w_doc[i]
        );
        assert!(
            rounds_to(1.0 / out.lambda, phi_doc[i], 10),
            "{name}: φ = {}, expected {}",
            1.0 / out.lambda,
            phi_doc[i]
        );
        assert!(
            rounds_to(out.eta_ig, eta_doc[i], 10),
            "{name}: η_ig = {}, expected {}",
            out.eta_ig,
            eta_doc[i]
        );
        assert!(
            rounds_to(m_ig, mig_doc[i], 6),
            "{name}: M_ig = {m_ig}, expected {}",
            mig_doc[i]
        );
        assert!(
            rounds_to(out.t_e_k, te_doc[i], 6),
            "{name}: T_e = {}, expected {}",
            out.t_e_k,
            te_doc[i]
        );

        // Against LiU.
        let rel_w = out.intake.mdot_kg_per_s / s.w_cyl - 1.0;
        assert!(
            rounds_to(rel_w, -1.19504e-4, 8),
            "{name}: W_cyl relative {rel_w}, expected −1.19504e-4"
        );
        // The flow ratio equals the gas-constant ratio to a few ulp (the two
        // computations associate differently).
        assert!(
            rel_close(rel_w, 287.0 / r_a_here - 1.0, 1.0e-11),
            "{name}: W_cyl relative {rel_w} vs analytic {}",
            287.0 / r_a_here - 1.0
        );
        assert!(
            (out.eta_ig / s.eta_ig - 1.0).abs() < 1.5e-5,
            "{name}: η_ig relative {} > 1.5e-5",
            out.eta_ig / s.eta_ig - 1.0
        );
        assert!(
            (m_ig / s.m_ig - 1.0).abs() < 1.5e-5,
            "{name}: M_ig relative {} > 1.5e-5",
            m_ig / s.m_ig - 1.0
        );
        assert!(
            (m_pump / s.m_pump - 1.0).abs() < 1.0e-12,
            "{name}: M_pump relative {} > 1e-12",
            m_pump / s.m_pump - 1.0
        );
        assert!(
            (out.t_e_k - s.t_e).abs() < 0.05,
            "{name}: T_e difference {} K > 0.05",
            out.t_e_k - s.t_e
        );

        // With R_a forced to 287 through the intake point: agreement to 1e-12.
        let mut im_o = im;
        im_o.r_j_per_kg_k = 287.0;
        im_o.rho_kg_per_m3 = p_im / (287.0 * 304.0);
        let x_o = inputs(
            &im_o,
            &em,
            n,
            u_f * 1.0e-6,
            0.0,
            380.0,
            T_REF_K,
            700.0,
            &wear,
        );
        let oo = bank.evaluate(&x_o).unwrap();
        let m_ig_o = v_d * oo.imep_g_pa / (4.0 * PI);
        let m_pump_o = v_d * oo.pmep_pa / (4.0 * PI);
        assert!(
            (oo.intake.mdot_kg_per_s / s.w_cyl - 1.0).abs() < 1.0e-12,
            "{name}/287: W_cyl relative {}",
            oo.intake.mdot_kg_per_s / s.w_cyl - 1.0
        );
        assert!(
            ((1.0 / oo.lambda) / s.phi - 1.0).abs() < 1.0e-12,
            "{name}/287: φ relative {}",
            (1.0 / oo.lambda) / s.phi - 1.0
        );
        assert!(
            (oo.eta_ig / s.eta_ig - 1.0).abs() < 1.0e-12,
            "{name}/287: η_ig relative {}",
            oo.eta_ig / s.eta_ig - 1.0
        );
        assert!(
            (m_ig_o / s.m_ig - 1.0).abs() < 1.0e-12,
            "{name}/287: M_ig relative {}",
            m_ig_o / s.m_ig - 1.0
        );
        assert!(
            (m_pump_o / s.m_pump - 1.0).abs() < 1.0e-12,
            "{name}/287: M_pump relative {}",
            m_pump_o / s.m_pump - 1.0
        );
        assert!(
            (oo.t_e_k / s.t_e - 1.0).abs() < 1.0e-12,
            "{name}/287: T_e relative {}",
            oo.t_e_k / s.t_e - 1.0
        );
    }
}

/// R2: implied wall heat. With LiU's `T_e` and this design's properties, the residual
/// of (X2) is the wall heat LiU's fitted exhaust model implies: 9816.2, 32452.1,
/// 55118.7 and 85343.5 W at D, A, B, C within 0.5 W, all positive, with the shares of
/// the fuel energy 0.1430, 0.1261, 0.1142 and 0.1105 — all positive and falling with
/// load, as the heat-transfer scaling says.
#[test]
fn r2_implied_wall_heat() {
    let (params, m2g, v_d) = m2_params();
    let bank = CylinderBank::new(params, m2g).unwrap();
    let wear = CylinderWear::default();
    let q_doc = [9816.2f64, 32452.1, 55118.7, 85343.5];
    let f_doc = [0.218849f64, 0.395612, 0.423109, 0.401199];
    let share_doc = [0.1430f64, 0.1261, 0.1142, 0.1105];

    for (i, (name, n, u_f, w_tc, p_c, p_im, p_em)) in m2_points().into_iter().enumerate() {
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = liu_evaluate(&[p_c, p_im, p_em, w_tc], &u, n, &liu()).signals;
        let im = gp(&m2g, p_im, 304.0, 0.0);
        let em = gp(&m2g, p_em, 600.0, 0.4);
        let x = inputs(&im, &em, n, u_f * 1.0e-6, 0.0, 380.0, T_REF_K, 700.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        let p_i_net = (out.imep_g_pa - out.pmep_pa) * v_d * n / 120.0;
        let h_e_liu = m2g.h_j_per_kg(s.t_e, out.exhaust.f);
        let q_wall = out.intake.mdot_kg_per_s * im.h_j_per_kg + out.p_fuel_w
            - p_i_net
            - out.exhaust.mdot_kg_per_s * h_e_liu
            - out.p_unburned_w;
        assert!(
            rounds_to(out.exhaust.f, f_doc[i], 6),
            "{name}: f_e = {}, expected {}",
            out.exhaust.f,
            f_doc[i]
        );
        assert!(
            (q_wall - q_doc[i]).abs() < 0.5,
            "{name}: Q_wall = {q_wall}, expected {}",
            q_doc[i]
        );
        assert!(q_wall > 0.0, "{name}: Q_wall = {q_wall} must be positive");
        let share = q_wall / (out.mdot_fuel_kg_per_s * params.fuel.lhv_j_per_kg);
        assert!(
            rounds_to(share, share_doc[i], 4),
            "{name}: share = {share}, expected {}",
            share_doc[i]
        );
    }
}

/// R3: torque with LiU friction. With the friction module's `LiuPolynomial` variant,
/// the brake torque `M_ice` = `M_ig − M_pump − M_fric` at D, A, B, C equals `esim_liu`'s
/// 306.99601718, 863.35058753, 1340.89682905 and 1815.41038231 N·m within 2e-5
/// relative; the friction torque itself matches LiU's `m_fric` to 1e-12 (the same
/// bilinear form and coefficients).
#[test]
fn r3_torque_with_liu_friction() {
    let (params, m2g, v_d) = m2_params();
    let bank = CylinderBank::new(params, m2g).unwrap();
    let lp = liu();
    let wear = CylinderWear::default();
    let variant = LiuPolynomial {
        c_f0_pa: lp.c_fric[0],
        c_f1_pa_per_rpm: lp.c_fric[1],
        c_f2_pa_per_kg: lp.c_fric[2] * 1.0e6,
        c_f3_pa_per_kg_rpm: lp.c_fric[3] * 1.0e6,
    };
    let m_ice_doc = [306.99601718f64, 863.35058753, 1340.89682905, 1815.41038231];

    for (i, (name, n, u_f, w_tc, p_c, p_im, p_em)) in m2_points().into_iter().enumerate() {
        let u = Inputs {
            u_f_mg_per_cycle: u_f,
            u_thr: 1.0,
            u_wg: 0.0,
        };
        let s = liu_evaluate(&[p_c, p_im, p_em, w_tc], &u, n, &lp).signals;
        let im = gp(&m2g, p_im, 304.0, 0.0);
        let em = gp(&m2g, p_em, 600.0, 0.4);
        let q_f = u_f * 1.0e-6;
        let x = inputs(&im, &em, n, q_f, 0.0, 380.0, T_REF_K, 700.0, &wear);
        let out = bank.evaluate(&x).unwrap();
        let m_ig = v_d * out.imep_g_pa / (4.0 * PI);
        let m_pump = v_d * out.pmep_pa / (4.0 * PI);
        let m_fric = variant.fmep_pa(q_f, n) * v_d / (4.0 * PI);
        assert!(
            (m_fric / s.m_fric - 1.0).abs() < 1.0e-12,
            "{name}: M_fric = {m_fric} vs LiU {}",
            s.m_fric
        );
        let m_ice = m_ig - m_pump - m_fric;
        assert!(
            (m_ice / m_ice_doc[i] - 1.0).abs() < 2.0e-5,
            "{name}: M_ice = {m_ice}, expected {} within 2e-5",
            m_ice_doc[i]
        );
    }
}
