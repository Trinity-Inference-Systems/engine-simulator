//! Property-based tests for `esim-thermo`: thermodynamic identities (`h = u + R T`,
//! `cp - cv = R`, `gamma > 1`), exact enthalpy/internal-energy inversion, and isentropic
//! compression/expansion reversibility across `[220, 3000] K` and `f in [0, 1]`.

use esim_thermo::{DryAir, Fuel, WorkingGas};
use proptest::prelude::*;

fn diesel_gas() -> WorkingGas {
    WorkingGas::new(
        DryAir::standard().mixture(),
        &Fuel::new(1.8, 0.0).expect("diesel fuel"),
    )
    .expect("working gas")
}

proptest! {
    #[test]
    fn thermodynamic_identities_and_inversions_hold(
        t_k in 220.0f64..3000.0,
        f in 0.0f64..=1.0,
    ) {
        let gas = diesel_gas();
        let r = gas.r_j_per_kg_k(f);
        let cp = gas.cp_j_per_kg_k(t_k, f);
        let cv = gas.cv_j_per_kg_k(t_k, f);
        let gamma = gas.gamma(t_k, f);
        let h = gas.h_j_per_kg(t_k, f);
        let u = gas.u_j_per_kg(t_k, f);

        prop_assert!(r > 0.0 && cp > r && cv > 0.0);
        prop_assert!((cp - cv - r).abs() < 1e-9 * cp);
        prop_assert!(gamma > 1.0 && (gamma - cp / cv).abs() < 1e-12);
        prop_assert!((h - (u + r * t_k)).abs() < 1e-7 * h.abs().max(1.0));

        let t_from_h = gas.temperature_from_h(h, f, 600.0).unwrap();
        let t_from_u = gas.temperature_from_u(u, f, 600.0).unwrap();
        prop_assert!((t_from_h - t_k).abs() < 1e-6, "t={t_k} t_h={t_from_h}");
        prop_assert!((t_from_u - t_k).abs() < 1e-6, "t={t_k} t_u={t_from_u}");
    }

    #[test]
    fn isentropic_compression_and_expansion_is_reversible(
        t1 in 260.0f64..1500.0,
        pr in 1.01f64..8.0,
        f in 0.0f64..=1.0,
    ) {
        let gas = diesel_gas();
        let mix = gas.mixture(f).unwrap();
        let t2 = mix.temperature_after_isentropic(t1, pr).unwrap();
        prop_assert!(t2 > t1);
        let t1_back = mix.temperature_after_isentropic(t2, 1.0 / pr).unwrap();
        prop_assert!((t1_back - t1).abs() < 1e-5, "t1={t1} t2={t2} back={t1_back}");
    }
}
