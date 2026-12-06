//! Property-based tests for `esim-flow`: antisymmetry, monotonicity, continuity across
//! `pi_lin`, choked plateau, and finiteness across physical operating domains.

use esim_flow::{FlowLaw, GasState, LiquidRestriction, Orifice, critical_pressure_ratio};
use proptest::prelude::*;

proptest! {
    #[test]
    fn orifice_flow_is_antisymmetric_and_finite(
        area in 1.0e-6f64..1.0e-1,
        cd in 0.05f64..=1.0,
        pi_lin in 0.90f64..0.999,
        p_a in 1.0e4f64..1.0e6,
        p_b in 1.0e4f64..1.0e6,
        t_a in 220.0f64..2500.0,
        t_b in 220.0f64..2500.0,
        gamma in 1.2f64..1.6,
        use_ohata in any::<bool>(),
    ) {
        let law = if use_ohata { FlowLaw::Ohata } else { FlowLaw::Isentropic };
        let o = Orifice::new(area, cd)
            .unwrap()
            .with_pi_lin(pi_lin)
            .unwrap()
            .with_flow_law(law);
        let a = GasState { p_pa: p_a, t_k: t_a, r_j_per_kg_k: 287.0, gamma };
        let b = GasState { p_pa: p_b, t_k: t_b, r_j_per_kg_k: 287.0, gamma };
        let m_ab = o.mass_flow_kg_per_s(&a, &b);
        let m_ba = o.mass_flow_kg_per_s(&b, &a);
        prop_assert!(m_ab.is_finite());
        prop_assert_eq!(m_ab, -m_ba);
        if p_a > p_b {
            prop_assert!(m_ab > 0.0);
        } else if p_a < p_b {
            prop_assert!(m_ab < 0.0);
        } else {
            prop_assert_eq!(m_ab, 0.0);
        }
    }

    #[test]
    fn regularized_flow_function_is_nonincreasing_in_pi_and_choked_flat(
        pi_lin in 0.90f64..0.999,
        gamma in 1.2f64..1.65,
        pi1 in 0.0f64..=1.0,
        pi2 in 0.0f64..=1.0,
        use_ohata in any::<bool>(),
    ) {
        let law = if use_ohata { FlowLaw::Ohata } else { FlowLaw::Isentropic };
        let o = Orifice::new(1e-4, 0.8)
            .unwrap()
            .with_pi_lin(pi_lin)
            .unwrap()
            .with_flow_law(law);
        let (lo, hi) = if pi1 <= pi2 { (pi1, pi2) } else { (pi2, pi1) };
        let f_lo = o.regularized_flow_function(lo, gamma);
        let f_hi = o.regularized_flow_function(hi, gamma);
        prop_assert!(f_lo.is_finite() && f_hi.is_finite());
        prop_assert!(f_lo >= f_hi - 1e-12, "lo={lo} f_lo={f_lo} hi={hi} f_hi={f_hi}");
        prop_assert_eq!(o.regularized_flow_function(1.0, gamma), 0.0);
        if !use_ohata && hi <= critical_pressure_ratio(gamma) {
            prop_assert!((f_lo - f_hi).abs() < 1e-12);
        }
    }

    #[test]
    fn liquid_restriction_is_odd_and_strictly_monotone(
        area in 1.0e-7f64..1.0e-2,
        cd in 0.1f64..=1.0,
        dp_lin in 10.0f64..1.0e5,
        rho in 500.0f64..1500.0,
        p_a in 1.0e4f64..1.0e6,
        p_b in 1.0e4f64..1.0e6,
        delta in 1.0f64..1.0e5,
    ) {
        let r = LiquidRestriction::new(area, cd, dp_lin).unwrap();
        let m_ab = r.mass_flow_kg_per_s(p_a, p_b, rho);
        let m_ba = r.mass_flow_kg_per_s(p_b, p_a, rho);
        prop_assert!(m_ab.is_finite());
        prop_assert!((m_ab + m_ba).abs() <= 1e-12 * m_ab.abs().max(1.0));
        let m_higher = r.mass_flow_kg_per_s(p_a + delta, p_b, rho);
        prop_assert!(m_higher > m_ab);
    }
}
