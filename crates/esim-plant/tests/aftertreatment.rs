//! Unit and conservation tests for the lumped DOC/DPF/SCR aftertreatment sub-model.

use esim_plant::{
    AftertreatmentInputs, AftertreatmentParams, AftertreatmentState, Y_O2_AIR, step_aftertreatment,
};

#[test]
fn thermal_energy_ledger_closes_to_machine_precision() {
    let p = AftertreatmentParams::medium_duty_default();
    let mut s = AftertreatmentState {
        t_doc_k: 540.0,
        t_dpf_k: 520.0,
        m_soot_kg: 0.030,
        m_ash_kg: 0.010,
        t_scr_k: 500.0,
        theta_nh3: 0.3,
    };
    let e0 = s.thermal_energy_j(&p);
    let u = AftertreatmentInputs {
        mdot_exh_kg_per_s: 0.14,
        t_in_k: 620.0,
        cp_exh_j_per_kg_k: 1080.0,
        y_o2: 0.12,
        mdot_nox_in_kg_per_s: 1.2e-4,
        mdot_soot_in_kg_per_s: 2.0e-6,
        mdot_hc_dose_kg_per_s: 6.0e-4,
        mdot_urea_kg_per_s: 3.0e-4,
        t_amb_k: 298.15,
    };
    let mut net_in = 0.0;
    let mut scale = 0.0;
    for _ in 0..200 {
        let (_, e) = step_aftertreatment(&mut s, &u, &p, 0.1);
        net_in += e.e_gas_to_at_j + e.e_hc_j + e.e_soot_j - e.e_amb_j;
        scale += e.e_gas_to_at_j.abs() + e.e_hc_j.abs() + e.e_soot_j.abs() + e.e_amb_j.abs();
    }
    let de = s.thermal_energy_j(&p) - e0;
    let rel = (de - net_in).abs() / scale.max(1.0);
    assert!(
        rel < 1e-12,
        "aftertreatment thermal ledger residual {rel:e}"
    );
}

#[test]
fn hc_dosing_exotherm_regenerates_loaded_dpf_and_restores_area() {
    let p = AftertreatmentParams::medium_duty_default();
    let mut s = AftertreatmentState {
        t_doc_k: 560.0,
        t_dpf_k: 550.0,
        m_soot_kg: 0.040,
        m_ash_kg: 0.0,
        t_scr_k: 530.0,
        theta_nh3: 0.0,
    };
    let u = AftertreatmentInputs {
        mdot_exh_kg_per_s: 0.12,
        t_in_k: 580.0,
        cp_exh_j_per_kg_k: 1090.0,
        y_o2: 0.12,
        mdot_nox_in_kg_per_s: 8.0e-5,
        mdot_soot_in_kg_per_s: 1.0e-6,
        mdot_hc_dose_kg_per_s: 1.4e-3,
        mdot_urea_kg_per_s: 0.0,
        t_amb_k: 298.15,
    };
    let (out0, _) = step_aftertreatment(&mut s, &u, &p, 0.1);
    let mut out_last = out0;
    for _ in 0..3000 {
        let (out, _) = step_aftertreatment(&mut s, &u, &p, 0.1);
        out_last = out;
    }
    assert!(
        s.t_dpf_k > 850.0,
        "HC exotherm should heat DPF above 850 K, got {:.1} K",
        s.t_dpf_k
    );
    assert!(
        s.m_soot_kg < 0.015,
        "active regen should oxidize soot from 40 g, remaining {:.4} kg",
        s.m_soot_kg
    );
    assert!(
        out_last.dpf_area_factor > out0.dpf_area_factor + 0.25,
        "area factor should recover: start {:.3} -> end {:.3}",
        out0.dpf_area_factor,
        out_last.dpf_area_factor
    );
}

#[test]
fn scr_stores_ammonia_and_reduces_nox_once_warm() {
    let p = AftertreatmentParams::medium_duty_default();
    let mut s_cold = AftertreatmentState::clean_at(320.0);
    let mut s_warm = AftertreatmentState::clean_at(580.0);
    let u_cold = AftertreatmentInputs {
        mdot_exh_kg_per_s: 0.10,
        t_in_k: 320.0,
        cp_exh_j_per_kg_k: 1010.0,
        y_o2: Y_O2_AIR * 0.7,
        mdot_nox_in_kg_per_s: 1.0e-4,
        mdot_soot_in_kg_per_s: 0.0,
        mdot_hc_dose_kg_per_s: 0.0,
        mdot_urea_kg_per_s: 3.5e-4,
        t_amb_k: 298.15,
    };
    let u_warm = AftertreatmentInputs {
        t_in_k: 580.0,
        ..u_cold
    };
    let mut eta_cold = 0.0;
    let mut eta_warm = 0.0;
    for _ in 0..600 {
        eta_cold = step_aftertreatment(&mut s_cold, &u_cold, &p, 0.1).0.eta_nox;
        eta_warm = step_aftertreatment(&mut s_warm, &u_warm, &p, 0.1).0.eta_nox;
    }
    assert!(
        s_warm.theta_nh3 > 0.05,
        "NH3 coverage built up: {}",
        s_warm.theta_nh3
    );
    assert!(eta_warm > 0.75, "warm SCR conversion {eta_warm:.3}");
    assert!(eta_cold < 0.10, "cold SCR conversion {eta_cold:.3}");
}
