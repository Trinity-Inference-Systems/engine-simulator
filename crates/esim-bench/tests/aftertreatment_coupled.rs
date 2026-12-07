//! Plant-coupled aftertreatment test on the Interim Tier 4 Deere 4045 plant: soot loading
//! feeds back live restriction into the plant's `dpf` orifice, raising filter upstream and
//! exhaust manifold pressures while keeping every kernel conservation invariant clean.

use esim_bench::it4;
use esim_bench::model::{hold_ambient, hold_speed_inputs};
use esim_bench::point::PointSpec;
use esim_engine::{AftertreatmentDosing, InitialState, Simulation};
use esim_plant::{AftertreatmentParams, AftertreatmentState};

#[test]
fn dpf_soot_loading_raises_live_backpressure_on_it4_plant() {
    let model = it4::model().unwrap();
    let cond = model.conditions().unwrap();
    let cmds = [0.25, 0.0]; // EGR partially open, exhaust throttle open
    let omega = 2200.0 * std::f64::consts::PI / 30.0;
    let spec = PointSpec {
        omega_rad_per_s: omega,
        q_fuel_kg: 70.0e-6,
        fan_on_crank: true,
    };
    let mut solve_plant = it4::plant(&model).unwrap();
    let (pt, guess) = it4::solve(&model, &mut solve_plant, &spec, cmds, None, None).unwrap();

    let run_with_soot = |m_soot_kg: f64| -> (f64, f64, f64) {
        let mut plant = it4::plant(&model).unwrap();
        it4::hold(&model, &mut plant, omega, cmds).unwrap();
        let thermal = plant.thermal_params.unwrap();
        let gas = *plant.air.gas();
        let init = InitialState {
            volumes: guess.volumes.clone().unwrap(),
            comp_flows: guess.comp_flows.clone().unwrap(),
            shaft_omegas: guess.shaft_omegas.clone().unwrap(),
            crank_omega: None,
            crank_phase: None,
            actuators: Some(cmds.to_vec()),
            thermal: guess.thermal,
        };
        let mut sim = Simulation::new(plant, &init, 500).unwrap();
        hold_ambient(sim.air_mut(), &gas, &cond);
        sim.held_mut().omega_e_rad_per_s = omega;
        sim.held_mut().q_fuel_kg = pt.point.spec.q_fuel_kg;
        hold_speed_inputs(sim.air_mut(), &thermal, omega, true);
        sim.set_commands(&cmds).unwrap();

        let at_params = AftertreatmentParams::medium_duty_default();
        let mut at_state = AftertreatmentState::clean_at(pt.point.t_to_k);
        at_state.m_soot_kg = m_soot_kg;
        sim.attach_aftertreatment(at_params, at_state).unwrap();
        sim.set_aftertreatment_dosing(AftertreatmentDosing {
            mdot_nox_in_kg_per_s: 1.0e-4,
            mdot_soot_in_kg_per_s: 1.0e-6,
            mdot_hc_dose_kg_per_s: 0.0,
            mdot_urea_kg_per_s: 2.0e-4,
        });
        sim.run(250).unwrap();
        let i_tt = sim.air().signal_index("tt.p_pa").unwrap();
        let i_em = sim.air().signal_index("em.p_pa").unwrap();
        let af = sim.aftertreatment_outputs().unwrap().dpf_area_factor;
        (sim.signals()[i_tt], sim.signals()[i_em], af)
    };

    let (p_tt_clean, p_em_clean, af_clean) = run_with_soot(0.0);
    let (p_tt_loaded, p_em_loaded, af_loaded) = run_with_soot(0.050);

    assert!(af_clean > 0.99, "clean DPF area factor {af_clean:.3}");
    assert!(af_loaded < 0.45, "loaded DPF area factor {af_loaded:.3}");
    assert!(
        p_tt_loaded > p_tt_clean + 5_000.0,
        "loaded DPF upstream pressure {p_tt_loaded:.0} Pa should exceed clean {p_tt_clean:.0} Pa"
    );
    assert!(
        p_em_loaded > p_em_clean + 2_000.0,
        "loaded exhaust manifold pressure {p_em_loaded:.0} Pa should exceed clean {p_em_clean:.0} Pa"
    );
}
