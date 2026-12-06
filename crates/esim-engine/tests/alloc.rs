//! No allocation after the first tick (design document section 12.5, A17), under a
//! counting global allocator.

mod common;

use esim_engine::{IntegrationSettings, Integrator, Simulation};
use esim_solve::OdeSystem;

/// A17 No allocation: on the full conservation rig, with the truth log sampling every
/// tick, one right-hand-side evaluation and 200 full ticks after the first (including
/// a load step and a command change) make zero heap allocations, for the implicit and
/// the explicit air-path integrator.
#[test]
fn a17_no_allocation_after_first_tick() {
    // The counter sees this thread's allocations (a positive control).
    let control = allocation_counter::measure(|| {
        std::hint::black_box(vec![0u8; 16]);
    });
    assert_eq!(
        control.count_total, 1,
        "the counting allocator is not installed"
    );
    for air_path in [Integrator::Sdirk3, Integrator::Rk4] {
        let (plant, initial) = common::full_rig(IntegrationSettings {
            air_path,
            substeps: if air_path == Integrator::Rk4 { 4 } else { 1 },
            truth_every_ticks: 1,
            ..IntegrationSettings::default()
        });
        let mut sim = Simulation::new(plant, &initial, 202).unwrap();
        sim.step().unwrap();
        let y = sim.state().0.to_vec();
        let mut dydt = vec![0.0; y.len()];
        let info = allocation_counter::measure(|| {
            sim.air_mut().rhs(0.0, &y, &mut dydt);
            sim.run(100).unwrap();
            sim.held_mut().load_torque_n_m = common::LOAD_HIGH_N_M;
            sim.set_commands(&[0.3]).unwrap();
            sim.run(100).unwrap();
        });
        println!(
            "A17 {air_path:?}: {} allocations, {} bytes over 1 rhs + 200 ticks",
            info.count_total, info.bytes_total
        );
        assert_eq!(info.count_total, 0, "{air_path:?} allocated");
    }
}
