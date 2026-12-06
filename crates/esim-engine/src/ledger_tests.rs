//! Ledger completeness (design document section 12.3, A9), with the test-only hook
//! that drops one ledger registration.

use crate::common;
use crate::{EngineError, IntegrationSettings, Simulation, ViolationKind};

/// The cooler duty slot of the full rig.
const COOLER_SLOT: &str = "ledger.q_cooler_cac_j";

/// A9 Ledger completeness: on the full conservation rig with the charge air cooler's
/// ledger slot dropped, the energy check fails on the first tick with a residual equal
/// to the cooler duty over the tick (from the intact plant's ledger) within 1e-9
/// relative, and the report's `terms` list every energy slot of the plant by name,
/// the dropped one at zero.
#[test]
fn a9_dropped_cooler_slot_fails_energy_check() {
    let settings = IntegrationSettings {
        truth_every_ticks: 1,
        ..IntegrationSettings::default()
    };

    // The cooler duty over the first tick, from the intact plant.
    let (plant, initial) = common::full_rig(settings);
    let mut sim = Simulation::new(plant, &initial, 1).unwrap();
    sim.step().unwrap();
    let col = sim
        .log()
        .column_index(&format!("ledger_power.{COOLER_SLOT}"))
        .unwrap();
    let q_tick_j = sim.log().columns[col].values[0] * settings.tick_s;
    assert!(q_tick_j != 0.0, "the cooler carries no duty");

    // The same plant with the cooler's registration dropped.
    let (mut plant, initial) = common::full_rig(settings);
    let energy_slots: Vec<String> = plant
        .slot_defs
        .iter()
        .filter(|s| s.role.e != 0)
        .map(|s| s.name.clone())
        .collect();
    let slot = plant
        .slot_defs
        .iter()
        .position(|s| s.name == COOLER_SLOT)
        .unwrap();
    plant.air.drop_slot(slot);
    let mut sim = Simulation::new(plant, &initial, 1).unwrap();
    let Err(EngineError::Invariant(report)) = sim.step() else {
        panic!("the dropped cooler slot was not caught");
    };
    assert_eq!(report.kind, ViolationKind::Energy);
    assert_eq!(report.tick, 0);
    // The booked duty enters the residual with sign +1; missing, it leaves −Q Δt.
    let rel = (report.value + q_tick_j).abs() / q_tick_j.abs();
    println!(
        "A9: residual {:.6e} J, cooler duty over the tick {:.6e} J, relative difference \
         {rel:.3e}, bound {:.3e} J",
        report.value, q_tick_j, report.bound
    );
    assert!(rel <= 1.0e-9, "residual differs from the duty by {rel:.3e}");
    for name in &energy_slots {
        let term = report.terms.iter().find(|(n, _)| n == name);
        assert!(term.is_some(), "terms lack slot {name}");
    }
    let dropped = report.terms.iter().find(|(n, _)| n == COOLER_SLOT).unwrap();
    assert_eq!(dropped.1, 0.0);
}
