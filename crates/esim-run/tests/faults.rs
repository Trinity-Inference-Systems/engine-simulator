//! Fault resolution (faults and harness design, Section 4): a `ramp_s` is only defined for
//! a hook with a numeric magnitude, so resolving a scenario rejects a ramp on the datalink
//! and controller actions, on a sensor hook without a magnitude and on a stuck thermostat,
//! while a numeric sensor hook ramps.

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, deere_dir};
use esim_engine::{AirPath, CrankMode};
use esim_run::{EngineIo, RunError, Scenario, resolve_faults};

/// The IO and a plant air path to resolve against. The plant is only read for plant hooks
/// (never solved), so building it is cheap.
fn rig() -> (EngineIo, AirPath) {
    let model = EngineModel::deere().unwrap();
    let io = EngineIo::build(&model, &deere_dir(), DEERE, 1.0e-3).unwrap();
    let conditions = model.conditions().unwrap();
    let plant = model.plant(CrankMode::Speed, &conditions).unwrap();
    (io, plant.air)
}

/// A scenario holding one `[[fault]]` table on the rated point.
fn scenario(fault: &str) -> Scenario {
    Scenario::parse(&format!(
        r#"description = "test"
variant = "deere-4045-hf285-t3"

[run]
seed = 1
duration_s = 10.0

[start]
speed_rpm = 2200.0
fuel_fraction = 1.0

[ecu]
t_run_s = 200.0

[schedule]
governor = "pedal"
lever = [[0.0, 1.0]]
dyno = "speed"
dyno_setpoint = [[0.0, 2200.0]]

{fault}
"#
    ))
    .unwrap()
}

/// Resolving `fault` with a ramp must fail with a scenario error.
fn assert_ramp_rejected(io: &EngineIo, air: &AirPath, fault: &str) {
    let s = scenario(fault);
    let err = resolve_faults(&s, io, air, 1.0e-3).unwrap_err();
    assert!(matches!(err, RunError::Spec(_)), "{fault}: {err:?}");
}

/// A datalink group stop, a competing claim, a bus-off and a controller code carry no
/// magnitude to ramp; neither does a sensor hook that has none (stuck) nor a stuck
/// thermostat. A ramp on any of them is a scenario error, not a silent no-op.
#[test]
fn ramp_on_action_without_magnitude_is_rejected() {
    let (io, air) = rig();
    for fault in [
        r#"[[fault]]
id = "et1_stop"
layer = "datalink"
target = "61011"
hook = "stop"
t_on_s = 5.0
ramp_s = 10.0"#,
        r#"[[fault]]
id = "claim"
layer = "datalink"
target = "node"
hook = "competing_claim"
text = "0x001234"
t_on_s = 5.0
ramp_s = 10.0"#,
        r#"[[fault]]
id = "busoff"
layer = "datalink"
target = "node"
hook = "bus_off"
t_on_s = 5.0
ramp_s = 10.0"#,
        r#"[[fault]]
id = "spurious"
layer = "ecu"
target = "1347.7"
hook = "force"
t_on_s = 5.0
ramp_s = 10.0"#,
        r#"[[fault]]
id = "ect_stuck"
layer = "sensor"
target = "ect"
hook = "stuck"
t_on_s = 5.0
ramp_s = 10.0"#,
        r#"[[fault]]
id = "thermo_stuck"
layer = "plant"
target = "thermostat"
hook = "stuck"
value = 1.0
t_on_s = 5.0
ramp_s = 10.0"#,
    ] {
        assert_ramp_rejected(&io, &air, fault);
    }
}

/// A sensor hook with a numeric magnitude ramps: the scenario resolves and the ramp is
/// carried into ticks.
#[test]
fn ramp_on_numeric_magnitude_hook_resolves() {
    let (io, air) = rig();
    let s = scenario(
        r#"[[fault]]
id = "mat_bias"
layer = "sensor"
target = "mat"
hook = "bias"
value = 15.0
t_on_s = 5.0
ramp_s = 10.0"#,
    );
    let faults = resolve_faults(&s, &io, &air, 1.0e-3).unwrap();
    assert_eq!(faults.len(), 1);
    // 10 s at a 1 ms tick.
    assert_eq!(faults[0].ramp, 10_000);
}
