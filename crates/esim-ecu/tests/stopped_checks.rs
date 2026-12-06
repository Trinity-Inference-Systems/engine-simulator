//! Timing of the stopped-check codes of Section 5.3 of the sensors design: 100.31 and the
//! stopped branch of 108.02 require the engine to be stopped for 2 s (Q26) *and* then the
//! normal maturation debounce (Q19); the out-of-range branch of 108.02 has no stopped
//! requirement. The "stopped for 2 s" is a gate on the condition, not a maturation time.

use esim_ecu::{
    ControllerParams, Defaults, Derates, DiagCal, DtcState, Ecu, EcuSpec, EngineState,
    EstimatorCal, GovernorMode, InputCal, InputKind, Protection, RailCal, SpeedCal, StateCal,
};
use esim_sensor::EcuInputs;

const TICK_S: f64 = 1.0e-3;
// One crank edge every 100 ticks: a full revolution of the 4-position wheel after 400 ticks,
// so the engine state (and the stopped time) is defined from tick 400 on.
const EDGE_EVERY: u64 = 100;
const WHEEL_POSITIONS: usize = 4;

// Counts giving, through the ratiometric transfer of the spec: map 0, 80 or 100 kPa,
// oil 150 kPa, bap 100 or 0 kPa.
const COUNT_0_KPA: u16 = 409;
const COUNT_OIL_150_KPA: u16 = 901;
const COUNT_BAP_100_KPA: u16 = 3031;
const COUNT_MAP_80_KPA: u16 = 1064;
const COUNT_MAP_100_KPA: u16 = 1228;
const COUNT_QUIET: u16 = 2048; // 2.5 V: no pin or supply code trips
const COUNT_HIGH: u16 = 4095;

fn spec() -> EcuSpec {
    let input = |id: &str, spn: u32, kind: InputKind| InputCal {
        id: id.to_string(),
        spn,
        kind,
        tau_filter_s: 0.0,
    };
    let ratiometric = |p_max: f64| InputKind::Ratiometric {
        p_min: 0.0,
        p_max,
        lo: 0.1,
        span: 0.8,
        monitor: None,
    };
    let inputs = vec![
        input("ect", 110, InputKind::Level),
        input("fuel_t", 174, InputKind::Level),
        input("mat", 105, InputKind::Level),
        input("map", 102, ratiometric(400.0e3)),
        input("oil_p", 100, ratiometric(1.0e6)),
        input("rail_p", 157, ratiometric(250.0e6)),
        input("bap", 108, ratiometric(125.0e3)),
        input("ecu_t", 1136, InputKind::Level),
        input(
            "thr",
            91,
            InputKind::Potentiometer {
                lo: 0.2,
                span: 0.6,
                monitor: 11,
            },
        ),
        input("wif", 97, InputKind::Level),
        input("vbat", 168, InputKind::Level),
        input("sup1", 3509, InputKind::Divider { ratio: 0.5 }),
        input("sup2", 3510, InputKind::Divider { ratio: 0.5 }),
        input("sup3", 3511, InputKind::Divider { ratio: 0.5 }),
    ];
    // Every code of the table needs an alarm level (Q22); Warning for all here.
    let alarm_levels = [
        (110, 3),
        (110, 4),
        (110, 15),
        (110, 16),
        (110, 0),
        (105, 3),
        (105, 4),
        (105, 15),
        (105, 16),
        (105, 0),
        (174, 3),
        (174, 4),
        (174, 16),
        (174, 0),
        (100, 4),
        (100, 18),
        (100, 1),
        (100, 31),
        (157, 3),
        (157, 4),
        (1347, 7),
        (108, 2),
        (102, 2),
        (91, 3),
        (91, 4),
        (97, 3),
        (97, 4),
        (97, 16),
        (3509, 3),
        (3509, 4),
        (3510, 3),
        (3510, 4),
        (3511, 3),
        (3511, 4),
        (627, 18),
        (1136, 16),
        (1136, 0),
        (190, 16),
        (190, 0),
        (637, 8),
        (637, 2),
        (637, 10),
        (637, 7),
        (636, 8),
        (636, 2),
        (636, 10),
        (1569, 31),
        (189, 0),
        (1109, 31),
        (1110, 31),
    ]
    .iter()
    .map(|&(spn, fmi)| (spn, fmi, false))
    .collect();
    EcuSpec {
        tick_s: TICK_S,
        adc: (5.0, 12),
        v_supply_nominal: 5.0,
        inputs,
        speed: SpeedCal {
            crank_positions: WHEEL_POSITIONS,
            crank_teeth: WHEEL_POSITIONS,
            pump_edges: 2,
            pump_extra_crank_rad: std::f64::consts::PI / 2.0,
            firing_order: [1, 3, 4, 2],
        },
        // Well above the speed of the test edges: the engine stays Stopped.
        state: StateCal {
            cranking_rad_per_s: 100.0,
            stopped_rad_per_s: 50.0,
            running_rad_per_s: 80.0,
        },
        diag: DiagCal {
            thermistor_v: (0.5, 4.5),
            ratiometric_v: (0.5, 4.5),
            rail_v: (0.5, 4.5),
            throttle_frac: (0.05, 0.95),
            supply_v: (4.0, 6.0),
            coolant_k: [380.0, 390.0, 400.0],
            mat_k: [360.0, 370.0, 380.0],
            fuel_k: [350.0, 360.0],
            ecu_k: [360.0, 370.0],
            oil_tables: [vec![(0.0, 100.0e3)], vec![(0.0, 50.0e3)]],
            oil_stopped_pa: 50.0e3,
            bap_range_pa: (50.0e3, 115.0e3),
            bap_map_pa: 10.0e3,
            stopped_check_s: 2.0,
            map_model: (20.0e3, 5.0, 10.0),
            rail_mismatch: (1.0e9, 1.0),
            wif: (0.5, 1.0),
            battery_low: (1.0, 5.0),
            overspeed: (3.0e3, 3.5e3),
            pump_ref_tol_rad: 0.5,
            // The normal debounce of Q19: both codes mature 1 s after their condition turns
            // true.
            mature_s: 1.0,
            heal_s: 2.0,
            hysteresis: (2.0, 5.0e3, 0.05),
            run_enable_s: 180.0,
            defaults: Defaults {
                coolant_k: 360.0,
                mat_k: 300.0,
                fuel_k: 320.0,
                bap_pa: 100.0e3,
                rail_pa: 30.0e6,
            },
            derates: Derates {
                coolant: (0.0, 0.0),
                mat: (0.0, 0.0),
                fuel: 0.0,
                oil: (0.0, 0.0),
                rail: 0.0,
                wif: 0.0,
                crank: 0.0,
            },
            derate_rate_per_s: 0.1,
            speed_limit_rad_per_s: 1.0e3,
            shutdown_lead_s: 5.0,
            protection: Protection::None,
        },
        control: ControllerParams {
            kp: 1.0e-6,
            ki: 1.0,
            omega_low_idle: 15.0,
            omega_high_idle: 40.0,
            full_load: vec![(10.0, 1.0e-4), (50.0, 5.0e-4)],
            lambda_smoke: 1.8,
            afr_s: 14.5,
            c_v: [0.8, 0.0, 0.0],
            v_d_m3: 7.1e-3,
            n_cyl: 6.0,
            r_air: 287.0,
            dt_s: TICK_S,
        },
        est: EstimatorCal {
            t_full_load: vec![(10.0, 400.0), (50.0, 500.0)],
            t_friction: vec![(10.0, 50.0), (50.0, 80.0)],
            t_ref_n_m: 500.0,
            // The MAP model sits at the MAP input of the stopped-difference test, so 102.02
            // stays quiet (it is run-enabled anyway).
            map_model: (vec![0.0], vec![0.0], vec![vec![80.0e3]]),
            rho_fuel_kg_per_m3: 840.0,
            rho_fuel_t_ref_k: 288.65,
            rho_fuel_beta_per_k: 0.0,
        },
        rail: RailCal {
            p_lo_pa: 30.0e6,
            p_hi_pa: 200.0e6,
            n_lo_rad_per_s: 10.0,
            n_hi_rad_per_s: 40.0,
        },
        totals_start: (0.0, 0.0),
        // Start Stopped: the stopped time counts from the first tick on.
        t_run_start_s: None,
        alarm_levels,
    }
}

/// A controller on the spec above with constant counts and one crank edge every
/// [`EDGE_EVERY`] ticks.
struct Rig {
    ecu: Ecu,
    inputs: EcuInputs,
    k: u64,
}

impl Rig {
    fn new(counts: [u16; 14]) -> Self {
        let spec = spec();
        let mut inputs = EcuInputs::new(spec.inputs.len());
        inputs.counts.copy_from_slice(&counts);
        Self {
            ecu: Ecu::build(&spec, &[], 2.0e-5).unwrap(),
            inputs,
            k: 0,
        }
    }

    /// Runs ticks up to (exclusive) `until`; the engine is Stopped and the stopped time of
    /// the controller counts from tick 0 (whether or not crank edges have arrived).
    fn run_to(&mut self, until: u64) {
        while self.k < until {
            self.inputs.crank.clear();
            if self.k.is_multiple_of(EDGE_EVERY) {
                self.inputs.crank.push(self.k * 1000);
            }
            self.ecu.tick(self.k, &self.inputs, GovernorMode::AllSpeed);
            self.k += 1;
        }
    }

    /// Runs ticks up to (exclusive) `until` with zero crank edges (genuine KOEO).
    fn run_koeo_to(&mut self, until: u64) {
        self.inputs.crank.clear();
        self.inputs.pump.clear();
        while self.k < until {
            self.ecu.tick(self.k, &self.inputs, GovernorMode::AllSpeed);
            self.k += 1;
        }
    }

    fn state(&self, spn: u32, fmi: u8) -> DtcState {
        self.ecu.dtc(spn, fmi).unwrap().state
    }
}

/// 108.02 out of range (BAP below 50 kPa): the condition holds from the first tick and the
/// code matures after the normal 1 s debounce (100 diagnostic steps), well before the 2 s
/// stopped time has elapsed — the out-of-range branch has no stopped gate.
#[test]
fn bap_out_of_range_matures_on_the_normal_debounce() {
    let mut rig = Rig::new([
        COUNT_QUIET, // ect
        COUNT_QUIET, // fuel_t
        COUNT_QUIET, // mat
        COUNT_0_KPA, // map: 0 kPa, equal to BAP so the stopped difference stays 0
        COUNT_0_KPA, // oil_p
        COUNT_QUIET, // rail_p
        COUNT_0_KPA, // bap: 0 kPa, below the 50 kPa range
        COUNT_QUIET, // ecu_t
        COUNT_QUIET, // thr
        COUNT_HIGH,  // wif: dry
        COUNT_HIGH,  // vbat
        COUNT_QUIET, // sup1
        COUNT_QUIET, // sup2
        COUNT_QUIET, // sup3
    ]);
    rig.run_to(901);
    assert_eq!(rig.state(108, 2), DtcState::Pending, "not mature at 0.9 s");
    rig.run_to(1101);
    assert_eq!(rig.state(108, 2), DtcState::Active, "mature at 1.0 s");
    // The engine had been stopped well under 2 s when the code matured.
    assert_eq!(rig.ecu.state(), EngineState::Stopped);
}

/// 108.02 stopped branch (|BAP − MAP| > 10 kPa with the engine stopped): the condition
/// holds from the first tick, but the code does not even start maturing until the engine
/// has been stopped for 2 s (Q26), and then matures after the normal 1 s debounce: the
/// stopped gate opens at tick 2000 and the code is active at tick 3000.
#[test]
fn bap_stopped_difference_waits_for_the_stopped_gate() {
    let mut rig = Rig::new([
        COUNT_QUIET,       // ect
        COUNT_QUIET,       // fuel_t
        COUNT_QUIET,       // mat
        COUNT_MAP_80_KPA,  // map: 80 kPa
        COUNT_0_KPA,       // oil_p
        COUNT_QUIET,       // rail_p
        COUNT_BAP_100_KPA, // bap: 100 kPa, 20 kPa above MAP, inside the range
        COUNT_QUIET,       // ecu_t
        COUNT_QUIET,       // thr
        COUNT_HIGH,        // wif
        COUNT_HIGH,        // vbat
        COUNT_QUIET,       // sup1
        COUNT_QUIET,       // sup2
        COUNT_QUIET,       // sup3
    ]);
    // 1.99 s: the difference held since the start, the stopped time is 1.99 s: no maturing.
    rig.run_to(1991);
    assert_eq!(rig.state(108, 2), DtcState::Inactive);
    // 2.01 s: the stopped gate has opened; maturing started.
    rig.run_to(2011);
    assert_eq!(rig.state(108, 2), DtcState::Pending);
    // 2.99 s: 0.99 s of the 1 s debounce elapsed.
    rig.run_to(2991);
    assert_eq!(rig.state(108, 2), DtcState::Pending);
    // 3.00 s: the debounce elapsed.
    rig.run_to(3001);
    assert_eq!(rig.state(108, 2), DtcState::Active);
    // 100.31 stays quiet: the oil pressure is 0.
    assert_eq!(rig.state(100, 31), DtcState::Inactive);
}

/// 100.31 (oil pressure above 50 kPa with the engine stopped): the same timing as the
/// stopped branch of 108.02 — the 2 s stopped gate first (opening at tick 2000), then the
/// normal 1 s debounce (active at tick 3000).
#[test]
fn oil_stopped_waits_for_the_stopped_gate() {
    let mut rig = Rig::new([
        COUNT_QUIET,       // ect
        COUNT_QUIET,       // fuel_t
        COUNT_QUIET,       // mat
        COUNT_MAP_100_KPA, // map: 100 kPa
        COUNT_OIL_150_KPA, // oil_p: 150 kPa, above the 50 kPa stopped limit
        COUNT_QUIET,       // rail_p
        COUNT_BAP_100_KPA, // bap: 100 kPa, equal to MAP within 0.01 kPa: 108.02 stays quiet
        COUNT_QUIET,       // ecu_t
        COUNT_QUIET,       // thr
        COUNT_HIGH,        // wif
        COUNT_HIGH,        // vbat
        COUNT_QUIET,       // sup1
        COUNT_QUIET,       // sup2
        COUNT_QUIET,       // sup3
    ]);
    // 1.99 s: the oil pressure held since the start, the stopped time is 1.99 s.
    rig.run_to(1991);
    assert_eq!(rig.state(100, 31), DtcState::Inactive);
    rig.run_to(2011);
    assert_eq!(rig.state(100, 31), DtcState::Pending);
    rig.run_to(2991);
    assert_eq!(rig.state(100, 31), DtcState::Pending);
    rig.run_to(3001);
    assert_eq!(rig.state(100, 31), DtcState::Active);
    // 108.02 stays quiet: BAP and MAP differ by well under 10 kPa and BAP is in range.
    assert_eq!(rig.state(108, 2), DtcState::Inactive);
}

/// C5: Genuine KOEO (zero crank edges from tick 0): both 100.31 and the stopped branch of
/// 108.02 open at 2 s and mature at 3 s without ever receiving crank edges.
#[test]
fn genuine_koeo_zero_crank_edges_activates_stopped_checks() {
    let mut rig_oil = Rig::new([
        COUNT_QUIET,       // ect
        COUNT_QUIET,       // fuel_t
        COUNT_QUIET,       // mat
        COUNT_MAP_100_KPA, // map
        COUNT_OIL_150_KPA, // oil_p: 150 kPa > 50 kPa
        COUNT_QUIET,       // rail_p
        COUNT_BAP_100_KPA, // bap
        COUNT_QUIET,       // ecu_t
        COUNT_QUIET,       // thr
        COUNT_HIGH,        // wif
        COUNT_HIGH,        // vbat
        COUNT_QUIET,       // sup1
        COUNT_QUIET,       // sup2
        COUNT_QUIET,       // sup3
    ]);
    rig_oil.run_koeo_to(1991);
    assert_eq!(rig_oil.state(100, 31), DtcState::Inactive);
    rig_oil.run_koeo_to(2011);
    assert_eq!(rig_oil.state(100, 31), DtcState::Pending);
    rig_oil.run_koeo_to(3001);
    assert_eq!(rig_oil.state(100, 31), DtcState::Active);
    assert_eq!(rig_oil.state(108, 2), DtcState::Inactive);

    let mut rig_bap = Rig::new([
        COUNT_QUIET,       // ect
        COUNT_QUIET,       // fuel_t
        COUNT_QUIET,       // mat
        COUNT_MAP_80_KPA,  // map: 80 kPa
        COUNT_0_KPA,       // oil_p
        COUNT_QUIET,       // rail_p
        COUNT_BAP_100_KPA, // bap: 100 kPa (20 kPa diff)
        COUNT_QUIET,       // ecu_t
        COUNT_QUIET,       // thr
        COUNT_HIGH,        // wif
        COUNT_HIGH,        // vbat
        COUNT_QUIET,       // sup1
        COUNT_QUIET,       // sup2
        COUNT_QUIET,       // sup3
    ]);
    rig_bap.run_koeo_to(1991);
    assert_eq!(rig_bap.state(108, 2), DtcState::Inactive);
    rig_bap.run_koeo_to(2011);
    assert_eq!(rig_bap.state(108, 2), DtcState::Pending);
    rig_bap.run_koeo_to(3001);
    assert_eq!(rig_bap.state(108, 2), DtcState::Active);
    assert_eq!(rig_bap.state(100, 31), DtcState::Inactive);
}
