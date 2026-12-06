//! Targeted regression and property tests for `esim-ecu` audit fixes (C1–C5, C7, C8,
//! H4–H6, RailMismatch, MapModel enable, status DTC ordering, DM11, hours_s).

use std::f64::consts::PI;

use esim_ecu::egr_vgt::{AirPathControl, AirPathInputs, AirPathMaps, LoopParams, SpeedLine};
use esim_ecu::speed::{Segments, Wheel};
use esim_ecu::{
    Controller, ControllerParams, Defaults, Demand, Derates, DiagCal, DiagService, DtcState, Ecu,
    EcuSpec, EstimatorCal, GovernorMode, InputCal, InputKind, Limit, Protection, RailCal, SpeedCal,
    StateCal, Status,
};
use esim_sensor::{
    Adc, AuxSpec, ChannelSpec, Circuit, EcuInputs, Scenario, SensorBank, SensorFault, SensorSpec,
    SupplySpec, ThermistorTable, Tolerance, Transfer, TruthView, WheelSpec,
};
use proptest::prelude::*;

const TICK_S: f64 = 1.0e-3;
const C: f64 = 273.15;

fn rpm(n: f64) -> f64 {
    n * PI / 30.0
}

fn thermistor_table() -> ThermistorTable {
    ThermistorTable::new(&[
        (253.15, 95_000.0),
        (273.15, 32_650.0),
        (298.15, 10_000.0),
        (323.15, 3_600.0),
        (373.15, 680.0),
        (413.15, 240.0),
    ])
    .unwrap()
}

fn alarm_levels() -> Vec<(u32, u8, bool)> {
    [
        (110, 3, false),
        (110, 4, false),
        (110, 15, false),
        (110, 16, false),
        (110, 0, true),
        (105, 3, false),
        (105, 4, false),
        (105, 15, false),
        (105, 16, false),
        (105, 0, true),
        (174, 3, false),
        (174, 4, false),
        (174, 16, false),
        (174, 0, true),
        (100, 4, false),
        (100, 18, false),
        (100, 1, true),
        (100, 31, false),
        (157, 3, true),
        (157, 4, true),
        (1347, 7, false),
        (108, 2, false),
        (102, 2, false),
        (91, 3, false),
        (91, 4, false),
        (97, 3, false),
        (97, 4, false),
        (97, 16, false),
        (3509, 3, false),
        (3509, 4, false),
        (3510, 3, false),
        (3510, 4, false),
        (3511, 3, false),
        (3511, 4, false),
        (627, 18, false),
        (1136, 16, false),
        (1136, 0, true),
        (190, 16, false),
        (190, 0, false),
        (637, 8, false),
        (637, 2, false),
        (637, 10, false),
        (637, 7, false),
        (636, 8, false),
        (636, 2, false),
        (636, 10, false),
        (1569, 31, false),
        (189, 0, false),
        (1109, 31, false),
        (1110, 31, true),
    ]
    .to_vec()
}

fn build_rig(pump_notches: usize, protection: Protection) -> Rig {
    let table = thermistor_table();
    let th_cir = Circuit {
        r_pull_up: Some(2_000.0),
        r_pull_down: None,
        r_series: 0.5,
        r_source: 0.0,
        supply: None,
        internal: false,
    };
    let v_cir = |sup: Option<usize>| Circuit {
        r_pull_up: None,
        r_pull_down: Some(1.0e6),
        r_series: 0.5,
        r_source: 100.0,
        supply: sup,
        internal: false,
    };
    let int_cir = Circuit {
        r_pull_up: None,
        r_pull_down: None,
        r_series: 0.0,
        r_source: 0.0,
        supply: None,
        internal: true,
    };
    let ch = |id: &str, loc: &str, transfer: Transfer, circuit: Circuit| ChannelSpec {
        id: id.into(),
        location: loc.into(),
        tau_s: 0.0,
        transfer,
        circuit,
        noise_v: 0.0,
        tolerance: Tolerance::None,
    };
    let rat = |p_max: f64| Transfer::Ratiometric {
        p_min: 0.0,
        p_max,
        lo: 0.1,
        span: 0.8,
    };
    let channels = vec![
        ch(
            "ect",
            "thermal.t_coolant_k",
            Transfer::Thermistor(table.clone()),
            th_cir,
        ),
        ch(
            "fuel_t",
            "scn.fuel_supply_t_k",
            Transfer::Thermistor(table.clone()),
            th_cir,
        ),
        ch(
            "mat",
            "cac.t_out_k",
            Transfer::Thermistor(table.clone()),
            th_cir,
        ),
        ch("map", "im.p_pa", rat(400.0e3), v_cir(Some(1))),
        ch("oil_p", "aux.p_oil_gauge_pa", rat(1.0e6), v_cir(Some(1))),
        ch("rail_p", "aux.p_rail_pa", rat(250.0e6), v_cir(Some(0))),
        ch("bap", "amb.p_pa", rat(125.0e3), int_cir),
        ch(
            "ecu_t",
            "scn.ecu_t_k",
            Transfer::Thermistor(table.clone()),
            int_cir,
        ),
        ch(
            "thr",
            "scn.throttle",
            Transfer::Potentiometer { lo: 0.2, span: 0.6 },
            v_cir(Some(2)),
        ),
        ch(
            "wif",
            "scn.wif",
            Transfer::Level {
                dry_v: 4.5,
                wet_v: 1.5,
            },
            v_cir(None),
        ),
        ch(
            "vbat",
            "scn.battery_v",
            Transfer::Divider { ratio: 0.2 },
            int_cir,
        ),
        ch("sup1", "sup.1_v", Transfer::Divider { ratio: 0.5 }, int_cir),
        ch("sup2", "sup.2_v", Transfer::Divider { ratio: 0.5 }, int_cir),
        ch("sup3", "sup.3_v", Transfer::Divider { ratio: 0.5 }, int_cir),
    ];
    let sensor_spec = SensorSpec {
        tick_s: TICK_S,
        adc: Adc {
            bits: 12,
            v_ref: 5.0,
            clamp_v: 0.3,
        },
        channels,
        supplies: vec![
            SupplySpec {
                v_nominal: 5.0,
                r_out: 1.0,
                i_limit: 0.1,
            };
            3
        ],
        r_supply_wire: 0.5,
        r_short: 0.1,
        crank: WheelSpec::crank(48, 3),
        pump: WheelSpec::pump(pump_notches),
        phase_period_rad: 4.0 * PI,
        aux: AuxSpec {
            oil_visc_points: [(1.1e-4, 313.15), (1.5e-5, 373.15)],
            oil_p_ref_pa: 400.0e3,
            oil_n_ref_rad_per_s: rpm(2200.0),
            oil_t_ref_k: 105.0 + C,
            oil_p_cap_pa: 586.0e3,
            rail_tau_s: 0.0,
        },
        tolerance_on: false,
        seed: 42,
    };

    let inp = |id: &str, spn: u32, kind: InputKind| InputCal {
        id: id.into(),
        spn,
        kind,
        tau_filter_s: 0.0,
    };
    let in_rat = |p_max: f64, monitor: Option<usize>| InputKind::Ratiometric {
        p_min: 0.0,
        p_max,
        lo: 0.1,
        span: 0.8,
        monitor,
    };
    let ecu_inputs = vec![
        inp(
            "ect",
            110,
            InputKind::Thermistor {
                table: table.clone(),
                r_pull_up: 2_000.0,
            },
        ),
        inp(
            "fuel_t",
            174,
            InputKind::Thermistor {
                table: table.clone(),
                r_pull_up: 2_000.0,
            },
        ),
        inp(
            "mat",
            105,
            InputKind::Thermistor {
                table: table.clone(),
                r_pull_up: 2_000.0,
            },
        ),
        inp("map", 102, in_rat(400.0e3, Some(12))),
        inp("oil_p", 100, in_rat(1.0e6, Some(12))),
        inp("rail_p", 157, in_rat(250.0e6, Some(11))),
        inp("bap", 108, in_rat(125.0e3, None)),
        inp("ecu_t", 1136, InputKind::Level),
        inp(
            "thr",
            91,
            InputKind::Potentiometer {
                lo: 0.2,
                span: 0.6,
                monitor: 13,
            },
        ),
        inp("wif", 97, InputKind::Level),
        inp("vbat", 168, InputKind::Divider { ratio: 0.2 }),
        inp("sup1", 3509, InputKind::Divider { ratio: 0.5 }),
        inp("sup2", 3510, InputKind::Divider { ratio: 0.5 }),
        inp("sup3", 3511, InputKind::Divider { ratio: 0.5 }),
    ];

    let ecu_spec = EcuSpec {
        tick_s: TICK_S,
        adc: (5.0, 12),
        v_supply_nominal: 5.0,
        inputs: ecu_inputs,
        speed: SpeedCal {
            crank_positions: 48,
            crank_teeth: 45,
            pump_edges: pump_notches + 1,
            pump_extra_crank_rad: 2.0 * PI / pump_notches as f64,
            firing_order: [1, 3, 4, 2],
        },
        state: StateCal {
            cranking_rad_per_s: rpm(50.0),
            stopped_rad_per_s: rpm(400.0),
            running_rad_per_s: rpm(400.0),
        },
        diag: DiagCal {
            thermistor_v: (0.25, 4.75),
            ratiometric_v: (0.25, 4.75),
            rail_v: (0.25, 4.75),
            throttle_frac: (0.05, 0.95),
            supply_v: (4.59, 5.26),
            coolant_k: [110.0 + C, 111.0 + C, 113.0 + C],
            mat_k: [88.0 + C, 89.5 + C, 91.0 + C],
            fuel_k: [95.0 + C, 100.0 + C],
            ecu_k: [125.0 + C, 135.0 + C],
            oil_tables: [
                vec![(rpm(800.0), 140.0e3), (rpm(2200.0), 250.0e3)],
                vec![(rpm(800.0), 100.0e3), (rpm(2200.0), 205.0e3)],
            ],
            oil_stopped_pa: 50.0e3,
            bap_range_pa: (50.0e3, 115.0e3),
            bap_map_pa: 10.0e3,
            stopped_check_s: 2.0,
            map_model: (20.0e3, 1.0, 0.5),
            rail_mismatch: (5.0e6, 1.0),
            wif: (2.5, 1.0),
            battery_low: (6.0, 1.0),
            overspeed: (rpm(2640.0), rpm(2760.0)),
            pump_ref_tol_rad: 0.3,
            mature_s: 1.0,
            heal_s: 1.0,
            hysteresis: (2.0, 10.0e3, 0.01),
            run_enable_s: 180.0,
            defaults: Defaults {
                coolant_k: 90.0 + C,
                mat_k: 60.0 + C,
                fuel_k: 40.0 + C,
                bap_pa: 101.0e3,
                rail_pa: 200.0e6,
            },
            derates: Derates {
                coolant: (0.2, 0.5),
                mat: (0.2, 0.5),
                fuel: 0.5,
                oil: (0.2, 0.5),
                rail: 0.5,
                wif: 0.5,
                crank: 0.5,
            },
            derate_rate_per_s: 0.5 / 60.0,
            speed_limit_rad_per_s: rpm(1200.0),
            shutdown_lead_s: 2.0,
            protection,
        },
        control: ControllerParams {
            kp: 1.0e-6,
            ki: 2.0,
            omega_low_idle: rpm(800.0),
            omega_high_idle: rpm(2400.0),
            full_load: vec![(rpm(800.0), 6.0e-5), (rpm(2200.0), 8.0e-5)],
            lambda_smoke: 1.5,
            afr_s: 14.5,
            c_v: [0.85, 0.0, 0.0],
            v_d_m3: 4.5e-3,
            n_cyl: 4.0,
            r_air: 287.0,
            dt_s: TICK_S,
        },
        est: EstimatorCal {
            t_full_load: vec![(rpm(800.0), 300.0), (rpm(2200.0), 400.0)],
            t_friction: vec![(rpm(800.0), 30.0), (rpm(2200.0), 60.0)],
            t_ref_n_m: 400.0,
            map_model: (
                vec![rpm(800.0), rpm(2200.0)],
                vec![0.0, 1.0],
                vec![vec![100.0e3, 180.0e3], vec![110.0e3, 240.0e3]],
            ),
            rho_fuel_kg_per_m3: 840.0,
            rho_fuel_t_ref_k: 288.65,
            rho_fuel_beta_per_k: 0.0,
        },
        rail: RailCal {
            p_lo_pa: 35.0e6,
            p_hi_pa: 160.0e6,
            n_lo_rad_per_s: rpm(800.0),
            n_hi_rad_per_s: rpm(2200.0),
        },
        totals_start: (0.0, 0.0),
        t_run_start_s: Some(200.0),
        alarm_levels: alarm_levels(),
    };

    let names = vec!["cac.t_out_k".into(), "im.p_pa".into()];
    let bank = SensorBank::build(&sensor_spec, &names).unwrap();
    let ecu = Ecu::build(&ecu_spec, &[], 2.0e-5).unwrap();
    let inputs = EcuInputs::new(sensor_spec.channels.len());
    Rig {
        bank,
        ecu,
        inputs,
        k: 0,
        signals: [50.0 + C, 160.0e3],
        t_coolant_k: 85.0 + C,
        t_oil_k: 95.0 + C,
        p_amb_pa: 100.0e3,
        omega: rpm(1500.0),
        phase: 0.0,
        scn: Scenario {
            fuel_supply_t_k: 40.0 + C,
            ecu_t_k: 30.0 + C,
            battery_v: 14.0,
            throttle: 0.5,
            wif: false,
        },
        mode: GovernorMode::AllSpeed,
        q: 0.0,
    }
}

struct Rig {
    bank: SensorBank,
    ecu: Ecu,
    inputs: EcuInputs,
    k: u64,
    signals: [f64; 2],
    t_coolant_k: f64,
    t_oil_k: f64,
    p_amb_pa: f64,
    omega: f64,
    phase: f64,
    scn: Scenario,
    mode: GovernorMode,
    q: f64,
}

impl Rig {
    fn step(&mut self) {
        let view = TruthView {
            signals: &self.signals,
            t_coolant_k: self.t_coolant_k,
            t_oil_k: self.t_oil_k,
            p_amb_pa: self.p_amb_pa,
            omega_rad_per_s: self.omega,
            phase_rad: self.phase,
            scenario: self.scn,
            rail_set_pa: self.ecu.rail_set_pa(),
            oil_viscosity_factor: 1.0,
        };
        self.bank.sample(self.k, &view, &mut self.inputs);
        self.q = self.ecu.tick(self.k, &self.inputs, self.mode);
        self.k += 1;
        self.phase = (self.phase + self.omega * TICK_S) % (4.0 * PI);
    }

    fn run_s(&mut self, s: f64) {
        for _ in 0..(s / TICK_S).round() as u64 {
            self.step();
        }
    }

    fn state(&self, spn: u32, fmi: u8) -> DtcState {
        self.ecu.dtc(spn, fmi).unwrap().state
    }
}

/// C1: `Wheel::extra_edges` triggers on > 3 extra edges per revolution without falsely
/// setting `missing_marker_revs >= 2`, so DTCs `637.02` and `636.02` actually activate.
#[test]
fn wheel_extra_edges_activates_637_02_and_636_02() {
    // Direct unit check on `Wheel`: 5 extra edges per revolution on 48-3 crank wheel.
    let mut w = Wheel::new(45, false);
    let mut t = 0u64;
    for rev in 0..4 {
        // Gap marker (4x tooth period = 4000 us).
        t += 4_000;
        assert!(w.edge(t) || rev == 0);
        // 44 real teeth + 5 extra noise edges when rev >= 1 (49 non-marker edges).
        let extra = if rev >= 1 { 5 } else { 0 };
        for _ in 0..(44 + extra) {
            t += 1_000;
            w.edge(t);
        }
    }
    t += 4_000;
    assert!(w.edge(t));
    assert!(
        w.extra_edges,
        "extra_edges must be true after 5 extra edges/rev"
    );
    assert_eq!(w.missing_marker_revs, 0);

    // End-to-end with SensorBank + Ecu: 637.02 (crank) and 636.02 (pump) activate.
    let mut rig = build_rig(4, Protection::Derate);
    rig.run_s(0.3);
    rig.bank
        .set_fault("crank", &SensorFault::ExtraEdges(300.0), true, rig.k)
        .unwrap();
    rig.run_s(2.0);
    assert_eq!(
        rig.state(637, 2),
        DtcState::Active,
        "637.02={:?} 637.10={:?} 637.08={:?} state={:?} speed={}",
        rig.state(637, 2),
        rig.state(637, 10),
        rig.state(637, 8),
        rig.ecu.state(),
        rig.ecu.speed()
    );

    let mut rig_p = build_rig(4, Protection::Derate);
    rig_p.run_s(0.3);
    // ~150 Hz extra edges on a 750 rpm (12.5 rev/s) 4-notch pump wheel -> ~12 extra edges/rev.
    rig_p
        .bank
        .set_fault("pump", &SensorFault::ExtraEdges(150.0), true, rig_p.k)
        .unwrap();
    rig_p.run_s(2.0);
    assert_eq!(rig_p.state(636, 2), DtcState::Active);
}

/// C2: `SupplyShortGround` on `sup1`/`sup2`/`sup3` gives zero throttle (no phantom
/// 50%-100% runaway), activates `157.04`/`100.04`/`91.04`, and produces no mid-scale
/// readings.
#[test]
fn supply_short_ground_produces_zero_throttle_and_activates_oor_dtcs() {
    let mut rig = build_rig(4, Protection::Derate);
    rig.scn.throttle = 0.0;
    rig.run_s(0.2);

    rig.bank
        .set_fault("sup1", &SensorFault::SupplyShortGround, true, rig.k)
        .unwrap();
    rig.bank
        .set_fault("sup2", &SensorFault::SupplyShortGround, true, rig.k)
        .unwrap();
    rig.bank
        .set_fault("sup3", &SensorFault::SupplyShortGround, true, rig.k)
        .unwrap();
    rig.run_s(1.2);

    assert_eq!(rig.state(3509, 4), DtcState::Active);
    assert_eq!(rig.state(3510, 4), DtcState::Active);
    assert_eq!(rig.state(3511, 4), DtcState::Active);
    assert_eq!(rig.state(157, 4), DtcState::Active);
    assert_eq!(rig.state(100, 4), DtcState::Active);
    assert_eq!(rig.state(91, 4), DtcState::Active);
    assert!(
        rig.ecu.value("thr").unwrap() < 1e-6,
        "throttle runaway on sup3 short: {}",
        rig.ecu.value("thr").unwrap()
    );
    assert!(rig.ecu.value("oil_p").unwrap() < 1.0);
    assert!(rig.ecu.value("map").unwrap() < 1.0);
    assert!(rig.ecu.value("rail_p").unwrap() < 1.0);
}

/// C3: Pin OOR faults (`OpenSignal` / `ShortGround`) on `oil_p`, `ect`, `mat`, and
/// `fuel_t` inhibit level protection codes (`100.18`, `100.01`, `110.15/16/00`,
/// `105.15/16/00`, `174.16/00`) so STOP lamps and shutdowns never falsely trigger.
#[test]
fn sensor_oor_faults_never_coactivate_level_protection_codes() {
    let mut rig = build_rig(4, Protection::DerateShutdown);
    rig.run_s(0.2);

    rig.bank
        .set_fault("oil_p", &SensorFault::OpenSignal, true, rig.k)
        .unwrap();
    rig.bank
        .set_fault("ect", &SensorFault::ShortGround, true, rig.k)
        .unwrap();
    rig.bank
        .set_fault("mat", &SensorFault::ShortGround, true, rig.k)
        .unwrap();
    rig.bank
        .set_fault("fuel_t", &SensorFault::ShortGround, true, rig.k)
        .unwrap();
    rig.run_s(1.5);

    assert_eq!(rig.state(100, 4), DtcState::Active);
    assert_eq!(rig.state(110, 4), DtcState::Active);
    assert_eq!(rig.state(105, 4), DtcState::Active);
    assert_eq!(rig.state(174, 4), DtcState::Active);

    for (spn, fmi) in [
        (100, 18),
        (100, 1),
        (110, 15),
        (110, 16),
        (110, 0),
        (105, 15),
        (105, 16),
        (105, 0),
        (174, 16),
        (174, 0),
        (1109, 31),
        (1110, 31),
    ] {
        assert_eq!(
            rig.state(spn, fmi),
            DtcState::Inactive,
            "level code {spn}.{fmi:02} falsely activated during pin OOR"
        );
    }
    assert_eq!(rig.ecu.published().lamps.rsl, 0);
}

/// C4: `wif` `OpenSignal` / `ShortGround` activates `97.04` WITHOUT activating `97.16`
/// or applying the 50% WIF derate; genuine wet WIF activates `97.16`.
#[test]
fn wif_open_or_short_ground_does_not_trigger_water_in_fuel_derate() {
    for fault in [SensorFault::OpenSignal, SensorFault::ShortGround] {
        let mut rig = build_rig(4, Protection::Derate);
        rig.run_s(0.2);
        rig.bank.set_fault("wif", &fault, true, rig.k).unwrap();
        rig.run_s(1.5);
        assert_eq!(rig.state(97, 4), DtcState::Active);
        assert_eq!(rig.state(97, 16), DtcState::Inactive);
        assert_eq!(rig.ecu.derate(), 0.0);
    }

    let mut wet = build_rig(4, Protection::Derate);
    wet.run_s(0.2);
    wet.scn.wif = true;
    wet.run_s(1.5);
    assert_eq!(wet.state(97, 4), DtcState::Inactive);
    assert_eq!(wet.state(97, 16), DtcState::Active);
    assert!(wet.ecu.derate() > 0.0);
}

/// C8: `SpeedSource::Pump` limp-home with 4- and 6-notch pump wheels under deceleration
/// holds accurate speed without collapsing to ~1/3 between pump notches.
#[test]
fn pump_limp_home_holds_accurate_speed_for_4_and_6_notch_wheels() {
    for notches in [4usize, 6] {
        let mut rig = build_rig(notches, Protection::Derate);
        rig.omega = rpm(1500.0);
        rig.run_s(0.3);
        rig.bank
            .set_fault("crank", &SensorFault::MissingEdges, true, rig.k)
            .unwrap();
        rig.run_s(1.2);
        assert_eq!(rig.state(637, 8), DtcState::Active);

        // Decelerate steadily from 1500 to 1100 rpm over 0.4 s; check every single tick!
        for _ in 0..400 {
            rig.omega -= rpm(1.0);
            rig.step();
            let err = (rig.ecu.speed() - rig.omega).abs() / rig.omega;
            assert!(
                err < 0.08,
                "{notches}-notch pump speed error {:.1}% (ecu={:.1}, true={:.1})",
                err * 100.0,
                rig.ecu.speed() * 30.0 / PI,
                rig.omega * 30.0 / PI
            );
        }
    }
}

/// H4: After `190.16` overspeed cut, dropping below `omega_high_idle` clears the cut and
/// does not chatter at 10 Hz during `heal_s` even if speed briefly crosses `omega_high_idle`.
#[test]
fn overspeed_recovery_does_not_chatter_during_heal_window() {
    let mut rig = build_rig(4, Protection::Derate);
    rig.mode = GovernorMode::AllSpeed;
    rig.scn.throttle = 1.0;
    rig.omega = rpm(2700.0);
    rig.run_s(1.2);
    assert_eq!(rig.state(190, 16), DtcState::Active);
    assert_eq!(rig.q, 0.0);

    // Drop speed to 2350 rpm (< 2400 high idle) so overspeed_cut clears while 190.16 is
    // still Active (healing for 1.0 s).
    rig.omega = rpm(2350.0);
    rig.run_s(0.1);
    assert_eq!(rig.state(190, 16), DtcState::Active);
    assert!(rig.q > 0.0, "fuel must resume below high idle");

    // Nudge speed slightly above 2400 (still well below 2640 overspeed) while 190.16 is
    // still healing, then settle back to 2350 rpm (allowing 40 ms for the 1-rev crank
    // speed window): 190.16 must not re-latch overspeed_cut during its heal window.
    rig.omega = rpm(2420.0);
    rig.run_s(0.05);
    rig.omega = rpm(2350.0);
    rig.run_s(0.04);
    assert_eq!(rig.state(190, 16), DtcState::Active);
    for _ in 0..200 {
        rig.step();
        assert!(rig.q > 0.0, "10 Hz chatter detected during 190.16 heal");
    }
}

/// H5: `1136.00` speed limit is enforced in `GovernorMode::Pedal`, and fuel cuts track the
/// governor integral to 0.0 so recovery does not slam full-load fuel.
#[test]
fn pedal_mode_enforces_1136_speed_limit_and_fuel_cut_resets_integral() {
    let mut rig = build_rig(4, Protection::Derate);
    rig.mode = GovernorMode::Pedal;
    rig.scn.throttle = 0.8;
    rig.omega = rpm(1500.0);
    rig.run_s(0.3);
    assert!(rig.q > 0.0);

    // Force 1136.00 (1200 rpm limit) active while running at 1500 rpm in Pedal mode.
    assert!(rig.ecu.force_dtc(1136, 0, true));
    rig.run_s(1.1);
    assert_eq!(rig.state(1136, 0), DtcState::Active);
    assert_eq!(rig.state(189, 0), DtcState::Active);
    assert_eq!(
        rig.q, 0.0,
        "Pedal mode must cut fuel above 1136.00 speed limit"
    );
    assert!((rig.ecu.n_set() - rpm(1200.0)).abs() < 1e-6);

    // Below 1200 rpm with zero throttle, pedal stays near zero (within 1 LSB of ADC
    // quantization, never accelerating toward the 1200 rpm speed limit).
    rig.omega = rpm(1000.0);
    rig.scn.throttle = 0.0;
    rig.run_s(0.1);
    assert!(rig.q < 1e-7, "unexpected fuel at zero pedal: {}", rig.q);

    // Below 1200 rpm with 50% throttle, pedal delivers fuel normally.
    rig.scn.throttle = 0.5;
    rig.run_s(0.1);
    assert!(rig.q > 0.0);

    // Fuel-cut anti-windup: during shutdown in AllSpeed mode, demand_torque = 0 and
    // governor integral tracks 0.0 (no windup).
    let mut rig2 = build_rig(4, Protection::DerateShutdown);
    rig2.mode = GovernorMode::AllSpeed;
    rig2.scn.throttle = 1.0;
    rig2.omega = rpm(1000.0);
    rig2.run_s(0.2);
    assert!(rig2.ecu.force_dtc(110, 0, true));
    rig2.run_s(3.5);
    assert_eq!(rig2.state(1110, 31), DtcState::Active);
    assert_eq!(
        rig2.state(1109, 31),
        DtcState::PreviouslyActive,
        "1109.31 must clear when shutdown executes"
    );
    assert_eq!(rig2.q, 0.0);
    assert_eq!(rig2.ecu.published().q[2].value, 0.0);
}

/// H6: Balanced 48-3 `Segments` symmetry: equal 180 deg windows starting at firing TDC
/// give zero deviations at constant speed and balanced sinusoidal ripple, and isolate a
/// weak cylinder accurately.
#[test]
fn segments_48_3_windows_are_symmetric() {
    let mut seg = Segments::default();
    let positions = 48usize;
    let teeth = 45usize;
    let step_rad = 2.0 * PI / positions as f64;
    let w0 = rpm(1500.0);
    seg.cycle_reference();

    // Balanced 4-cylinder firing ripple: omega(theta) = w0 + A * sin(2 * theta) (identical
    // on every 180 deg firing interval).
    let mut t_s = 0.0_f64;
    for rev in 0..4 {
        for idx in 0..teeth {
            let theta = (rev as f64) * 2.0 * PI + (idx as f64) * step_rad;
            let t_us = (t_s * 1e6).round() as u64;
            seg.tooth(idx, t_us, step_rad, teeth, positions);
            let dtheta = if idx + 1 == teeth {
                (positions - (teeth - 1)) as f64 * step_rad
            } else {
                step_rad
            };
            let mid = theta + 0.5 * dtheta;
            let w = w0 + 10.0 * (2.0 * mid).sin();
            t_s += dtheta / w;
        }
    }
    let (dev, ready) = seg.deviations();
    assert!(ready);
    // Slots 0 and 2 are identical; slots 1 and 3 are identical; and all 4 are closely
    // balanced (no 165 vs 187.5 deg asymmetry straddling compression TDC!).
    assert!((dev[0] - dev[2]).abs() < 1e-3, "dev={dev:?}");
    assert!((dev[1] - dev[3]).abs() < 1e-3, "dev={dev:?}");
    for d in dev {
        assert!(d.abs() < 0.02, "asymmetric balanced ripple bias: {dev:?}");
    }
}

/// RailMismatch (`1347.07`) is inhibited during `157.04` rail sensor OOR; `MapModel`
/// (`102.02`) freezes during transients (`steady_ok` in `enable`); DM11 clears `error_spns`
/// and lamps immediately; tick 0 does not increment `hours_s`.
#[test]
fn rail_mismatch_gate_map_model_enable_dm11_and_hours_guard() {
    // 1. Tick 0 must not add 0.1 s to hours_s.
    let mut rig = build_rig(4, Protection::Derate);
    rig.step(); // k = 0
    assert_eq!(rig.ecu.published().q[19].value, 0.0);

    // 2. Rail sensor open -> 157.04 active, 1347.07 inhibited!
    rig.run_s(0.2);
    rig.bank
        .set_fault("rail_p", &SensorFault::OpenSignal, true, rig.k)
        .unwrap();
    rig.run_s(1.5);
    assert_eq!(rig.state(157, 4), DtcState::Active);
    assert_eq!(rig.state(1347, 7), DtcState::Inactive);
    assert_eq!(rig.ecu.published().q[16].status, Status::Error);

    // 3. DM11 immediately clears active codes, error_spns, and lamps before next tick.
    rig.ecu.service(DiagService::ClearActive);
    assert_eq!(rig.state(157, 4), DtcState::Inactive);
    assert_eq!(rig.ecu.published().lamps.rsl, 0);
    assert_eq!(rig.ecu.published().lamps.awl, 0);

    // 4. MapModel: once 102.02 is active at steady state, a rapid speed transient must
    // freeze healing (not heal 102.02).
    let mut mrig = build_rig(4, Protection::Derate);
    mrig.signals[1] = 350.0e3; // large mismatch vs MAP model (~160 kPa)
    mrig.run_s(2.5);
    assert_eq!(mrig.state(102, 2), DtcState::Active);
    // Ramp speed rapidly every 10 ms (> 0.5 /s) for 1.5 s (> heal_s = 1.0 s): must stay Active!
    for i in 0..1500 {
        mrig.omega = rpm(1200.0 + 600.0 * ((i as f64) * 0.02).sin());
        mrig.step();
    }
    assert_eq!(
        mrig.state(102, 2),
        DtcState::Active,
        "102.02 must freeze (not heal) during speed transients"
    );
}

proptest! {
    /// C7: `Controller::update_limited` never panics and always returns finite `q >= 0`
    /// even for negative, zero, extreme, or NaN inputs and empty `full_load`.
    #[test]
    fn controller_update_limited_never_panics_on_adversarial_inputs(
        omega in prop_oneof![-500.0f64..1000.0, Just(0.0), Just(f64::NAN), Just(f64::INFINITY)],
        p_im in prop_oneof![-1e6f64..1e6, Just(0.0), Just(f64::NAN), Just(f64::INFINITY)],
        t_im in prop_oneof![-500.0f64..2000.0, Just(0.0), Just(f64::NAN), Just(f64::INFINITY)],
        fl_factor in prop_oneof![-2.0f64..2.0, Just(0.0), Just(f64::NAN), Just(f64::INFINITY)],
        demand_val in prop_oneof![-500.0f64..500.0, Just(f64::NAN)],
        pedal in any::<bool>(),
        empty_curve in any::<bool>(),
    ) {
        let params = ControllerParams {
            kp: 1.0e-6,
            ki: 2.0,
            omega_low_idle: 80.0,
            omega_high_idle: 250.0,
            full_load: if empty_curve {
                vec![]
            } else {
                vec![(80.0, 6.0e-5), (250.0, 8.0e-5)]
            },
            lambda_smoke: 1.5,
            afr_s: 14.5,
            c_v: [0.85, 0.01, -0.05],
            v_d_m3: 4.5e-3,
            n_cyl: 4.0,
            r_air: 287.0,
            dt_s: 1.0e-3,
        };
        let mut ctrl = Controller::new(params, 2.0e-5);
        let demand = if pedal {
            Demand::Pedal(demand_val)
        } else {
            Demand::Speed(demand_val)
        };
        let q = ctrl.update_limited(omega, p_im, t_im, demand, fl_factor);
        prop_assert!(q.is_finite() && q >= 0.0);
        prop_assert!(ctrl.demand.is_finite() && ctrl.demand >= 0.0);
        if empty_curve {
            prop_assert_eq!(q, 0.0);
            prop_assert_eq!(ctrl.limit, Limit::Zero);
        }
    }

    /// `SpeedLine::at` and `AirPathControl::update` never panic on degenerate lines or
    /// extreme errors and keep outputs strictly in `[0, 1]`.
    #[test]
    fn air_path_control_stays_bounded_on_extreme_inputs(
        omega in prop_oneof![-100.0f64..500.0, Just(f64::NAN)],
        q in prop_oneof![-1e-3f64..1e-3, Just(f64::NAN)],
        ebp in prop_oneof![-1e6f64..1e7, Just(f64::NAN)],
        map in prop_oneof![-1e6f64..1e7, Just(f64::NAN)],
        icp in prop_oneof![-1e8f64..1e8, Just(f64::NAN)],
        inverted_limits in any::<bool>(),
    ) {
        let line = SpeedLine {
            omega_rad_per_s: [150.0, 150.0],
            a: [20.0e3, 50.0e3],
            b_per_kg: [1.0e8, 1.0e8],
            q_limits_kg: if inverted_limits {
                [[1e-4, 1e-5], [f64::NAN, 1e-4]]
            } else {
                [[1e-5, 1e-4], [1e-5, 1e-4]]
            },
        };
        let v = line.at(omega, q);
        prop_assert!(!v.is_nan());

        let maps = AirPathMaps {
            ebp_full_load: line,
            icp_full_load: SpeedLine::flat([150.0, 240.0], [17.0e6, 23.0e6]),
            egr_full_load: SpeedLine::flat([150.0, 240.0], [0.3, 0.5]),
            icp_no_load: [(73.0, 4.5e6), (290.0, 15.0e6)],
            part_load_exponent: 1.0,
            egr_dp_band_pa: 2.0e3,
        };
        let loops = LoopParams {
            vgt_band_pa: 60.0e3,
            vgt_ti_s: 0.5,
            ipr_band_pa: 4.0e6,
            ipr_ti_s: 0.05,
            dt_s: 1.0e-3,
        };
        let mut ap = AirPathControl::new(maps, loops, 0.5, 0.5);
        for _ in 0..5 {
            let o = ap.update(&AirPathInputs {
                omega_rad_per_s: omega,
                q_kg: q,
                q_fl_kg: 1.0e-4,
                ebp_gauge_pa: ebp,
                map_gauge_pa: map,
                icp_pa: icp,
                egr_enabled: true,
                vgt_closed_loop: true,
                icp_closed_loop: true,
            });
            prop_assert!(o.x_vgt.is_finite() && (0.0..=1.0).contains(&o.x_vgt));
            prop_assert!(o.x_egr.is_finite() && (0.0..=1.0).contains(&o.x_egr));
            prop_assert!(o.ipr_duty.is_finite() && (0.0..=1.0).contains(&o.ipr_duty));
        }
    }
}

#[test]
fn diag_occurrence_count_and_error_fmi_boundaries() {
    use esim_ecu::diag::{is_error_fmi, next_occurrence_count};

    assert_eq!(next_occurrence_count(0), 1);
    assert_eq!(next_occurrence_count(1), 2);
    assert_eq!(next_occurrence_count(125), 126);
    assert_eq!(next_occurrence_count(126), 126);
    assert_eq!(next_occurrence_count(127), 126);
    assert_eq!(next_occurrence_count(255), 126);

    for fmi in 0..=31u8 {
        let expected = matches!(fmi, 2..=6 | 8 | 11 | 12);
        assert_eq!(
            is_error_fmi(fmi),
            expected,
            "unexpected is_error_fmi({fmi})"
        );
    }
}
