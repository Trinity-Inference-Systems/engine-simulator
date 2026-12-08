//! Sensor chain and controller tests SC1–SC10 and EC1–EC10 of the sensors design
//! (Section 13), on Engine 1's chains and controller built from its description, driven by
//! a synthetic truth (the plant is not needed: the chains read locations, the controller
//! reads counts and edges).

use std::f64::consts::PI;

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, deere_dir};
use esim_ecu::{Alarm, DtcState, Ecu, GovernorMode, Protection, Status};
use esim_j1939::{DtcEntry, Lamps, Node, NodeConfig, NodeOutput, Published, ValueStatus};
use esim_run::EngineIo;
use esim_sensor::{EcuInputs, Scenario, SensorBank, SensorFault, TruthView};

const C: f64 = 273.15;

fn rpm(n: f64) -> f64 {
    n * PI / 30.0
}

fn io() -> (EngineIo, EngineModel) {
    let model = EngineModel::deere().unwrap();
    let io = EngineIo::build(&model, &deere_dir(), DEERE, 1.0e-3).unwrap();
    (io, model)
}

/// A sensor bank and controller on a synthetic truth.
struct Rig {
    bank: SensorBank,
    ecu: Ecu,
    inputs: EcuInputs,
    k: u64,
    /// Plant signals `cac.t_out_k`, `im.p_pa`.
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
    fn new(io: &EngineIo, noise: bool, t_run_s: Option<f64>, protection: Protection) -> Self {
        let mut s = io.sensors.clone();
        s.seed = 1;
        if !noise {
            for c in &mut s.channels {
                c.noise_v = 0.0;
            }
        }
        let mut e = io.ecu.clone();
        e.t_run_start_s = t_run_s;
        e.diag.protection = protection;
        let names = vec!["cac.t_out_k".to_string(), "im.p_pa".to_string()];
        Self {
            inputs: EcuInputs::new(s.channels.len()),
            bank: SensorBank::build(&s, &names).unwrap(),
            ecu: Ecu::build(&e, &[], 2.0e-5).unwrap(),
            k: 0,
            signals: [320.0, 150.0e3],
            t_coolant_k: 85.0 + C,
            t_oil_k: 95.0 + C,
            p_amb_pa: 99.0e3,
            omega: rpm(1500.0),
            phase: 0.0,
            scn: Scenario {
                fuel_supply_t_k: 40.0 + C,
                ecu_t_k: 25.0 + C,
                battery_v: 14.0,
                throttle: 0.4375,
                wif: false,
            },
            mode: GovernorMode::AllSpeed,
            q: 0.0,
        }
    }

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
        self.phase = (self.phase + self.omega * 1.0e-3) % (4.0 * PI);
    }

    fn run_s(&mut self, s: f64) {
        for _ in 0..(s * 1000.0).round() as u64 {
            self.step();
        }
    }

    fn ch(&self, id: &str) -> usize {
        self.bank.channel(id).unwrap()
    }

    fn state(&self, spn: u32, fmi: u8) -> DtcState {
        self.ecu.dtc(spn, fmi).unwrap().state
    }

    fn fault(&mut self, target: &str, f: SensorFault, on: bool) {
        let k = self.k;
        self.bank.set_fault(target, &f, on, k).unwrap();
    }
}

/// SC1: the thermistor curve passes through every IT4 table entry (1e-12 relative) and its
/// inverse returns the table temperature (1e-9 K).
#[test]
fn sc1_thermistor_table_exactness() {
    let (_, model) = io();
    for name in ["ect_table", "mat_table"] {
        let t = model.v("sensor", &format!("{name}_t_k")).unwrap();
        let r = model.v("sensor", &format!("{name}_r_ohm")).unwrap();
        let pts: Vec<(f64, f64)> = t.iter().copied().zip(r.iter().copied()).collect();
        let tb = esim_sensor::ThermistorTable::new(&pts).unwrap();
        for (tk, rr) in pts {
            assert!((tb.resistance(tk) / rr - 1.0).abs() < 1e-12, "{name} {tk}");
            assert!((tb.temperature(rr) - tk).abs() < 1e-9, "{name} {rr}");
        }
        // Strictly monotone, including the extended end segments.
        let mut prev = f64::INFINITY;
        for i in 0..400 {
            let r = tb.resistance(200.0 + i as f64);
            assert!(r < prev);
            prev = r;
        }
    }
}

fn counts(rig: &Rig, id: &str) -> u16 {
    rig.inputs.counts[rig.ch(id)]
}

/// SC2: the reference values of Section 4.4 through the full chain, noise off, with the
/// configured input circuits: 2 kΩ thermistor pull-ups (Q3) and the rail maker's line for the
/// rail pressure sensor (Q5). The counts include the nominal wire and sensor output
/// resistances of Q9; the MAP and throttle rows sit within 0.03 % of a code boundary, where
/// those resistances decide the count.
#[test]
fn sc2_reference_values() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    let cases: [(&str, f64, u16, f64); 4] = [
        ("ect", 25.0, 2387, 25.0012),
        ("ect", 90.0, 441, 90.0237),
        ("ect", 113.0, 236, 112.9244),
        ("mat", 64.3, 993, 0.0),
    ];
    for (id, t, n, reported) in cases {
        let mut r = Rig::new(&io, false, Some(200.0), Protection::Derate);
        if id == "ect" {
            r.t_coolant_k = t + C;
        } else {
            r.signals[0] = t + C;
        }
        r.step();
        assert_eq!(counts(&r, id), n, "{id} {t}");
        let v = r.ecu.value(id).unwrap() - C;
        if reported > 0.0 {
            assert!((v - reported).abs() < 1e-4, "{id} {t}: {v}");
        } else {
            // MAT at count 993 reports 64.2993 °C.
            assert!((v - 64.3).abs() < 0.02, "{v}");
        }
    }
    // Pressure and throttle rows.
    rig.signals[1] = 234.8e3;
    rig.p_amb_pa = 99.0e3;
    rig.scn.throttle = 0.5;
    let ch_oil = rig.ch("oil_p");
    rig.bank
        .set_fault("oil_p", &SensorFault::LocationStuck(400.0e3), true, 0)
        .unwrap();
    rig.bank
        .set_fault("rail_p", &SensorFault::LocationStuck(160.0e6), true, 0)
        .unwrap();
    rig.step();
    let _ = ch_oil;
    assert_eq!(counts(&rig, "oil_p"), 1720);
    assert!((rig.ecu.value("oil_p").unwrap() / 1e3 - 399.9268).abs() < 1e-4);
    assert_eq!(counts(&rig, "bap"), 3004);
    assert!((rig.ecu.value("bap").unwrap() / 1e3 - 98.9876).abs() < 1e-4);
    assert_eq!(counts(&rig, "rail_p"), 2916);
    assert!((rig.ecu.value("rail_p").unwrap() / 1e6 - 159.9570).abs() < 1e-4);
    // Within one count of the table (2333 and 2048), below it by the Q9 loading.
    assert_eq!(counts(&rig, "map"), 2332);
    assert_eq!(counts(&rig, "thr"), 2047);
    let v_sup = (2048.5 * 5.0 / 4096.0) * 2.0;
    let v_map = (2332.5 * 5.0 / 4096.0) * 5.0 / v_sup;
    let p_map = (v_map / 5.0 - 0.1) / 0.8 * 400.0;
    assert!((rig.ecu.value("map").unwrap() / 1e3 - p_map).abs() < 1e-9);
    let x = ((2047.5 * 5.0 / 4096.0) / v_sup - 0.2) / 0.6;
    assert!((rig.ecu.value("thr").unwrap() - x).abs() < 1e-12);
    // Battery monitor: 14.0 V reads 13.9990 V.
    assert!((rig.ecu.value("vbat").unwrap() - 13.9990).abs() < 1e-4);
}

/// SC3: the thermistor limits through the configured circuit: each input's pull-up (Q3),
/// the ADC reference and the out-of-range limits (Q4) give the temperatures at which a
/// reading leaves the range, on each input's table (Q1).
///
/// The Level 16 manual says the high-voltage limit "corresponds to a temperature that is
/// lower than what is physically possible" for the coolant
/// (deere-ctm502-level16-hpcr-2015 p.459); Deere's operator's manual for the engine gives
/// cold starting below −30 °C and coolant protected to −37 °C at 50 % glycol
/// (deere-omrg37407-powertech-e-operators-manual-2018 p.84, p.42). With the 2 kΩ pull-up,
/// the centre of the input resistance the Level 16 manual prints for these pins (1 to 3 kΩ,
/// p.461, p.432, p.515), the coolant and manifold air inputs leave their range below about
/// −38.4 °C, below the coolant's protection limit, and the fuel input below −53 °C. The
/// coolant and air tables are still the Interim Tier 4 ones (Q1), printed only down to 0 °C
/// and extended below it by Q2.
#[test]
fn sc3_limits() {
    let (io, _) = io();
    let v_ref = io.ecu.adc.0;
    let (v_lo, v_hi) = io.ecu.diag.thermistor_v;
    for (id, hot, cold) in [
        ("ect", 156.79, -38.38),
        ("mat", 164.51, -38.59),
        ("fuel_t", 166.59, -53.42),
    ] {
        let input = io.ecu.inputs.iter().find(|c| c.id == id).unwrap();
        let esim_ecu::InputKind::Thermistor { table, r_pull_up } = &input.kind else {
            panic!("{id}")
        };
        let r_at = |v: f64| r_pull_up * v / (v_ref - v);
        let (t_hot, t_cold) = (
            table.temperature(r_at(v_lo)) - C,
            table.temperature(r_at(v_hi)) - C,
        );
        assert!((t_hot - hot).abs() < 0.005, "{id} hot {t_hot}");
        assert!((t_cold - cold).abs() < 0.005, "{id} cold {t_cold}");
    }
    // Coolant and manifold air at −37 °C, the coolant's protection limit at 50 % glycol, read
    // in range; at −40 °C they read as open circuits and set 110.03 and 105.03.
    for (t, active) in [(-37.0, false), (-40.0, true)] {
        let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
        rig.t_coolant_k = t + C;
        rig.signals[0] = t + C;
        rig.run_s(1.1);
        for (spn, fmi) in [(110, 3), (105, 3)] {
            assert_eq!(
                rig.state(spn, fmi) == DtcState::Active,
                active,
                "{spn}.{fmi} at {t} °C"
            );
        }
    }
}

/// SC4: a coolant step 80 → 100 °C: 15 s later the element is at 100 − 20 e^-1 °C.
#[test]
fn sc4_element_lag() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.t_coolant_k = 80.0 + C;
    rig.step();
    rig.t_coolant_k = 100.0 + C;
    rig.run_s(15.0);
    let e = rig.bank.element(rig.ch("ect")) - C;
    assert!((e - (100.0 - 20.0 * (-1.0f64).exp())).abs() < 1e-9, "{e}");
}

/// SC5: wiring faults: an open coolant signal reads 5.000 V (4095) and sets 110.03 after
/// 1 s; an open oil-pressure signal reads 0 V and sets 100.04; a MAP short to battery clamps
/// at 5.3 V (4095); supply #2 shorted to ground sets 3510.04 with MAP and oil pins near 0 V.
#[test]
fn sc5_wiring() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.run_s(0.1);
    rig.fault("ect", SensorFault::OpenSignal, true);
    rig.fault("oil_p", SensorFault::OpenSignal, true);
    rig.step();
    assert!((rig.bank.pin(rig.ch("ect")) - 5.0).abs() < 1e-12);
    assert_eq!(counts(&rig, "ect"), 4095);
    assert_eq!(rig.bank.pin(rig.ch("oil_p")), 0.0);
    rig.run_s(0.98);
    assert_eq!(rig.state(110, 3), DtcState::Pending);
    rig.run_s(0.03);
    assert_eq!(rig.state(110, 3), DtcState::Active);
    assert_eq!(rig.state(100, 4), DtcState::Active);
    rig.fault("map", SensorFault::ShortBattery, true);
    rig.step();
    assert!((rig.bank.pin(rig.ch("map")) - 5.3).abs() < 1e-9);
    assert_eq!(counts(&rig, "map"), 4095);
    rig.fault("map", SensorFault::ShortBattery, false);
    rig.fault("oil_p", SensorFault::OpenSignal, false);
    rig.fault("sup2", SensorFault::SupplyShortGround, true);
    rig.run_s(1.1);
    assert_eq!(rig.state(3510, 4), DtcState::Active);
    assert!(rig.ecu.value("sup2").unwrap() < 4.59);
    assert!(rig.bank.pin(rig.ch("map")).abs() < 0.01);
    assert!(rig.bank.pin(rig.ch("oil_p")).abs() < 0.01);
}

/// SC6: an intermittent contact with mean dwells of 0.1 s: over 1000 s the open fraction is
/// 0.5 ± 0.02 and the mean dwell 0.1 ± 0.01 s.
#[test]
fn sc6_intermittent() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.fault(
        "ect",
        SensorFault::Intermittent {
            tau_on_s: 0.1,
            tau_off_s: 0.1,
        },
        true,
    );
    let i = rig.ch("ect");
    let (mut open, mut switches, mut last) = (0u64, 0u64, false);
    let n = 1_000_000u64;
    let mut s = rig.bank.clone();
    let mut inputs = EcuInputs::new(io.sensors.channels.len());
    for k in 0..n {
        let view = TruthView {
            signals: &rig.signals,
            t_coolant_k: rig.t_coolant_k,
            t_oil_k: rig.t_oil_k,
            p_amb_pa: rig.p_amb_pa,
            omega_rad_per_s: 0.0,
            phase_rad: 0.0,
            scenario: rig.scn,
            rail_set_pa: 35.0e6,
            oil_viscosity_factor: 1.0,
        };
        s.sample(k, &view, &mut inputs);
        let o = s.intermittent_open(i);
        open += u64::from(o);
        if o != last {
            switches += 1;
            last = o;
        }
    }
    let frac = open as f64 / n as f64;
    let dwell = n as f64 * 1e-3 / switches as f64;
    assert!((frac - 0.5).abs() < 0.02, "{frac}");
    assert!((dwell - 0.1).abs() < 0.01, "{dwell}");
}

/// SC7: with supply #2 at 4.80 V the ratiometric correction keeps the oil reading at
/// 400 kPa within one count of the 5.00 V reading.
#[test]
fn sc7_ratiometric_correction() {
    let (io, _) = io();
    let read = |offset: f64| {
        let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
        rig.fault("oil_p", SensorFault::LocationStuck(400.0e3), true);
        if offset != 0.0 {
            rig.fault("sup2", SensorFault::SupplyOffset(offset), true);
        }
        rig.step();
        rig.ecu.value("oil_p").unwrap()
    };
    let lsb_pa = 5.0 / 4096.0 / 5.0 / 0.8 * 1.0e6;
    let d = (read(-0.2) - read(0.0)).abs();
    assert!(d <= lsb_pa, "{d} Pa");
}

/// SC8: at a constant 1500 rpm the crank wheel (45 teeth and a three-tooth gap on 48
/// positions) gives 45 edges per 40 ms revolution and the measured speed is 1500 rpm within
/// the 1 µs timer resolution; 30 revolutions without crank edges set 637.08 and the
/// controller uses the pump-wheel speed.
#[test]
fn sc8_tooth_edges() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    let mut n = 0;
    for _ in 0..40 {
        rig.step();
        n += rig.inputs.crank.as_slice().len();
    }
    for _ in 0..400 {
        rig.step();
        n += rig.inputs.crank.as_slice().len();
    }
    // 440 ms = 11 revolutions at 1500 rpm.
    assert!((n as i64 - 11 * 45).abs() <= 1, "{n}");
    let w = rig.ecu.speed();
    assert!((w / rpm(1500.0) - 1.0).abs() < 3.0e-5, "{}", w * 30.0 / PI);
    rig.fault("crank", SensorFault::MissingEdges, true);
    rig.run_s(1.2);
    assert_eq!(rig.state(637, 8), DtcState::Active);
    rig.run_s(0.1);
    assert!((rig.ecu.speed() / rpm(1500.0) - 1.0).abs() < 1.0e-4);
    assert!(rig.q > 0.0);
}

/// SC9: oil pressure stand-in: 196.3 kPa at 800 rpm and 93 °C, 400.0 kPa at 2200 rpm and
/// 105 °C, the 586 kPa cap at 2200 rpm and 80 °C.
#[test]
fn sc9_oil_pressure_model() {
    let (io, _) = io();
    let bank = SensorBank::build(&io.sensors, &["cac.t_out_k".into(), "im.p_pa".into()]).unwrap();
    let m = bank.oil_model();
    assert!((m.pressure_gauge_pa(rpm(800.0), 93.0 + C, 1.0) / 1e3 - 196.3).abs() < 0.05);
    assert!((m.pressure_gauge_pa(rpm(2200.0), 105.0 + C, 1.0) / 1e3 - 400.0).abs() < 1e-6);
    assert!((m.pressure_gauge_pa(rpm(2200.0), 80.0 + C, 1.0) / 1e3 - 586.0).abs() < 1e-9);
    // Oil thinned to 75 % of its viscosity (the M5 oil fault): 300 kPa at the reference
    // point, below the cap.
    assert!((m.pressure_gauge_pa(rpm(2200.0), 105.0 + C, 0.75) / 1e3 - 300.0).abs() < 1e-6);
}

/// SC10 (and A17 for the controller): no allocation in `SensorBank::sample` and
/// `Ecu::tick` over 10^4 ticks after the first.
#[test]
fn sc10_no_allocation() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, true, Some(200.0), Protection::Derate);
    rig.run_s(1.0);
    let info = allocation_counter::measure(|| {
        rig.run_s(10.0);
    });
    assert_eq!(info.count_total, 0);
}

/// EC1: a coolant location steady at 113.5 °C from the start with 200 s of running: 110.15,
/// .16 and .00 turn active at 1.00 s (100 diagnostic steps) with OC 1, amber and red lamps.
#[test]
fn ec1_maturation() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.t_coolant_k = 113.5 + C;
    rig.run_s(1.0);
    for f in [15, 16, 0] {
        assert_eq!(rig.state(110, f), DtcState::Pending);
    }
    rig.step();
    for f in [15, 16, 0] {
        let s = rig.ecu.dtc(110, f).unwrap();
        assert_eq!((s.state, s.oc, s.since_tick), (DtcState::Active, 1, 1000));
    }
    let l = rig.ecu.published().lamps;
    assert_eq!((l.awl, l.rsl), (1, 1));
}

/// M4 injection carries a listed code's recorded alarm level (Section 5.3): 105.00, MAT
/// signal extremely high, is STOP in the facts and reaches the controller table at that
/// level, while a listed code without a recorded level (2000.13) stays Warning. Injecting
/// 105.00 matures it to active and lights the red stop lamp only (Section 5.5, Q22).
#[test]
fn listed_stop_code_injection() {
    let (io, _) = io();
    assert!(io.extra_dtcs.contains(&(105, 0, true)));
    assert!(io.extra_dtcs.contains(&(110, 0, true)));
    assert!(io.extra_dtcs.contains(&(2000, 13, false)));
    let mut e_derate = io.ecu.clone();
    e_derate.t_run_start_s = Some(200.0);
    e_derate.diag.protection = Protection::Derate;
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.ecu = Ecu::build(&e_derate, &io.extra_dtcs, 2.0e-5).unwrap();
    assert!(rig.ecu.force_dtc(105, 0, true));
    rig.run_s(1.001);
    assert_eq!(rig.state(105, 0), DtcState::Active);
    assert!(
        rig.ecu
            .published()
            .active
            .iter()
            .any(|d| d.spn == 105 && d.fmi == 0)
    );
    let def = rig
        .ecu
        .dtcs()
        .iter()
        .find(|d| d.spn == 105 && d.fmi == 0)
        .unwrap();
    assert_eq!(def.alarm, Alarm::Stop);
    // SPN 105 FMI 0 triggers a protection torque derate under Protection::Derate, so
    // status code SPN 1569 FMI 31 (Alarm::Warning) activates on the same diagnostic tick
    // alongside the STOP code (lighting both AWL and RSL).
    assert_eq!(rig.state(1569, 31), DtcState::Active);
    let l = rig.ecu.published().lamps;
    assert_eq!((l.awl, l.rsl), (1, 1));
    // Under Protection::None, no derate occurs and only the STOP lamp lights.
    let mut e_none = io.ecu.clone();
    e_none.t_run_start_s = Some(200.0);
    e_none.diag.protection = Protection::None;
    let mut rig_none = Rig::new(&io, false, Some(200.0), Protection::None);
    rig_none.ecu = Ecu::build(&e_none, &io.extra_dtcs, 2.0e-5).unwrap();
    assert!(rig_none.ecu.force_dtc(105, 0, true));
    rig_none.run_s(1.001);
    assert_eq!(rig_none.state(1569, 31), DtcState::Inactive);
    let l_none = rig_none.ecu.published().lamps;
    assert_eq!((l_none.awl, l_none.rsl), (0, 1));
}

/// EC2: the same with 60 s of running: nothing active until the running time reaches
/// 180 s, then active 1 s later.
#[test]
fn ec2_enable() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(60.0), Protection::Derate);
    rig.t_coolant_k = 113.5 + C;
    rig.run_s(120.0);
    assert_eq!(rig.state(110, 0), DtcState::Inactive);
    rig.run_s(1.0);
    assert_eq!(rig.state(110, 0), DtcState::Pending);
    rig.run_s(0.011);
    assert_eq!(rig.state(110, 0), DtcState::Active);
}

/// EC3: the coolant location steps from 113.5 to 100 °C: each code turns previously active
/// 1 s after the processed temperature falls below its threshold minus 2 K; DM2 lists them
/// with OC 1; a recurrence raises OC to 2.
#[test]
fn ec3_healing_and_dm2() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.t_coolant_k = 113.5 + C;
    rig.run_s(2.0);
    rig.t_coolant_k = 100.0 + C;
    let mut below: Vec<Option<u64>> = vec![None; 3];
    let mut healed: Vec<Option<u64>> = vec![None; 3];
    let thr = [110.0, 111.0, 113.0];
    for _ in 0..60_000 {
        rig.step();
        let v = rig.ecu.value("ect").unwrap() - C;
        for (i, f) in [15u8, 16, 0].into_iter().enumerate() {
            // Diagnostics run on ticks that are multiples of 10: the first step seeing the
            // value below the threshold less the hysteresis.
            if below[i].is_none() && v < thr[i] - 2.0 && (rig.k - 1).is_multiple_of(10) {
                below[i] = Some(rig.k - 1);
            }
            if healed[i].is_none() && rig.state(110, f) == DtcState::PreviouslyActive {
                healed[i] = Some(rig.k - 1);
            }
        }
    }
    for i in 0..3 {
        let (b, h) = (below[i].unwrap(), healed[i].unwrap());
        assert_eq!(h - b, 990, "code {i}: below at {b}, healed at {h}");
    }
    let prev = &rig.ecu.published().previous;
    for f in [15, 16, 0] {
        assert!(prev.iter().any(|d| d.spn == 110 && d.fmi == f && d.oc == 1));
    }
    // The element (15 s) reaches 113 °C about 49 s after the step back up.
    rig.t_coolant_k = 113.5 + C;
    rig.run_s(60.0);
    assert_eq!(rig.ecu.dtc(110, 0).unwrap().oc, 2);
}

/// Values, active and previous codes, and lamps as the node reads them.
type View = (Vec<(f64, ValueStatus)>, Vec<DtcEntry>, Vec<DtcEntry>, Lamps);

fn published_view(ecu: &Ecu) -> View {
    let p = ecu.published();
    let v =
        p.q.iter()
            .map(|q| {
                (
                    q.value,
                    match q.status {
                        Status::Error => ValueStatus::Error,
                        Status::NotAvailable => ValueStatus::NotAvailable,
                        _ => ValueStatus::Valid,
                    },
                )
            })
            .collect();
    let d = |l: &[esim_ecu::Dtc]| {
        l.iter()
            .map(|d| DtcEntry {
                spn: d.spn,
                fmi: d.fmi,
                oc: d.oc,
            })
            .collect()
    };
    (
        v,
        d(&p.active),
        d(&p.previous),
        Lamps {
            awl: p.lamps.awl,
            rsl: p.lamps.rsl,
            ..Lamps::default()
        },
    )
}

/// EC4: with 110.03 active the control uses 90 °C (363.15 K) and ET1 byte 1 is `FE`.
#[test]
fn ec4_substitution() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.fault("ect", SensorFault::OpenSignal, true);
    rig.run_s(1.1);
    assert_eq!(rig.state(110, 3), DtcState::Active);
    assert!((rig.ecu.used("ect").unwrap() - 363.15).abs() < 1e-12);
    let (v, a, p, lamps) = published_view(&rig.ecu);
    let mut node = Node::new(&NodeConfig {
        set: io.set.clone(),
        seed: 1,
        jitter_ticks: vec![],
    });
    let pub_ = Published {
        values: &v,
        active: &a,
        previous: &p,
        lamps,
    };
    assert_eq!(node.encode_group(65262, &pub_).unwrap()[0], 0xFE);
    let mut out = NodeOutput::with_capacity();
    node.tick(0, &[], &pub_, &mut out);
}

/// EC5: 110.16 at full load and 1500 rpm: the derate reaches 0.20 24 s after the code is
/// active (50 %/min) and the fuel is limited to 0.8 of full-load fuel.
#[test]
fn ec5_derate_ramp() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.t_coolant_k = 111.5 + C;
    rig.scn.throttle = 1.0;
    rig.signals[1] = 209.7e3;
    rig.run_s(1.01);
    assert_eq!(rig.state(110, 16), DtcState::Active);
    rig.run_s(23.9);
    assert!(rig.ecu.derate() < 0.2);
    rig.run_s(0.2);
    assert!((rig.ecu.derate() - 0.2).abs() < 1e-12);
    let q_fl = rig.ecu.controller().full_load_fuel(rig.ecu.speed());
    assert!((rig.q / q_fl - 0.8).abs() < 1e-9, "{}", rig.q / q_fl);
}

/// EC6 (controller part): with `derate_shutdown`, 110.00 active at 1 s sets 1109.31 in the
/// same step; 30 s later the fuel is cut and 1110.31 is active; with `derate` only, no
/// shutdown. The engine coming to rest is checked on the plant (composed-run test).
#[test]
fn ec6_shutdown() {
    let (io, _) = io();
    for (prot, expect) in [
        (Protection::DerateShutdown, true),
        (Protection::Derate, false),
    ] {
        let mut rig = Rig::new(&io, false, Some(200.0), prot);
        rig.t_coolant_k = 113.5 + C;
        rig.run_s(1.001);
        assert_eq!(rig.state(110, 0), DtcState::Active);
        assert_eq!(rig.state(1109, 31) == DtcState::Active, expect);
        rig.run_s(29.98);
        assert_eq!(rig.state(1110, 31), DtcState::Inactive);
        assert!(rig.q > 0.0);
        rig.run_s(0.03);
        assert_eq!(rig.state(1110, 31) == DtcState::Active, expect);
        assert_eq!(rig.q == 0.0, expect);
    }
}

/// EC7: at 1500 rpm the oil-pressure thresholds are 212 and 205 kPa: 210 kPa sets 100.18
/// only.
#[test]
fn ec7_oil_pressure_tables() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.fault("oil_p", SensorFault::LocationStuck(210.0e3), true);
    rig.run_s(1.2);
    assert_eq!(rig.state(100, 18), DtcState::Active);
    assert_eq!(rig.state(100, 1), DtcState::Inactive);
}

/// EC8: lever 0 gives an 800 rpm set point, lever 1 2400 rpm; a throttle pin below 5 % of
/// its supply sets 91.04 and the throttle counts as 0 %.
#[test]
fn ec8_throttle() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    for (x, n) in [(0.0, 800.0), (1.0, 2400.0)] {
        rig.scn.throttle = x;
        rig.run_s(0.2);
        assert!((rig.ecu.n_set() * 30.0 / PI - n).abs() < 2.0, "{x}");
    }
    rig.fault("thr", SensorFault::ShortGround, true);
    rig.run_s(1.1);
    assert_eq!(rig.state(91, 4), DtcState::Active);
    assert_eq!(rig.ecu.used("thr").unwrap(), 0.0);
    rig.step();
    assert!((rig.ecu.n_set() * 30.0 / PI - 800.0).abs() < 1e-9);
}

/// EC9: motored to 2700 rpm by the dynamometer: 190.16 once above 2640 rpm for the
/// maturation time, and the fuel is cut.
#[test]
fn ec9_overspeed() {
    let (io, _) = io();
    let mut rig = Rig::new(&io, false, Some(200.0), Protection::Derate);
    rig.scn.throttle = 1.0;
    rig.omega = rpm(2400.0);
    rig.run_s(0.5);
    rig.omega = rpm(2700.0);
    rig.run_s(1.1);
    assert_eq!(rig.state(190, 16), DtcState::Active);
    assert_eq!(rig.state(190, 0), DtcState::Inactive);
    assert_eq!(rig.q, 0.0);
}

/// EC10: the controller crate depends on no plant crate (the dependency list, not source
/// text).
#[test]
fn ec10_separation() {
    let out = std::process::Command::new(env!("CARGO"))
        .args(["metadata", "--format-version", "1", "--no-deps"])
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .unwrap();
    let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    let pkg = v["packages"]
        .as_array()
        .unwrap()
        .iter()
        .find(|p| p["name"] == "esim-ecu")
        .unwrap();
    let deps: Vec<&str> = pkg["dependencies"]
        .as_array()
        .unwrap()
        .iter()
        .map(|d| d["name"].as_str().unwrap())
        .collect();
    for plant in [
        "esim-plant",
        "esim-engine",
        "esim-flow",
        "esim-thermo",
        "esim-bench",
    ] {
        assert!(!deps.contains(&plant), "esim-ecu depends on {plant}");
    }
    assert!(deps.contains(&"esim-sensor"));
}
