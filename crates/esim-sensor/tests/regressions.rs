//! Regression and property tests for `esim-sensor`.

use std::f64::consts::PI;

use esim_sensor::edges::{EDGE_CAPACITY, Hermite, WheelFaults, emit};
use esim_sensor::{
    Adc, AuxSpec, ChannelSpec, Circuit, EcuInputs, OilPressureModel, Scenario, SensorBank,
    SensorError, SensorFault, SensorSpec, SupplySpec, ThermistorTable, Tolerance, Transfer,
    TruthView, WheelSpec,
};
use proptest::prelude::*;

fn basic_table() -> ThermistorTable {
    ThermistorTable::new(&[(273.15, 32_000.0), (298.15, 10_000.0), (373.15, 680.0)]).unwrap()
}

fn aux_spec(rail_tau_s: f64) -> AuxSpec {
    AuxSpec {
        oil_visc_points: [(1.1e-4, 313.15), (1.5e-5, 373.15)],
        oil_p_ref_pa: 400.0e3,
        oil_n_ref_rad_per_s: 230.0,
        oil_t_ref_k: 378.15,
        oil_p_cap_pa: 586.0e3,
        rail_tau_s,
    }
}

fn minimal_spec(rail_tau_s: f64, n_supplies: usize) -> SensorSpec {
    let mut channels = vec![
        ChannelSpec {
            id: "ect".into(),
            location: "thermal.t_coolant_k".into(),
            tau_s: 0.0,
            transfer: Transfer::Thermistor(basic_table()),
            circuit: Circuit {
                r_pull_up: Some(2_000.0),
                r_pull_down: None,
                r_series: 0.0,
                r_source: 0.0,
                supply: None,
                internal: false,
            },
            noise_v: 0.0,
            tolerance: Tolerance::None,
        },
        ChannelSpec {
            id: "rail_p".into(),
            location: "aux.p_rail_pa".into(),
            tau_s: 0.0,
            transfer: Transfer::Ratiometric {
                p_min: 0.0,
                p_max: 250.0e6,
                lo: 0.1,
                span: 0.8,
            },
            circuit: Circuit {
                r_pull_up: None,
                r_pull_down: Some(1.0e6),
                r_series: 0.0,
                r_source: 100.0,
                supply: Some(0),
                internal: false,
            },
            noise_v: 0.0,
            tolerance: Tolerance::None,
        },
        ChannelSpec {
            id: "sup1".into(),
            location: "sup.1_v".into(),
            tau_s: 0.0,
            transfer: Transfer::Divider { ratio: 0.5 },
            circuit: Circuit {
                r_pull_up: None,
                r_pull_down: None,
                r_series: 0.0,
                r_source: 0.0,
                supply: None,
                internal: true,
            },
            noise_v: 0.0,
            tolerance: Tolerance::None,
        },
    ];
    if n_supplies == 0 {
        channels.retain(|c| c.circuit.supply.is_none() && c.id != "sup1");
    }
    SensorSpec {
        tick_s: 1.0e-3,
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
            n_supplies
        ],
        r_supply_wire: 0.5,
        r_short: 0.1,
        crank: WheelSpec::crank(48, 3),
        pump: WheelSpec::pump(4),
        phase_period_rad: 4.0 * PI,
        aux: aux_spec(rail_tau_s),
        tolerance_on: false,
        seed: 7,
    }
}

fn truth(rail_set_pa: f64, omega: f64, phase: f64) -> TruthView<'static> {
    TruthView {
        signals: &[],
        t_coolant_k: 360.0,
        t_oil_k: 365.0,
        p_amb_pa: 101.3e3,
        omega_rad_per_s: omega,
        phase_rad: phase,
        scenario: Scenario {
            fuel_supply_t_k: 310.0,
            ecu_t_k: 300.0,
            battery_v: 14.0,
            throttle: 0.5,
            wif: false,
        },
        rail_set_pa,
        oil_viscosity_factor: 1.0,
    }
}

/// H1: `rail_tau_s == 0.0` is true zero-tick pass-through on every tick (no 1-tick lag).
#[test]
fn rail_tau_zero_is_zero_tick_passthrough() {
    let spec = minimal_spec(0.0, 1);
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    let mut out = EcuInputs::new(spec.channels.len());
    let ch = bank.channel("rail_p").unwrap();

    for (k, p) in [(0, 10.0e6), (1, 55.0e6), (2, 180.0e6), (3, 35.0e6)] {
        bank.sample(k, &truth(p, 150.0, 0.0), &mut out);
        assert!(
            (bank.element(ch) - p).abs() < 1e-6,
            "tick {k}: expected {p}, got {}",
            bank.element(ch)
        );
    }
}

/// H2: `SupplyOpen` drives both the monitored supply voltage (`sup.1_v`) and dependent
/// sensor output pins to 0 V.
#[test]
fn supply_open_zeros_monitor_voltage_and_dependent_channels() {
    let spec = minimal_spec(0.0, 1);
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    let mut out = EcuInputs::new(spec.channels.len());
    let sup1 = bank.channel("sup1").unwrap();
    let rail = bank.channel("rail_p").unwrap();

    bank.sample(0, &truth(100.0e6, 150.0, 0.0), &mut out);
    assert!((bank.pin(sup1) - 2.5).abs() < 1e-9);
    assert!(bank.pin(rail) > 1.0);

    bank.set_fault("sup1", &SensorFault::SupplyOpen, true, 1)
        .unwrap();
    bank.sample(1, &truth(100.0e6, 150.0, 0.15), &mut out);
    assert_eq!(bank.pin(sup1), 0.0);
    assert_eq!(out.counts[sup1], 0);
    assert_eq!(bank.pin(rail), 0.0);

    let mut row = Vec::new();
    bank.truth_row(&mut row);
    let cols = bank.truth_columns(&[]);
    let idx = cols.iter().position(|(n, _)| n == "sup.1_v").unwrap();
    assert_eq!(row[idx], 0.0);
}

/// H3: `ThermistorTable::new` rejects non-finite points; `temperature` stays finite and
/// positive (`<= 5000 K`) as `r -> 0+`; `resistance` guards `t_k <= 0` and NaN.
#[test]
fn thermistor_table_guards_extreme_and_non_finite_inputs() {
    assert!(ThermistorTable::new(&[(273.15, f64::INFINITY), (373.15, 100.0)]).is_err());
    assert!(ThermistorTable::new(&[(273.15, 1000.0), (f64::INFINITY, 100.0)]).is_err());
    assert!(ThermistorTable::new(&[(f64::NAN, 1000.0), (373.15, 100.0)]).is_err());
    assert!(ThermistorTable::new(&[(0.0, 1000.0), (373.15, 100.0)]).is_err());

    let tbl = basic_table();
    for r in [1e-6, 1e-30, 1e-300, 0.0, -5.0, f64::NAN] {
        let t = tbl.temperature(r);
        assert!(t.is_finite() && t > 0.0 && t <= 5000.0, "r={r} -> T={t}");
    }
    let t_inf = tbl.temperature(f64::INFINITY);
    assert!(t_inf.is_finite() && t_inf >= 1.0);
    for t_k in [0.0, -100.0, f64::NAN, f64::INFINITY] {
        let r = tbl.resistance(t_k);
        assert!(!r.is_nan() && r > 0.0, "T={t_k} -> r={r}");
    }
}

/// Validation in `build` and `set_fault`: out-of-range supply location, ADC bit width,
/// negative/NaN fault parameters, and invalid wheels.
#[test]
fn build_and_set_fault_reject_invalid_parameters() {
    let spec = minimal_spec(0.0, 1);
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    assert!(matches!(
        bank.set_fault(
            "ect",
            &SensorFault::LocationWrong("sup.3_v".into()),
            true,
            0
        ),
        Err(SensorError::UnknownLocation(_))
    ));
    assert!(matches!(
        bank.set_fault(
            "ect",
            &SensorFault::AdcStuckBit {
                bit: 12,
                value: true
            },
            true,
            0
        ),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault("ect", &SensorFault::SeriesResistance(-1.0), true, 0),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault("ect", &SensorFault::Leakage(0.0), true, 0),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault("ect", &SensorFault::Leakage(-10.0), true, 0),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault(
            "ect",
            &SensorFault::Dropout {
                tau_on_s: 0.0,
                tau_off_s: 0.1
            },
            true,
            0
        ),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault(
            "ect",
            &SensorFault::Intermittent {
                tau_on_s: f64::NAN,
                tau_off_s: 0.1
            },
            true,
            0
        ),
        Err(SensorError::BadParameter(_))
    ));
    assert!(matches!(
        bank.set_fault("crank", &SensorFault::ExtraEdges(-1.0), true, 0),
        Err(SensorError::BadParameter(_))
    ));

    // Invalid channel supply location in build.
    let mut bad_loc = minimal_spec(0.0, 1);
    bad_loc.channels[2].location = "sup.3_v".into();
    assert!(matches!(
        SensorBank::build(&bad_loc, &[]),
        Err(SensorError::UnknownLocation(_))
    ));

    // Invalid ADC bit counts in build.
    for bits in [0u8, 17] {
        let mut bad_adc = minimal_spec(0.0, 1);
        bad_adc.adc.bits = bits;
        assert!(matches!(
            SensorBank::build(&bad_adc, &[]),
            Err(SensorError::BadParameter(_))
        ));
    }

    // Invalid wheels do not panic and are rejected by build.
    assert!(WheelSpec::try_crank(0, 0).is_err());
    assert!(WheelSpec::try_crank(4, 4).is_err());
    assert!(WheelSpec::try_crank(4, 5).is_err());
    assert!(WheelSpec::try_pump(0).is_err());
    let mut bad_wheel = minimal_spec(0.0, 1);
    bad_wheel.crank = WheelSpec::crank(4, 5);
    assert!(SensorBank::build(&bad_wheel, &[]).is_err());
    let mut bad_pump = minimal_spec(0.0, 1);
    bad_pump.pump = WheelSpec::pump(0);
    assert!(SensorBank::build(&bad_pump, &[]).is_err());
}

/// Pre-tick-0 `Stuck` and `LocationStuck(NaN)` latch the first sampled value rather than
/// `0.0`, and `Drift` with `k < k0` or repeated `k == 0` never panics on underflow.
#[test]
fn pre_tick_zero_stuck_latches_first_sample_and_saturating_sub_guards_underflow() {
    let spec = minimal_spec(0.0, 1);
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    let mut out = EcuInputs::new(spec.channels.len());
    let ect = bank.channel("ect").unwrap();
    let rail = bank.channel("rail_p").unwrap();

    bank.set_fault("ect", &SensorFault::Stuck, true, 0).unwrap();
    bank.set_fault("rail_p", &SensorFault::LocationStuck(f64::NAN), true, 0)
        .unwrap();

    // Tick 0 latches ect = 360 K and rail_p = 120 MPa.
    bank.sample(0, &truth(120.0e6, 150.0, 0.0), &mut out);
    assert!((bank.element(ect) - 360.0).abs() < 1e-9);
    assert!((bank.element(rail) - 120.0e6).abs() < 1e-6);

    // Tick 1 changes truth; both stay latched at tick-0 values.
    let mut t1 = truth(200.0e6, 150.0, 0.15);
    t1.t_coolant_k = 390.0;
    bank.sample(1, &t1, &mut out);
    assert!((bank.element(ect) - 360.0).abs() < 1e-9);
    assert!((bank.element(rail) - 120.0e6).abs() < 1e-6);

    // Drift set at k0 = 100 sampled at k = 0 does not underflow.
    bank.set_fault("ect", &SensorFault::Stuck, false, 1)
        .unwrap();
    bank.set_fault("ect", &SensorFault::Drift(1.0), true, 100)
        .unwrap();
    bank.sample(0, &t1, &mut out);
    assert!((bank.element(ect) - 390.0).abs() < 1e-9);
}

/// `Hermite::solve` terminates for `tol <= 0.0` / NaN, `emit` ignores NaN inputs, and
/// `OilPressureModel` returns 0.0 on NaN/negative inputs instead of `cap`.
#[test]
fn hermite_emit_and_oil_model_guard_degenerate_inputs() {
    let h = Hermite {
        th0: 0.0,
        th1: 1.0,
        m0: 1.0,
        m1: 1.0,
    };
    for tol in [0.0, -1.0, f64::NAN] {
        let s = h.solve(0.5, tol);
        assert!((s - 0.5).abs() < 1e-12, "tol={tol} -> s={s}");
    }
    let wheel = WheelSpec::crank(48, 3);
    let mut buf = esim_sensor::EdgeBuf::default();
    emit(
        &wheel,
        &WheelFaults::default(),
        &Hermite {
            th0: f64::NAN,
            th1: 1.0,
            m0: 1.0,
            m1: 1.0,
        },
        0,
        1_000_000,
        &mut buf,
    );
    assert!(buf.as_slice().is_empty());

    let oil = OilPressureModel::new(&aux_spec(0.0)).unwrap();
    for (w, t, kv) in [
        (f64::NAN, 360.0, 1.0),
        (150.0, f64::NAN, 1.0),
        (150.0, 360.0, f64::NAN),
        (150.0, 360.0, -1.0),
        (-10.0, 360.0, 1.0),
        (150.0, -10.0, 1.0),
    ] {
        assert_eq!(oil.pressure_gauge_pa(w, t, kv), 0.0);
    }
}

/// Phase unwrapping around `omega * dt` works even when `omega * dt > 0.5 * period`, and
/// `ExtraEdges` emits a true Poisson count (> 1 edge per tick when rate * dt > 1).
#[test]
fn phase_unwrap_large_step_and_poisson_extra_edges() {
    let mut spec = minimal_spec(0.0, 1);
    spec.tick_s = 0.01;
    spec.phase_period_rad = 2.0 * PI;
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    let mut out = EcuInputs::new(spec.channels.len());

    // omega = 400 rad/s, dt = 0.01 s -> advance = 4.0 rad (> pi = half period!).
    bank.sample(0, &truth(50.0e6, 400.0, 0.0), &mut out);
    bank.sample(1, &truth(50.0e6, 400.0, 4.0), &mut out);
    assert!(
        out.crank.as_slice().len() >= 25,
        "expected forward edges for 4.0 rad advance, got {}",
        out.crank.as_slice().len()
    );

    // ExtraEdges at 500 Hz with tick_s = 0.01 s => lambda = 5.0 per tick.
    let mut bank2 = SensorBank::build(&spec, &[]).unwrap();
    bank2
        .set_fault("crank", &SensorFault::ExtraEdges(500.0), true, 0)
        .unwrap();
    bank2.sample(0, &truth(50.0e6, 0.0, 0.0), &mut out);
    let mut total = 0usize;
    let mut max_in_tick = 0usize;
    for k in 1..=200 {
        bank2.sample(k, &truth(50.0e6, 0.0, 0.0), &mut out);
        let n = out.crank.as_slice().len();
        total += n;
        max_in_tick = max_in_tick.max(n);
    }
    let mean = total as f64 / 200.0;
    assert!(
        max_in_tick > 1,
        "Poisson extra edges must allow > 1 edge/tick, max={max_in_tick}"
    );
    assert!(
        (3.5..=6.5).contains(&mean),
        "expected Poisson mean near 5.0, got {mean}"
    );
}

/// Thevenin supply short-to-ground model uses both `SupplySpec::r_out` and
/// `SensorSpec::r_supply_wire` for voltage-limited shorts while capping at `i_limit`
/// when current-limited.
#[test]
fn supply_short_ground_uses_r_out_and_r_supply_wire_for_voltage_limited_shorts() {
    let measure_sup1 = |r_out: f64, r_supply_wire: f64, r_short: f64, i_limit: f64| -> f64 {
        let mut spec = minimal_spec(0.0, 1);
        spec.supplies[0].r_out = r_out;
        spec.supplies[0].i_limit = i_limit;
        spec.r_supply_wire = r_supply_wire;
        spec.r_short = r_short;
        let mut bank = SensorBank::build(&spec, &[]).unwrap();
        let mut out = EcuInputs::new(spec.channels.len());
        bank.set_fault("sup1", &SensorFault::SupplyShortGround, true, 0)
            .unwrap();
        bank.sample(0, &truth(50.0e6, 150.0, 0.0), &mut out);
        // sup1 divider ratio is 0.5, so supply voltage is 2 * pin(sup1).
        2.0 * bank.pin(bank.channel("sup1").unwrap())
    };

    // Voltage-limited short: v_nominal / (r_out + r_supply_wire + r_short) = 5 / 20 = 0.25 A < 10 A.
    let v_base = measure_sup1(10.0, 5.0, 5.0, 10.0);
    assert!((v_base - 1.25).abs() < 1e-9, "got {v_base}");

    // Increasing r_out reduces the voltage-limited short current and bus voltage.
    let v_high_rout = measure_sup1(30.0, 5.0, 5.0, 10.0);
    assert!((v_high_rout - 0.625).abs() < 1e-9, "got {v_high_rout}");

    // Increasing r_supply_wire likewise reduces the voltage-limited short current and bus voltage.
    let v_high_wire = measure_sup1(10.0, 25.0, 5.0, 10.0);
    assert!((v_high_wire - 0.625).abs() < 1e-9, "got {v_high_wire}");

    // Current-limited short: 5 / (1.0 + 0.5 + 0.1) = 3.125 A > 0.1 A -> capped at i_limit * r_short.
    let v_cur_lim = measure_sup1(1.0, 0.5, 0.1, 0.1);
    assert!((v_cur_lim - 0.01).abs() < 1e-9, "got {v_cur_lim}");
}

/// `Tolerance::Thermistor` draws a single unit sample `w in [-1, 1]` on tick 0 and
/// evaluates the temperature-dependent bound at live temperature, scaling linearly
/// between 25 °C and 100 °C and clamping outside that range.
#[test]
fn thermistor_tolerance_scales_smoothly_with_live_temperature() {
    let mut spec = minimal_spec(0.0, 1);
    spec.tolerance_on = true;
    spec.seed = 7;
    spec.channels[0].tolerance = Tolerance::Thermistor {
        at_25: 1.4,
        at_100: 3.4,
    };
    let mut bank = SensorBank::build(&spec, &[]).unwrap();
    let mut out = EcuInputs::new(spec.channels.len());
    let ect = bank.channel("ect").unwrap();

    let mut sample_err = |k: u64, t_c: f64| -> f64 {
        let mut tv = truth(50.0e6, 150.0, 0.0);
        let t_k = 273.15 + t_c;
        tv.t_coolant_k = t_k;
        bank.sample(k, &tv, &mut out);
        bank.element(ect) - t_k
    };

    // Start cold at 25 °C, then sweep across [0 °C, 120 °C].
    let e_25 = sample_err(0, 25.0);
    let e_0 = sample_err(1, 0.0);
    let e_62_5 = sample_err(2, 62.5);
    let e_100 = sample_err(3, 100.0);
    let e_120 = sample_err(4, 120.0);

    assert!(e_25.abs() > 1e-6 && e_25.abs() <= 1.4, "e_25={e_25}");
    assert!(e_100.abs() <= 3.4, "e_100={e_100}");
    assert!((e_0 - e_25).abs() < 1e-12, "e_0={e_0}, e_25={e_25}");
    assert!(
        (e_100 / e_25 - 3.4 / 1.4).abs() < 1e-12,
        "ratio={}, expected {}",
        e_100 / e_25,
        3.4 / 1.4
    );
    assert!(
        (e_62_5 - 0.5 * (e_25 + e_100)).abs() < 1e-12,
        "e_62_5={e_62_5}, mid={}",
        0.5 * (e_25 + e_100)
    );
    assert!(
        (e_120 - e_100).abs() < 1e-12,
        "e_120={e_120}, e_100={e_100}"
    );
}

proptest! {
    #[test]
    fn thermistor_temperature_and_resistance_stay_in_positive_domain(
        r in prop_oneof![
            1e-300f64..1e12,
            Just(0.0),
            Just(-10.0),
            Just(f64::NAN),
            Just(f64::INFINITY),
        ],
        t_k in prop_oneof![
            -200.0f64..5000.0,
            Just(0.0),
            Just(f64::NAN),
            Just(f64::INFINITY),
        ],
    ) {
        let tbl = basic_table();
        let t = tbl.temperature(r);
        prop_assert!(t.is_finite() && (1.0..=5000.0).contains(&t));
        let res = tbl.resistance(t_k);
        prop_assert!(!res.is_nan() && res > 0.0);
    }

    #[test]
    fn oil_pressure_model_never_exceeds_cap_or_returns_nan(
        omega in prop_oneof![-100.0f64..500.0, Just(f64::NAN), Just(f64::INFINITY)],
        t_oil in prop_oneof![-50.0f64..600.0, Just(f64::NAN), Just(f64::INFINITY)],
        k_visc in prop_oneof![-2.0f64..5.0, Just(f64::NAN), Just(f64::INFINITY)],
    ) {
        let spec = aux_spec(0.0);
        let oil = OilPressureModel::new(&spec).unwrap();
        let p = oil.pressure_gauge_pa(omega, t_oil, k_visc);
        prop_assert!(p.is_finite() && p >= 0.0 && p <= spec.oil_p_cap_pa);
    }

    #[test]
    fn hermite_solve_always_terminates_in_unit_interval(
        th0 in -100.0f64..100.0,
        dth in 1e-6f64..20.0,
        frac in 0.0f64..1.0,
        tol in prop_oneof![-1.0f64..1e-2, Just(0.0), Just(f64::NAN)],
    ) {
        let h = Hermite {
            th0,
            th1: th0 + dth,
            m0: dth,
            m1: dth,
        };
        let s = h.solve(th0 + frac * dth, tol);
        prop_assert!(s.is_finite() && (0.0..=1.0).contains(&s));
    }

    #[test]
    fn emit_never_exceeds_edge_capacity_or_panics(
        th0 in -10.0f64..10.0,
        dth in -5.0f64..500.0,
        dt_ns in 0u64..10_000_000,
    ) {
        let wheel = WheelSpec::crank(48, 3);
        let h = Hermite { th0, th1: th0 + dth, m0: dth, m1: dth };
        let mut buf = esim_sensor::EdgeBuf::default();
        emit(&wheel, &WheelFaults::default(), &h, 0, dt_ns, &mut buf);
        prop_assert!(buf.as_slice().len() <= EDGE_CAPACITY);
    }
}
