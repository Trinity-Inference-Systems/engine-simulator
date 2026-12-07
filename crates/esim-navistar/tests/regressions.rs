//! Targeted regression and property tests for `esim-navistar` (C6, H8, H9, H10, H11,
//! H13, H14, threshold hysteresis, PressureLine clamp, published_err[4]/[10], EEC1
//! torque_mode, Can2 x_egr clamp / integer-tick scheduling / egr_lost cleanup).

use std::f64::consts::PI;

use esim_ecu::control::Demand;
use esim_j1587::Ident;
use esim_navistar::Ecm;
use esim_navistar::can2::{Can2, Can2Fault, EcmCommands, EcmView};
use esim_navistar::spec::{Channel, Condition, EcmSpec, Ewps, PressureLine, parse_codes};
use esim_sensor::EcuInputs;
use proptest::prelude::*;

fn load_spec() -> EcmSpec {
    let variant = "navistar-dt466-epa04";
    let dir = esim_bench::model::variant_dir(variant).unwrap();
    let model = esim_bench::EngineModel::load(&dir, variant).unwrap();
    EcmSpec::build(&model, &dir, 1.0e-3).unwrap()
}

fn count_for_volts(spec: &EcmSpec, v: f64) -> u16 {
    let (v_ref, bits) = spec.adc;
    let full = f64::from(1u32 << bits);
    let max_c = (1u32 << bits) - 1;
    (v / v_ref * full).floor().clamp(0.0, f64::from(max_c)) as u16
}

fn count_for_pressure(spec: &EcmSpec, idx: usize, p_pa: f64) -> u16 {
    let line = spec.pressures[idx];
    let v =
        line.v[0] + (p_pa - line.p_pa[0]) * (line.v[1] - line.v[0]) / (line.p_pa[1] - line.p_pa[0]);
    count_for_volts(spec, v)
}

fn nominal_inputs(spec: &EcmSpec, icp_pa: f64, aps: f64) -> EcuInputs {
    let mut inp = EcuInputs::new(spec.sensor.channels.len());
    // Thermistors (ECT, EOT, IAT, MAT) at ~2.0 V (warm, in range).
    for i in 0..4 {
        inp.counts[i] = count_for_volts(spec, 2.0);
    }
    inp.counts[Channel::Map as usize] = count_for_pressure(spec, 0, 150.0e3);
    inp.counts[Channel::Ebp as usize] = count_for_pressure(spec, 1, 170.0e3);
    inp.counts[Channel::Bap as usize] = count_for_pressure(spec, 2, 100.0e3);
    inp.counts[Channel::Eop as usize] = count_for_pressure(spec, 3, 400.0e3);
    inp.counts[Channel::Icp as usize] = count_for_pressure(spec, 4, icp_pa);
    let [v0, v1] = spec.aps_v;
    inp.counts[Channel::Aps as usize] = count_for_volts(spec, v0 + aps * (v1 - v0));
    inp.counts[Channel::Battery as usize] = count_for_volts(spec, 13.5 * spec.battery_ratio);
    inp.counts[Channel::Sup1 as usize] = count_for_volts(spec, 0.5 * spec.v_supply);
    inp
}

/// C6: `icp_start_pa` (5 MPa) injection inhibit: starting with ICP < 5 MPa inhibits
/// injection (`q_kg == 0`), enables at >= 5 MPa, stays enabled at low idle (4.5 MPa >=
/// VOP ~ 3.94 MPa), inhibits again on HPOP collapse (< VOP) until recovering to >= 5 MPa,
/// and does not kill injection on an ICP sensor open circuit (`!icp_ok`).
#[test]
fn icp_start_threshold_inhibits_injection_until_5_mpa_and_on_pump_collapse() {
    let spec = load_spec();
    let w = 1800.0 * PI / 30.0;
    let mut ecm = Ecm::new(spec.clone(), 5.0e-5, w, (0.5, 0.0, 0.5), 0.0);
    let view = EcmView::default();

    // 1. Start with ICP = 4.0 MPa (< 5.0 MPa icp_start_pa): injection MUST be inhibited.
    let inp_4 = nominal_inputs(&spec, 4.0e6, 0.5);
    let out = ecm.step(0, &inp_4, Demand::Pedal(0.5), &view);
    assert_eq!(out.q_kg, 0.0, "ICP < 5 MPa at start must inhibit injection");

    // 2. Raise ICP to 5.5 MPa (>= 5.0 MPa): injection enables!
    let inp_55 = nominal_inputs(&spec, 5.5e6, 0.5);
    let out = ecm.step(1, &inp_55, Demand::Pedal(0.5), &view);
    assert!(out.q_kg > 0.0, "ICP >= 5 MPa must enable injection");

    // 3. Stabilized low idle at 4.5 MPa (>= VOP ~ 3.94 MPa): stays enabled!
    let inp_45 = nominal_inputs(&spec, 4.5e6, 0.5);
    let out = ecm.step(2, &inp_45, Demand::Pedal(0.5), &view);
    assert!(
        out.q_kg > 0.0,
        "4.5 MPa low idle must stay enabled once started"
    );

    // 4. HPOP collapse to 2.5 MPa (< VOP ~ 3.94 MPa): inhibits injection!
    let inp_25 = nominal_inputs(&spec, 2.5e6, 0.5);
    let out = ecm.step(3, &inp_25, Demand::Pedal(0.5), &view);
    assert_eq!(
        out.q_kg, 0.0,
        "HPOP collapse below VOP must inhibit injection"
    );

    // 5. Partial recovery to 4.5 MPa (< 5.0 MPa): stays inhibited until >= icp_start_pa!
    let out = ecm.step(4, &inp_45, Demand::Pedal(0.5), &view);
    assert_eq!(
        out.q_kg, 0.0,
        "after collapse, must stay inhibited until ICP >= 5 MPa"
    );

    // 6. Full recovery to 5.2 MPa (>= 5.0 MPa): re-enables injection!
    let inp_52 = nominal_inputs(&spec, 5.2e6, 0.5);
    let out = ecm.step(5, &inp_52, Demand::Pedal(0.5), &view);
    assert!(out.q_kg > 0.0);

    // 7. ICP sensor open circuit (0 V -> !icp_ok): open-loop fallback does NOT kill fuel.
    let mut inp_open = nominal_inputs(&spec, 15.0e6, 0.5);
    inp_open.counts[Channel::Icp as usize] = 0;
    let out = ecm.step(6, &inp_open, Demand::Pedal(0.5), &view);
    assert!(out.q_kg > 0.0);
    assert!(
        (0.0..=1.0).contains(&out.air.ipr_duty),
        "open-loop IPR duty out of [0, 1]: {}",
        out.air.ipr_duty
    );
}

/// H8: Open-loop `out.air.ipr_duty` is always clamped to `[0.0, 1.0]` even at extreme
/// target pressures where `steady_duty` saturates.
#[test]
fn open_loop_ipr_duty_is_clamped_to_unit_interval() {
    let spec = load_spec();
    let w = 2400.0 * PI / 30.0;
    let mut ecm = Ecm::new(spec.clone(), 8.0e-5, w, (0.5, 0.0, 0.5), 0.0);
    let view = EcmView::default();
    let mut inp = nominal_inputs(&spec, 15.0e6, 1.0);
    // Open ICP pin -> open-loop steady_duty path.
    inp.counts[Channel::Icp as usize] = 0;
    let out = ecm.step(0, &inp, Demand::Pedal(1.0), &view);
    assert!(
        out.air.ipr_duty.is_finite() && (0.0..=1.0).contains(&out.air.ipr_duty),
        "open-loop ipr_duty={}",
        out.air.ipr_duty
    );
}

/// H9: Stall > 200 ms clears `last_edge_ns` so crank restart recovers speed immediately,
/// non-monotonic edges are ignored, and starting right at the 60-2 gap detects the gap
/// on the very first interval using `last_gap_ns` initialized from `omega0`.
#[test]
fn speed_stall_restart_and_start_at_60_2_gap() {
    let spec = load_spec();
    let (positions, missing) = spec.crank_wheel;
    let w0 = 1800.0 * PI / 30.0;
    let tooth_us = ((2.0 * PI / positions as f64) / w0 * 1e6).round() as u64;
    let gap_us = tooth_us * (missing as u64 + 1);
    let mut ecm = Ecm::new(spec.clone(), 5.0e-5, w0, (0.5, 0.0, 0.5), 0.0);
    let mut inp = nominal_inputs(&spec, 15.0e6, 0.5);
    let view = EcmView::default();

    // Very first interval spans the 60-2 missing-tooth gap (3 * tooth_us): because
    // last_gap_ns is initialized from omega0, speed must stay near w0 (NOT w0 / 3!).
    inp.crank.push(1_000);
    inp.crank.push(1_000 + gap_us);
    ecm.step(2, &inp, Demand::Pedal(0.5), &view);
    assert!(
        (ecm.omega - w0).abs() / w0 < 0.03,
        "start-at-gap speed collapsed: expected {:.1}, got {:.1}",
        w0,
        ecm.omega
    );

    // Non-monotonic edge <= prev ignored.
    inp.crank.clear();
    inp.crank.push(500);
    ecm.step(3, &inp, Demand::Pedal(0.5), &view);
    assert!((ecm.omega - w0).abs() / w0 < 0.03);

    // Stall for 2 seconds (> 200 ms timeout).
    inp.crank.clear();
    for k in 4..2000 {
        ecm.step(k, &inp, Demand::Pedal(0.0), &view);
    }
    assert_eq!(ecm.omega, 0.0);

    // Crank restart at 600 rpm: first edge sets baseline, second edge recovers exact speed!
    let w_crank = 600.0 * PI / 30.0;
    let dt_crank = ((2.0 * PI / positions as f64) / w_crank * 1e6).round() as u64;
    inp.crank.push(2_000_000);
    ecm.step(2000, &inp, Demand::Pedal(0.0), &view);
    assert_eq!(ecm.omega, 0.0);
    inp.crank.clear();
    inp.crank.push(2_000_000 + dt_crank);
    ecm.step(2002, &inp, Demand::Pedal(0.0), &view);
    assert!(
        (ecm.omega - w_crank).abs() / w_crank < 0.02,
        "crank restart speed mismatch: expected {:.2}, got {:.2}",
        w_crank,
        ecm.omega
    );
}

/// H10 & torque_mode & published_err: `demand_torque` is non-zero on Pedal idle when
/// idle governor takes over, becomes `0.0` on EWPS shutdown (not stale!), `torque_mode`
/// reports 0/1/8/9, and `published_err[4]` includes `!ok(Bap)` while `published_err[10]`
/// includes `BatLow`/`BatHigh`.
#[test]
fn demand_torque_shutdown_pedal_idle_torque_mode_and_published_err() {
    let mut spec = load_spec();
    spec.ewps = Ewps::Protection;
    let w_lo = spec.gov.omega_low_idle;
    let mut ecm = Ecm::new(spec.clone(), 2.0e-5, w_lo, (0.5, 0.0, 0.5), 0.0);
    let view = EcmView::default();

    // 1. Pedal idle (aps = 0, omega slightly below low idle): idle governor takes over ->
    // demand_torque > 0 (not 0!) and torque_mode == 0.0 (idle).
    let inp_idle = nominal_inputs(&spec, 6.0e6, 0.0);
    ecm.omega = w_lo - 2.0;
    let out_idle = ecm.step(0, &inp_idle, Demand::Pedal(0.0), &view);
    assert!(out_idle.q_kg > 0.0);
    assert!(
        ecm.published[20] > 0.0,
        "Pedal idle must report idle governor demand_torque > 0"
    );
    assert_eq!(ecm.published[19], 0.0, "expected torque_mode 0 at idle");

    // 2. Mid-load pedal -> torque_mode == 1.0, demand_torque > 0.
    let inp_mid = nominal_inputs(&spec, 15.0e6, 0.5);
    ecm.omega = 1600.0 * PI / 30.0;
    ecm.step(1, &inp_mid, Demand::Pedal(0.5), &view);
    assert_eq!(
        ecm.published[19], 1.0,
        "expected torque_mode 1 on mid pedal"
    );
    assert!(ecm.published[20] > 0.1);

    // 3. Full-load / smoke-limited -> torque_mode == 8.0.
    let mut inp_full = nominal_inputs(&spec, 20.0e6, 1.0);
    inp_full.counts[Channel::Map as usize] = count_for_pressure(&spec, 0, 100.0e3); // low boost -> smoke limit
    ecm.step(2, &inp_full, Demand::Pedal(1.0), &view);
    assert_eq!(
        ecm.published[19], 8.0,
        "expected torque_mode 8 at smoke/full-load limit"
    );

    // 4. Overspeed -> torque_mode == 9.0.
    ecm.omega = spec.gov.omega_high_idle + 10.0;
    ecm.step(3, &inp_full, Demand::Pedal(1.0), &view);
    assert_eq!(
        ecm.published[19], 9.0,
        "expected torque_mode 9 on overspeed"
    );

    // 5. BAP fault sets published_err[4] (boost) & [12] (bap); BatLow sets published_err[10].
    let mut inp_err = nominal_inputs(&spec, 15.0e6, 0.5);
    inp_err.counts[Channel::Bap as usize] = 0; // BAP OOR low
    inp_err.counts[Channel::Battery as usize] = count_for_volts(&spec, 5.0 * spec.battery_ratio);
    ecm.omega = 1600.0 * PI / 30.0;
    ecm.step(4, &inp_err, Demand::Pedal(0.5), &view);
    assert!(
        ecm.published_err[4],
        "boost published_err[4] must include !ok(Bap)"
    );
    assert!(ecm.published_err[12]);
    assert!(
        ecm.published_err[10],
        "battery published_err[10] must flag BatLow"
    );

    // 6. EWPS shutdown clears demand_torque to 0.0 (not stale from step 4!).
    ecm.shut_down = true;
    let out_sd = ecm.step(5, &inp_mid, Demand::Pedal(0.5), &view);
    assert_eq!(out_sd.q_kg, 0.0);
    assert_eq!(
        ecm.published[20], 0.0,
        "demand_torque must be 0.0 after shutdown, got {}",
        ecm.published[20]
    );
}

/// Threshold hysteresis on Navistar diagnostics prevents boundary chatter.
#[test]
fn threshold_diagnostics_have_hysteresis() {
    let mut spec = load_spec();
    spec.heal_s = 0.002;
    for c in &mut spec.codes {
        if c.cond == Condition::Overspeed {
            c.mature_s = 0.002;
        }
    }
    let idx = spec
        .codes
        .iter()
        .position(|c| c.cond == Condition::Overspeed)
        .unwrap();
    let w_os = spec.overspeed_rad_per_s;
    let mut ecm = Ecm::new(spec.clone(), 0.0, w_os + 5.0, (0.5, 0.0, 0.5), 0.0);
    let inp = nominal_inputs(&spec, 15.0e6, 0.0);
    let view = EcmView::default();

    for k in 0..10 {
        ecm.omega = w_os + 5.0;
        ecm.step(k, &inp, Demand::Pedal(0.0), &view);
    }
    assert!(ecm.codes[idx].active);

    // Drop to 0.995 * overspeed (inside 1% hysteresis band): must stay active!
    for k in 10..25 {
        ecm.omega = w_os * 0.995;
        ecm.step(k, &inp, Demand::Pedal(0.0), &view);
    }
    assert!(
        ecm.codes[idx].active,
        "Overspeed must hold inside hysteresis band"
    );

    // Drop below 0.99 * overspeed: heals cleanly!
    for k in 25..40 {
        ecm.omega = w_os * 0.98;
        ecm.step(k, &inp, Demand::Pedal(0.0), &view);
    }
    assert!(!ecm.codes[idx].active);
}

/// H13/H14: `parse_codes` safely rejects malformed codes, multi-byte UTF-8, trailing
/// tokens, `injector_open 0` / `injector_open 9`, and `low sup1`.
#[test]
fn parse_codes_rejects_malformed_inputs_and_out_of_range_injectors() {
    let wrap = |code: &str, cond: &str| {
        format!(
            "[[code]]\ndtc = 100\ncode = \"{code}\"\nlamp = \"amber\"\ntext = \"t\"\ncondition = \"{cond}\"\n"
        )
    };
    let m = |_: Condition| Ok(0.5);
    for (code, cond) in [
        (" 3", "low ect"),
        ("é 3", "low ect"),
        ("p110 3", "map_idle extra"),
        ("p110 3", "low ect extra"),
        ("s001 5", "injector_open 0"),
        ("s009 5", "injector_open 9"),
        ("p110 4", "low sup1"),
    ] {
        assert!(
            parse_codes(&wrap(code, cond), &m).is_err(),
            "expected Err for code={code:?} cond={cond:?}"
        );
    }
}

/// `Can2` clamps `x_egr` to `[0, 1]`, schedules on exact integer nanoseconds with zero
/// drift over 100,000 ticks, and clears `egr_actuator_fault` when `egr_lost` trips.
#[test]
fn can2_clamps_x_egr_has_zero_schedule_drift_and_clears_actuator_fault_on_loss() {
    let start = EcmCommands {
        q_kg: 80.0e-6,
        eot_k: 370.0,
        icp_pa: 20.0e6,
        x_egr: 1.5, // out of [0, 1] -> clamped
    };
    let mut c =
        Can2::new((0.01, 0.01, 0.1), (1.0, 1.0, 1.0), 850.0, start).with_egr_monitor(0.1, 0.05);
    assert_eq!(c.egr_drive(0.0), 1.0);

    // Negative / >1 x_egr commands clamp cleanly to [0, 1].
    let cmd_hi = EcmCommands {
        x_egr: 2.5,
        ..start
    };
    c.tick(0.0, &cmd_hi, 0.2);
    assert!((c.egr_drive(0.0) - 1.0).abs() < 1e-6);

    // Trigger egr_actuator_fault (valve at 0.2 while drive is 1.0 for > 0.05 s).
    for k in 1..100 {
        c.tick(f64::from(k) * 1e-3, &cmd_hi, 0.2);
    }
    assert!(c.view().egr_actuator_fault);

    // Now silence EGR module -> after 1 s timeout, egr_lost clears egr_actuator_fault!
    c.set_fault(Can2Fault::EgrModuleSilent, true);
    for k in 100..1200 {
        c.tick(f64::from(k) * 1e-3, &cmd_hi, 0.2);
    }
    assert!(c.view().egr_lost);
    assert_eq!(c.view().egr_position, 1.0);
    assert!(
        !c.view().egr_actuator_fault,
        "egr_lost must clear stale egr_actuator_fault"
    );

    // Integer-tick scheduling: 100,000 ticks (100 s) with 10 ms period fires on exact
    // 10 ms boundaries with zero drift (last frame at exact 99.99 s = 99_990_000_000 ns).
    let mut c2 = Can2::new((0.01, 0.01, 0.1), (1.0, 1.0, 1.0), 850.0, start);
    let mut cmd_frames = 0usize;
    for k in 0..100_000u64 {
        c2.tick(k as f64 * 1e-3, &start, 0.5);
        if c2
            .frames
            .iter()
            .any(|(_, f)| ((f.id >> 8) & 0xFFFF) == 0xFF01)
        {
            assert_eq!(k % 10, 0, "drift detected at tick {k}");
            cmd_frames += 1;
        }
    }
    assert_eq!(cmd_frames, 10_000);
}

/// `Can2::with_bit_rate` serializes back-to-back frames emitted on the same tick using
/// `esim_j1939::frame_bits` and the configured `can2_bit_rate_per_s`.
#[test]
fn can2_bit_rate_serializes_frame_timestamps() {
    let spec = load_spec();
    let start = EcmCommands {
        q_kg: 80.0e-6,
        eot_k: 370.0,
        icp_pa: 20.0e6,
        x_egr: 0.3,
    };
    let mut c_250k = Can2::new(
        (spec.can2.1, spec.can2.2, spec.can2.3),
        spec.timeouts_s,
        spec.rho_fuel,
        start,
    )
    .with_bit_rate(spec.can2.0);
    c_250k.tick(0.0, &start, 0.3);
    assert_eq!(c_250k.frames.len(), 4);
    for w in c_250k.frames.windows(2) {
        assert!(
            w[1].0 > w[0].0,
            "frames on the same tick must serialize strictly in time: {:?} vs {:?}",
            w[0].0,
            w[1].0
        );
    }

    // Doubling bit rate halves total serialization time across the 4 simultaneous frames.
    let mut c_500k = Can2::new(
        (spec.can2.1, spec.can2.2, spec.can2.3),
        spec.timeouts_s,
        spec.rho_fuel,
        start,
    )
    .with_bit_rate(2.0 * spec.can2.0);
    c_500k.tick(0.0, &start, 0.3);
    assert_eq!(c_500k.frames.len(), 4);
    let t_250 = c_250k.frames[3].0 as f64;
    let t_500 = c_500k.frames[3].0 as f64;
    assert!(
        (t_250 / t_500 - 2.0).abs() < 1e-3,
        "expected 2x frame time ratio, got {t_250} / {t_500}"
    );
}

proptest! {
    /// H11: `Ecm::force`/`suppress` return `bool`, forcing wins over suppression and
    /// `!enable`, and `!enable && !forced` freezes timers.
    #[test]
    fn navistar_force_suppress_enable_parity(
        actions in prop::collection::vec((any::<bool>(), any::<bool>()), 1..40),
    ) {
        let mut spec = load_spec();
        spec.heal_s = 0.002;
        for c in &mut spec.codes {
            if c.cond == Condition::OilWarning {
                c.mature_s = 0.002;
            }
        }
        let idx = spec
            .codes
            .iter()
            .position(|c| c.cond == Condition::OilWarning)
            .unwrap();
        let def_id = spec.codes[idx].ident;
        let def_fmi = spec.codes[idx].fmi;
        // Unknown code returns false.
        let mut ecm = Ecm::new(spec.clone(), 0.0, 0.0, (0.5, 0.0, 0.5), 0.0);
        prop_assert!(!ecm.force(Ident::Pid(255), 31, true));
        prop_assert!(!ecm.suppress(Ident::Pid(255), 31, true));

        let inp = nominal_inputs(&spec, 15.0e6, 0.0);
        let view = EcmView::default();
        // While omega == 0, OilWarning has enable == running == false.
        for (k, (forced, suppressed)) in actions.into_iter().enumerate() {
            prop_assert!(ecm.force(def_id, def_fmi, forced));
            prop_assert!(ecm.suppress(def_id, def_fmi, suppressed));
            let prev = ecm.codes[idx];
            ecm.step(k as u64, &inp, Demand::Pedal(0.0), &view);
            let cur = ecm.codes[idx];
            if !forced {
                prop_assert_eq!(cur.active, prev.active);
                prop_assert_eq!(cur.pending, prev.pending);
                prop_assert_eq!(cur.t_on, prev.t_on);
                prop_assert_eq!(cur.t_off, prev.t_off);
            } else if prev.active {
                prop_assert!(cur.active);
                prop_assert_eq!(cur.t_off, 0);
            } else {
                prop_assert!(cur.active || cur.t_on > prev.t_on);
            }
        }
    }

    #[test]
    fn pressure_line_always_non_negative_and_finite(
        v in prop_oneof![-10.0f64..10.0, Just(0.0), Just(f64::NAN), Just(f64::INFINITY)],
    ) {
        let line = PressureLine {
            p_pa: [100.0e3, 400.0e3],
            v: [0.5, 4.5],
        };
        let p = line.pressure(v);
        prop_assert!(p.is_finite() && p >= 0.0);
    }

    #[test]
    fn parse_codes_never_panics_on_arbitrary_utf8(s in "\\PC{0,64}") {
        let m = |_: Condition| Ok(0.5);
        let _ = parse_codes(&s, &m);
    }
}
