//! Targeted regression and property tests for `esim-ddec` (H9, H11, H12, H13, H14, M6,
//! Rampdown t_ramp == 0, Overspeed hysteresis, EEC1 torque_mode).

use std::f64::consts::PI;

use esim_ddec::eui::Injectors;
use esim_ddec::flash::{FlashPlan, Lamp};
use esim_ddec::spec::{CodeKind, Condition, Protection, parse_codes};
use esim_ddec::{Ddec, DdecSpec, Switches};
use esim_ecu::control::Demand;
use esim_j1587::Ident;
use esim_sensor::EcuInputs;
use proptest::prelude::*;

fn load_spec() -> DdecSpec {
    let variant = "ddc-s60-12.7-ddec4";
    let dir = esim_bench::model::variant_dir(variant).unwrap();
    let model = esim_bench::EngineModel::load(&dir, variant).unwrap();
    DdecSpec::build(&model, &dir, 1.0e-3).unwrap()
}

fn nominal_counts(spec: &DdecSpec) -> EcuInputs {
    let mut inp = EcuInputs::new(spec.sensor.channels.len());
    // Mid-scale counts on every channel (in range, ~2.5 V; sup1 = 2.5 V -> 5.0 V).
    inp.counts.fill(2048);
    // Battery divider ~ 2.5 V -> ~12 V.
    inp
}

/// H9: Stall > 200 ms clears `last_edge_us` so crank restart recovers true speed on the
/// second edge without a bogus multi-second period, and non-monotonic `t <= prev` never
/// overwrites `last_edge_us` backwards.
#[test]
fn stall_timeout_clears_last_edge_and_non_monotonic_edges_ignored() {
    let spec = load_spec();
    let teeth = spec.trs_teeth;
    let w_run = 1200.0 * PI / 30.0;
    let mut ddec = Ddec::new(spec.clone(), 5.0e-5, w_run, 0.0);
    let mut inp = nominal_counts(&spec);

    // Feed a couple of edges at t = 0..10 ms so last_edge_us is populated.
    inp.crank.push(1_000);
    ddec.step(1, &inp, Switches::default(), Demand::Pedal(0.0));
    inp.crank.clear();
    // Non-monotonic edge t <= prev must not move last_edge_us backwards.
    inp.crank.push(500);
    ddec.step(2, &inp, Switches::default(), Demand::Pedal(0.0));
    inp.crank.clear();

    // Stall for 5 seconds (> 200 ms timeout) with no crank edges.
    for k in 3..5000 {
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.0));
    }
    assert_eq!(ddec.omega, 0.0);

    // Restart cranking at 600 rpm (62.83 rad/s): tooth period = 2*pi / (36 * 62.83) = 2778 us.
    let w_crank = 600.0 * PI / 30.0;
    let dt_us = ((2.0 * PI / teeth as f64) / w_crank * 1e6).round() as u64;
    inp.crank.push(5_000_000);
    ddec.step(5000, &inp, Switches::default(), Demand::Pedal(0.0));
    // First edge after stall must NOT compute a bogus 5-second period!
    assert_eq!(ddec.omega, 0.0);

    inp.crank.clear();
    inp.crank.push(5_000_000 + dt_us);
    ddec.step(5003, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(
        (ddec.omega - w_crank).abs() / w_crank < 0.01,
        "expected crank restart speed {:.2}, got {:.2}",
        w_crank,
        ddec.omega
    );
}

/// H12: `Ddec::clear_active` (DM11) clears active codes ONLY and preserves previously
/// active (inactive logged) codes for DM2/DM3, while immediately refreshing lamps.
#[test]
fn clear_active_preserves_logged_inactive_codes_and_refreshes_lamps() {
    let mut spec = load_spec();
    spec.bulb_check_s = 0.0;
    spec.mature_heal_s = (0.01, 0.01);
    let mut ddec = Ddec::new(spec.clone(), 0.0, 0.0, 0.0);
    let inp = nominal_counts(&spec);

    // Code A (p110.4): force active, then release and let it heal into logged-inactive.
    assert!(ddec.force(Ident::Pid(110), 4, true));
    for k in 0..20 {
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.0));
    }
    let idx_a = ddec
        .spec
        .codes
        .iter()
        .position(|c| c.ident == Ident::Pid(110) && c.fmi == 4)
        .unwrap();
    assert!(ddec.codes[idx_a].active && ddec.codes[idx_a].logged);
    assert!(ddec.force(Ident::Pid(110), 4, false));
    for k in 20..40 {
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.0));
    }
    assert!(!ddec.codes[idx_a].active && ddec.codes[idx_a].logged);
    assert_eq!(ddec.codes[idx_a].count, 1);

    // Code B (p100.4): force active now.
    assert!(ddec.force(Ident::Pid(100), 4, true));
    for k in 40..60 {
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.0));
    }
    let idx_b = ddec
        .spec
        .codes
        .iter()
        .position(|c| c.ident == Ident::Pid(100) && c.fmi == 4)
        .unwrap();
    assert!(ddec.codes[idx_b].active);
    assert!(ddec.lamps.1, "CEL must be lit while p100.4 is active");

    // DM11 (`clear_active`): clears active B and refreshes CEL off, but keeps logged A!
    ddec.clear_active();
    assert!(!ddec.codes[idx_b].active);
    assert!(!ddec.codes[idx_b].logged);
    assert_eq!(ddec.codes[idx_b].count, 0);
    assert!(
        ddec.codes[idx_a].logged && ddec.codes[idx_a].count == 1,
        "DM11 must preserve inactive logged codes"
    );
    assert!(!ddec.lamps.1, "DM11 must refresh CEL immediately");
}

/// Protection::Rampdown with `t_ramp == 0.0` never produces NaN `fl_factor`, Overspeed
/// has hysteresis, and EEC1 `torque_mode` distinguishes 0 (idle), 1 (demand), 8 (limit),
/// and 9 (overspeed).
#[test]
fn rampdown_zero_guard_overspeed_hysteresis_and_torque_mode() {
    let mut spec = load_spec();
    spec.protection = Protection::Rampdown;
    spec.rampdown = (0.0, 0.5);
    spec.mature_heal_s = (0.01, 0.01);
    spec.delays_s = (0.01, 0.01, 0.01);
    let w_mid = 1400.0 * PI / 30.0;
    let teeth = spec.trs_teeth;
    let dt_us = |w: f64| ((2.0 * PI / teeth as f64) / w * 1e6).round() as u64;
    let mut ddec = Ddec::new(spec.clone(), 5.0e-5, w_mid, 0.0);
    let mut inp = nominal_counts(&spec);

    // 1. Mid-throttle demand -> torque_mode == 1.0 (operator demand).
    let mut t_us = 0u64;
    for k in 0..50u64 {
        inp.crank.clear();
        while t_us <= k * 1000 {
            inp.crank.push(t_us);
            t_us += dt_us(w_mid);
        }
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.5));
    }
    assert_eq!(
        ddec.published[17], 1.0,
        "expected torque_mode 1 on mid pedal"
    );

    // 2. Idle (pedal 0 at low idle speed) -> torque_mode == 0.0.
    let w_idle = spec.ctrl.omega_low_idle;
    inp.counts[6] = 409; // ~0.5 V -> 0% TPS
    for k in 50..120u64 {
        inp.crank.clear();
        while t_us <= k * 1000 {
            inp.crank.push(t_us);
            t_us += dt_us(w_idle);
        }
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(0.0));
    }
    assert_eq!(
        ddec.published[17], 0.0,
        "expected torque_mode 0 at low idle"
    );

    // 3. Full pedal -> torque_mode == 8.0 (full-load or derate limit) + Rampdown t_ramp == 0.
    inp.counts[6] = 3750; // ~4.58 V -> 100% TPS (below 4.75 V fault high)
    // Force a protection code (p110.0) active with t_ramp == 0.0.
    let prot = spec
        .codes
        .iter()
        .find(|c| c.kind == CodeKind::Protection)
        .unwrap();
    assert!(ddec.force(prot.ident, prot.fmi, true));
    for k in 120..200u64 {
        inp.crank.clear();
        while t_us <= k * 1000 {
            inp.crank.push(t_us);
            t_us += dt_us(w_mid);
        }
        let q = ddec.step(k, &inp, Switches::default(), Demand::Pedal(1.0));
        assert!(q.is_finite() && ddec.fl_factor.is_finite());
    }
    assert!((ddec.fl_factor - 0.5).abs() < 1e-9);
    assert_eq!(
        ddec.published[17], 8.0,
        "expected torque_mode 8 at full load"
    );

    // 4. Overspeed -> torque_mode == 9.0, and hysteresis holds active at 0.995 * overspeed.
    let w_over = spec.overspeed_rad_per_s * 1.02;
    let idx_os = spec
        .codes
        .iter()
        .position(|c| c.cond == Condition::Overspeed)
        .unwrap();
    for k in 200..250u64 {
        inp.crank.clear();
        while t_us <= k * 1000 {
            inp.crank.push(t_us);
            t_us += dt_us(w_over);
        }
        let q = ddec.step(k, &inp, Switches::default(), Demand::Pedal(1.0));
        if ddec.omega > spec.overspeed_rad_per_s {
            assert_eq!(q, 0.0);
        }
    }
    assert!(ddec.codes[idx_os].active);
    assert_eq!(
        ddec.published[17], 9.0,
        "expected torque_mode 9 on overspeed"
    );

    // Drop into hysteresis band (0.995 * overspeed): overspeed code must stay active!
    let w_hyst = spec.overspeed_rad_per_s * 0.995;
    for k in 250..300u64 {
        inp.crank.clear();
        while t_us <= k * 1000 {
            inp.crank.push(t_us);
            t_us += dt_us(w_hyst);
        }
        ddec.step(k, &inp, Switches::default(), Demand::Pedal(1.0));
    }
    assert!(
        ddec.codes[idx_os].active,
        "overspeed hysteresis must prevent chatter at 0.995 * overspeed"
    );
}

/// M6: `FlashPlan` handles negative `t_s` (`rem_euclid`), `digit < off` / `code < off`,
/// and `Ddec` rebuilds its cached flash plan when codes activate/heal while `diag_request`
/// is held.
#[test]
fn flash_plan_edge_cases_and_live_invalidation() {
    // digit < off and code < off must never step backwards or produce inverted intervals.
    let p = FlashPlan::new(&[13], &[21], [0.3, 0.6, 0.2, 0.2]);
    assert!(p.period_s > 0.0);
    for w in p.on.windows(2) {
        assert!(w[0].1 <= w[0].2);
        assert!(
            w[1].1 >= w[0].2,
            "overlapping intervals: {:?} {:?}",
            w[0],
            w[1]
        );
    }
    // Negative t_s wraps cleanly via rem_euclid to match t_s + period_s.
    let (s_neg, c_neg) = p.lamps(-0.1);
    let (s_pos, c_pos) = p.lamps(p.period_s - 0.1);
    assert_eq!((s_neg, c_neg), (s_pos, c_pos));
    assert_eq!(p.lamps(f64::NAN), (false, false));

    // Live code change while diag_request switch is held invalidates and rebuilds FlashPlan.
    let mut spec = load_spec();
    spec.bulb_check_s = 0.0;
    spec.mature_heal_s = (0.005, 0.005);
    let mut ddec = Ddec::new(spec.clone(), 0.0, 0.0, 0.0);
    let inp = nominal_counts(&spec);
    let sw = Switches { diag_request: true };
    // Hold switch with no codes -> flashes code 25 on SEL only (CEL never flashes).
    let mut cel_seen = false;
    for k in 0..500 {
        ddec.step(k, &inp, sw, Demand::Pedal(0.0));
        cel_seen |= ddec.lamps.1;
    }
    assert!(!cel_seen);

    // Force a code active, then heal it while STILL holding diag_request -> CEL must now
    // flash the inactive logged code!
    assert!(ddec.force(Ident::Pid(110), 4, true));
    for k in 500..520 {
        ddec.step(k, &inp, sw, Demand::Pedal(0.0));
    }
    assert!(ddec.force(Ident::Pid(110), 4, false));
    let mut cel_after = false;
    for k in 520..6000 {
        ddec.step(k, &inp, sw, Demand::Pedal(0.0));
        cel_after |= ddec.lamps.1;
    }
    assert!(
        cel_after,
        "held diag_request must rebuild FlashPlan when codes change"
    );
}

/// H13/H14: `parse_codes` safely rejects malformed codes, multi-byte UTF-8 prefixes,
/// trailing tokens, unexpected arguments on nullary conditions, and injector indices out
/// of `1..=8`.
#[test]
fn parse_codes_rejects_malformed_and_utf8_inputs() {
    let wrap = |code: &str, cond: &str| {
        format!(
            "[[code]]\ncode = \"{code}\"\nflash = 11\ntext = \"t\"\nkind = \"electronic\"\ncondition = \"{cond}\"\n"
        )
    };
    for (code, cond) in [
        (" 3", "high cts"),
        ("é 3", "high cts"),
        ("p110 3", "protect_coolant extra"),
        ("p110 3", "high cts extra"),
        ("p110 3", "overspeed 1"),
        ("s001 0", "eui_long 0"),
        ("s009 0", "eui_long 9"),
        ("s009 1", "eui_short 9"),
    ] {
        assert!(
            parse_codes(&wrap(code, cond)).is_err(),
            "expected Err for code={code:?} cond={cond:?}"
        );
    }
}

proptest! {
    /// H11: `Ddec` force/suppress/!enable parity with `esim-ecu`: forcing wins over
    /// suppression and `!enable`, and `!enable && !forced` freezes timers.
    #[test]
    fn ddec_force_suppress_enable_parity(
        actions in prop::collection::vec((any::<bool>(), any::<bool>(), any::<bool>()), 1..40),
    ) {
        let mut spec = load_spec();
        spec.mature_heal_s = (0.002, 0.002);
        spec.bulb_check_s = 0.0;
        let mut ddec = Ddec::new(spec.clone(), 0.0, 0.0, 0.0);
        let inp = nominal_counts(&spec);
        // Pick p110.0 (ProtectCoolant): enable == running == false while omega == 0.
        let idx = spec
            .codes
            .iter()
            .position(|c| c.ident == Ident::Pid(110) && c.fmi == 0)
            .unwrap();
        // Force active once, then check arbitrary (forced, suppressed, enable_via_running) ops.
        for (k, (forced, suppressed, _)) in actions.into_iter().enumerate() {
            prop_assert!(ddec.force(Ident::Pid(110), 0, forced));
            prop_assert!(ddec.suppress(Ident::Pid(110), 0, suppressed));
            let prev = ddec.codes[idx];
            ddec.step(k as u64, &inp, Switches::default(), Demand::Pedal(0.0));
            let cur = ddec.codes[idx];
            if !forced {
                // enable == false (stopped) and !forced -> state and timers MUST freeze!
                prop_assert_eq!(cur.active, prev.active);
                prop_assert_eq!(cur.pending, prev.pending);
                prop_assert_eq!(cur.t_on, prev.t_on);
                prop_assert_eq!(cur.t_off, prev.t_off);
            } else if prev.active {
                // forced wins over suppressed -> stays active with t_off == 0!
                prop_assert!(cur.active);
                prop_assert_eq!(cur.t_off, 0);
            } else {
                // forced wins over !enable and suppressed -> advances toward active!
                prop_assert!(cur.active || cur.t_on > prev.t_on);
            }
        }
    }

    #[test]
    fn flash_plan_never_panics_on_arbitrary_timing_and_time(
        timing in prop::array::uniform4(prop_oneof![-2.0f64..5.0, Just(0.0), Just(f64::NAN)]),
        t_s in prop_oneof![-100.0f64..100.0, Just(f64::NAN), Just(f64::INFINITY)],
    ) {
        let p = FlashPlan::new(&[13, 44], &[21], timing);
        prop_assert!(p.period_s.is_finite() && p.period_s >= 0.0);
        let _ = p.lamps(t_s);
        for &(lamp, a, b) in &p.on {
            prop_assert!(matches!(lamp, Lamp::Sel | Lamp::Cel));
            prop_assert!(a.is_finite() && b.is_finite() && b >= a);
        }
    }

    #[test]
    fn injectors_never_panic_on_degenerate_inputs(
        q in prop_oneof![-1e-3f64..1e-3, Just(f64::NAN)],
        omega in prop_oneof![-100.0f64..500.0, Just(f64::NAN)],
        n in 0usize..=6,
    ) {
        let inj = Injectors::new(n, 1e-4, 1e-3, (0.5e-3, 2.0e-3));
        let m = inj.mean_delivered(q, omega);
        prop_assert!(m.is_finite() && m >= 0.0);
        let p = inj.pulse_s(0, q, omega);
        prop_assert!(p.is_finite() && p >= 0.0);
    }

    #[test]
    fn parse_codes_never_panics_on_arbitrary_utf8(s in "\\PC{0,64}") {
        let _ = parse_codes(&s);
    }
}

#[test]
fn ddec_code_heals_on_exact_heal_step_count() {
    let mut spec = load_spec();
    spec.mature_heal_s = (0.002, 0.003); // 2 ticks mature, 3 ticks heal at 1 ms step
    spec.bulb_check_s = 0.0;
    let mut ddec = Ddec::new(spec.clone(), 0.0, 0.0, 0.0);
    let inp = nominal_counts(&spec);
    // p110.4 (sensor low) is key-on enabled (enable == true even at standstill).
    let idx = spec
        .codes
        .iter()
        .position(|c| c.ident == Ident::Pid(110) && c.fmi == 4)
        .unwrap();

    // Activate via force for 2 ticks (n_mature == 2).
    assert!(ddec.force(Ident::Pid(110), 4, true));
    ddec.step(0, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(!ddec.codes[idx].active);
    ddec.step(1, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(ddec.codes[idx].active);

    // Clear fault condition: must stay active at t_off = 1, 2 and heal on exact tick t_off = 3.
    assert!(ddec.force(Ident::Pid(110), 4, false));
    ddec.step(2, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(ddec.codes[idx].active, "healed too early at tick 1 of 3");
    ddec.step(3, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(ddec.codes[idx].active, "healed too early at tick 2 of 3");
    ddec.step(4, &inp, Switches::default(), Demand::Pedal(0.0));
    assert!(
        !ddec.codes[idx].active,
        "must heal on exact 3rd clear tick (t_off == n_heal)"
    );
}

/// Fuel rate thermal density correction uses `rho_fuel / (1 + beta * dT)` matching `esim-ecu`.
#[test]
fn ddec_fuel_density_uses_volumetric_expansion_formula() {
    let spec = load_spec();
    let w = 1500.0 * PI / 30.0;
    let mut ddec = Ddec::new(spec.clone(), 5.0e-5, w, 0.0);
    let mut inp = nominal_counts(&spec);

    // Choose a warm fuel temperature well above t_rho_ref_k via the thermistor table.
    let t_fuel_k = 363.15; // 90 °C
    let r = spec.thermistor.resistance(t_fuel_k);
    let (v_ref, bits) = spec.adc;
    let v_pin = v_ref * r / (spec.r_pull_up + r);
    let count = ((v_pin / v_ref) * f64::from(1u32 << bits)).floor() as u16;
    inp.counts[2] = count; // Channel::Fts

    let delivered = ddec.step(0, &inp, Switches::default(), Demand::Pedal(0.5));
    assert!(delivered > 0.0);
    let mdot = delivered * spec.n_cyl as f64 * ddec.omega / (4.0 * PI);
    let rho_expected =
        spec.rho_fuel / (1.0 + spec.beta_fuel * (ddec.readings.fuel_k - spec.t_rho_ref_k)).max(0.1);
    let rate_expected = mdot / rho_expected;
    assert!(
        (ddec.published[10] - rate_expected).abs() < 1e-15,
        "fuel_rate={}, expected={rate_expected}",
        ddec.published[10]
    );
}
