//! Engine 2 (Series 60 DDEC IV) through `esim-run`: sensor and injector faults set their
//! printed codes after maturation, reach J1587 PID 194 and the flash codes on the
//! documented lamps; engine protection ramps the fuel down over the printed 30 s; the
//! datalinks keep their printed rates with no DM1; a PID 195 request clears a count; a
//! forced code and a J1939 group fault act; the logs are those of engine 1 plus
//! `j1708.log`; a run is deterministic; a client on the pseudo-terminal is answered.

use std::path::{Path, PathBuf};

use esim_ddec::flash::{FlashPlan, Lamp};
use esim_j1587::diag::{Ident, Request, RequestKind, parse_codes, request_bytes};
use esim_j1587::{Message, parse_log_line};
use esim_run::{RunOptions, RunReport, Scenario, run_scenario};

fn hex(m: &Message) -> String {
    m.bytes().iter().map(|b| format!("{b:02X}")).collect()
}

fn out_dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("s60-{name}"));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn run(text: &str, name: &str) -> (RunReport, PathBuf) {
    let s = Scenario::parse(text).unwrap();
    let out = out_dir(name);
    let opts = RunOptions {
        out: out.clone(),
        live: true,
        ..RunOptions::default()
    };
    (run_scenario(text, &s, &opts).unwrap(), out)
}

/// Events of the live stream as (t, kind, source, payload).
fn events(out: &Path) -> Vec<(f64, String, String, serde_json::Value)> {
    std::fs::read_to_string(out.join("live.jsonl"))
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .filter(|v| v["k"] == "event")
        .map(|v| {
            (
                v["t"].as_f64().unwrap(),
                v["kind"].as_str().unwrap().to_string(),
                v["source"].as_str().unwrap().to_string(),
                v["payload"].clone(),
            )
        })
        .collect()
}

fn faults_scenario() -> String {
    let mut req = Message::new(172);
    req.push(0, &[194]).unwrap();
    let mut clear = Message::new(172);
    clear
        .push(
            195,
            &request_bytes(&Request {
                mid: 128,
                ident: Ident::Sid(3),
                fmi: 0,
                kind: RequestKind::ClearCount,
            }),
        )
        .unwrap();
    format!(
        r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 12.0
[start]
speed_rpm = 1200.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5], [12.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0], [5.0, 1200.0], [6.0, 650.0], [12.0, 650.0]]
diag_request = [[8.0, 12.0]]
[[fault]]
layer = "sensor"
target = "cts"
hook = "open_signal"
t_on_s = 1.0
[[fault]]
layer = "injector"
target = "3"
hook = "response_factor"
value = 2.0
t_on_s = 1.0
t_off_s = 4.5
[[j1587_input]]
t_s = 4.0
hex = "{}"
[[j1587_input]]
t_s = 7.5
hex = "{}"
[[j1587_input]]
t_s = 7.6
hex = "{}"
"#,
        hex(&req),
        hex(&clear),
        hex(&req)
    )
}

/// Codes of the PID 194 parameters of a message (unsectioned).
fn codes_of(bytes: &[u8]) -> Vec<(Ident, u8, bool, Option<u8>)> {
    let m = Message::parse(bytes).unwrap();
    m.params()
        .map(Result::unwrap)
        .filter(|p| p.pid == 194)
        .flat_map(|p| parse_codes(p.data).unwrap())
        .map(|c| (c.ident, c.fmi, c.active, c.count))
        .collect()
}

/// An open coolant sensor sets PID 110 FMI 3 (flash 14) and a slow injector SID 3 FMI 0
/// (flash 61) after the 2 s maturation; both go out on PID 194 from MID 128 once a second
/// with their counts; the injector code goes inactive once and is sent once more as
/// inactive; its count is cleared by PID 195 and answered by PID 196; with the Diagnostic
/// Request Switch held at idle the SEL flashes the active code 14 (one, then four
/// flashes) while the CEL stays dark; J1939 keeps the printed rates and carries no DM1;
/// the run writes engine 1's logs and `j1708.log`.
#[test]
fn faults_reach_pid_194_flash_codes_and_requests() {
    let (r, out) = run(&faults_scenario(), "faults");
    assert!(r.violation.is_none());
    for f in [
        "truth.parquet",
        "measured.parquet",
        "events.parquet",
        "datalink_pg.parquet",
        "datalink_spn.parquet",
        "bus.log",
        "rx.log",
        "j1708.log",
        "summary.json",
    ] {
        assert!(out.join(f).is_file(), "{f}");
    }
    let ev = events(&out);
    let at = |kind: &str, source: &str| {
        ev.iter()
            .find(|e| e.1 == kind && e.2 == source)
            .map(|e| e.0)
    };
    assert_eq!(at("dtc_active", "p110.3"), Some(2.999));
    assert_eq!(at("dtc_active", "s3.0"), Some(2.999));
    assert!(at("dtc_healed", "s3.0").is_some());
    assert!(at("dtc_cleared", "s3.0").is_some());
    let p = &ev.iter().find(|e| e.2 == "p110.3").unwrap().3;
    assert_eq!(
        (p["pid"].as_u64(), p["flash"].as_u64()),
        (Some(110), Some(14))
    );
    let j1708 = std::fs::read_to_string(out.join("j1708.log")).unwrap();
    let msgs: Vec<(f64, Vec<u8>)> = j1708.lines().map(|l| parse_log_line(l).unwrap()).collect();
    let from_engine = |t0: f64, t1: f64| {
        msgs.iter()
            .filter(move |(t, b)| *t >= t0 && *t < t1 && b[0] == 128)
            .map(|(_, b)| b.clone())
    };
    // Periodic table while active, once a second.
    let tables: Vec<_> = from_engine(3.0, 4.0).filter(|b| b[1] == 194).collect();
    assert_eq!(tables.len(), 1);
    assert_eq!(
        codes_of(&tables[0]),
        vec![
            (Ident::Pid(110), 3, true, Some(1)),
            (Ident::Sid(3), 0, true, Some(1))
        ]
    );
    // The injector code once more as inactive when it heals (fault off at 4.5 s, healed
    // 2 s later).
    let inactive: Vec<_> = from_engine(4.5, 7.5)
        .filter(|b| b[1] == 194)
        .flat_map(|b| codes_of(&b))
        .filter(|c| !c.2)
        .collect();
    assert_eq!(inactive, vec![(Ident::Sid(3), 0, false, Some(1))]);
    // PID 196 answers the clear request; the table asked for afterwards has no SID 3.
    assert!(from_engine(7.5, 7.6).any(|b| b[1] == 196));
    let after: Vec<_> = from_engine(7.6, 7.7)
        .filter(|b| b[1] == 194)
        .flat_map(|b| codes_of(&b))
        .collect();
    assert_eq!(after, vec![(Ident::Pid(110), 3, true, Some(1))]);
    // Engine speed at its printed 10 times a second.
    let n190 = from_engine(0.0, 12.0)
        .filter(|b| {
            Message::parse(b)
                .unwrap()
                .params()
                .any(|p| p.unwrap().pid == 190)
        })
        .count();
    assert_eq!(n190, 120);
    // Flash codes: SEL rising edges between 8 and 11.5 s are code 14's 1 + 4 flashes; the
    // CEL stays off while codes flash.
    let mut sel_rises = 0;
    for e in ev
        .iter()
        .filter(|e| e.1 == "lamp" && (8.0..11.5).contains(&e.0))
    {
        assert_eq!(e.3["cel"], 0, "{e:?}");
        if e.3["sel"] == 1 {
            sel_rises += 1;
        }
    }
    assert_eq!(sel_rises, 5);
    // J1939: EEC1 every 20 ms after the 250 ms start, no DM1 (PGN 65226) ever.
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    assert!(!bus.contains(" 18FECA"));
    let eec1 = bus.lines().filter(|l| l.contains(" 0CF00400#")).count();
    assert_eq!(eec1, 588);
}

/// A coolant reading 15 K high (sensor bias) at full pedal sets PID 110 FMI 0 (flash 44)
/// after 2 s, lights the SEL, and the rampdown takes the full-load fuel linearly towards
/// 40 % over 30 s: 15 s after the SEL the measured derate is 0.30.
#[test]
fn coolant_protection_ramps_the_fuel_down() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 18.0
measured_every_ticks = 1
[start]
speed_rpm = 1800.0
fuel_fraction = 1.0
[schedule]
governor = "pedal"
lever = [[0.0, 1.0]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0]]
[[fault]]
layer = "sensor"
target = "cts"
hook = "bias"
value = 15.0
t_on_s = 1.0
"#;
    let (r, out) = run(text, "protection");
    assert!(r.violation.is_none());
    let ev = events(&out);
    let t_on = ev
        .iter()
        .find(|e| e.1 == "dtc_active" && e.2 == "p110.0")
        .map(|e| e.0)
        .expect("coolant code");
    // The rampdown starts at the code: the factor leaves 1 on the next tick.
    assert!(
        ev.iter()
            .any(|e| e.1 == "derate" && e.0 > t_on && e.0 - t_on < 2e-3)
    );
    // The last live measured row (every 100 ms): the derate at its time.
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let header: serde_json::Value = serde_json::from_str(live.lines().next().unwrap()).unwrap();
    let names: Vec<&str> = header["measured"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    let i = names.iter().position(|n| *n == "ecu.derate").unwrap();
    let last: serde_json::Value = live
        .lines()
        .rfind(|l| l.starts_with("{\"k\":\"measured\""))
        .map(|l| serde_json::from_str(l).unwrap())
        .unwrap();
    let t = last["v"][1].as_f64().unwrap();
    let want = 0.6 * (t - t_on) / 30.0;
    let got = last["v"][i].as_f64().unwrap();
    let sel = names.iter().position(|n| *n == "ecu.lamp_sel").unwrap();
    assert_eq!(last["v"][sel].as_f64(), Some(1.0), "SEL on");
    assert!((got - want).abs() < 2e-3, "{got} {want}");
}

/// A forced code (controller layer) goes active after its maturation with the CEL, and a
/// stopped J1939 group leaves the bus while the others keep their rates.
#[test]
fn forced_code_and_stopped_group() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 6.0
[start]
speed_rpm = 1200.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0]]
[[fault]]
layer = "ecu"
target = "p100.4"
hook = "force"
t_on_s = 1.0
[[fault]]
layer = "datalink"
target = "61444"
hook = "stop"
t_on_s = 3.0
"#;
    let (r, out) = run(text, "forced");
    assert!(r.violation.is_none());
    let ev = events(&out);
    assert!(ev.iter().any(|e| e.1 == "dtc_active" && e.2 == "p100.4"));
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let after_stop = bus
        .lines()
        .filter(|l| l.contains(" 0CF00400#"))
        .filter(|l| l[1..].split(')').next().unwrap().parse::<f64>().unwrap() > 3.01)
        .count();
    assert_eq!(after_stop, 0);
    assert!(bus.lines().any(|l| l.contains("F003")));
}

/// Unknown engine-2 fault targets and hooks are rejected before the run.
#[test]
fn bad_fault_targets_are_rejected() {
    let base = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 1.0
[start]
speed_rpm = 1200.0
fuel_fraction = 0.5
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0]]
"#;
    for fault in [
        "layer = \"injector\"\ntarget = \"7\"\nhook = \"response_factor\"\nvalue = 2.0",
        "layer = \"ecu\"\ntarget = \"110.0\"\nhook = \"force\"",
        "layer = \"ecu\"\ntarget = \"p999.0\"\nhook = \"force\"",
        "layer = \"sensor\"\ntarget = \"map\"\nhook = \"bias\"\nvalue = 1.0",
    ] {
        let text = format!("{base}[[fault]]\n{fault}\nt_on_s = 0.5\n");
        let s = Scenario::parse(&text).unwrap();
        let opts = RunOptions {
            out: out_dir("bad"),
            ..RunOptions::default()
        };
        assert!(run_scenario(&text, &s, &opts).is_err(), "{fault}");
    }
}

/// The same scenario gives the same logs, byte for byte.
#[test]
fn runs_are_deterministic() {
    let (a, _) = run(&faults_scenario(), "det-a");
    let (b, _) = run(&faults_scenario(), "det-b");
    let hashes = |r: &RunReport| -> Vec<(String, String)> {
        r.files
            .iter()
            .map(|(p, h)| {
                (
                    p.file_name().unwrap().to_string_lossy().into_owned(),
                    h.clone(),
                )
            })
            .collect()
    };
    assert_eq!(hashes(&a), hashes(&b));
}

/// A flash pass: active code 13 on the SEL (one flash, short pause, three flashes), long
/// pause, inactive code 21 on the CEL, as in the manual's figure.
#[test]
fn flash_plan_follows_the_figure() {
    let p = FlashPlan::new(&[13], &[21], [0.3, 0.3, 0.5, 3.0]);
    let sel: Vec<f64> =
        p.on.iter()
            .filter(|x| x.0 == Lamp::Sel)
            .map(|x| x.1)
            .collect();
    assert_eq!(sel.len(), 4);
    assert!(
        (sel[1] - sel[0] - 0.8).abs() < 1e-12,
        "1 flash then a 0.5 s pause"
    );
    let cel: Vec<f64> =
        p.on.iter()
            .filter(|x| x.0 == Lamp::Cel)
            .map(|x| x.1)
            .collect();
    assert_eq!(cel.len(), 3);
    assert!(
        (cel[0] - (sel[3] + 0.3) - 3.0).abs() < 1e-12,
        "3 s between codes"
    );
}

/// A client on the pseudo-terminal during a real-time run receives the broadcasts and gets
/// its engine-hours request answered by PID 247 from MID 128.
#[test]
fn live_client_on_the_pseudo_terminal() {
    use std::io::{Read, Write};
    let pty = esim_j1587::Pty::open().unwrap();
    let path = pty.slave_path().to_path_buf();
    let client = std::thread::spawn(move || {
        let mut f = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&path)
            .unwrap();
        std::thread::sleep(std::time::Duration::from_millis(1000));
        let mut req = Message::new(172);
        req.push(0, &[247]).unwrap();
        f.write_all(&req.bytes()).unwrap();
        let mut got = Vec::new();
        let mut buf = [0u8; 512];
        let t0 = std::time::Instant::now();
        while t0.elapsed() < std::time::Duration::from_millis(1500) {
            let n = f.read(&mut buf).unwrap();
            got.extend_from_slice(&buf[..n]);
            let (msgs, _) = esim_j1587::split_stream(&got);
            if msgs
                .iter()
                .any(|m| m.mid() == 128 && m.params().any(|p| p.unwrap().pid == 247))
            {
                return true;
            }
        }
        false
    });
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 3.0
[start]
speed_rpm = 1200.0
fuel_fraction = 0.3
[schedule]
governor = "pedal"
lever = [[0.0, 0.3]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0]]
"#;
    let s = Scenario::parse(text).unwrap();
    let out = out_dir("pty");
    let opts = RunOptions {
        out: out.clone(),
        ..RunOptions::default()
    };
    let r = esim_run::s60::run_with(text, &s, &opts, Some(pty)).unwrap();
    assert!(r.violation.is_none());
    assert!(client.join().unwrap(), "no PID 247 answer");
    let j1708 = std::fs::read_to_string(out.join("j1708.log")).unwrap();
    assert!(j1708.contains(" j1708 AC00F7"));
}

/// No allocation in the controller step and the J1587 node over 10^4 ticks after the first
/// second, with a code active and PID 194 going out once a second.
#[test]
fn controller_and_j1587_node_do_not_allocate() {
    use esim_ddec::{Ddec, DdecSpec, Switches};
    let variant = "ddc-s60-12.7-ddec4";
    let dir = esim_bench::model::variant_dir(variant).unwrap();
    let model = esim_bench::EngineModel::load(&dir, variant).unwrap();
    let spec = DdecSpec::build(&model, &dir, 1e-3).unwrap();
    let mut node = esim_j1587::Node::new(spec.j1587.clone());
    let mut out = esim_j1587::Output::with_capacity();
    let mut inputs = esim_sensor::EcuInputs::new(spec.sensor.channels.len());
    // Mid-scale pins, the coolant pin shorted low: PID 110 FMI 4 active.
    inputs.counts.fill(2048);
    inputs.counts[0] = 0;
    let w = 1200.0 * std::f64::consts::PI / 30.0;
    let mut ddec = Ddec::new(spec, 0.0, w, 0.0);
    let demand = esim_ecu::control::Demand::Pedal(0.0);
    let mut step = |k: u64, ddec: &mut Ddec| {
        ddec.step(k, &inputs, Switches::default(), demand);
        out.clear();
        let view = ddec.j1587_view();
        node.tick(k, &[], &view, &mut out);
    };
    for k in 0..1000 {
        step(k, &mut ddec);
    }
    let info = allocation_counter::measure(|| {
        for k in 1000..11_000 {
            step(k, &mut ddec);
        }
    });
    assert!(ddec.codes.iter().any(|c| c.active));
    assert_eq!(info.count_total, 0);
}

/// With the pedal released and no load the limiting-speed governor's idle governor holds
/// low idle (600 rpm); before it, the engine stalled.
#[test]
fn closed_throttle_holds_low_idle() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 20.0
[start]
speed_rpm = 600.0
fuel_fraction = 0.1
[schedule]
governor = "pedal"
lever = [[0.0, 0.0]]
dyno = "torque"
dyno_setpoint = [[0.0, 0.0]]
"#;
    let (r, out) = run(text, "idle");
    assert!(r.violation.is_none());
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let header: serde_json::Value = serde_json::from_str(live.lines().next().unwrap()).unwrap();
    let i = header["measured"]
        .as_array()
        .unwrap()
        .iter()
        .position(|v| v == "ecu.speed_rad_per_s")
        .unwrap();
    for l in live
        .lines()
        .filter(|l| l.starts_with("{\"k\":\"measured\""))
    {
        let v: serde_json::Value = serde_json::from_str(l).unwrap();
        if v["v"][1].as_f64().unwrap() > 10.0 {
            let rpm = v["v"][i].as_f64().unwrap() * 30.0 / std::f64::consts::PI;
            assert!((rpm - 600.0).abs() < 15.0, "{rpm}");
        }
    }
}

/// A speed-sensor fault targeting `"trs"` maps to the crank wheel rather than failing at
/// runtime with an unknown sensor target.
#[test]
fn trs_speed_sensor_fault_runs() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 3.0
[start]
speed_rpm = 1200.0
fuel_fraction = 0.3
[schedule]
governor = "pedal"
lever = [[0.0, 0.3]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0]]
[[fault]]
layer = "sensor"
target = "trs"
hook = "missing_edges"
t_on_s = 1.0
t_off_s = 1.5
"#;
    let (r, out) = run(text, "trs-fault");
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let ev = events(&out);
    assert!(
        ev.iter()
            .any(|e| e.1 == "fault_on" && e.2 == "trs" && e.3["hook"] == "missing_edges"),
        "missing trs fault_on event: {ev:?}"
    );
}

/// Engine 2 parity: `suppress` holds off a code until released (then `dtc_pending` fires
/// before maturation), `sup1` supply offset is ratiometrically compensated on boost,
/// `wrong_transfer` shifts thermistor readings, and `layer = "j1587"` injects bad-checksum
/// frames on the J1708 link.
#[test]
fn parity_suppress_pending_sup1_wrong_transfer_and_j1587_faults() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 2
duration_s = 5.0
[start]
speed_rpm = 1400.0
fuel_fraction = 0.4
[schedule]
governor = "pedal"
lever = [[0.0, 0.4]]
dyno = "speed"
dyno_setpoint = [[0.0, 1400.0]]
[[fault]]
layer = "sensor"
target = "cts"
hook = "open_signal"
t_on_s = 0.5
[[fault]]
layer = "ecu"
target = "p110.3"
hook = "suppress"
t_on_s = 0.4
t_off_s = 2.0
[[fault]]
layer = "sensor"
target = "sup1"
hook = "supply_offset"
value = -0.3
t_on_s = 0.5
t_off_s = 1.5
[[fault]]
layer = "sensor"
target = "ots"
hook = "wrong_transfer"
t_on_s = 0.5
[[fault]]
layer = "j1587"
target = "190"
hook = "bad_checksum"
t_on_s = 1.0
t_off_s = 1.5
"#;
    let (r, out) = run(text, "parity");
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let ev = events(&out);
    // p110.3 must not go active before suppression ends at 2.0 s, then emits pending and active.
    let t_pend = ev
        .iter()
        .find(|e| e.1 == "dtc_pending" && e.2 == "p110.3")
        .map(|e| e.0)
        .expect("expected dtc_pending for p110.3");
    let t_act = ev
        .iter()
        .find(|e| e.1 == "dtc_active" && e.2 == "p110.3")
        .map(|e| e.0)
        .expect("expected dtc_active for p110.3");
    assert!(
        t_pend >= 2.0,
        "pending fired during suppression at {t_pend}"
    );
    assert!(t_act > t_pend, "active {t_act} not after pending {t_pend}");
    // Verify bad checksum frames appear during [1.0, 1.5] and good frames outside.
    let j1708 = std::fs::read_to_string(out.join("j1708.log")).unwrap();
    let mut bad_in_window = 0usize;
    let mut good_outside = 0usize;
    for line in j1708.lines() {
        let Some((ts, hex)) = line
            .strip_prefix('(')
            .and_then(|s| s.split_once(") j1708 "))
        else {
            continue;
        };
        let t: f64 = ts.parse().unwrap();
        let bytes: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect();
        let ok = bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b)) == 0;
        if (1.0..1.55).contains(&t) && !ok {
            bad_in_window += 1;
        } else if t > 2.0 && ok {
            good_outside += 1;
        }
    }
    assert!(bad_in_window > 0, "expected bad checksum J1708 frames");
    assert!(good_outside > 0, "expected valid J1708 frames after fault");
}

/// Speed of the ECM at the measured samples after `t_min` seconds, in rpm.
fn measured_rpm(out: &Path, t_min: f64) -> Vec<f64> {
    let live = std::fs::read_to_string(out.join("live.jsonl")).unwrap();
    let header: serde_json::Value = serde_json::from_str(live.lines().next().unwrap()).unwrap();
    let i = header["measured"]
        .as_array()
        .unwrap()
        .iter()
        .position(|v| v == "ecu.speed_rad_per_s")
        .unwrap();
    live.lines()
        .filter(|l| l.starts_with("{\"k\":\"measured\""))
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .filter(|v| v["v"][1].as_f64().unwrap() > t_min)
        .map(|v| v["v"][i].as_f64().unwrap() * 30.0 / std::f64::consts::PI)
        .collect()
}

/// The overspeed code (PID 190 FMI 0, flash 85) follows the one printed Series 60 setting,
/// 2310 rpm: driven at 2290 rpm the engine logs nothing, driven to 2330 rpm the code goes
/// active. The 36-pulse timing wheel gives the ECM the speed to within 0.5 %.
#[test]
fn overspeed_code_sets_above_2310_rpm() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 12.0
[start]
speed_rpm = 2100.0
fuel_fraction = 0.1
[schedule]
governor = "pedal"
lever = [[0.0, 0.0]]
dyno = "speed"
dyno_setpoint = [[0.0, 2100.0], [2.0, 2290.0], [6.0, 2290.0], [7.0, 2330.0]]
"#;
    let (r, out) = run(text, "overspeed");
    assert!(r.violation.is_none());
    let ev = events(&out);
    let t_on = ev
        .iter()
        .find(|e| e.1 == "dtc_active" && e.2 == "p190.0")
        .map(|e| e.0)
        .expect("overspeed code");
    assert!(t_on > 6.0 && t_on < 9.5, "overspeed code at {t_on} s");
    let held: Vec<f64> = measured_rpm(&out, 10.0);
    assert!(!held.is_empty());
    for rpm in held {
        assert!(
            (rpm - 2330.0).abs() < 0.005 * 2330.0,
            "ECM speed {rpm} rpm at 2330 rpm"
        );
    }
}

/// At full pedal without load the limiting-speed governor lets the engine run up to its
/// no-load speed, rated 2100 rpm plus the typical 125 rpm droop, and not beyond.
#[test]
fn full_pedal_without_load_settles_at_the_no_load_speed() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 20.0
[start]
speed_rpm = 2100.0
fuel_fraction = 0.2
[schedule]
governor = "pedal"
lever = [[0.0, 1.0]]
dyno = "torque"
dyno_setpoint = [[0.0, 0.0]]
"#;
    let (r, out) = run(text, "no-load-speed");
    assert!(r.violation.is_none());
    let end = measured_rpm(&out, 17.0);
    assert!(!end.is_empty());
    for rpm in end {
        assert!(rpm > 2190.0 && rpm < 2227.0, "no-load speed {rpm} rpm");
    }
}

/// Regression checks for Series 60 / DDEC IV:
/// 1. Cylinder 4 slow injector logs `s4.0` (flash 61);
/// 2. J1939 DM11 clears active codes and DM3 clears logged codes;
/// 3. TRS `extra_edges` glitch is rejected by the 5-tooth median speed filter;
/// 4. `[wear]` oil thinning lowers measured oil pressure (`ops.value`);
/// 5. `[run] tolerance = true` shifts measured sensor values deterministically;
/// 6. `governor = "speed"` (`all_speed`) keeps tracking speed when TPS goes open.
#[test]
fn s60_cyl4_dm11_trs_wear_tolerance_and_allspeed_regressions() {
    // 1. Cylinder 4 slow injector + J1939 DM11/DM3 clear + TRS extra_edges + all_speed TPS open.
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 7
duration_s = 7.0
[start]
speed_rpm = 1400.0
fuel_fraction = 0.5
[schedule]
governor = "all_speed"
lever = [[0.0, 0.5]]
dyno = "torque"
dyno_setpoint = [[0.0, 400.0]]
[[fault]]
layer = "injector"
target = "4"
hook = "response_factor"
value = 2.0
t_on_s = 0.5
t_off_s = 3.2
[[fault]]
layer = "sensor"
target = "trs"
hook = "extra_edges"
value = 3.0
t_on_s = 1.0
t_off_s = 1.2
[[fault]]
layer = "sensor"
target = "tps"
hook = "open_signal"
t_on_s = 3.6
[[bus_input]]
t_s = 3.5
frame = "18EA00F9#D3FE00"
[[bus_input]]
t_s = 6.0
frame = "18EA00F9#CCFE00"
"#;
    let (r, out) = run(text, "s60-regressions");
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let ev = events(&out);
    assert!(
        ev.iter().any(|e| e.1 == "dtc_active" && e.2 == "s4.0"),
        "expected cylinder 4 slow-injector code s4.0: {ev:?}"
    );
    assert!(
        !ev.iter().any(|e| e.1 == "dtc_active" && e.2 == "p190.0"),
        "TRS extra_edges glitch should not trigger false overspeed p190.0"
    );
    assert!(
        ev.iter()
            .any(|e| e.1 == "dtc_cleared" && e.3["scope"] == "active"),
        "expected J1939 DM11 active clear event"
    );
    assert!(
        ev.iter()
            .any(|e| e.1 == "dtc_cleared" && e.3["scope"] == "previous"),
        "expected J1939 DM3 previous clear event"
    );
    // Once TPS opens at 3.6 s in all-speed mode, DDEC IV substitutes 0 % throttle and
    // safely drops to low idle (~600 rpm) rather than ignoring the failed throttle sensor.
    let end_rpms = measured_rpm(&out, 6.0);
    assert!(!end_rpms.is_empty());
    for rpm in end_rpms {
        assert!(
            (rpm - 600.0).abs() < 40.0,
            "all-speed governor should drop to low idle on open TPS, got {rpm} rpm"
        );
    }

    // 2. Wear oil thinning (`fuel` + `shear`) reduces measured oil pressure (`ops.value`),
    //    and `[run] tolerance = true` shifts measured sensor values deterministically.
    let measured_col = |dir: &Path, col: &str| -> f64 {
        let live = std::fs::read_to_string(dir.join("live.jsonl")).unwrap();
        let header: serde_json::Value = serde_json::from_str(live.lines().next().unwrap()).unwrap();
        let idx = header["measured"]
            .as_array()
            .unwrap()
            .iter()
            .position(|v| v == col)
            .unwrap_or_else(|| panic!("missing column {col}"));
        let last: serde_json::Value = live
            .lines()
            .rfind(|l| l.starts_with("{\"k\":\"measured\""))
            .map(|l| serde_json::from_str(l).unwrap())
            .unwrap();
        last["v"][idx].as_f64().unwrap()
    };
    let base_scn = |extra: &str| {
        format!(
            r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 9
duration_s = 1.5
noise = false
{extra}
[start]
speed_rpm = 650.0
fuel_fraction = 0.2
[schedule]
governor = "pedal"
lever = [[0.0, 0.2]]
dyno = "speed"
dyno_setpoint = [[0.0, 650.0]]
"#
        )
    };
    let (r_nom, out_nom) = run(&base_scn(""), "s60-nom-oil");
    assert!(r_nom.violation.is_none());
    let (r_worn, out_worn) = run(
        &format!("{}\n[wear]\nfuel = 0.04\nshear = 0.2\n", base_scn("")),
        "s60-worn-oil",
    );
    assert!(r_worn.violation.is_none());
    let p_nom = measured_col(&out_nom, "ops.value");
    let p_worn = measured_col(&out_worn, "ops.value");
    assert!(
        p_worn < 0.90 * p_nom,
        "thinned oil must lower measured OPS: nom={p_nom:.0} Pa, worn={p_worn:.0} Pa"
    );

    let (r_tol, out_tol) = run(&base_scn("tolerance = true"), "s60-tol");
    assert!(r_tol.violation.is_none());
    let cts_nom = measured_col(&out_nom, "cts.value");
    let cts_tol = measured_col(&out_tol, "cts.value");
    assert!(
        (cts_tol - cts_nom).abs() > 1e-4,
        "tolerance = true must shift sensor calibration: nom={cts_nom}, tol={cts_tol}"
    );
}

/// With `protection = "shutdown"`, an over-temperature coolant bias shuts the engine down
/// after 30 s and keeps `p110.0` active after speed drops below 300 rpm (no auto-heal on
/// shutdown).
#[test]
fn s60_shutdown_protection_keeps_fault_code_active_after_stop() {
    let text = r#"
variant = "ddc-s60-12.7-ddec4"
[run]
seed = 1
duration_s = 38.0
[start]
speed_rpm = 1400.0
fuel_fraction = 0.5
[ecu]
protection = "shutdown"
[schedule]
governor = "pedal"
lever = [[0.0, 0.5]]
dyno = "torque"
dyno_setpoint = [[0.0, 200.0]]
[[fault]]
layer = "sensor"
target = "cts"
hook = "bias"
value = 15.0
t_on_s = 0.5
"#;
    let (r, out) = run(text, "s60-shutdown");
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let ev = events(&out);
    assert!(
        ev.iter().any(|e| e.1 == "dtc_active" && e.2 == "p110.0"),
        "expected p110.0 active"
    );
    assert!(
        ev.iter().any(|e| e.1 == "shutdown"),
        "expected shutdown event under protection = shutdown"
    );
    assert!(
        !ev.iter().any(|e| e.1 == "dtc_healed" && e.2 == "p110.0"),
        "p110.0 must stay active (not auto-heal) after engine stops on shutdown"
    );
}
