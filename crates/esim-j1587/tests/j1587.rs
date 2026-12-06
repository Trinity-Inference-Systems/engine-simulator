//! J1587 conformance: the published byte examples decode as printed, the diagnostic table
//! and its sections round-trip, the node keeps the printed rates and the diagnostic
//! rules, bus timing keeps the J1708 gaps, and a client on the pseudo-terminal exchanges
//! messages with the simulator.

use std::io::{Read, Write};

use esim_j1587::codec::{decode_value, encode_value, is_message};
use esim_j1587::diag::{
    Code, Ident, Reassembler, Request, RequestKind, parse_codes, request_bytes, sectioned,
};
use esim_j1587::{
    Bus, CodeState, Message, MessageSet, Node, Output, Pty, Published, Service, split_stream,
};

/// The design's PID 194 example: coolant out of range high, active, count 1, from MID 128
/// is `80 C2 03 6E A3 01` with checksum `A9`.
#[test]
fn pid_194_example_encodes_as_printed() {
    let mut data = Vec::new();
    Code {
        ident: Ident::Pid(110),
        fmi: 3,
        active: true,
        count: Some(1),
    }
    .write(&mut data);
    let mut m = Message::new(128);
    m.push(194, &data).unwrap();
    assert_eq!(m.bytes(), vec![0x80, 0xC2, 0x03, 0x6E, 0xA3, 0x01, 0xA9]);
    let back = Message::parse(&m.bytes()).unwrap();
    let p = back.params().next().unwrap().unwrap();
    assert_eq!(parse_codes(p.data).unwrap()[0].ident, Ident::Pid(110));
}

/// A captured truck frame decodes to the published values: road speed 13.5 mph,
/// accelerator 50.8 %, load 44 %. Engine speed `C0 11` least significant byte first is
/// 0x11C0 = 4544, 1136 rpm; the source prints 3089 (772.25 rpm), which matches no byte
/// order of `C0 11` (datalink reference, Section 3.2).
#[test]
fn captured_frame_decodes() {
    let bytes = [
        0x80, 0x54, 0x1B, 0xBE, 0xC0, 0x11, 0x28, 0xCF, 0x5B, 0x7F, 0x5C, 0x58, 0xFD,
    ];
    let m = Message::parse(&bytes).unwrap();
    let p: Vec<_> = m.params().map(Result::unwrap).collect();
    assert_eq!(
        p.iter().map(|x| x.pid).collect::<Vec<_>>(),
        vec![84, 190, 40, 91, 92]
    );
    assert_eq!(decode_value(p[0].data, 0.5, false), 13.5);
    assert_eq!(decode_value(p[1].data, 0.25, false), 1136.0);
    assert!((decode_value(p[3].data, 0.4, false) - 50.8).abs() < 1e-12);
    assert_eq!(decode_value(p[4].data, 0.5, false), 44.0);
    // A page-2 PID: 255 shifts B7 (183) to 439.
    let m = Message::parse(&[0x80, 0xFF, 0xB7, 0x00, 0x00, 0xCA]).unwrap();
    assert_eq!(m.params().next().unwrap().unwrap().pid, 439);
    // One bit flipped fails the checksum.
    assert!(
        Message::parse(&[
            0x80, 0x54, 0x1A, 0xBE, 0xC0, 0x11, 0x28, 0xCF, 0x5B, 0x7F, 0x5C, 0x58, 0xFD
        ])
        .is_err()
    );
}

/// Signed values round to the nearest raw step and clamp to the raw range.
#[test]
fn values_round_and_clamp() {
    let mut out = [0u8; 2];
    assert!(!encode_value(-40.0, 0.25, 2, true, &mut out));
    assert_eq!(decode_value(&out, 0.25, true), -40.0);
    assert!(encode_value(400.0, 1.0, 1, false, &mut out));
    assert_eq!(out[0], 255);
}

/// Ten active codes do not fit one message: they go out as PID 192 sections of at most 21
/// characters each and reassemble to the same table.
#[test]
fn long_code_table_is_sectioned_and_reassembles() {
    let codes: Vec<Code> = (0..10)
        .map(|i| Code {
            ident: if i % 2 == 0 {
                Ident::Pid(100 + i)
            } else {
                Ident::Sid(i)
            },
            fmi: i % 16,
            active: i % 3 != 0,
            count: Some(i + 1),
        })
        .collect();
    let mut data = Vec::new();
    for c in &codes {
        c.write(&mut data);
    }
    let mut msgs = Vec::new();
    sectioned(128, 194, &data, &mut msgs).unwrap();
    assert!(msgs.len() >= 2);
    let mut r = Reassembler::default();
    let mut got = None;
    for m in &msgs {
        assert!(m.bytes().len() <= 21);
        assert!(is_message(&m.bytes()));
        let p = m.params().next().unwrap().unwrap();
        assert_eq!(p.pid, 192);
        got = r.feed(p.data).or(got);
    }
    let (pid, whole) = got.unwrap();
    assert_eq!(pid, 194);
    assert_eq!(parse_codes(&whole).unwrap(), codes);
}

/// Messages written back to back without timing split at their checksums.
#[test]
fn byte_stream_splits_into_messages() {
    let a = [
        0x80, 0x54, 0x1B, 0xBE, 0xC0, 0x11, 0x28, 0xCF, 0x5B, 0x7F, 0x5C, 0x58, 0xFD,
    ];
    let mut req = Message::new(172);
    req.push(0, &[194]).unwrap();
    let mut s = a.to_vec();
    s.extend(req.bytes());
    s.extend(&a[..5]);
    let (msgs, used) = split_stream(&s);
    assert_eq!(msgs.len(), 2);
    assert_eq!(msgs[1].mid(), 172);
    assert_eq!(used, a.len() + req.bytes().len());
}

/// Each message waits for 10 idle bit times and its priority delay after the previous one
/// and lasts 10 bit times per character.
#[test]
fn bus_keeps_the_j1708_gaps() {
    let mut bus = Bus::default();
    let bit = 1.0 / 9600.0;
    let a = bus.schedule(0.0, 8, 13);
    let b = bus.schedule(0.0, 8, 7);
    assert!((a.t_end_s - a.t_start_s - 130.0 * bit).abs() < 1e-12);
    assert!((b.t_start_s - a.t_end_s - 26.0 * bit).abs() < 1e-12);
}

const SET: &str = r#"
[node]
mid = 128
broadcast_priority = 8
diagnostic_priority = 8
response_priority = 8
diagnostic_period_ms = 1000

[[pid]]
pid = 190
name = "Engine Speed"
value = "speed"
period_ms = 100
bytes = 2
signed = false
resolution = 0.25
unit = "rpm"
basis = "p.547"

[[pid]]
pid = 110
name = "Coolant Temperature"
value = "coolant"
period_ms = 1000
phase_ms = 3
bytes = 1
signed = false
resolution = 1.0
unit = "deg_f"
basis = "p.541"

[[pid]]
pid = 247
name = "Total Engine Hours"
value = "hours"
period_ms = 0
bytes = 4
signed = false
resolution = 0.05
unit = "hour"
basis = "p.555"
"#;

fn code(active: bool, logged: bool) -> CodeState {
    CodeState {
        ident: Ident::Pid(110),
        fmi: 0,
        active,
        logged,
        count: 2,
        first_h: 10.0,
        last_h: 12.0,
        seconds_active: 30.0,
    }
}

/// Engine speed goes out ten times a second, coolant temperature once a second at its
/// phase; an active code goes out once a second, once more when it becomes inactive, and
/// on request with the inactive table; a clear request reaches the controller.
#[test]
fn node_keeps_rates_and_diagnostic_rules() {
    let set = MessageSet::parse(SET, &["speed", "coolant", "hours"], 1).unwrap();
    let mut node = Node::new(set);
    let mut out = Output::with_capacity();
    let vals = [std::f64::consts::PI * 1800.0 / 30.0, 363.15, 3600.0 * 100.0];
    let mut speed = 0;
    let mut coolant = 0;
    let mut codes194 = Vec::new();
    for k in 0..3000u64 {
        let active = k < 1500;
        let codes = [code(active, true)];
        out.clear();
        node.tick(
            k,
            &[],
            &Published {
                values: &vals,
                codes: &codes,
            },
            &mut out,
        );
        for t in &out.tx {
            for p in t.message.params().map(Result::unwrap) {
                match p.pid {
                    190 => {
                        speed += 1;
                        assert_eq!(decode_value(p.data, 0.25, false), 1800.0);
                    }
                    110 => {
                        coolant += 1;
                        assert_eq!(k % 1000, 3);
                        assert_eq!(p.data[0], 194);
                    }
                    194 => codes194.push((k, parse_codes(p.data).unwrap()[0].active)),
                    _ => {}
                }
            }
        }
    }
    assert_eq!(speed, 30);
    assert_eq!(coolant, 3);
    assert_eq!(codes194, vec![(0, true), (1000, true), (1500, false)]);
    // Requests: the table with the inactive code; engine hours; clear count.
    let mut req = Message::new(172);
    req.push(0, &[194]).unwrap();
    req.push(0, &[247]).unwrap();
    req.push(
        195,
        &request_bytes(&Request {
            mid: 128,
            ident: Ident::Pid(110),
            fmi: 0,
            kind: RequestKind::ClearCount,
        }),
    )
    .unwrap();
    out.clear();
    let codes = [code(false, true)];
    node.tick(
        3001,
        &[req],
        &Published {
            values: &vals,
            codes: &codes,
        },
        &mut out,
    );
    let pids: Vec<u16> = out
        .tx
        .iter()
        .flat_map(|t| {
            t.message
                .params()
                .map(|p| p.unwrap().pid)
                .collect::<Vec<_>>()
        })
        .collect();
    assert!(pids.contains(&194) && pids.contains(&247) && pids.contains(&196));
    let hours = out
        .tx
        .iter()
        .find_map(|t| {
            t.message
                .params()
                .map(Result::unwrap)
                .find(|p| p.pid == 247)
        })
        .unwrap();
    assert_eq!(decode_value(hours.data, 0.05, false), 100.0);
    assert_eq!(out.services, vec![Service::ClearCount(Ident::Pid(110), 0)]);
    // Clearing an active code's count must not emit ClearCount or acknowledge action-performed.
    let mut clear_active = Message::new(172);
    clear_active
        .push(
            195,
            &request_bytes(&Request {
                mid: 128,
                ident: Ident::Pid(110),
                fmi: 0,
                kind: RequestKind::ClearCount,
            }),
        )
        .unwrap();
    out.clear();
    let active_codes = [code(true, true)];
    node.tick(
        3002,
        &[clear_active],
        &Published {
            values: &vals,
            codes: &active_codes,
        },
        &mut out,
    );
    assert!(out.services.is_empty(), "active code should not be cleared");
    assert!(
        !out.tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .any(|p| p.pid == 196),
        "active code clear must not send PID 196 action-performed"
    );
}

/// A client on the slave side of the pseudo-terminal receives what the simulator sends
/// and its request reaches the simulator intact.
#[test]
fn pseudo_terminal_carries_messages_both_ways() {
    let mut pty = Pty::open().unwrap();
    let mut client = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(pty.slave_path())
        .unwrap();
    let mut m = Message::new(128);
    m.push(190, &[0xC0, 0x11]).unwrap();
    pty.send(&m.bytes()).unwrap();
    let mut buf = [0u8; 8];
    client.read_exact(&mut buf[..m.bytes().len()]).unwrap();
    assert_eq!(&buf[..m.bytes().len()], &m.bytes()[..]);
    let mut req = Message::new(172);
    req.push(0, &[194]).unwrap();
    client.write_all(&req.bytes()).unwrap();
    let mut got = Vec::new();
    for _ in 0..200 {
        pty.receive(&mut got).unwrap();
        if got.len() >= req.bytes().len() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    let (msgs, _) = split_stream(&got);
    assert_eq!(msgs, vec![req]);
}

/// Regression tests for J1587 wire-level edge cases:
/// - PID 254 (proprietary) carries no leading length byte;
/// - `split_stream` does not split on a `[0x80, 0x80, ...]` two-byte zero-sum prefix;
/// - 8-byte `encode_value` handles full u64/i64 range without i128 overflow;
/// - `Reassembler` rejects sections whose `last` section number disagrees;
/// - `PidFault::Freeze` works at `t_on_s = 0.0` and on PID 194;
/// - PID 195 ClearCount/AdditionalInfo is ignored when the requested code is not logged.
#[test]
fn j1587_edge_case_regressions() {
    use esim_j1587::PidFault;

    // 1. PID 254 (proprietary) has NO length byte: everything after 0xFE up to checksum is payload.
    let mut raw_254 = vec![128u8, 254, 172, 0x11, 0x22, 0x33];
    let cs = 0u8.wrapping_sub(raw_254.iter().copied().fold(0u8, u8::wrapping_add));
    raw_254.push(cs);
    let m254 = Message::parse(&raw_254).unwrap();
    let params254: Vec<_> = m254.params().map(Result::unwrap).collect();
    assert_eq!(params254.len(), 1);
    assert_eq!(params254[0].pid, 254);
    assert_eq!(params254[0].data, &[172, 0x11, 0x22, 0x33]);

    // 2. split_stream with [0x80, 0x80, ...] (MID 128, PID 128 = 2-byte data, 2-byte prefix sums to 0!).
    let mut m128 = Message::new(128);
    m128.push(128, &[0x55, 0xAA]).unwrap();
    let bytes128 = m128.bytes();
    assert_eq!(bytes128[0], 0x80);
    assert_eq!(bytes128[1], 0x80);
    let (split_msgs, used) = split_stream(&bytes128);
    assert_eq!(split_msgs.len(), 1);
    assert_eq!(used, bytes128.len());
    assert_eq!(split_msgs[0].params().next().unwrap().unwrap().pid, 128);

    // 3. 8-byte encode_value clamps cleanly without i128 overflow.
    let mut out8 = [0u8; 8];
    assert!(encode_value(1e30, 1.0, 8, false, &mut out8));
    assert_eq!(out8, [0xFF; 8]);
    assert!(encode_value(-1e30, 1.0, 8, true, &mut out8));
    assert_eq!(i64::from_le_bytes(out8), i64::MIN);
    assert!(!encode_value(42.0, 1.0, 8, false, &mut out8));
    assert_eq!(u64::from_le_bytes(out8), 42);

    // 4. Reassembler rejects mismatched `last` across sections (upper nibble = cur, lower nibble = last,
    //    section 0 starts with total byte count).
    let mut r = Reassembler::default();
    assert!(r.feed(&[194, 0x02, 9, 0x6E, 0xA3, 0x01]).is_none());
    // Claim last=3 on section 1 -> mismatch resets reassembler.
    assert!(r.feed(&[194, 0x13, 0x64, 0xA3, 0x01]).is_none());
    // Old section 2 after reset cannot complete.
    assert!(r.feed(&[194, 0x22, 0x6E, 0xA3, 0x01]).is_none());

    // 5. PidFault::Freeze at t_on_s = 0.0 freezes PID 190 immediately and also freezes PID 194.
    let set = MessageSet::parse(SET, &["speed", "coolant", "hours"], 1).unwrap();
    let mut node = Node::new(set);
    assert!(node.set_pid_fault(190, Some(PidFault::Freeze)));
    assert!(node.set_pid_fault(194, Some(PidFault::Freeze)));
    let mut out = Output::with_capacity();
    let vals0 = [std::f64::consts::PI * 1000.0 / 30.0, 353.15, 0.0];
    let vals1 = [std::f64::consts::PI * 2000.0 / 30.0, 353.15, 0.0];
    let codes0 = [code(true, true)];
    let mut codes1 = [code(true, true)];
    codes1[0].fmi = 4;
    node.tick(
        0,
        &[],
        &Published {
            values: &vals0,
            codes: &codes0,
        },
        &mut out,
    );
    out.clear();
    node.tick(
        100,
        &[],
        &Published {
            values: &vals1,
            codes: &codes1,
        },
        &mut out,
    );
    let rpm_100 = out
        .tx
        .iter()
        .flat_map(|t| t.message.params().map(Result::unwrap))
        .find(|p| p.pid == 190)
        .map(|p| decode_value(p.data, 0.25, false))
        .expect("PID 190 at k=100");
    assert_eq!(rpm_100, 1000.0, "PID 190 must stay frozen at tick-0 value");

    out.clear();
    node.tick(
        1000,
        &[],
        &Published {
            values: &vals1,
            codes: &codes1,
        },
        &mut out,
    );
    let frozen_194 = out
        .tx
        .iter()
        .flat_map(|t| t.message.params().map(Result::unwrap))
        .find(|p| p.pid == 194)
        .map(|p| parse_codes(p.data).unwrap())
        .expect("PID 194 at k=1000");
    assert_eq!(
        frozen_194[0].fmi, 0,
        "PID 194 must stay frozen at FMI 0 rather than updating to FMI 4"
    );

    // 6. PID 195 ClearCount and AdditionalInfo on an unlogged code produce no service / no PID 196.
    let set2 = MessageSet::parse(SET, &["speed", "coolant", "hours"], 1).unwrap();
    let mut node2 = Node::new(set2);
    let mut req = Message::new(172);
    req.push(
        195,
        &request_bytes(&Request {
            mid: 128,
            ident: Ident::Pid(110),
            fmi: 0,
            kind: RequestKind::ClearCount,
        }),
    )
    .unwrap();
    req.push(
        195,
        &request_bytes(&Request {
            mid: 128,
            ident: Ident::Pid(110),
            fmi: 0,
            kind: RequestKind::AdditionalInfo,
        }),
    )
    .unwrap();
    out.clear();
    let unlogged = [code(false, false)];
    node2.tick(
        5,
        &[req],
        &Published {
            values: &vals0,
            codes: &unlogged,
        },
        &mut out,
    );
    assert!(
        out.services.is_empty(),
        "unlogged code must not emit ClearCount"
    );
    assert!(
        !out.tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .any(|p| p.pid == 196),
        "unlogged code must not send PID 196"
    );
}

/// Regression C2: writing >4 KiB to a non-blocking PTY without a reader drops frames
/// cleanly and counts them instead of crashing with WouldBlock, while keeping framing
/// aligned once a client attaches and reads.
#[test]
fn pty_full_buffer_drops_without_crashing() {
    let mut pty = Pty::open().unwrap();
    let mut m = Message::new(128);
    m.push(190, &[0xC0, 0x11]).unwrap();
    m.push(110, &[194]).unwrap();
    let wire = m.bytes();
    assert_eq!(wire.len(), 7);
    // Write ~140 KiB (> Linux PTY tty_buffer + N_TTY queue) with no reader attached.
    for _ in 0..20_000 {
        pty.send(&wire).unwrap();
    }
    assert!(
        pty.dropped() > 0,
        "expected dropped frames when PTY buffer fills"
    );
    // Once a client opens and drains the slave, the next send flushes any pending tail and
    // delivers intact frames.
    let mut client = std::fs::OpenOptions::new()
        .read(true)
        .open(pty.slave_path())
        .unwrap();
    let mut drained = Vec::new();
    let mut chunk = [0u8; 512];
    // Drain initial unread buffer (non-blocking via small read + new sends).
    let n = client.read(&mut chunk).unwrap();
    drained.extend_from_slice(&chunk[..n]);
    pty.send(&wire).unwrap();
    let (msgs, _) = split_stream(&drained);
    assert!(!msgs.is_empty());
    assert!(msgs.iter().all(|x| x.mid() == 128));
}

/// Regression H8: `Node::tick` clears `out`, updates `was_active` during `bus_off`,
/// handles Page-2 requests (`256` and `384`), and `Drop(1.0)` drops 100% of frames.
#[test]
fn node_tick_clear_bus_off_page2_and_drop_prob_one() {
    use esim_j1587::PidFault;

    let set_with_page2 = format!(
        "{SET}\n[[pid]]\npid = 300\nname = \"Page2 Test\"\nvalue = \"speed\"\nperiod_ms = 0\nbytes = 1\nsigned = false\nresolution = 1.0\nunit = \"rpm\"\nbasis = \"test\"\n"
    );
    let set = MessageSet::parse(&set_with_page2, &["speed", "coolant", "hours"], 1).unwrap();
    let mut node = Node::new(set);
    let mut out = Output::with_capacity();
    let vals = [std::f64::consts::PI * 100.0 / 30.0, 353.15, 0.0];

    // 1. Reusing `out` without manual `out.clear()` does not accumulate stale messages.
    let active = [code(true, true)];
    node.tick(
        0,
        &[],
        &Published {
            values: &vals,
            codes: &active,
        },
        &mut out,
    );
    assert!(!out.tx.is_empty());
    node.tick(
        1,
        &[],
        &Published {
            values: &vals,
            codes: &active,
        },
        &mut out,
    );
    assert!(
        out.tx.is_empty(),
        "Node::tick must clear out before running"
    );

    // 2. Healing during bus_off updates was_active so leaving bus_off emits no stale burst.
    let inactive = [code(false, true)];
    node.set_bus_off(true);
    node.tick(
        2,
        &[],
        &Published {
            values: &vals,
            codes: &inactive,
        },
        &mut out,
    );
    assert!(out.tx.is_empty());
    node.set_bus_off(false);
    node.tick(
        3,
        &[],
        &Published {
            values: &vals,
            codes: &inactive,
        },
        &mut out,
    );
    assert!(
        !out.tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .any(|p| p.pid == 194),
        "healed code during bus_off must not emit stale inactive PID 194 after resume"
    );

    // 3. Page-2 requests: PID 256 (global) and PID 384 (component-specific) return PID 300.
    let mut req256 = Message::new(172);
    req256.push(256, &[44]).unwrap(); // 256 + 44 = 300
    node.tick(
        4,
        &[req256],
        &Published {
            values: &vals,
            codes: &[],
        },
        &mut out,
    );
    assert!(
        out.tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .any(|p| p.pid == 300),
        "PID 256 must answer Page-2 PID 300"
    );
    let mut req384 = Message::new(172);
    req384.push(384, &[44, 128]).unwrap();
    node.tick(
        5,
        &[req384],
        &Published {
            values: &vals,
            codes: &[],
        },
        &mut out,
    );
    assert!(
        out.tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .any(|p| p.pid == 300),
        "PID 384 must answer Page-2 PID 300 for MID 128"
    );

    // 4. PidFault::Drop(1.0) drops every single broadcast instance.
    assert!(node.set_pid_fault(190, Some(PidFault::Drop(1.0))));
    let mut sent = 0;
    for k in (100..=50_000).step_by(100) {
        node.tick(
            k,
            &[],
            &Published {
                values: &vals,
                codes: &[],
            },
            &mut out,
        );
        sent += out
            .tx
            .iter()
            .flat_map(|t| t.message.params().map(Result::unwrap))
            .filter(|p| p.pid == 190)
            .count();
    }
    assert_eq!(sent, 0, "Drop(1.0) must drop 100% of instances");
}

/// Regression H9 & L3b: `decode_value` empty/>8/8-byte unsigned, `encode_value` `bytes > 8`,
/// `Message::push` invalid PIDs, `parse_log_line` UTF-8/NaN/negative, idle `Bus` at t=0.
#[test]
fn codec_and_link_hardening() {
    use esim_j1587::{CodecError, parse_log_line};

    assert_eq!(decode_value(&[], 1.0, true), 0.0);
    assert_eq!(decode_value(&[1; 9], 1.0, false), 0.0);
    let max_u64_decoded = decode_value(&[0xFF; 8], 1.0, false);
    assert!(
        max_u64_decoded > 1e18,
        "8-byte unsigned must not decode negative: {max_u64_decoded}"
    );
    assert_eq!(decode_value(&[0xFF; 8], 1.0, true), -1.0);

    let mut big = [0u8; 12];
    let _ = encode_value(42.0, 1.0, 12, false, &mut big);
    assert_eq!(big[0], 42);

    let mut m = Message::new(128);
    assert_eq!(m.push(512, &[1]), Err(CodecError::InvalidPid));
    assert_eq!(m.push(255, &[1]), Err(CodecError::InvalidPid));
    assert_eq!(m.push(511, &[1]), Err(CodecError::InvalidPid));

    assert!(parse_log_line("(1.0) j1708 a\u{00e9}").is_none());
    assert!(parse_log_line("(NaN) j1708 80").is_none());
    assert!(parse_log_line("(inf) j1708 80").is_none());
    assert!(parse_log_line("(-0.5) j1708 80").is_none());
    assert!(parse_log_line("(1.0) j1708 +1").is_none());

    // Idle bus starts first message immediately at t = 0.0 without idle+priority penalty.
    let mut bus = Bus::default();
    let first = bus.schedule(0.0, 8, 10);
    assert_eq!(first.t_start_s, 0.0);
}

/// Regression M5 & M6: `MessageSet::parse` validation, PID 194 cap at 79 codes, and
/// `parse_request` bit-5 rejection for expansion codes.
#[test]
fn message_set_validation_pid194_cap_and_request_bit5() {
    use esim_j1587::{CodecError, diag::parse_request};

    // M5: MessageSet::parse rejects tick_ms == 0, MID < 128, priority out of 1..=8, bad PID/resolution.
    assert!(MessageSet::parse(SET, &["speed", "coolant", "hours"], 0).is_err());
    let low_mid = SET.replacen("mid = 128", "mid = 127", 1);
    assert!(MessageSet::parse(&low_mid, &["speed", "coolant", "hours"], 1).is_err());
    let bad_prio = SET.replacen("broadcast_priority = 8", "broadcast_priority = 9", 1);
    assert!(MessageSet::parse(&bad_prio, &["speed", "coolant", "hours"], 1).is_err());
    let zero_prio = SET.replacen("response_priority = 8", "response_priority = 0", 1);
    assert!(MessageSet::parse(&zero_prio, &["speed", "coolant", "hours"], 1).is_err());
    let high_pid = SET.replacen("pid = 190", "pid = 600", 1);
    assert!(MessageSet::parse(&high_pid, &["speed", "coolant", "hours"], 1).is_err());
    let bad_res = SET.replacen("resolution = 0.25", "resolution = 0.0", 1);
    assert!(MessageSet::parse(&bad_res, &["speed", "coolant", "hours"], 1).is_err());
    let inf_res = SET.replacen("resolution = 0.25", "resolution = inf", 1);
    assert!(MessageSet::parse(&inf_res, &["speed", "coolant", "hours"], 1).is_err());

    // M5: >79 active codes must cap at 79 codes (237 bytes) and section cleanly rather than drop.
    let set = MessageSet::parse(SET, &["speed", "coolant", "hours"], 1).unwrap();
    let mut node = Node::new(set);
    let mut out = Output::with_capacity();
    let vals = [0.0, 353.15, 0.0];
    let many_codes: Vec<CodeState> = (0..85u8)
        .map(|i| CodeState {
            ident: Ident::Pid(100 + i),
            fmi: i % 15,
            active: true,
            logged: true,
            count: 1,
            first_h: 1.0,
            last_h: 1.0,
            seconds_active: 1.0,
        })
        .collect();
    node.tick(
        0,
        &[],
        &Published {
            values: &vals,
            codes: &many_codes,
        },
        &mut out,
    );
    let mut reasm = Reassembler::default();
    let mut reassembled = None;
    for t in &out.tx {
        for p in t.message.params().map(Result::unwrap) {
            if p.pid == 192 {
                reassembled = reasm.feed(p.data).or(reassembled);
            }
        }
    }
    let (pid, data) = reassembled.expect("PID 194 must section instead of dropping");
    assert_eq!(pid, 194);
    assert_eq!(parse_codes(&data).unwrap().len(), 79);

    // M6: parse_request rejects expansion (page-2) diagnostic requests with bit 5 clear.
    assert_eq!(
        parse_request(&[128, 110, 0x03]),
        Err(CodecError::UnsupportedCode)
    );
    assert!(parse_request(&[128, 110, 0x23]).is_ok());
}

/// Regression M7: `split_stream` does not prematurely split multi-PID or PID 254 messages
/// on accidental zero-sum prefixes, while still splitting back-to-back PID 254 + normal messages.
#[test]
fn split_stream_zero_sum_prefixes() {
    // 1. Multi-PID message whose first 4 bytes sum to 0 (MID=0x80, PID=0x54, data=0x1B, next PID=0x11 -> sum 0x100).
    let mut multi = Message::new(0x80);
    multi.push(0x54, &[0x1B]).unwrap();
    multi.push(0x11, &[0x22]).unwrap();
    let multi_wire = multi.bytes();
    assert_eq!(
        multi_wire[..4].iter().fold(0u8, |a, &b| a.wrapping_add(b)),
        0
    );
    let (msgs, used) = split_stream(&multi_wire);
    assert_eq!(msgs, vec![multi]);
    assert_eq!(used, multi_wire.len());

    // Followed immediately by another valid message.
    let mut next = Message::new(172);
    next.push(0, &[194]).unwrap();
    let mut stream = multi_wire.clone();
    stream.extend_from_slice(&next.bytes());
    let (msgs, used) = split_stream(&stream);
    assert_eq!(msgs, vec![multi, next]);
    assert_eq!(used, stream.len());

    // 2. PID 254 proprietary message with an internal 3-byte zero-sum prefix (0x80 + 0xFE + 0x82 = 0).
    let mut prop = Message::new(0x80);
    prop.push(254, &[0x82, 0x11, 0x22]).unwrap();
    let prop_wire = prop.bytes();
    assert_eq!(
        prop_wire[..3].iter().fold(0u8, |a, &b| a.wrapping_add(b)),
        0
    );
    let (msgs, used) = split_stream(&prop_wire);
    assert_eq!(msgs, vec![prop]);
    assert_eq!(used, prop_wire.len());

    // 3. Back-to-back PID 254 + normal message (combined length <= 21) splits into 2 messages.
    let mut prop_short = Message::new(0x80);
    prop_short.push(254, &[0x11]).unwrap();
    let mut combined = prop_short.bytes();
    combined.extend_from_slice(&next.bytes());
    assert!(combined.len() <= 21);
    let (msgs, used) = split_stream(&combined);
    assert_eq!(msgs, vec![prop_short, next]);
    assert_eq!(used, combined.len());
}
