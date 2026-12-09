//! End-to-end OBD-II (ISO 15765-2 + SAE J1979) integration tests through `esim-run`:
//! 11-bit standard CAN and 29-bit extended CAN queries sharing the bus with J1939.

use esim_j1939::parse_candump_line;
use esim_run::{RunOptions, Scenario, run_scenario};

/// Reassembles every ISO-TP response transmitted with identifier `tx_id` (`extended`) from
/// a candump `bus.log`.
fn collect_isotp_responses(bus_log: &str, tx_id: u32, extended: bool) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut cur: Option<(usize, Vec<u8>)> = None;
    for line in bus_log.lines() {
        let Some((_, _, f)) = parse_candump_line(line) else {
            continue;
        };
        if f.extended != extended || f.id != tx_id || f.len == 0 {
            continue;
        }
        let d = f.bytes();
        match d[0] >> 4 {
            0 => {
                let len = (d[0] & 0x0F) as usize;
                out.push(d[1..1 + len].to_vec());
            }
            1 => {
                let total = (usize::from(d[0] & 0x0F) << 8) | usize::from(d[1]);
                cur = Some((total, d[2..8].to_vec()));
            }
            2 => {
                if let Some((total, mut buf)) = cur.take() {
                    let rem = total - buf.len();
                    let take = rem.min(7);
                    buf.extend_from_slice(&d[1..1 + take]);
                    if buf.len() >= total {
                        out.push(buf);
                    } else {
                        cur = Some((total, buf));
                    }
                }
            }
            _ => {}
        }
    }
    out
}

/// 11-bit OBD-II over CAN on Engine 1 answers Service 01 PID 0C (live RPM), Service 03
/// (confirmed P0118 after open ECT sensor), and Service 09 PID 02 (multi-frame 17-char VIN)
/// alongside periodic J1939 traffic with zero invariant violations.
#[test]
fn obd2_11bit_services_01_03_09_on_deere() {
    let text = r#"description = "11-bit OBD-II on Engine 1"
variant = "deere-4045-hf285-t3"

[run]
seed = 11
duration_s = 3.0

[start]
speed_rpm = 1800.0
fuel_fraction = 0.5

[ecu]
t_run_s = 200.0

[schedule]
governor = "pedal"
lever = [[0.0, 0.5], [3.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0], [3.0, 1800.0]]

[obd2]
enabled = true
addressing = "11bit"
vin = "1JDE4045HF2850001"
calid = "DEERE4045T3CAL01"
ecuname = "ECM-Deere4045ECU"

[[fault]]
id = "ect_open"
layer = "sensor"
target = "ect"
hook = "open_signal"
t_on_s = 0.2

[[bus_input]]
t_s = 0.5
frame = "7DF#02010C0000000000"

[[bus_input]]
t_s = 2.0
frame = "7DF#0103000000000000"

[[bus_input]]
t_s = 2.2
frame = "7E0#0209020000000000"

[[bus_input]]
t_s = 2.205
frame = "7E0#3000000000000000"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-obd2-11bit-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let resps = collect_isotp_responses(&bus, 0x7E8, false);
    assert_eq!(resps.len(), 3, "expected 3 OBD-II responses, got {resps:?}");

    // Service 01 PID 0C: live RPM near 1800.
    assert_eq!(&resps[0][..2], &[0x41, 0x0C]);
    let rpm = f64::from(u16::from_be_bytes([resps[0][2], resps[0][3]])) / 4.0;
    assert!((rpm - 1800.0).abs() < 25.0, "OBD-II RPM {rpm}");

    // Service 03: open ECT (SPN 110 FMI 3) -> P0118 (0x01, 0x18).
    assert_eq!(resps[1][0], 0x43);
    assert!(resps[1][1] >= 1);
    assert!(
        resps[1][2..].as_chunks::<2>().0.contains(&[0x01, 0x18]),
        "expected P0118 in Service 03 response: {:02X?}",
        resps[1]
    );

    // Service 09 PID 02: full 17-character VIN reassembled across FF + CFs.
    assert_eq!(&resps[2][..3], &[0x49, 0x02, 0x01]);
    assert_eq!(&resps[2][3..], b"1JDE4045HF2850001");
    let _ = std::fs::remove_dir_all(&out);
}

/// 29-bit OBD-II over CAN on Engine 3 (DT 466) answers Service 01 PID 0C and PID 23 (ICP
/// rail pressure) alongside J1939 and J1587 traffic.
#[test]
fn obd2_29bit_on_dt466() {
    let text = r#"description = "29-bit OBD-II on Engine 3"
variant = "navistar-dt466-epa04"

[run]
seed = 12
duration_s = 1.5

[start]
speed_rpm = 1800.0
fuel_fraction = 0.5

[schedule]
governor = "pedal"
lever = [[0.0, 0.5], [1.5, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0], [1.5, 1800.0]]

[obd2]
enabled = true
addressing = "29bit"
vin = "1HTMMAAN45H999999"

[[bus_input]]
t_s = 0.5
frame = "18DB33F1#03010C2300000000"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-obd2-29bit-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let resps = collect_isotp_responses(&bus, 0x18DA_F100, true);
    assert_eq!(resps.len(), 1, "expected 1 OBD-II response, got {resps:?}");
    assert_eq!(resps[0][0], 0x41);
    assert_eq!(resps[0][1], 0x0C);
    let rpm = f64::from(u16::from_be_bytes([resps[0][2], resps[0][3]])) / 4.0;
    assert!((rpm - 1800.0).abs() < 30.0, "DT 466 OBD-II RPM {rpm}");
    assert_eq!(resps[0][4], 0x23);
    let icp_kpa = f64::from(u16::from_be_bytes([resps[0][5], resps[0][6]])) * 10.0;
    assert!(
        (8_000.0..=30_000.0).contains(&icp_kpa),
        "DT 466 HEUI ICP rail pressure {icp_kpa} kPa"
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// 11-bit OBD-II on Series 60 (Engine 2): Service 01 PID 0B reports absolute MAP (boost +
/// baro reference, > 105 kPa) and Service 03 maps open ATS (`PID 172 FMI 3`) to `P0113`.
#[test]
fn obd2_11bit_on_series_60() {
    let text = r#"description = "11-bit OBD-II on Engine 2 (Series 60)"
variant = "ddc-s60-12.7-ddec4"

[run]
seed = 13
duration_s = 4.0

[start]
speed_rpm = 1600.0
fuel_fraction = 0.6

[schedule]
governor = "pedal"
lever = [[0.0, 0.6]]
dyno = "speed"
dyno_setpoint = [[0.0, 1600.0]]

[obd2]
enabled = true
addressing = "11bit"

[[fault]]
id = "ats_open"
layer = "sensor"
target = "ats"
hook = "open_signal"
t_on_s = 0.2

[[bus_input]]
t_s = 0.5
frame = "7DF#02010B0000000000"

[[bus_input]]
t_s = 3.2
frame = "7DF#0103000000000000"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-obd2-s60-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let resps = collect_isotp_responses(&bus, 0x7E8, false);
    assert_eq!(resps.len(), 2, "expected 2 OBD-II responses, got {resps:?}");
    // Service 01 PID 0B: absolute MAP includes atmospheric reference (~100 kPa + boost).
    assert_eq!(&resps[0][..2], &[0x41, 0x0B]);
    let map_kpa = resps[0][2];
    assert!(
        map_kpa >= 115,
        "Series 60 OBD-II absolute MAP {map_kpa} kPa should include baro reference"
    );
    // Service 03: PID 172 FMI 3 (ATS open) -> P0113 (0x01, 0x13).
    assert_eq!(resps[1][0], 0x43);
    assert!(
        resps[1][2..].as_chunks::<2>().0.contains(&[0x01, 0x13]),
        "expected P0113 for open Series 60 ATS in Service 03: {:02X?}",
        resps[1]
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// 11-bit OBD-II on Deere Interim Tier 4 (`deere-4045-it4-below-130kw`): answers live RPM
/// on Service 01 PID 0C and maps both open ECT (`P0118`) and EGR valve stuck closed
/// (`SPN 2791 FMI 7` -> `P0401`) on Service 03.
#[test]
fn obd2_11bit_on_deere_it4() {
    let text = r#"description = "11-bit OBD-II on Deere IT4"
variant = "deere-4045-it4-below-130kw"

[run]
seed = 14
duration_s = 6.0

[start]
speed_rpm = 2000.0
fuel_fraction = 0.7

[ecu]
t_run_s = 200.0

[schedule]
governor = "pedal"
lever = [[0.0, 0.7]]
dyno = "speed"
dyno_setpoint = [[0.0, 2000.0]]

[obd2]
enabled = true
addressing = "11bit"

[[fault]]
id = "ect_open"
layer = "sensor"
target = "ect"
hook = "open_signal"
t_on_s = 0.2

[[fault]]
id = "egr_stuck_closed"
layer = "actuator"
target = "egr_valve"
hook = "stuck"
value = 0.0
t_on_s = 0.5

[[bus_input]]
t_s = 0.5
frame = "7DF#02010C0000000000"

[[bus_input]]
t_s = 5.0
frame = "7DF#0103000000000000"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-obd2-it4-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let resps = collect_isotp_responses(&bus, 0x7E8, false);
    assert_eq!(resps.len(), 2, "expected 2 OBD-II responses, got {resps:?}");
    assert_eq!(&resps[0][..2], &[0x41, 0x0C]);
    let rpm = f64::from(u16::from_be_bytes([resps[0][2], resps[0][3]])) / 4.0;
    assert!((rpm - 2000.0).abs() < 35.0, "IT4 OBD-II RPM {rpm}");
    assert_eq!(resps[1][0], 0x43);
    let dtcs = resps[1][2..].as_chunks::<2>().0;
    assert!(
        dtcs.contains(&[0x01, 0x18]) && dtcs.contains(&[0x04, 0x01]),
        "expected P0118 and P0401 on IT4 Service 03: {:02X?}",
        resps[1]
    );
    let _ = std::fs::remove_dir_all(&out);
}

/// OBD-II Mode 03 confirmed DTCs persist after a fault heals (moves to PreviouslyActive),
/// clear on Service 04, and J1939 DM1 SPN 1213 (MIL) agrees with OBD-II Service 01 PID 01
/// MIL status throughout the active -> healed -> cleared lifecycle.
#[test]
fn obd2_confirmed_persists_after_heal_clears_on_service_04_and_syncs_dm1_mil() {
    let text = r#"description = "OBD-II Mode 03 persistence, Mode 04 clear, and DM1 MIL sync"
variant = "deere-4045-hf285-t3"

[run]
seed = 15
duration_s = 7.0

[start]
speed_rpm = 1800.0
fuel_fraction = 0.5

[ecu]
t_run_s = 200.0

[schedule]
governor = "pedal"
lever = [[0.0, 0.5], [7.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0], [7.0, 1800.0]]

[obd2]
enabled = true
addressing = "11bit"

[[fault]]
id = "ect_open_transient"
layer = "sensor"
target = "ect"
hook = "open_signal"
t_on_s = 0.2
t_off_s = 2.0

# 1. Active fault (~1.6 s): query PID 01 (MIL) and Mode 03.
[[bus_input]]
t_s = 1.6
frame = "7DF#0201010000000000"

[[bus_input]]
t_s = 1.7
frame = "7DF#0103000000000000"

# 2. Healed fault (~4.5 s, fault ended at 2.0 s and healed after 1.0 s): still confirmed!
[[bus_input]]
t_s = 4.5
frame = "7DF#0201010000000000"

[[bus_input]]
t_s = 4.6
frame = "7DF#0103000000000000"

# 3. Mode 04 clear at 5.0 s, then verify PID 01 (MIL off) and Mode 03 (empty).
[[bus_input]]
t_s = 5.0
frame = "7DF#0104000000000000"

[[bus_input]]
t_s = 5.5
frame = "7DF#0201010000000000"

[[bus_input]]
t_s = 5.6
frame = "7DF#0103000000000000"
"#;
    let s = Scenario::parse(text).unwrap();
    let out = std::env::temp_dir().join(format!("esim-obd2-persist-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out);
    let r = run_scenario(
        text,
        &s,
        &RunOptions {
            out: out.clone(),
            ..RunOptions::default()
        },
    )
    .unwrap();
    assert!(r.violation.is_none(), "{:?}", r.violation);
    let bus = std::fs::read_to_string(out.join("bus.log")).unwrap();
    let _ = std::fs::remove_dir_all(&out);

    let resps = collect_isotp_responses(&bus, 0x7E8, false);
    assert_eq!(
        resps.len(),
        7,
        "expected 7 OBD-II responses, got {resps:02X?}"
    );

    // 1. Active: PID 01 MIL=1, count>=1; Mode 03 contains P0118.
    assert_eq!(&resps[0][..2], &[0x41, 0x01]);
    assert_ne!(resps[0][2] & 0x80, 0, "MIL must be ON while active");
    assert!((resps[0][2] & 0x7F) >= 1);
    assert_eq!(resps[1][0], 0x43);
    assert!(resps[1][2..].as_chunks::<2>().0.contains(&[0x01, 0x18]));

    // 2. Healed (PreviouslyActive): Mode 03 MUST still retain P0118 and PID 01 MIL=1.
    assert_eq!(&resps[2][..2], &[0x41, 0x01]);
    assert_ne!(resps[2][2] & 0x80, 0, "MIL must stay ON until cleared");
    assert_eq!(resps[3][0], 0x43);
    assert!(
        resps[3][2..].as_chunks::<2>().0.contains(&[0x01, 0x18]),
        "healed P0118 vanished from Mode 03: {:02X?}",
        resps[3]
    );

    // 3. Service 04 clear -> positive 0x44, then PID 01 MIL=0 and Mode 03 empty.
    assert_eq!(resps[4], vec![0x44]);
    assert_eq!(&resps[5][..2], &[0x41, 0x01]);
    assert_eq!(resps[5][2], 0x00, "MIL and count must be 0 after Mode 04");
    assert_eq!(resps[6], vec![0x43, 0x00]);

    // J1939 DM1 frames during active fault must report MIL = 01 (bits 7..6 = 0x40), not NotAvailable (0xC0).
    let active_dm1: Vec<u8> = bus
        .lines()
        .filter_map(parse_candump_line)
        .filter(|(_, _, f)| f.extended && f.pgn() == 0xFECA)
        .map(|(_, _, f)| f.bytes()[0])
        .collect();
    assert!(!active_dm1.is_empty(), "expected active J1939 DM1 frames");
    for lamp0 in active_dm1 {
        assert_eq!(
            (lamp0 >> 6) & 3,
            1,
            "J1939 DM1 MIL must be ON (1), not NotAvailable (3), when OBD-II MIL is ON: {lamp0:#04x}"
        );
    }
}

/// Within each modelled engine's J1939 DTC catalogue (Deere Tier 3 and IT4 controllers
/// built from their descriptions, Navistar DT 466 code table), no code produced by the
/// `P1xxx` fallback hash is shared with a catalogued DTC of another SPN, so OBD-II Mode 03
/// never reports two different catalogued faults under one P-code.
#[test]
fn catalogued_j1939_fallback_codes_do_not_alias_other_spns() {
    use std::collections::{BTreeMap, BTreeSet};

    use esim_bench::EngineModel;
    use esim_bench::model::{DEERE, deere_dir, engine_dir};
    use esim_obd2::Dtc;

    let mut catalogues: Vec<(&str, Vec<(u32, u8)>)> = Vec::new();
    for variant in [DEERE, "deere-4045-it4-below-130kw"] {
        let model = EngineModel::load(&deere_dir(), variant).unwrap();
        let mut io = esim_run::EngineIo::build(&model, &deere_dir(), variant, 1.0e-3).unwrap();
        if variant != DEERE {
            for code in esim_run::it4::IT4_DTCS {
                if !io
                    .extra_dtcs
                    .iter()
                    .any(|&(s, f, _)| (s, f) == (code.0, code.1))
                {
                    io.extra_dtcs.push(code);
                }
            }
        }
        let ecu = esim_ecu::Ecu::build(&io.ecu, &io.extra_dtcs, 2.0e-5).unwrap();
        catalogues.push((variant, ecu.dtcs().iter().map(|d| (d.spn, d.fmi)).collect()));
    }
    let codes =
        std::fs::read_to_string(engine_dir("navistar-dt466").join("navistar-dt466.codes.toml"))
            .unwrap();
    let dt466 = esim_navistar::spec::parse_codes(&codes, &|_| Ok(0.5)).unwrap();
    catalogues.push((
        "navistar-dt466",
        dt466.iter().map(|c| (c.spn, c.fmi)).collect(),
    ));

    let mut fallback_count = 0;
    for (engine, dtcs) in &catalogues {
        let mut spns_by_code: BTreeMap<Dtc, BTreeSet<u32>> = BTreeMap::new();
        for &(spn, fmi) in dtcs {
            spns_by_code
                .entry(Dtc::from_j1939(spn, fmi))
                .or_default()
                .insert(spn);
        }
        for &(spn, fmi) in dtcs {
            if Dtc::explicit_j1939(spn, fmi).is_some() {
                continue;
            }
            fallback_count += 1;
            let code = Dtc::from_j1939(spn, fmi);
            let spns = &spns_by_code[&code];
            assert_eq!(
                spns.len(),
                1,
                "{engine}: fallback {} of SPN {spn} FMI {fmi} aliases SPNs {spns:?}",
                code.format()
            );
        }
    }
    // Non-vacuity: the catalogues do contain DTCs without an explicit SAE mapping.
    assert!(fallback_count > 0);
}
