//! Live TLC-to-Rust conformance tests for `docs/formal/EcuFaultMachine.tla` and boundary
//! checks on the compiled protocol wire primitives.
//!
//! This test invokes the real TLC model checker (`tlc2.TLC -dump dot,actionlabels`) directly
//! on `docs/formal/EcuFaultMachine.tla` (single-DTC model), parses TLC's exported
//! state-transition graph, and verifies every reachable ECU-side state and labeled transition
//! against the compiled production `esim_ecu::Ecu` (client-side timeout variables are checked
//! inside TLC only). A live mutation test confirms that editing the `.tla` file breaks this
//! conformance check.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

use esim_bench::EngineModel;
use esim_bench::model::{DEERE, deere_dir};
use esim_ecu::{DiagService, DtcState, Ecu, GovernorMode, diag};
use esim_j1939::id::{CanFrame, make_id};
use esim_j1939::wire::{dtc_bytes, raw_max};
use esim_obd2::Dtc;
use esim_obd2::j2012::fallback_p1xxx;
use esim_run::EngineIo;
use esim_sensor::EcuInputs;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum TlaAction {
    StepTrue,
    StepFalse,
    Dm3ClearPrevious,
    Dm11ClearActive,
}

/// ECU-side state projected from a node in TLC's exported state graph of
/// `docs/formal/EcuFaultMachine.tla`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct EcuTuple {
    state: u8,
    before: u8,
    oc: u8,
    t_mature: u32,
    t_heal: u32,
    dm3_cleared: bool,
}

#[derive(Debug)]
struct TlaGraph {
    init_id: i64,
    nodes: BTreeMap<i64, EcuTuple>,
    edges: BTreeMap<i64, Vec<(TlaAction, i64)>>,
}

fn state_code(s: DtcState) -> u8 {
    match s {
        DtcState::Inactive => 0,
        DtcState::Pending => 1,
        DtcState::Active => 2,
        DtcState::PreviouslyActive => 3,
    }
}

fn parse_tla_state_str(s: &str) -> Result<u8, String> {
    match s.trim().trim_matches('"') {
        "Inactive" => Ok(0),
        "Pending" => Ok(1),
        "Active" => Ok(2),
        "PreviouslyActive" => Ok(3),
        other => Err(format!("unknown TLA+ state {other:?}")),
    }
}

fn parse_tla_bool(s: &str) -> Result<bool, String> {
    match s.trim() {
        "TRUE" => Ok(true),
        "FALSE" => Ok(false),
        other => Err(format!("unknown TLA+ bool {other:?}")),
    }
}

fn parse_tla_action(s: &str) -> Result<TlaAction, String> {
    match s.trim() {
        "StepTrue" => Ok(TlaAction::StepTrue),
        "StepFalse" => Ok(TlaAction::StepFalse),
        "Dm3ClearPrevious" => Ok(TlaAction::Dm3ClearPrevious),
        "Dm11ClearActive" => Ok(TlaAction::Dm11ClearActive),
        other => Err(format!("unexpected TLC action label {other:?}")),
    }
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates dir")
        .parent()
        .expect("repo root")
        .to_path_buf()
}

fn resolve_tlc_jar() -> PathBuf {
    if let Ok(p) = std::env::var("ESIM_TLC_JAR")
        && !p.is_empty()
    {
        let path = PathBuf::from(p);
        assert!(
            path.is_file(),
            "ESIM_TLC_JAR does not exist: {}",
            path.display()
        );
        return path;
    }
    let default = repo_root().join("target/tools/tla2tools.jar");
    assert!(
        default.is_file(),
        "TLC jar not found at {} (run `./scripts/fetch-tlc`)",
        default.display()
    );
    default
}

/// Runs real `tlc2.TLC -dump dot,actionlabels` on `spec_path` + `cfg_path` and parses the
/// full reachable state-transition graph.
fn run_tlc_graph(spec_path: &Path, cfg_path: &Path) -> Result<TlaGraph, String> {
    static NEXT_ID: AtomicU64 = AtomicU64::new(0);
    let jar = resolve_tlc_jar();
    let seq = NEXT_ID.fetch_add(1, Ordering::Relaxed);
    let work_dir = std::env::temp_dir().join(format!("esim-tla-conf-{}-{seq}", std::process::id()));
    let _ = std::fs::remove_dir_all(&work_dir);
    std::fs::create_dir_all(&work_dir).map_err(|e| format!("create temp dir: {e}"))?;

    let spec_name = spec_path
        .file_name()
        .ok_or_else(|| "spec path has no file name".to_string())?;
    let cfg_name = cfg_path
        .file_name()
        .ok_or_else(|| "cfg path has no file name".to_string())?;
    let local_spec = work_dir.join(spec_name);
    let local_cfg = work_dir.join(cfg_name);
    std::fs::copy(spec_path, &local_spec).map_err(|e| format!("copy spec: {e}"))?;
    std::fs::copy(cfg_path, &local_cfg).map_err(|e| format!("copy cfg: {e}"))?;

    let meta_dir = work_dir.join("meta");
    let dot_path = work_dir.join("graph.dot");
    let output = Command::new("java")
        .arg("-XX:+UseParallelGC")
        .arg("-cp")
        .arg(&jar)
        .arg("tlc2.TLC")
        .arg("-workers")
        .arg("1")
        .arg("-cleanup")
        .arg("-metadir")
        .arg(&meta_dir)
        .arg("-dump")
        .arg("dot,actionlabels")
        .arg(&dot_path)
        .arg("-config")
        .arg(&local_cfg)
        .arg(&local_spec)
        .output()
        .map_err(|e| format!("failed to spawn java/tlc2.TLC: {e}"))?;

    if !output.status.success() {
        let stdout = String::from_utf8_lossy(&output.stdout);
        let stderr = String::from_utf8_lossy(&output.stderr);
        let _ = std::fs::remove_dir_all(&work_dir);
        return Err(format!(
            "TLC exited with {}:\n{stdout}\n{stderr}",
            output.status
        ));
    }

    let dot = std::fs::read_to_string(&dot_path)
        .map_err(|e| format!("read TLC dot dump {}: {e}", dot_path.display()))?;
    let _ = std::fs::remove_dir_all(&work_dir);
    parse_tlc_dot(&dot)
}

fn parse_tlc_dot(dot: &str) -> Result<TlaGraph, String> {
    let mut init_id: Option<i64> = None;
    let mut nodes: BTreeMap<i64, EcuTuple> = BTreeMap::new();
    let mut edges: BTreeMap<i64, Vec<(TlaAction, i64)>> = BTreeMap::new();

    for raw_line in dot.lines() {
        let line = raw_line.trim();
        if line.is_empty()
            || line.starts_with("strict ")
            || line.starts_with("nodesep")
            || line.starts_with("subgraph")
            || line.starts_with("color=")
            || line.starts_with('{')
            || line.starts_with('}')
        {
            continue;
        }
        if let Some((lhs, rhs)) = line.split_once(" -> ") {
            let src: i64 = lhs
                .trim()
                .parse()
                .map_err(|e| format!("bad edge src {lhs:?}: {e}"))?;
            let (dst_str, attr) = rhs
                .split_once(" [")
                .ok_or_else(|| format!("edge missing attrs: {line}"))?;
            let dst: i64 = dst_str
                .trim()
                .parse()
                .map_err(|e| format!("bad edge dst {dst_str:?}: {e}"))?;
            let lbl_start = attr
                .find("label=\"")
                .ok_or_else(|| format!("edge missing label: {line}"))?
                + "label=\"".len();
            let lbl_rest = &attr[lbl_start..];
            let lbl_end = lbl_rest
                .find('"')
                .ok_or_else(|| format!("unterminated edge label: {line}"))?;
            let action = parse_tla_action(&lbl_rest[..lbl_end])?;
            edges.entry(src).or_default().push((action, dst));
        } else if let Some((id_str, attr)) = line.split_once(" [label=\"") {
            let id: i64 = id_str
                .trim()
                .parse()
                .map_err(|e| format!("bad node id {id_str:?}: {e}"))?;
            if attr.contains("style = filled") {
                init_id = Some(id);
            }
            // Extract everything up to the closing quote of the label (unescaping `\"` inside).
            let mut label = String::new();
            let mut chars = attr.chars().peekable();
            while let Some(c) = chars.next() {
                if c == '\\' {
                    if let Some(&next) = chars.peek() {
                        match next {
                            '"' => {
                                chars.next();
                                label.push('"');
                            }
                            'n' => {
                                chars.next();
                                label.push('\n');
                            }
                            '\\' => {
                                chars.next();
                                label.push('\\');
                            }
                            _ => label.push(c),
                        }
                    }
                } else if c == '"' {
                    break;
                } else {
                    label.push(c);
                }
            }
            let mut state = None;
            let mut before = None;
            let mut oc = None;
            let mut t_mature = None;
            let mut t_heal = None;
            let mut dm3_cleared = None;
            for part in label.lines() {
                let p = part.trim().trim_start_matches("/\\").trim();
                let Some((k, v)) = p.split_once('=') else {
                    continue;
                };
                match k.trim() {
                    "state" => state = Some(parse_tla_state_str(v)?),
                    "before" => before = Some(parse_tla_state_str(v)?),
                    "oc" => {
                        oc = Some(
                            v.trim()
                                .parse::<u8>()
                                .map_err(|e| format!("bad oc {v:?}: {e}"))?,
                        );
                    }
                    "tMature" => {
                        t_mature = Some(
                            v.trim()
                                .parse::<u32>()
                                .map_err(|e| format!("bad tMature {v:?}: {e}"))?,
                        );
                    }
                    "tHeal" => {
                        t_heal = Some(
                            v.trim()
                                .parse::<u32>()
                                .map_err(|e| format!("bad tHeal {v:?}: {e}"))?,
                        );
                    }
                    "dm3Cleared" => dm3_cleared = Some(parse_tla_bool(v)?),
                    _ => {}
                }
            }
            let tuple = EcuTuple {
                state: state.ok_or_else(|| format!("node {id} missing state"))?,
                before: before.ok_or_else(|| format!("node {id} missing before"))?,
                oc: oc.ok_or_else(|| format!("node {id} missing oc"))?,
                t_mature: t_mature.ok_or_else(|| format!("node {id} missing tMature"))?,
                t_heal: t_heal.ok_or_else(|| format!("node {id} missing tHeal"))?,
                dm3_cleared: dm3_cleared.ok_or_else(|| format!("node {id} missing dm3Cleared"))?,
            };
            nodes.insert(id, tuple);
        }
    }

    let init_id = init_id.ok_or_else(|| "TLC dot dump had no filled Init node".to_string())?;
    Ok(TlaGraph {
        init_id,
        nodes,
        edges,
    })
}

fn replay_on_real_ecu(io: &EngineIo, ect_idx: usize, actions: &[TlaAction]) -> EcuTuple {
    let mut spec = io.ecu.clone();
    // Diagnostic step runs every 10 ticks = 10 ms -> mature_s = heal_s = 20 ms gives
    // StepsMature = 2 and StepsHeal = 2, matching `docs/formal/EcuFaultMachine.cfg`.
    spec.diag.mature_s = 0.02;
    spec.diag.heal_s = 0.02;
    let mut ecu = Ecu::build(&spec, &[], 2.0e-5).expect("build Deere ECU");
    let mut inputs = EcuInputs::new(spec.inputs.len());
    // Set nominal mid-scale ADC counts (~2.5 V) on all channels so no unintended fault fires.
    inputs.counts.fill(2048);
    let mut diag_step: u64 = 0;
    let mut dm3_cleared = false;
    for &act in actions {
        match act {
            TlaAction::StepTrue | TlaAction::StepFalse => {
                // SPN 110 FMI 3 (`Cond::PinHigh(ect, thi)` with `Enable::Key`):
                // 4095 counts (~5.0 V) trips PinHigh; 2048 counts (~2.5 V) clears it.
                inputs.counts[ect_idx] = if matches!(act, TlaAction::StepTrue) {
                    4095
                } else {
                    2048
                };
                ecu.tick(diag_step * 10, &inputs, GovernorMode::Pedal);
                diag_step += 1;
                let st = ecu.dtc(110, 3).expect("SPN 110.3");
                if st.state == DtcState::Active || st.state == DtcState::PreviouslyActive {
                    dm3_cleared = false;
                }
            }
            TlaAction::Dm3ClearPrevious => {
                ecu.service(DiagService::ClearPrevious);
                dm3_cleared = true;
            }
            TlaAction::Dm11ClearActive => {
                ecu.service(DiagService::ClearActive);
                dm3_cleared = false;
            }
        }
    }
    let st = ecu.dtc(110, 3).expect("SPN 110.3");
    EcuTuple {
        state: state_code(st.state),
        before: state_code(st.before),
        oc: st.oc,
        t_mature: st.t_mature,
        t_heal: st.t_heal,
        dm3_cleared,
    }
}

/// Checks EVERY reachable state and labeled transition in TLC's live graph of `spec_path`
/// against the compiled production Rust `esim_ecu::Ecu`.
fn verify_tla_spec_against_rust_ecu(
    io: &EngineIo,
    ect_idx: usize,
    spec_path: &Path,
    cfg_path: &Path,
    max_oc: u8,
) -> Result<(usize, usize), String> {
    let graph = run_tlc_graph(spec_path, cfg_path)?;

    // BFS over TLC's real graph from the filled Init node to build shortest action traces.
    let mut paths: BTreeMap<i64, Vec<TlaAction>> = BTreeMap::new();
    paths.insert(graph.init_id, Vec::new());
    let mut queue: VecDeque<i64> = VecDeque::new();
    queue.push_back(graph.init_id);
    while let Some(u) = queue.pop_front() {
        let cur_path = paths[&u].clone();
        if let Some(out) = graph.edges.get(&u) {
            for &(act, v) in out {
                if let std::collections::btree_map::Entry::Vacant(e) = paths.entry(v) {
                    let mut next_path = cur_path.clone();
                    next_path.push(act);
                    e.insert(next_path);
                    queue.push_back(v);
                }
            }
        }
    }
    if paths.len() != graph.nodes.len() {
        return Err(format!(
            "unreachable TLC nodes: visited {} of {}",
            paths.len(),
            graph.nodes.len()
        ));
    }

    let project_oc = |t: EcuTuple| EcuTuple {
        oc: t.oc.min(max_oc),
        ..t
    };

    // Check Init state.
    let init_expected = graph.nodes[&graph.init_id];
    let init_actual = project_oc(replay_on_real_ecu(io, ect_idx, &[]));
    if init_actual != init_expected {
        return Err(format!(
            "Init mismatch: Rust={init_actual:?}, TLC={init_expected:?}"
        ));
    }

    // Check EVERY outgoing transition in TLC's real graph AND verify disabled DM3/DM11
    // actions are genuine no-ops on compiled Rust Ecu.
    let mut edges_checked = 0usize;
    for (&src_id, path) in &paths {
        let src_node = graph.nodes[&src_id];
        let mut has_dm3 = false;
        let mut has_dm11 = false;
        if let Some(out) = graph.edges.get(&src_id) {
            for &(act, dst_id) in out {
                if act == TlaAction::Dm3ClearPrevious {
                    has_dm3 = true;
                }
                if act == TlaAction::Dm11ClearActive {
                    has_dm11 = true;
                }
                let mut next_path = path.clone();
                next_path.push(act);
                let actual = project_oc(replay_on_real_ecu(io, ect_idx, &next_path));
                let expected = graph.nodes[&dst_id];
                if actual != expected {
                    return Err(format!(
                        "Rust Ecu diverged from {} on {next_path:?}: Rust={actual:?}, TLC={expected:?}",
                        spec_path.display()
                    ));
                }
                edges_checked += 1;
            }
        }
        // Converse check for guarded services: when TLC disables DM3 or DM11 in `src_node`,
        // calling that service on compiled Rust Ecu must leave (state, before, oc, t_mature, t_heal)
        // completely unchanged.
        let before_svc = replay_on_real_ecu(io, ect_idx, path);
        if !has_dm3 {
            let mut p = path.clone();
            p.push(TlaAction::Dm3ClearPrevious);
            let after_svc = replay_on_real_ecu(io, ect_idx, &p);
            if (
                after_svc.state,
                after_svc.before,
                after_svc.oc,
                after_svc.t_mature,
                after_svc.t_heal,
            ) != (
                before_svc.state,
                before_svc.before,
                before_svc.oc,
                before_svc.t_mature,
                before_svc.t_heal,
            ) {
                return Err(format!(
                    "DM3 disabled in TLC node {src_node:?} yet mutated Rust Ecu: {before_svc:?} -> {after_svc:?}"
                ));
            }
        }
        if !has_dm11 {
            let mut p = path.clone();
            p.push(TlaAction::Dm11ClearActive);
            let after_svc = replay_on_real_ecu(io, ect_idx, &p);
            if (
                after_svc.state,
                after_svc.before,
                after_svc.oc,
                after_svc.t_mature,
                after_svc.t_heal,
            ) != (
                before_svc.state,
                before_svc.before,
                before_svc.oc,
                before_svc.t_mature,
                before_svc.t_heal,
            ) {
                return Err(format!(
                    "DM11 disabled in TLC node {src_node:?} yet mutated Rust Ecu: {before_svc:?} -> {after_svc:?}"
                ));
            }
        }
    }

    Ok((graph.nodes.len(), edges_checked))
}

/// Exhaustively verifies that the compiled production `esim_ecu::Ecu` matches TLC's live
/// exported state-transition graph of `docs/formal/EcuFaultMachine.tla` across BOTH J20
/// configurations (`EcuFaultMachine.cfg` and `EcuFaultMachineNotify.cfg`), plus the full
/// SAE J1939 `oc = 126` saturation and zero-step boundary behaviors.
#[test]
fn compiled_rust_ecu_matches_live_tlc_graph_of_spec() {
    let model = EngineModel::deere().expect("Deere model");
    let io = EngineIo::build(&model, &deere_dir(), DEERE, 1.0e-3).expect("EngineIo");
    let ect_idx = io
        .ecu
        .inputs
        .iter()
        .position(|c| c.id == "ect")
        .expect("ect input channel");

    let formal_dir = repo_root().join("docs/formal");
    let spec = formal_dir.join("EcuFaultMachine.tla");

    let (silent_states, silent_edges) = verify_tla_spec_against_rust_ecu(
        &io,
        ect_idx,
        &spec,
        &formal_dir.join("EcuFaultMachine.cfg"),
        3,
    )
    .expect("SilentAtHeal=TRUE conformance");
    assert_eq!(
        silent_states, 52,
        "unexpected TLC state count (SilentAtHeal=TRUE)"
    );
    assert!(
        silent_edges >= 100,
        "unexpectedly few TLC transitions (SilentAtHeal=TRUE): {silent_edges}"
    );

    let (notify_states, notify_edges) = verify_tla_spec_against_rust_ecu(
        &io,
        ect_idx,
        &spec,
        &formal_dir.join("EcuFaultMachineNotify.cfg"),
        3,
    )
    .expect("SilentAtHeal=FALSE conformance");
    assert_eq!(
        notify_states, 70,
        "unexpected TLC state count (SilentAtHeal=FALSE)"
    );
    assert!(
        notify_edges >= 140,
        "unexpectedly few TLC transitions (SilentAtHeal=FALSE): {notify_edges}"
    );

    // Also verify zero-step boundaries (`steps_mature = 0`, `steps_heal = 0`) and full
    // SAE J1939 OC cap at 126 directly on `esim_ecu::diag::step`.
    let mut st = diag::DtcStatus::default();
    for i in 0..140u64 {
        diag::step(&mut st, true, true, 0, 0, i * 2);
        assert_eq!(st.state, DtcState::Active);
        assert_eq!(st.oc, ((i + 1).min(126)) as u8);
        diag::step(&mut st, false, true, 0, 0, i * 2 + 1);
        assert_eq!(st.state, DtcState::PreviouslyActive);
        assert_eq!(st.oc, ((i + 1).min(126)) as u8);
    }
    assert_eq!(st.oc, 126);
}

/// Negative control: editing `docs/formal/EcuFaultMachine.tla` MUST fail the Rust conformance
/// check, proving the test genuinely reads and checks the `.tla` specification via TLC.
#[test]
fn mutating_tla_spec_breaks_rust_conformance_test() {
    let model = EngineModel::deere().expect("Deere model");
    let io = EngineIo::build(&model, &deere_dir(), DEERE, 1.0e-3).expect("EngineIo");
    let ect_idx = io
        .ecu
        .inputs
        .iter()
        .position(|c| c.id == "ect")
        .expect("ect input channel");

    let formal_dir = repo_root().join("docs/formal");
    let raw = std::fs::read_to_string(formal_dir.join("EcuFaultMachine.tla")).expect("read .tla");
    // Mutate the maturation step rule in the TLA+ spec: mature after 1 step instead of 2.
    let needle = "IF tMature + 1 >= StepsMature THEN";
    assert!(raw.contains(needle), "expected maturation guard in .tla");
    let mutated = raw.replace(needle, "IF tMature + 2 >= StepsMature THEN");

    let tmp_dir = std::env::temp_dir().join(format!("esim-tla-mut-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).expect("create mut dir");
    let mut_spec = tmp_dir.join("EcuFaultMachine.tla");
    std::fs::write(&mut_spec, mutated).expect("write mutated .tla");

    let err = verify_tla_spec_against_rust_ecu(
        &io,
        ect_idx,
        &mut_spec,
        &formal_dir.join("EcuFaultMachine.cfg"),
        3,
    )
    .expect_err("mutated EcuFaultMachine.tla MUST fail conformance against compiled Rust Ecu");
    let _ = std::fs::remove_dir_all(&tmp_dir);
    assert!(
        err.contains("diverged from"),
        "expected conformance divergence error, got: {err}"
    );
}

/// Anchors the Z3 bit-vector models in `verification/test_formal_smt.py` to the compiled Rust
/// wire codecs on boundary and exhaustive inputs (PDU1/PDU2 boundary, `raw_max`, DTC packing,
/// SAE J2012 round-trip, `fallback_p1xxx`, and J1587 checksums).
#[test]
fn compiled_rust_wire_codecs_match_smt_models_on_boundaries() {
    // 1. J1939 29-bit CAN ID PDU1/PDU2 boundary (PF = 0, 239, 240, 255).
    for pri in [0u8, 3, 7] {
        for pf in [0u32, 239, 240, 255] {
            for ps_or_da in [0u8, 0x21, 0xFF] {
                for sa in [0u8, 0xF9, 0xFE] {
                    let pgn = if pf < 240 {
                        pf << 8
                    } else {
                        (pf << 8) | u32::from(ps_or_da)
                    };
                    let id = make_id(pri, pgn, ps_or_da, sa);
                    let f = CanFrame::from_bytes(id, [0; 8], 0);
                    assert_eq!(f.priority(), pri);
                    assert_eq!(f.pgn(), pgn);
                    assert_eq!(f.sa(), sa);
                }
            }
        }
    }

    // 2. J1939 raw_max sentinel separation for 8/16/32-bit fields.
    assert_eq!(raw_max(8), 250);
    assert_eq!(raw_max(16), 64_255);
    assert_eq!(raw_max(32), 4_211_081_215);

    // 3. J1939 4-byte DTC packing boundary values.
    for spn in [0u32, 100, 524_287] {
        for fmi in [0u8, 4, 31] {
            for oc in [0u8, 1, 126, 127, 255] {
                let b = dtc_bytes(spn, fmi, oc);
                let dec_spn =
                    u32::from(b[0]) | (u32::from(b[1]) << 8) | ((u32::from(b[2] >> 5)) << 16);
                let dec_fmi = b[2] & 0x1F;
                let dec_cm = b[3] >> 7;
                let dec_oc = b[3] & 0x7F;
                assert_eq!(dec_spn, spn);
                assert_eq!(dec_fmi, fmi);
                assert_eq!(dec_cm, 0);
                assert_eq!(dec_oc, oc.min(126));
            }
        }
    }

    // 4. Exhaustive 16-bit OBD-II DTC round-trip (all 65,536 values) + `fallback_p1xxx`.
    for raw in 0..=u16::MAX {
        let dtc = Dtc(raw);
        let bytes = dtc.to_bytes();
        assert_eq!(Dtc::from_bytes(bytes), dtc);
        assert_eq!(Dtc::parse(&dtc.format()), Some(dtc));
    }
    for spn in [0u32, 1, 127, 128, 16_384, 524_287] {
        let mut seen = BTreeSet::new();
        for fmi in 0..32u8 {
            let code = fallback_p1xxx(spn, fmi);
            assert!((0x1000..=0x1FFF).contains(&code));
            assert!(seen.insert(code));
        }
        // Single-bit SPN sensitivity across all 19 SPN bits.
        let base = fallback_p1xxx(spn, 0);
        for bit in 0..19u32 {
            assert_ne!(fallback_p1xxx(spn ^ (1 << bit), 0), base);
        }
    }

    // 5. J1587 two's-complement checksum catches every single-byte corruption across 2..=21 bytes.
    for len in 2..=21usize {
        let mut payload = vec![0u8; len - 1];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = ((i as u8).wrapping_mul(37)).wrapping_add(128);
        }
        let mut wire = payload.clone();
        wire.push(esim_j1587::checksum(&payload));
        assert_eq!(wire.len(), len);
        assert!(esim_j1587::Message::parse(&wire).is_ok());
        for idx in 0..len {
            for delta in [1u8, 0x80, 0xFF] {
                let mut bad = wire.clone();
                bad[idx] = bad[idx].wrapping_add(delta);
                assert!(esim_j1587::Message::parse(&bad).is_err());
            }
        }
    }
}
