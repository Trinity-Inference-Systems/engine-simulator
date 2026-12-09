"""Verification & formal proof pyramid data and live fast-proof runner for the UI."""

from __future__ import annotations

import re
import subprocess
import sys
import threading
import time
import tomllib
from collections import Counter
from pathlib import Path
from typing import Any

from esim_conformance.runner import ROOT
from srcdb.cite import check_citations
from srcdb.repo import Repo

from . import provenance

PYTEST_LINE_RE = re.compile(r"^(verification/[^\s]+::[^\s]+)\s+(PASSED|FAILED|SKIPPED)")
RUST_TEST_RE = re.compile(r"^test\s+([A-Za-z0-9_:]+)\s+\.\.\.\s+(ok|FAILED)")


def _count_matches(paths: list[Path], pattern: str) -> int:
    rx = re.compile(pattern, re.MULTILINE)
    total = 0
    for path in paths:
        if path.is_file():
            total += len(rx.findall(path.read_text(encoding="utf-8")))
    return total


def _corpus_stats() -> dict[str, Any]:
    corpus = provenance.corpus()
    verif = Counter(str(f.data.get("verification", "exact")) for f in corpus.facts)
    stored_records = sum(1 for r in corpus.records.values() if r.data.get("blob"))
    cited_records = len({str(f.data.get("source")) for f in corpus.facts if f.data.get("source")})
    cite_report = check_citations(Repo(ROOT), [ROOT / "docs"])
    return {
        "records": len(corpus.records),
        "cited_records": cited_records,
        "stored_records": stored_records,
        "facts": len(corpus.facts),
        "verification_breakdown": dict(verif),
        "doc_files": cite_report.files,
        "citations": cite_report.citations,
    }


def _crate_forbids_unsafe(cargo_toml: Path, workspace_unsafe: str) -> bool:
    doc = tomllib.loads(cargo_toml.read_text(encoding="utf-8"))
    if doc.get("lints", {}).get("workspace") is True and workspace_unsafe == "forbid":
        return True
    lint_val = doc.get("lints", {}).get("rust", {}).get("unsafe_code")
    if lint_val == "forbid":
        return True
    return isinstance(lint_val, dict) and lint_val.get("level") == "forbid"


def _rust_workspace_stats() -> dict[str, Any]:
    cargo = tomllib.loads((ROOT / "Cargo.toml").read_text(encoding="utf-8"))
    workspace = cargo.get("workspace", {})
    excluded = set(workspace.get("exclude", []))
    ws_unsafe = str(workspace.get("lints", {}).get("rust", {}).get("unsafe_code", ""))
    manifests = sorted((ROOT / "crates").glob("*/Cargo.toml"))
    workspace_crates: list[str] = []
    excluded_crates: list[str] = []
    forbid_unsafe_count = 0
    for manifest in manifests:
        name = manifest.parent.name
        if f"crates/{name}" in excluded:
            excluded_crates.append(name)
        else:
            workspace_crates.append(name)
        if _crate_forbids_unsafe(manifest, ws_unsafe):
            forbid_unsafe_count += 1
    prop_files = sorted((ROOT / "crates").glob("*/tests/props.rs"))
    proptest_fns = _count_matches(prop_files, r"^\s*#\[test\]")
    return {
        "edition": workspace.get("package", {}).get("edition", "2024"),
        "unsafe_code": ws_unsafe,
        "crate_count": len(workspace_crates),
        "total_crate_count": len(manifests),
        "excluded_crates": excluded_crates,
        "forbid_unsafe_count": forbid_unsafe_count,
        "crates": workspace_crates,
        "proptest_crates": [p.parent.parent.name for p in prop_files],
        "proptest_count": proptest_fns,
    }


def _verification_file_stats() -> dict[str, Any]:
    vdir = ROOT / "verification"
    arch_tests = _count_matches([vdir / "test_architecture.py"], r"^def test_")
    hyp_tests = _count_matches([vdir / "test_properties.py"], r"^def test_")
    smt_tests = _count_matches([vdir / "test_formal_smt.py"], r"^def test_smt_")
    tlc_tests = _count_matches([vdir / "test_formal_smt.py"], r"^def test_tlc_")
    mut_count = _count_matches([vdir / "mutation_audit.py"], r"^\s*Mutant\(")
    tla_path = ROOT / "docs" / "formal" / "EcuFaultMachine.tla"
    tla_text = tla_path.read_text(encoding="utf-8") if tla_path.is_file() else ""
    det_path = ROOT / "crates" / "esim-run" / "tests" / "determinism.rs"
    det_tests = _count_matches([det_path], r"^\s*#\[test\]")
    fuzz_path = ROOT / "crates" / "esim-run" / "tests" / "fuzz_replay.rs"
    fuzz_tests = _count_matches([fuzz_path], r"^\s*#\[test\]")
    return {
        "architecture_tests": arch_tests,
        "hypothesis_tests": hyp_tests,
        "smt_tests": smt_tests,
        "tlc_tests": tlc_tests,
        "mutants": mut_count,
        "determinism_tests": det_tests,
        "fuzz_replay_tests": fuzz_tests,
        "tla_spec": tla_text,
        "has_deny": (ROOT / "deny.toml").is_file(),
        "has_ci": (ROOT / ".gitlab-ci.yml").is_file(),
    }


def overview() -> dict[str, Any]:
    """Structured overview of the verification layers and provenance corpus health."""
    corpus = _corpus_stats()
    rust = _rust_workspace_stats()
    vf = _verification_file_stats()

    excluded_note = (
        f" (+{len(rust['excluded_crates'])} excluded: {', '.join(rust['excluded_crates'])})"
        if rust["excluded_crates"]
        else ""
    )
    unsafe_metric = (
        f'unsafe_code = "{rust["unsafe_code"]}" across all {rust["total_crate_count"]} crates'
        if rust["forbid_unsafe_count"] == rust["total_crate_count"]
        else (
            f'unsafe_code = "{rust["unsafe_code"]}" '
            f"({rust['forbid_unsafe_count']}/{rust['total_crate_count']} crates; workspace lint)"
        )
    )

    layers: list[dict[str, Any]] = [
        {
            "number": 1,
            "name": "Codebase shape",
            "tagline": "Make illegal states unrepresentable at type boundaries",
            "metrics": [
                f"{rust['crate_count']} workspace Rust {rust['edition']} crates{excluded_note}",
                unsafe_metric,
                "Sum-typed scenario schedule (GovernorKind, DynoKind)",
            ],
            "artifacts": [
                "Cargo.toml",
                "crates/esim-run/src/scenario.rs",
                "crates/esim-maint/src/plant.rs",
            ],
        },
        {
            "number": 2,
            "name": "Static analysis & boundaries",
            "tagline": "Automated layer rules, dependency policy, lints, and dead-code checks",
            "metrics": [
                "clippy --all-targets -D warnings",
                "cargo deny (advisories, licenses, bans, sources)"
                if vf["has_deny"]
                else "cargo deny",
                f"{vf['architecture_tests']} architecture & vulture checks",
                "ruff + basedpyright (0 errors)",
            ],
            "artifacts": [
                "deny.toml",
                "verification/test_architecture.py",
                "pyproject.toml",
            ],
        },
        {
            "number": 3,
            "name": "Property, fuzz & mutation testing",
            "tagline": "Randomized domain invariants and semantic mutant kills",
            "metrics": [
                (
                    f"{rust['proptest_count']} Rust property tests in "
                    f"{len(rust['proptest_crates'])} proptest suites"
                ),
                f"{vf['hypothesis_tests']} Python Hypothesis & parser fuzz tests",
                (
                    f"{vf['mutants']} semantic mutants defined "
                    "(run on demand via verification/mutation_audit.py)"
                ),
            ],
            "artifacts": [
                *(f"crates/{c}/tests/props.rs" for c in rust["proptest_crates"]),
                "verification/test_properties.py",
                "verification/mutation_audit.py",
            ],
        },
        {
            "number": 4,
            "name": "State-machine & specification checks (TLC & Python Z3)",
            "tagline": (
                "Single-DTC TLC graph replay against compiled Rust Ecu and standalone "
                "Python Z3 specification checks"
            ),
            "metrics": [
                (
                    f"{vf['tlc_tests']} TLA+ TLC model checker runs "
                    "(docs/formal/EcuFaultMachine.tla: single DTC, SilentAtHeal TRUE/FALSE "
                    "52 and 70 states + negative mutation controls)"
                ),
                (
                    "Live TLC state-graph conformance against compiled Rust Ecu on ECU-side "
                    "transitions (crates/esim-run/tests/tla_conformance.rs; client-side timeout "
                    "vars checked inside TLC only)"
                ),
                (
                    f"{vf['smt_tests']} standalone Python Z3 specification checks "
                    "(bit-packing, cubic orifice, ECU DM3/DM11 formulas; separate from Rust)"
                ),
                (
                    "Exhaustive compiled Rust unit tests over u8/19-bit wire and counter "
                    "primitives (make_id, raw_max, pid_fixed_len, fallback_p1xxx, "
                    "next_occurrence_count)"
                ),
            ],
            "artifacts": [
                "docs/formal/EcuFaultMachine.tla",
                "docs/formal/EcuFaultMachine.cfg",
                "docs/formal/EcuFaultMachineNotify.cfg",
                "crates/esim-run/tests/tla_conformance.rs",
                "verification/test_formal_smt.py",
            ],
        },
        {
            "number": 5,
            "name": "Runtime bookkeeping, fuzzing & deterministic replay",
            "tagline": (
                "Ledger conservation checks, seeded multi-fault fuzzing, and SHA-256 digests"
            ),
            "metrics": [
                f"{vf['determinism_tests']} multi-engine SHA-256 replay tests (5 variants + CA)",
                (
                    f"{vf['fuzz_replay_tests']} seeded multi-fault & bus-fuzz replay suites "
                    "(crates/esim-run/tests/fuzz_replay.rs)"
                ),
                "Runtime mass/burned-mass/energy ledger bookkeeping (catches sink/wiring drift)",
            ],
            "artifacts": [
                "crates/esim-run/tests/determinism.rs",
                "crates/esim-run/tests/fuzz_replay.rs",
                "crates/esim-engine/src/ledger.rs",
            ],
        },
        {
            "number": 6,
            "name": "Provenance & CI feedback loop",
            "tagline": "Source-checked facts, resolved citations, and CI verification gates",
            "metrics": [
                (
                    f"{corpus['facts']} facts across {corpus['cited_records']} cited sources "
                    f"({corpus['records']} records catalogued; srcdb verify checks quotes locally)"
                ),
                f"{corpus['citations']} Markdown citations in {corpus['doc_files']} docs",
                "./scripts/check --quick & GitLab CI" if vf["has_ci"] else "./scripts/check",
            ],
            "artifacts": [
                "scripts/check",
                ".gitlab-ci.yml",
                "sources/README.md",
            ],
        },
    ]

    case_studies = [
        {
            "title": "J1939 DM3 cleared DTCs could return from Pending",
            "layer": "Layer 4 · Z3 SMT and TLA+",
            "summary": (
                "Modelling Ecu::service(DiagService::ClearPrevious) in Z3 and TLA+ showed that "
                "clearing a PreviouslyActive DTC while it sat in Pending left its stored `before` "
                "state intact. When the condition dropped back to false, diag::step restored the "
                "cleared DTC with its old occurrence count. Fixed in crates/esim-ecu/src/ecu.rs, "
                "reproduced as a Z3 counterexample on the old rule, and proved UNSAT on the fix."
            ),
            "file": "crates/esim-ecu/src/ecu.rs",
        },
        {
            "title": "Mutation audit found three untested ECU fault transitions",
            "layer": "Layer 3 · Mutation testing",
            "summary": (
                "The first mutation run killed 9 of 12 mutants (75 %), leaving three transitions "
                "in esim-ecu/src/diag.rs uncovered: the exact heal step count, the SAE J1939 "
                "occurrence-count cap at 126, and Pending reverting to `before` when the condition "
                "clears. Adding behavioral tests brought the score to 12 of 12, and the suite has "
                "since expanded to cross-crate semantic mutants (verification/mutation_audit.py)."
            ),
            "file": "verification/mutation_audit.py",
        },
        {
            "title": "SDIRK stage update vs. discrete burned-mass conservation",
            "layer": "Layer 5 · Runtime invariants",
            "summary": (
                "Replacing the SDIRK final update y + h * sum(b_j * F_j) with y + K_s broke exact "
                "discrete burned-mass conservation during shutdown coast-down when burned mass "
                "decayed below 1e-18 kg. The runtime InvariantMonitor caught the residual across "
                "Deere, Series 60, and CAN-capture tests, and restoring the quadrature sum closed "
                "the ledger to machine tolerance."
            ),
            "file": "crates/esim-solve/src/sdirk.rs",
        },
    ]

    return {
        "corpus": corpus,
        "rust": rust,
        "mutants": vf["mutants"],
        "fuzz_replay_tests": vf["fuzz_replay_tests"],
        "layers": layers,
        "case_studies": case_studies,
        "tla_spec": vf["tla_spec"],
    }


class Runner:
    """Runs the fast live proof suite on demand from the UI and keeps the latest result."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._stop = threading.Event()
        self._state: dict[str, Any] = {
            "state": "idle",
            "started": None,
            "elapsed_s": None,
            "passed": 0,
            "failed": 0,
            "stages": [],
            "error": "",
        }

    def status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def start(self) -> dict[str, Any]:
        with self._lock:
            if self._state["state"] == "running":
                return dict(self._state)
            self._stop.clear()
            self._state = {
                "state": "running",
                "started": time.time(),
                "elapsed_s": None,
                "passed": 0,
                "failed": 0,
                "stages": [],
                "error": "",
            }
        threading.Thread(target=self._run, daemon=True).start()
        return self.status()

    def stop_all(self) -> None:
        """Stops any active proof subprocess during shutdown."""
        self._stop.set()
        with self._lock:
            proc = self._proc
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)

    def _commands(self) -> list[tuple[str, list[str], str]]:
        return [
            (
                "TLA+ TLC, Python Z3 SMT, Hypothesis & Architecture",
                [sys.executable, "-m", "pytest", "-v", "--tb=short", "verification/"],
                "pytest",
            ),
            (
                "Compiled Rust TLC Graph Conformance",
                ["cargo", "test", "--release", "-p", "esim-run", "--test", "tla_conformance"],
                "cargo",
            ),
            (
                "Multi-Engine Byte-Identical Replay (SHA-256)",
                ["cargo", "test", "--release", "-p", "esim-run", "--test", "determinism"],
                "cargo",
            ),
            (
                "Seeded Multi-Fault & Bus Fuzz Replay",
                ["cargo", "test", "--release", "-p", "esim-run", "--test", "fuzz_replay"],
                "cargo",
            ),
            (
                "Dependency & Advisory Policy (cargo-deny)",
                ["cargo", "deny", "check", "advisories", "licenses", "bans", "sources"],
                "deny",
            ),
        ]

    def _run_stage(self, name: str, cmd: list[str], kind: str) -> dict[str, Any]:
        st = time.monotonic()
        cmd_label = " ".join(cmd[2:] if cmd[0] == sys.executable else cmd)
        proc: subprocess.Popen[str] | None = None
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=ROOT,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            with self._lock:
                self._proc = proc
            stdout, stderr = proc.communicate(timeout=120)
            returncode = proc.returncode
        except subprocess.TimeoutExpired:
            if proc is not None:
                proc.kill()
                proc.communicate()
            dt = round(time.monotonic() - st, 2)
            return {
                "name": name,
                "command": cmd_label,
                "ok": False,
                "elapsed_s": dt,
                "passed": 0,
                "failed": 1,
                "items": [{"name": cmd_label, "status": "failed"}],
                "tail": f"timed out after 120 s: {cmd_label}",
            }
        except OSError as exc:
            dt = round(time.monotonic() - st, 2)
            return {
                "name": name,
                "command": cmd_label,
                "ok": False,
                "elapsed_s": dt,
                "passed": 0,
                "failed": 1,
                "items": [{"name": cmd_label, "status": "failed"}],
                "tail": f"{type(exc).__name__}: {exc}",
            }
        finally:
            with self._lock:
                if self._proc is proc:
                    self._proc = None

        dt = round(time.monotonic() - st, 2)
        combined = (stdout + "\n" + stderr).strip()
        items: list[dict[str, str]] = []
        if kind == "pytest":
            for line in combined.splitlines():
                m = PYTEST_LINE_RE.match(line.strip())
                if m:
                    items.append({"name": m.group(1), "status": m.group(2).lower()})
        elif kind == "cargo":
            for line in combined.splitlines():
                m = RUST_TEST_RE.match(line.strip())
                if m:
                    st_val = "passed" if m.group(2) == "ok" else "failed"
                    items.append({"name": m.group(1), "status": st_val})
        else:
            items.append(
                {
                    "name": "licenses, bans, sources",
                    "status": "passed" if returncode == 0 else "failed",
                }
            )
        p = sum(1 for x in items if x["status"] == "passed")
        f = sum(1 for x in items if x["status"] == "failed")
        if returncode != 0 and f == 0:
            f = 1
        return {
            "name": name,
            "command": cmd_label,
            "ok": returncode == 0,
            "elapsed_s": dt,
            "passed": p,
            "failed": f,
            "items": items,
            "tail": combined[-1200:] if returncode != 0 else "",
        }

    def _run(self) -> None:
        t0 = time.monotonic()
        stages: list[dict[str, Any]] = []
        total_pass = 0
        total_fail = 0
        err = ""
        for name, cmd, kind in self._commands():
            if self._stop.is_set():
                err = "verification interrupted during shutdown"
                total_fail += 1
                break
            stage = self._run_stage(name, cmd, kind)
            if self._stop.is_set():
                err = "verification interrupted during shutdown"
                total_fail += 1
                break
            total_pass += int(stage["passed"])
            total_fail += int(stage["failed"])
            stages.append(stage)
            with self._lock:
                self._state = {
                    "state": "running",
                    "started": self._state["started"],
                    "elapsed_s": round(time.monotonic() - t0, 2),
                    "passed": total_pass,
                    "failed": total_fail,
                    "stages": list(stages),
                    "error": "",
                }

        elapsed = round(time.monotonic() - t0, 2)
        with self._lock:
            self._state = {
                "state": "failed" if (err or total_fail > 0) else "finished",
                "started": self._state["started"],
                "elapsed_s": elapsed,
                "passed": total_pass,
                "failed": total_fail,
                "stages": stages,
                "error": err,
            }
