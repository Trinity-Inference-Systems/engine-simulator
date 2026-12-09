"""Layer 3 mutation-testing audit across critical Rust and Python modules.

Applies 24 targeted semantic mutations (boundary off-by-one, guard removal, sign flips,
bit-mask bugs, protocol framing, ECU protection/inhibit logic, unit conversion, Markdown
parsing) one at a time:

1. Verifies the mutated crate still compiles (`build_cmd`, e.g. `cargo test --no-run`) so a
   compile failure is reported as `COMPILE_ERROR` and never miscounted as `KILLED`.
2. Runs the crate/package's fast test suite and records `KILLED` vs `SURVIVED`.
3. Unconditionally restores every mutated file to its exact original bytes on normal exit,
   exception, or `SIGINT`/`SIGTERM`.

Run directly: `uv run python verification/mutation_audit.py`
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class Mutant:
    name: str
    rel_path: str
    target: str
    replacement: str
    cmd: tuple[str, ...]
    build_cmd: tuple[str, ...] | None = None


MUTANTS: tuple[Mutant, ...] = (
    # --- esim-ecu/src/diag.rs ---
    Mutant(
        "ecu-diag: mature off-by-one (>= -> >)",
        "crates/esim-ecu/src/diag.rs",
        "if s.t_mature >= steps_mature {",
        "if s.t_mature > steps_mature {",
        ("cargo", "test", "--release", "-q", "-p", "esim-ecu"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ecu"),
    ),
    Mutant(
        "ecu-diag: heal off-by-one (>= -> >)",
        "crates/esim-ecu/src/diag.rs",
        "if s.t_heal >= steps_heal {",
        "if s.t_heal > steps_heal {",
        ("cargo", "test", "--release", "-q", "-p", "esim-ecu"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ecu"),
    ),
    Mutant(
        "ecu-diag: drop SAE J1939 OC 126 cap",
        "crates/esim-ecu/src/diag.rs",
        "if oc < 126 { oc + 1 } else { 126 }",
        "if oc < 255 { oc + 1 } else { 255 }",
        ("cargo", "test", "--release", "-q", "-p", "esim-ecu"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ecu"),
    ),
    Mutant(
        "ecu-diag: forced loses to suppressed",
        "crates/esim-ecu/src/diag.rs",
        "let cond = (cond && !s.suppressed) || s.forced;",
        "let cond = (cond || s.forced) && !s.suppressed;",
        ("cargo", "test", "--release", "-q", "-p", "esim-ecu"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ecu"),
    ),
    Mutant(
        "ecu-diag: drop Pending revert on false",
        "crates/esim-ecu/src/diag.rs",
        "s.state = s.before;",
        "s.t_mature = 0;",
        ("cargo", "test", "--release", "-q", "-p", "esim-ecu"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ecu"),
    ),
    # --- esim-ddec/src/ecu.rs ---
    Mutant(
        "ddec-ecu: forced loses to suppressed",
        "crates/esim-ddec/src/ecu.rs",
        "let cond = (cond && !r.suppressed) || r.forced;",
        "let cond = (cond || r.forced) && !r.suppressed;",
        ("cargo", "test", "--release", "-q", "-p", "esim-ddec"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ddec"),
    ),
    Mutant(
        "ddec-ecu: heal off-by-one (>= -> >)",
        "crates/esim-ddec/src/ecu.rs",
        "if r.t_off >= n_heal {",
        "if r.t_off > n_heal {",
        ("cargo", "test", "--release", "-q", "-p", "esim-ddec"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-ddec"),
    ),
    # --- esim-navistar/src/ecm.rs ---
    Mutant(
        "navistar-ecm: drop ICP start inhibit in fuel cut",
        "crates/esim-navistar/src/ecm.rs",
        "let (q, limit, demand_q) = if self.shut_down || !running || icp_inhibit {",
        "let (q, limit, demand_q) = if self.shut_down || !running {",
        ("cargo", "test", "--release", "-q", "-p", "esim-navistar"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-navistar"),
    ),
    # --- esim-j1939/src/id.rs & wire.rs ---
    Mutant(
        "j1939-id: PDU1/PDU2 boundary (< 240 -> <= 240)",
        "crates/esim-j1939/src/id.rs",
        "let base = if pf < 240 {",
        "let base = if pf <= 240 {",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1939"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1939"),
    ),
    Mutant(
        "j1939-id: truncate priority mask (& 7 -> & 3)",
        "crates/esim-j1939/src/id.rs",
        "(((priority & 7) as u32) << 26)",
        "(((priority & 3) as u32) << 26)",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1939"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1939"),
    ),
    Mutant(
        "j1939-id: drop reserved bit 48 zeroing on Name",
        "crates/esim-j1939/src/id.rs",
        "| (u64::from(self.vehicle_system & 0x7F) << 49)",
        "| (u64::from(self.vehicle_system & 0x7F) << 48)",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1939"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1939"),
    ),
    Mutant(
        "j1939-wire: sub-byte raw_max collides with Error (- 3 -> - 2)",
        "crates/esim-j1939/src/wire.rs",
        "(1u64 << bits) - 3",
        "(1u64 << bits) - 2",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1939"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1939"),
    ),
    # --- esim-j1587/src/wire.rs & codec.rs ---
    Mutant(
        "j1587-wire: drop two's complement negation on checksum",
        "crates/esim-j1587/src/wire.rs",
        "s.wrapping_neg()",
        "s",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1587"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1587"),
    ),
    Mutant(
        "j1587-wire: PID 1-byte/2-byte boundary (<= 127 -> < 127)",
        "crates/esim-j1587/src/wire.rs",
        "if pid <= 127 {",
        "if pid < 127 {",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1587"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1587"),
    ),
    Mutant(
        "j1587-codec: allow page-shift escape PID 255 in Message::push",
        "crates/esim-j1587/src/codec.rs",
        "if pid > 511 || pid % 256 == 255 {",
        "if pid > 511 {",
        ("cargo", "test", "--release", "-q", "-p", "esim-j1587"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-j1587"),
    ),
    # --- esim-obd2/src/j2012.rs & j1979.rs ---
    Mutant(
        "obd2-j2012: corrupt fallback P1xxx nibble (0x1000 -> 0x2000)",
        "crates/esim-obd2/src/j2012.rs",
        "0x1000 | (spn_fold << 5) | ((fmi & 0x1F) as u16)",
        "0x2000 | (spn_fold << 5) | ((fmi & 0x1F) as u16)",
        ("cargo", "test", "--release", "-q", "-p", "esim-obd2"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-obd2"),
    ),
    Mutant(
        "obd2-j1979: truncate FMI bitmask in fallback (0x1F -> 0x0F)",
        "crates/esim-obd2/src/j2012.rs",
        "((fmi & 0x1F) as u16)",
        "((fmi & 0x0F) as u16)",
        ("cargo", "test", "--release", "-q", "-p", "esim-obd2"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-obd2"),
    ),
    # --- esim-flow/src/lib.rs ---
    Mutant(
        "flow: flip reverse-flow sign",
        "crates/esim-flow/src/lib.rs",
        "if a.p_pa > b.p_pa { mdot } else { -mdot }",
        "if a.p_pa > b.p_pa { mdot } else { mdot }",
        ("cargo", "test", "--release", "-q", "-p", "esim-flow"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-flow"),
    ),
    Mutant(
        "flow: corrupt cubic regularization coeff a",
        "crates/esim-flow/src/lib.rs",
        "let a = (3.0 * psi_lin - x_lin * dpsi_dx_lin) / (2.0 * x_lin);",
        "let a = (2.0 * psi_lin - x_lin * dpsi_dx_lin) / (2.0 * x_lin);",
        ("cargo", "test", "--release", "-q", "-p", "esim-flow"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-flow"),
    ),
    # --- esim-plant/src/aftertreatment.rs ---
    Mutant(
        "aftertreatment: drop soot loading term in dpf_area_factor",
        "crates/esim-plant/src/aftertreatment.rs",
        (
            "let mult = 1.0 + p.k_soot_per_kg * m_soot_kg.max(0.0)"
            " + p.k_ash_per_kg * m_ash_kg.max(0.0);"
        ),
        "let mult = 1.0 + p.k_ash_per_kg * m_ash_kg.max(0.0);",
        ("cargo", "test", "--release", "-q", "-p", "esim-plant", "--test", "aftertreatment"),
        (
            "cargo",
            "test",
            "--release",
            "--no-run",
            "-q",
            "-p",
            "esim-plant",
            "--test",
            "aftertreatment",
        ),
    ),
    # --- esim-solve/src/sdirk.rs ---
    Mutant(
        "sdirk: drop stiffly-accurate quadrature weights in step update",
        "crates/esim-solve/src/sdirk.rs",
        "*dst = y[m] + h * acc;",
        "*dst = y[m] + 0.5 * h * acc;",
        ("cargo", "test", "--release", "-q", "-p", "esim-solve"),
        ("cargo", "test", "--release", "--no-run", "-q", "-p", "esim-solve"),
    ),
    # --- tools/params/src/esim_params/units.py ---
    Mutant(
        "units: omit barometer offset for gauge pressure",
        "tools/params/src/esim_params/units.py",
        "return si + barometer_pa, conv.si_unit",
        "return si, conv.si_unit",
        (
            "uv",
            "run",
            "--no-sync",
            "pytest",
            "-q",
            "tools/params/tests/test_units.py",
            "verification/test_properties.py",
        ),
    ),
    Mutant(
        "units: drop conversion offset (breaks degC/degF)",
        "tools/params/src/esim_params/units.py",
        "si = conv.factor * value + conv.offset",
        "si = conv.factor * value",
        (
            "uv",
            "run",
            "--no-sync",
            "pytest",
            "-q",
            "tools/params/tests/test_units.py",
            "verification/test_properties.py",
        ),
    ),
    # --- tools/ui/src/esim_ui/mdtable.py ---
    Mutant(
        "mdtable: drop ragged-row truncation/padding",
        "tools/ui/src/esim_ui/mdtable.py",
        'return [*cells, *([""] * (width - len(cells)))]',
        "return cells",
        (
            "uv",
            "run",
            "--no-sync",
            "pytest",
            "-q",
            "tools/ui/tests/test_ui.py",
            "verification/test_properties.py",
        ),
    ),
)


def run_audit() -> int:
    active_restore: tuple[Path, str] | None = None

    def _restore_active() -> None:
        nonlocal active_restore
        if active_restore is not None:
            path, orig = active_restore
            path.write_text(orig, encoding="utf-8")
            active_restore = None

    def _on_signal(signum: int, _frame: object) -> None:
        _restore_active()
        sys.exit(128 + signum)

    prev_int = signal.signal(signal.SIGINT, _on_signal)
    prev_term = signal.signal(signal.SIGTERM, _on_signal)

    env = dict(os.environ)
    env["PROPTEST_FILE_FAILURE_PERSISTENCE"] = "off"
    killed = 0
    survived: list[str] = []
    compile_errors: list[str] = []

    try:
        for m in MUTANTS:
            path = ROOT / m.rel_path
            orig = path.read_text(encoding="utf-8")
            count = orig.count(m.target)
            assert count == 1, (
                f"{m.name}: target must occur exactly once in {m.rel_path} (found {count})"
            )
            mutated = orig.replace(m.target, m.replacement, 1)
            active_restore = (path, orig)
            try:
                path.write_text(mutated, encoding="utf-8")
                if m.build_cmd is not None:
                    bld = subprocess.run(
                        m.build_cmd,
                        cwd=ROOT,
                        env=env,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                    )
                    if bld.returncode != 0:
                        compile_errors.append(m.name)
                        print(f"COMPILE_ERROR {m.name}")
                        continue
                res = subprocess.run(
                    m.cmd,
                    cwd=ROOT,
                    env=env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
                if res.returncode != 0:
                    killed += 1
                    print(f"KILLED        {m.name}")
                else:
                    survived.append(m.name)
                    print(f"SURVIVED      {m.name}")
            finally:
                _restore_active()
    finally:
        _restore_active()
        signal.signal(signal.SIGINT, prev_int)
        signal.signal(signal.SIGTERM, prev_term)

    total = len(MUTANTS)
    print(
        f"\nMutation score: {killed}/{total} killed ({100.0 * killed / total:.1f}%), "
        f"{len(survived)} survived, {len(compile_errors)} compile errors"
    )
    if compile_errors:
        print("Compile errors (must fix mutant syntax):", compile_errors)
        return 2
    if survived:
        print("Surviving mutants:", survived)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(run_audit())
