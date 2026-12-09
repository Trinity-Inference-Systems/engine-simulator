"""TLA+ TLC model checking and standalone Python Z3 SMT specification checks.

TLA+ tests invoke the real TLC model checker (`tlc2.TLC` from pinned `tla2tools.jar` v1.7.4,
downloaded via `scripts/fetch-tlc`) directly on `docs/formal/EcuFaultMachine.tla` for both
J20 modes (`SilentAtHeal = TRUE` and `FALSE`), with guarded DM3/DM11 (no `ELSE UNCHANGED`
stuttering branches) and negative mutation controls proving TLC catches the pre-fix DM3
ghost-DTC bug and missing state-transition arms. The spec models a single DTC; live
conformance against the compiled Rust `esim_ecu::Ecu` runs directly from TLC's exported
state graph in `crates/esim-run/tests/tla_conformance.rs` on the ECU-side state variables,
while client-side timeout variables are checked inside TLC only.

Z3 SMT tests check standalone Python models of J1939/OBD-II/J1587 bit-packing, cubic
orifice regularization, and ECU DM3/DM11 transitions (`unsat` on negated properties).
These prove properties of the specification formulas rather than the Rust source directly;
compiled Rust behavior is verified by exhaustive unit tests in `esim-j1939`, `esim-j1587`,
`esim-obd2`, and `esim-ecu`, plus `proptest` suites and `tla_conformance.rs`.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any, cast

import pytest
import z3

ROOT = Path(__file__).resolve().parent.parent
TLA_DIR = ROOT / "docs" / "formal"
TLA_SPEC = TLA_DIR / "EcuFaultMachine.tla"
TLA_CFG_SILENT = TLA_DIR / "EcuFaultMachine.cfg"
TLA_CFG_NOTIFY = TLA_DIR / "EcuFaultMachineNotify.cfg"

_TLC_STATES_RE = re.compile(r"(\d+)\s+states generated,\s+(\d+)\s+distinct states found")


def _prove(claim: Any, description: str) -> None:
    """Proves `claim` holds universally by verifying `Not(claim)` is UNSAT."""
    s = z3.Solver()
    s.add(z3.Not(claim))
    result = s.check()
    assert result == z3.unsat, f"Counterexample to {description}: {s.model()}"


def _bv_if(cond: Any, a: z3.BitVecRef, b: z3.BitVecRef) -> z3.BitVecRef:
    return cast(z3.BitVecRef, z3.If(cond, a, b))


def _int_if(cond: Any, a: Any, b: Any) -> z3.ArithRef:
    return cast(z3.ArithRef, z3.If(cond, a, b))


def _real_if(cond: Any, a: Any, b: Any) -> z3.ArithRef:
    return cast(z3.ArithRef, z3.If(cond, a, b))


def _bool_if(cond: Any, a: Any, b: Any) -> z3.BoolRef:
    return cast(z3.BoolRef, z3.If(cond, a, b))


def _resolve_tlc() -> tuple[str, Path]:
    """Locates `java` and `tla2tools.jar`. Fails hard in CI; skips only locally if absent."""
    java = shutil.which("java")
    candidates = [
        Path(os.environ["ESIM_TLC_JAR"]) if os.environ.get("ESIM_TLC_JAR") else None,
        ROOT / "target" / "tools" / "tla2tools.jar",
    ]
    jar = next((p for p in candidates if p is not None and p.is_file()), None)
    if java is None or jar is None:
        msg = (
            "TLC model checker unavailable (need `java` and `target/tools/tla2tools.jar`; "
            "run `./scripts/fetch-tlc`)"
        )
        if os.environ.get("CI") == "true":
            pytest.fail(msg)
        pytest.skip(msg)
    return java, jar


def _run_tlc(spec: Path, cfg: Path, metadir: Path) -> subprocess.CompletedProcess[str]:
    java, jar = _resolve_tlc()
    # TLC v1.7.4 resolves `-config` relative to the `.tla` directory when given another directory.
    run_cfg = cfg
    if cfg.parent.resolve() != spec.parent.resolve():
        run_cfg = spec.parent / cfg.name
        shutil.copy2(cfg, run_cfg)
    return subprocess.run(
        [
            java,
            "-XX:+UseParallelGC",
            "-cp",
            str(jar),
            "tlc2.TLC",
            "-workers",
            "1",
            "-cleanup",
            "-metadir",
            str(metadir),
            "-config",
            run_cfg.name,
            str(spec),
        ],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )


def test_smt_j1939_29bit_can_id_bijection_and_disjointness() -> None:
    """Proves over all 2^29 CAN IDs that PDU1/PDU2 encode/decode is a total bijection."""
    pri = z3.BitVec("pri", 29)
    dp = z3.BitVec("dp", 29)
    pf = z3.BitVec("pf", 29)
    ps = z3.BitVec("ps", 29)
    da = z3.BitVec("da", 29)
    sa = z3.BitVec("sa", 29)

    valid_common = z3.And(
        z3.ULE(pri, 7),
        z3.ULE(dp, 3),
        z3.ULE(pf, 255),
        z3.ULE(ps, 255),
        z3.ULE(da, 255),
        z3.ULE(sa, 255),
    )

    # PDU1 (PF < 240): PGN carries PS = 0; CAN ID embeds DA in bits 8..15.
    pgn1 = (dp << 16) | (pf << 8)
    id1 = (pri << 26) | ((pgn1 | da) << 8) | sa
    dec_pri1 = z3.LShR(id1, 26) & 7
    dec_dp1 = z3.LShR(id1, 24) & 3
    dec_pf1 = z3.LShR(id1, 16) & 0xFF
    dec_ps1 = z3.LShR(id1, 8) & 0xFF
    dec_sa1 = id1 & 0xFF
    dec_pgn1 = (dec_dp1 << 16) | (dec_pf1 << 8)

    _prove(
        z3.Implies(
            z3.And(valid_common, z3.ULT(pf, 240)),
            z3.And(
                dec_pri1 == pri,
                dec_pgn1 == pgn1,
                dec_ps1 == da,
                dec_sa1 == sa,
                z3.ULT(dec_pf1, 240),
            ),
        ),
        "J1939 PDU1 bijection",
    )

    # PDU2 (PF >= 240): PGN carries PS; CAN ID is independent of DA.
    pgn2 = (dp << 16) | (pf << 8) | ps
    id2 = (pri << 26) | (pgn2 << 8) | sa
    dec_pri2 = z3.LShR(id2, 26) & 7
    dec_dp2 = z3.LShR(id2, 24) & 3
    dec_pf2 = z3.LShR(id2, 16) & 0xFF
    dec_sa2 = id2 & 0xFF
    dec_pgn2 = (dec_dp2 << 16) | (dec_pf2 << 8) | (z3.LShR(id2, 8) & 0xFF)

    _prove(
        z3.Implies(
            z3.And(valid_common, z3.UGE(pf, 240)),
            z3.And(
                dec_pri2 == pri,
                dec_pgn2 == pgn2,
                dec_sa2 == sa,
                z3.UGE(dec_pf2, 240),
            ),
        ),
        "J1939 PDU2 bijection",
    )

    # Disjointness: no PDU1 ID can ever collide with any PDU2 ID.
    pf2 = z3.BitVec("pf2", 29)
    id_pdu1 = (pri << 26) | (dp << 24) | (pf << 16) | (da << 8) | sa
    id_pdu2 = (pri << 26) | (dp << 24) | (pf2 << 16) | (ps << 8) | sa
    _prove(
        z3.Implies(
            z3.And(valid_common, z3.ULT(pf, 240), z3.UGE(pf2, 240), z3.ULE(pf2, 255)),
            id_pdu1 != id_pdu2,
        ),
        "J1939 PDU1/PDU2 disjointness",
    )


def test_smt_j1939_dtc_bit_packing_has_no_field_overlap() -> None:
    """Proves `dtc_bytes` packs SPN (19 bits), FMI (5 bits), CM=0, and OC<=126 losslessly."""
    spn = z3.BitVec("spn", 32)
    fmi = z3.BitVec("fmi", 8)
    oc = z3.BitVec("oc", 8)

    b0 = z3.Extract(7, 0, spn)
    b1 = z3.Extract(15, 8, spn)
    b2 = (z3.ZeroExt(5, z3.Extract(2, 0, z3.LShR(spn, 16))) << 5) | (fmi & 0x1F)
    oc_cap = _bv_if(z3.ULE(oc, 126), oc, z3.BitVecVal(126, 8))
    b3 = cast(z3.BitVecRef, oc_cap & z3.BitVecVal(0x7F, 8))

    dec_spn = (
        z3.ZeroExt(24, b0) | (z3.ZeroExt(24, b1) << 8) | (z3.ZeroExt(24, z3.LShR(b2, 5)) << 16)
    )
    dec_fmi = b2 & 0x1F
    dec_cm = z3.LShR(b3, 7)
    dec_oc = b3 & z3.BitVecVal(0x7F, 8)

    _prove(
        z3.Implies(
            z3.And(z3.ULE(spn, 0x7FFFF), z3.ULE(fmi, 31)),
            z3.And(
                dec_spn == spn,
                dec_fmi == fmi,
                dec_cm == 0,
                dec_oc == oc_cap,
                z3.ULE(dec_oc, 126),
            ),
        ),
        "J1939 DTC 4-byte packing",
    )


def test_smt_j1939_linear_encoding_monotone_and_sentinel_disjoint() -> None:
    """Proves J1939 linear parameter scaling + clamping to `[0, raw_max(b)]` is monotone and
    strictly disjoint from the J1939 Error (`0xFE..`) and NotAvailable (`0xFF..`) sentinels
    across 8-, 16-, and 32-bit fields."""
    for bits, rmax, err_lo, na_lo in (
        (8, 250, 0xFE, 0xFF),
        (16, 64_255, 0xFE00, 0xFF00),
        (32, 4_211_081_215, 0xFE00_0000, 0xFF00_0000),
    ):
        x1 = z3.Real(f"x1_{bits}")
        x2 = z3.Real(f"x2_{bits}")
        res = z3.Real(f"res_{bits}")
        off = z3.Real(f"off_{bits}")

        def encode(
            x: z3.ArithRef,
            r: z3.ArithRef = res,
            o: z3.ArithRef = off,
            m: int = rmax,
        ) -> z3.ArithRef:
            scaled = cast(z3.ArithRef, (x - o) / r)
            return _real_if(
                scaled < 0,
                z3.RealVal(0),
                _real_if(scaled > m, z3.RealVal(m), scaled),
            )

        y1 = encode(x1)
        y2 = encode(x2)
        _prove(
            z3.Implies(
                z3.And(res > 0, x1 <= x2),
                z3.And(
                    y1 >= 0,
                    y1 <= rmax,
                    y1 <= y2,
                    y1 < err_lo,
                    y2 < err_lo,
                    y2 < na_lo,
                ),
            ),
            f"J1939 {bits}-bit linear encoding monotonicity and sentinel disjointness",
        )


def test_smt_obd2_dtc_two_byte_bijection() -> None:
    """Proves SAE J2012 / OBD-II 2-byte DTC encoding is a total bijection over all 2^16 codes."""
    prefix = z3.BitVec("prefix", 8)
    d1 = z3.BitVec("d1", 8)
    d2 = z3.BitVec("d2", 8)
    d3 = z3.BitVec("d3", 8)
    d4 = z3.BitVec("d4", 8)

    valid = z3.And(
        z3.ULE(prefix, 3),
        z3.ULE(d1, 3),
        z3.ULE(d2, 15),
        z3.ULE(d3, 15),
        z3.ULE(d4, 15),
    )

    hi = (prefix << 6) | (d1 << 4) | d2
    lo = (d3 << 4) | d4

    dec_prefix = z3.LShR(hi, 6) & 3
    dec_d1 = z3.LShR(hi, 4) & 3
    dec_d2 = hi & 0x0F
    dec_d3 = z3.LShR(lo, 4) & 0x0F
    dec_d4 = lo & 0x0F

    _prove(
        z3.Implies(
            valid,
            z3.And(
                dec_prefix == prefix,
                dec_d1 == d1,
                dec_d2 == d2,
                dec_d3 == d3,
                dec_d4 == d4,
            ),
        ),
        "OBD-II 2-byte DTC round-trip (encode -> decode)",
    )

    raw_hi = z3.BitVec("raw_hi", 8)
    raw_lo = z3.BitVec("raw_lo", 8)
    rp = z3.LShR(raw_hi, 6) & 3
    r1 = z3.LShR(raw_hi, 4) & 3
    r2 = raw_hi & 0x0F
    r3 = z3.LShR(raw_lo, 4) & 0x0F
    r4 = raw_lo & 0x0F
    re_hi = (rp << 6) | (r1 << 4) | r2
    re_lo = (r3 << 4) | r4
    _prove(
        z3.And(re_hi == raw_hi, re_lo == raw_lo),
        "OBD-II 2-byte DTC surjectivity (decode -> encode)",
    )


def test_smt_obd2_fallback_p1xxx_fmi_injective_and_1bit_sensitive() -> None:
    """Proves `esim_obd2::j2012::fallback_p1xxx` always lands inside `0x1000..=0x1FFF`,
    is injective over all 32 FMIs for every 19-bit SPN, and changes output whenever any
    single SPN bit in `0..19` is flipped."""

    def fold(spn: z3.BitVecRef, fmi: z3.BitVecRef) -> z3.BitVecRef:
        h = (spn ^ z3.LShR(spn, 7) ^ z3.LShR(spn, 14)) & z3.BitVecVal(0x7F, 32)
        h16 = cast(z3.BitVecRef, z3.Extract(15, 0, h))
        return cast(
            z3.BitVecRef,
            z3.BitVecVal(0x1000, 16) | (h16 << 5) | z3.ZeroExt(8, fmi & z3.BitVecVal(0x1F, 8)),
        )

    spn = z3.BitVec("spn", 32)
    fmi1 = z3.BitVec("fmi1", 8)
    fmi2 = z3.BitVec("fmi2", 8)
    c1 = fold(spn, fmi1)
    c2 = fold(spn, fmi2)

    _prove(
        z3.Implies(
            z3.And(z3.ULE(spn, 0x7FFFF), z3.ULE(fmi1, 31), z3.ULE(fmi2, 31)),
            z3.And(
                z3.UGE(c1, 0x1000),
                z3.ULE(c1, 0x1FFF),
                z3.Implies(fmi1 != fmi2, c1 != c2),
            ),
        ),
        "fallback_p1xxx P1xxx range and FMI injectivity",
    )

    for bit in range(19):
        flipped = cast(z3.BitVecRef, spn ^ z3.BitVecVal(1 << bit, 32))
        _prove(
            z3.Implies(
                z3.And(z3.ULE(spn, 0x7FFFF), z3.ULE(fmi1, 31)),
                fold(spn, fmi1) != fold(flipped, fmi1),
            ),
            f"fallback_p1xxx single-bit SPN sensitivity (bit {bit})",
        )


def test_smt_j1587_checksum_detects_every_single_byte_error() -> None:
    """Proves J1587 two's-complement checksum catches every single-byte corruption for ALL
    20 valid J1708 wire lengths `2..=21`."""
    for n in range(2, 22):
        data = [z3.BitVec(f"b_{n}_{i}", 8) for i in range(n - 1)]
        total: Any = z3.BitVecVal(0, 8)
        for b in data:
            total = total + b
        csum = -total
        wire = [*data, csum]

        valid_sum: Any = z3.BitVecVal(0, 8)
        for b in wire:
            valid_sum = valid_sum + b
        _prove(valid_sum == 0, f"J1587 checksum sum==0 (len {n})")

        delta = z3.BitVec(f"delta_{n}", 8)
        for idx in range(n):
            corrupt_sum: Any = z3.BitVecVal(0, 8)
            for j, b in enumerate(wire):
                corrupt_sum = corrupt_sum + (b + delta if j == idx else b)
            _prove(
                z3.Implies(delta != 0, corrupt_sum != 0),
                f"J1587 single-byte error detection (len {n}, idx {idx})",
            )


def test_smt_ecu_dtc_inductive_invariants_dm3_and_dm11() -> None:
    """Proves inductive safety invariants of `esim-ecu` DTC lifecycle, including `steps_heal == 0`,
    DM3 ghost-DTC prevention (witnessing the counterexample on the pre-fix rule), and DM11 safety.

    States: 0=Inactive, 1=Pending, 2=Active, 3=PreviouslyActive.
    """
    INACTIVE, PENDING, ACTIVE, PREV = 0, 1, 2, 3

    state = z3.Int("state")
    before = z3.Int("before")
    oc = z3.Int("oc")
    t_mat = z3.Int("t_mat")
    t_heal = z3.Int("t_heal")
    steps_mat = z3.Int("steps_mat")
    steps_heal = z3.Int("steps_heal")
    cond_in = z3.Bool("cond_in")
    enable = z3.Bool("enable")
    forced = z3.Bool("forced")
    suppressed = z3.Bool("suppressed")

    def inv(st: z3.ArithRef, bef: z3.ArithRef, occ: z3.ArithRef) -> Any:
        return z3.And(
            st >= 0,
            st <= 3,
            z3.Or(bef == INACTIVE, bef == PREV),
            occ >= 0,
            occ <= 126,
            z3.Implies(st == ACTIVE, occ >= 1),
            z3.Implies(st == PREV, occ >= 1),
            z3.Implies(z3.And(st == PENDING, bef == PREV), occ >= 1),
        )

    eff_cond = z3.Or(z3.And(cond_in, z3.Not(suppressed)), forced)
    oc_inc = _int_if(oc < 126, oc + 1, 126)

    active_run = z3.Or(enable, forced)
    ns_from_idle = _int_if(eff_cond, _int_if(steps_mat == 0, ACTIVE, PENDING), state)
    nb_from_idle = _int_if(eff_cond, state, before)
    no_from_idle = _int_if(z3.And(eff_cond, steps_mat == 0), oc_inc, oc)

    ns_from_pend = _int_if(eff_cond, _int_if(t_mat + 1 >= steps_mat, ACTIVE, PENDING), before)
    no_from_pend = _int_if(z3.And(eff_cond, t_mat + 1 >= steps_mat), oc_inc, oc)

    ns_from_act = _int_if(eff_cond, ACTIVE, _int_if(t_heal + 1 >= steps_heal, PREV, ACTIVE))

    next_state = _int_if(
        z3.Not(active_run),
        state,
        _int_if(
            z3.Or(state == INACTIVE, state == PREV),
            ns_from_idle,
            _int_if(state == PENDING, ns_from_pend, ns_from_act),
        ),
    )
    next_before = _int_if(
        z3.And(active_run, z3.Or(state == INACTIVE, state == PREV)),
        nb_from_idle,
        before,
    )
    next_oc = _int_if(
        z3.Not(active_run),
        oc,
        _int_if(
            z3.Or(state == INACTIVE, state == PREV),
            no_from_idle,
            _int_if(state == PENDING, no_from_pend, oc),
        ),
    )

    domain = z3.And(steps_mat >= 0, steps_heal >= 0, t_mat >= 0, t_heal >= 0)

    _prove(
        z3.Implies(z3.And(domain, inv(state, before, oc)), inv(next_state, next_before, next_oc)),
        "ECU DTC invariant preservation under diag::step (incl. steps_heal == 0)",
    )

    # Pre-fix DM3 bug counterexample must be satisfiable; fixed DM3 proves UNSAT.
    old_dm3_s = _int_if(state == PREV, INACTIVE, state)
    old_dm3_b = _int_if(state == PREV, INACTIVE, before)
    old_after_false = _int_if(old_dm3_s == PENDING, old_dm3_b, old_dm3_s)
    bug_finder = z3.Solver()
    bug_finder.add(inv(state, before, oc), state != ACTIVE, old_after_false == PREV)
    assert bug_finder.check() == z3.sat, "Old DM3 bug counterexample must be witnessable"

    fix_dm3_s = _int_if(state == PREV, INACTIVE, state)
    fix_dm3_b = _int_if(
        z3.Or(state == PREV, z3.And(state == PENDING, before == PREV)), INACTIVE, before
    )
    fix_dm3_o = _int_if(z3.Or(state == PREV, z3.And(state == PENDING, before == PREV)), 0, oc)

    _prove(
        z3.Implies(inv(state, before, oc), inv(fix_dm3_s, fix_dm3_b, fix_dm3_o)),
        "Fixed DM3 preserves DTC invariant",
    )
    fix_after_false = _int_if(fix_dm3_s == PENDING, fix_dm3_b, fix_dm3_s)
    _prove(
        z3.Implies(z3.And(inv(state, before, oc), state != ACTIVE), fix_after_false != PREV),
        "Fixed DM3 prevents ghost PreviouslyActive resurrection",
    )

    dm11_s = _int_if(state == ACTIVE, INACTIVE, state)
    dm11_b = _int_if(state == ACTIVE, INACTIVE, before)
    dm11_o = _int_if(state == ACTIVE, 0, oc)
    _prove(
        z3.Implies(
            inv(state, before, oc),
            z3.And(
                inv(dm11_s, dm11_b, dm11_o),
                dm11_s != ACTIVE,
                z3.Implies(state == ACTIVE, z3.And(dm11_s == INACTIVE, dm11_o == 0)),
                z3.Implies(state != ACTIVE, z3.And(dm11_s == state, dm11_o == oc)),
            ),
        ),
        "DM11 ClearActive invariant preservation and active-clearing contract",
    )


def test_smt_ecu_hysteresis_prevents_band_chatter() -> None:
    """Proves a signal staying inside `(hi - hyst, hi)` cannot flip the latched condition."""
    hi = z3.Real("hi")
    hyst = z3.Real("hyst")
    x1 = z3.Real("x1")
    x2 = z3.Real("x2")
    prev = z3.Bool("prev")

    def eval_above(x: z3.ArithRef, was: z3.BoolRef) -> z3.BoolRef:
        return _bool_if(was, x >= hi - hyst, x >= hi)

    c1 = eval_above(x1, prev)
    c2 = eval_above(x2, c1)
    in_band = z3.And(x1 > hi - hyst, x1 < hi, x2 > hi - hyst, x2 < hi)
    _prove(
        z3.Implies(z3.And(hyst > 0, in_band), z3.And(c1 == prev, c2 == prev)),
        "Hysteresis dead-band eliminates chatter",
    )


def test_smt_orifice_cubic_regularization_is_positive_and_strictly_monotone() -> None:
    """Proves `esim-flow`'s cubic regularization `a*x + b*x^3` is strictly positive,
    strictly increasing, and C1-matched at `x_lin` for every concave nozzle curve."""
    x_lin: Any = z3.Real("x_lin")
    psi_l: Any = z3.Real("psi_l")
    dpsi_l: Any = z3.Real("dpsi_l")
    x: Any = z3.Real("x")
    a = (3 * psi_l - x_lin * dpsi_l) / (2 * x_lin)
    b = (x_lin * dpsi_l - psi_l) / (2 * x_lin * x_lin * x_lin)

    psi_reg = a * x + b * x * x * x
    dpsi_reg = a + 3 * b * x * x
    psi_at_lin = a * x_lin + b * x_lin * x_lin * x_lin
    dpsi_at_lin = a + 3 * b * x_lin * x_lin

    assumptions = z3.And(
        x_lin > 0,
        psi_l > 0,
        dpsi_l > 0,
        x_lin * dpsi_l < psi_l,
        x > 0,
        x <= x_lin,
    )
    _prove(
        z3.Implies(
            assumptions,
            z3.And(
                psi_reg > 0,
                dpsi_reg > 0,
                psi_at_lin == psi_l,
                dpsi_at_lin == dpsi_l,
            ),
        ),
        "Orifice cubic regularization positivity, monotonicity, and C1 match",
    )


def test_tlc_ecu_fault_machine_silent_at_heal(tmp_path: Path) -> None:
    """Runs the real TLC model checker on `docs/formal/EcuFaultMachine.tla` with
    `SilentAtHeal = TRUE`, verifying TypeInvariant, SafetyInvariant, and
    OcMonotoneWithoutClear over all 52 distinct reachable states."""
    proc = _run_tlc(TLA_SPEC, TLA_CFG_SILENT, tmp_path / "meta-silent")
    out = proc.stdout + proc.stderr
    assert proc.returncode == 0, f"TLC failed:\n{out}"
    assert "Model checking completed. No error has been found." in out, out
    assert "0 states left on queue." in out, out
    m = _TLC_STATES_RE.search(out)
    assert m is not None, f"Could not parse TLC state count:\n{out}"
    assert int(m.group(2)) == 52, f"Expected 52 distinct states, got {m.group(2)}:\n{out}"


def test_tlc_ecu_fault_machine_notify_at_heal(tmp_path: Path) -> None:
    """Runs the real TLC model checker on `docs/formal/EcuFaultMachine.tla` with
    `SilentAtHeal = FALSE`, verifying TypeInvariant, SafetyInvariant, and
    OcMonotoneWithoutClear over all 70 distinct reachable states."""
    proc = _run_tlc(TLA_SPEC, TLA_CFG_NOTIFY, tmp_path / "meta-notify")
    out = proc.stdout + proc.stderr
    assert proc.returncode == 0, f"TLC failed:\n{out}"
    assert "Model checking completed. No error has been found." in out, out
    assert "0 states left on queue." in out, out
    m = _TLC_STATES_RE.search(out)
    assert m is not None, f"Could not parse TLC state count:\n{out}"
    assert int(m.group(2)) == 70, f"Expected 70 distinct states, got {m.group(2)}:\n{out}"


def test_tlc_catches_pre_fix_dm3_ghost_dtc_bug(tmp_path: Path) -> None:
    """Negative control: mutates `Dm3ClearPrevious` back to the pre-fix buggy rule (leaving
    `before = PreviouslyActive` intact when DM3 runs during Pending) and confirms real TLC
    catches the `SafetyInvariant` ghost-DTC violation."""
    tla_text = TLA_SPEC.read_text(encoding="utf-8")
    fixed_arm = (
        '    \\/ /\\ state = "Pending"\n'
        '       /\\ before = "PreviouslyActive"\n'
        '       /\\ state\' = "Pending"\n'
        '       /\\ before\' = "Inactive"\n'
        "       /\\ oc' = 0\n"
        "       /\\ tMature' = tMature\n"
        "       /\\ tHeal' = tHeal\n"
        "       /\\ dm3Cleared' = TRUE\n"
        "       /\\ UNCHANGED <<clientActive, ticksSinceDm1>>\n"
    )
    buggy_arm = (
        '    \\/ /\\ state = "Pending"\n'
        '       /\\ before = "PreviouslyActive"\n'
        "       /\\ UNCHANGED <<state, before, oc, tMature, tHeal, clientActive, ticksSinceDm1>>\n"
        "       /\\ dm3Cleared' = TRUE\n"
    )
    assert fixed_arm in tla_text, "expected Pending-with-PreviouslyActive arm in TLA+ spec"
    mutated = tmp_path / "EcuFaultMachine.tla"
    mutated.write_text(tla_text.replace(fixed_arm, buggy_arm), encoding="utf-8")

    proc = _run_tlc(mutated, TLA_CFG_SILENT, tmp_path / "meta-bug")
    out = proc.stdout + proc.stderr
    assert proc.returncode != 0, f"TLC should reject the pre-fix DM3 bug:\n{out}"
    assert "Invariant SafetyInvariant is violated" in out, out


def test_tlc_catches_missing_step_case_arm(tmp_path: Path) -> None:
    """Negative control: drops the `Pending` CASE arm from `Step(cond)` (with guarded
    DM3/DM11 having no `ELSE UNCHANGED` fallback) and confirms TLC catches the missing
    transition natively without any wrapper around `Next`."""
    tla_text = TLA_SPEC.read_text(encoding="utf-8")
    start = tla_text.index('      [] state = "Pending" ->')
    end = tla_text.index('      [] state = "Active" ->')
    mutated = tmp_path / "EcuFaultMachine.tla"
    mutated.write_text(tla_text[:start] + tla_text[end:], encoding="utf-8")

    proc = _run_tlc(mutated, TLA_CFG_SILENT, tmp_path / "meta-missing-arm")
    out = proc.stdout + proc.stderr
    assert proc.returncode != 0, f"TLC should fail when Pending arm is dropped:\n{out}"
    assert "TLC encountered a CASE with no conditions true." in out, out
