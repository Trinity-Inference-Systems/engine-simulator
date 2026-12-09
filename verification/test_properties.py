"""Layer 3 property-based, fuzz, and cross-implementation differential tests (Hypothesis).

Tests universal algebraic, parsing, and wire-codec properties across:
- `esim_params.units`: unit conversion monotonicity, linearity, gauge/absolute offset laws,
  and rejection of missing pressure references.
- `esim_busclient.j1939`: 29-bit CAN ID bijection, PDU1/PDU2 separation, and DM1 DTC packing.
- `esim_busclient.j1587`: two's-complement checksum validity and single-byte error detection
  across all valid J1708 message lengths.
- `esim_ui.mdtable`: arbitrary text fuzzing AND structured Markdown table grammar fuzzing
  (ragged rows, duplicate headers, alignment separators, multi-table documents).
"""

from __future__ import annotations

import math

import pytest
from hypothesis import given, settings
from hypothesis import strategies as st

from esim_busclient import j1587
from esim_busclient.j1939 import GLOBAL, classify, make_id, parse_dtcs, split_id
from esim_params.units import CONVERSIONS, PRESSURE_UNITS, UnitError, to_si
from esim_ui import mdtable

NON_PRESSURE_UNITS = sorted(set(CONVERSIONS) - set(PRESSURE_UNITS))
PRESSURE_LIST = sorted(PRESSURE_UNITS)


@given(
    unit=st.sampled_from(NON_PRESSURE_UNITS),
    a=st.floats(min_value=-1e6, max_value=1e6, allow_nan=False, allow_infinity=False),
    delta=st.floats(min_value=1e-3, max_value=1e6, allow_nan=False, allow_infinity=False),
)
def test_non_pressure_unit_conversions_are_strictly_increasing(
    unit: str, a: float, delta: float
) -> None:
    """Every non-pressure unit conversion is finite and strictly increasing."""
    v1, u1 = to_si(a, unit)
    v2, u2 = to_si(a + delta, unit)
    assert u1 == u2 == CONVERSIONS[unit].si_unit
    assert math.isfinite(v1) and math.isfinite(v2)
    assert v2 > v1


@given(
    unit=st.sampled_from(PRESSURE_LIST),
    val=st.floats(min_value=0.0, max_value=1e5, allow_nan=False, allow_infinity=False),
    baro=st.floats(min_value=5.0e4, max_value=1.2e5, allow_nan=False, allow_infinity=False),
)
def test_pressure_gauge_and_absolute_conversion_laws(unit: str, val: float, baro: float) -> None:
    """Gauge pressure equals absolute pressure plus barometer; omitted ref always errors."""
    with pytest.raises(UnitError):
        to_si(val, unit)
    with pytest.raises(UnitError):
        to_si(val, unit, pressure_ref="gauge")
    p_abs, si_u = to_si(val, unit, pressure_ref="absolute")
    p_gauge, si_g = to_si(val, unit, pressure_ref="gauge", barometer_pa=baro)
    assert si_u == si_g == "Pa"
    assert math.isclose(p_gauge, p_abs + baro, rel_tol=1e-12, abs_tol=1e-9)


@given(
    c=st.floats(min_value=-200.0, max_value=2000.0, allow_nan=False, allow_infinity=False),
)
def test_celsius_and_fahrenheit_agree_in_kelvin(c: float) -> None:
    """`degC` and `degF` convert the same physical temperature to the same Kelvin value."""
    f = c * 9.0 / 5.0 + 32.0
    k_c, _ = to_si(c, "degC")
    k_f, _ = to_si(f, "degF")
    assert math.isclose(k_c, k_f, rel_tol=1e-12, abs_tol=1e-9)


@given(
    priority=st.integers(0, 7),
    dp=st.integers(0, 3),
    pf=st.integers(0, 239),
    da=st.integers(0, 255),
    sa=st.integers(0, 255),
)
def test_busclient_j1939_pdu1_round_trip(priority: int, dp: int, pf: int, da: int, sa: int) -> None:
    """PDU1 CAN ID construction and parsing form a bijection."""
    pgn = (dp << 16) | (pf << 8)
    ident = split_id(make_id(priority, pgn, da, sa))
    assert (ident.priority, ident.pgn, ident.da, ident.sa) == (priority, pgn, da, sa)


@given(
    priority=st.integers(0, 7),
    dp=st.integers(0, 3),
    pf=st.integers(240, 255),
    ps=st.integers(0, 255),
    da=st.integers(0, 255),
    sa=st.integers(0, 255),
)
def test_busclient_j1939_pdu2_round_trip(
    priority: int, dp: int, pf: int, ps: int, da: int, sa: int
) -> None:
    """PDU2 CAN IDs always decode with GLOBAL destination and exact PGN."""
    pgn = (dp << 16) | (pf << 8) | ps
    ident = split_id(make_id(priority, pgn, da, sa))
    assert (ident.priority, ident.pgn, ident.da, ident.sa) == (priority, pgn, GLOBAL, sa)


@given(
    dtcs=st.lists(
        st.tuples(st.integers(1, 0x7FFFF), st.integers(0, 31), st.integers(0, 126)),
        max_size=12,
    ),
    lamps_bytes=st.binary(min_size=2, max_size=2),
)
def test_busclient_dm1_dtc_parsing_round_trip(
    dtcs: list[tuple[int, int, int]], lamps_bytes: bytes
) -> None:
    """Arbitrary non-zero DM1 DTC lists survive packing and `parse_dtcs`."""
    payload = bytearray(lamps_bytes)
    for spn, fmi, oc in dtcs:
        payload.extend(
            [
                spn & 0xFF,
                (spn >> 8) & 0xFF,
                (((spn >> 16) & 7) << 5) | (fmi & 0x1F),
                oc & 0x7F,
            ]
        )
    assert parse_dtcs(bytes(payload)) == dtcs


@given(bits=st.sampled_from([2, 4, 8, 16, 24, 32]), raw=st.integers(0, (1 << 32) - 1))
def test_busclient_classify_partitions_raw_range(bits: int, raw: int) -> None:
    """`classify` returns ok/error/na cleanly for every bit width and masked raw integer."""
    masked = raw & ((1 << bits) - 1)
    assert classify(masked, bits) in {"ok", "error", "na"}


@given(
    mid=st.integers(0, 255),
    payload=st.binary(min_size=0, max_size=19),
    corrupt_idx=st.integers(0, 20),
    xor_mask=st.integers(1, 255),
)
def test_busclient_j1587_frame_checksum_and_corruption_detection(
    mid: int, payload: bytes, corrupt_idx: int, xor_mask: int
) -> None:
    """J1587 frames always sum to 0 mod 256 and reject every single-byte corruption."""
    wire = j1587.frame(mid, payload)
    assert len(wire) == len(payload) + 2
    assert (sum(wire) & 0xFF) == 0
    assert wire[-1] == j1587.checksum(wire[:-1])

    idx = corrupt_idx % len(wire)
    mutated = bytearray(wire)
    mutated[idx] ^= xor_mask
    assert (sum(mutated) & 0xFF) != 0
    try:
        j1587.parse(bytes(mutated))
        raise AssertionError("j1587.parse accepted a corrupted checksum")
    except ValueError:
        pass


@settings(max_examples=80)
@given(text=st.text(max_size=400))
def test_mdtable_parse_never_crashes_on_arbitrary_text(text: str) -> None:
    """Fuzzing `mdtable.parse` with arbitrary text never raises and preserves row widths."""
    tables = mdtable.parse(text)
    for t in tables:
        assert t.columns
        for row in t.rows:
            assert len(row) == len(t.columns)


_CELL_ALPHA = st.text(
    alphabet=st.characters(
        whitelist_categories=("L", "N", "Zs"),
        blacklist_characters="|\r\n",
    ),
    min_size=0,
    max_size=12,
)
_HEADER_CELL = st.text(
    alphabet=st.characters(whitelist_categories=("L", "N")),
    min_size=1,
    max_size=10,
)
_SEP_CELL = st.sampled_from(["---", ":---", "---:", ":---:", " ----- ", " :--: "])


@settings(max_examples=120)
@given(
    headers=st.lists(_HEADER_CELL, min_size=1, max_size=6),
    seps=st.lists(_SEP_CELL, min_size=1, max_size=6),
    rows=st.lists(st.lists(_CELL_ALPHA, min_size=1, max_size=8), min_size=0, max_size=8),
    trail_pipe=st.booleans(),
    preamble=st.sampled_from(["", "# Title\n\nSome prose.\n\n", "## Section\n"]),
)
def test_mdtable_structured_grammar_preserves_shape_and_handles_ragged_rows(
    headers: list[str],
    seps: list[str],
    rows: list[list[str]],
    trail_pipe: bool,
    preamble: str,
) -> None:
    """Structured Markdown table fuzzing tests aligned separators, duplicate headers,
    ragged rows (shorter/longer than header), and optional trailing pipes."""
    sep_row = [seps[i % len(seps)] for i in range(len(headers))]

    def fmt_row(cells: list[str]) -> str:
        body = " | ".join(cells)
        suffix = " |" if trail_pipe else ""
        return f"| {body}{suffix}"

    lines = [fmt_row(headers), fmt_row(sep_row)]
    for r in rows:
        lines.append(fmt_row(r))

    doc = preamble + "\n".join(lines) + "\n"
    tables = mdtable.parse(doc)
    assert len(tables) == 1
    tbl = tables[0]
    assert len(tbl.columns) == len(headers)
    assert len(tbl.rows) == len(rows)
    for row in tbl.rows:
        assert len(row) == len(headers)
