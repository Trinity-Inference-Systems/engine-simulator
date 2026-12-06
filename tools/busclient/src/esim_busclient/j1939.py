"""J1939 identifiers, raw parameter values and DTC lists, for the sample client."""

from __future__ import annotations

from dataclasses import dataclass

from .groups import Param

GLOBAL = 0xFF


@dataclass(frozen=True)
class Ident:
    """A split 29-bit identifier."""

    priority: int
    pgn: int
    da: int
    sa: int


def split_id(can_id: int) -> Ident:
    """Priority, PGN, destination and source of a 29-bit identifier."""
    can_id &= 0x1FFFFFFF
    pf = (can_id >> 16) & 0xFF
    ps = (can_id >> 8) & 0xFF
    dp = (can_id >> 24) & 0x3
    if pf < 240:
        return Ident((can_id >> 26) & 7, (dp << 16) | (pf << 8), ps, can_id & 0xFF)
    return Ident((can_id >> 26) & 7, (dp << 16) | (pf << 8) | ps, GLOBAL, can_id & 0xFF)


def make_id(priority: int, pgn: int, da: int, sa: int) -> int:
    """The identifier of `pgn` from `sa` to `da` (ignored for PDU2)."""
    pf = (pgn >> 8) & 0xFF
    base = (pgn & 0x3FF00) | da if pf < 240 else pgn & 0x3FFFF
    return ((priority & 7) << 26) | (base << 8) | sa


def raw_value(data: bytes, p: Param) -> int | None:
    """The raw value of `p` in `data` (least significant byte first), `None` if missing."""
    start = (p.byte - 1) * 8 + (p.bit - 1)
    if start < 0 or (start + p.bits + 7) // 8 > len(data):
        return None
    value = int.from_bytes(data, "little")
    return (value >> start) & ((1 << p.bits) - 1)


def classify(raw: int, bits: int) -> str:
    """`ok`, `error` or `na` for a raw value of `bits` bits (J1939 ranges: the top byte
    `FE` is the error indicator, all ones not available)."""
    if bits < 8:
        ones = (1 << bits) - 1
        if raw == ones:
            return "na"
        if raw == ones - 1:
            return "error"
        return "ok"
    top = raw >> (bits - 8)
    if top == 0xFF:
        return "na"
    if top == 0xFE:
        return "error"
    return "ok"


def parse_dtcs(payload: bytes) -> list[tuple[int, int, int]]:
    """The (SPN, FMI, OC) list of a DM1/DM2 payload; the no-DTC pattern gives []."""
    out: list[tuple[int, int, int]] = []
    i = 2
    while i + 4 <= len(payload):
        b = payload[i : i + 4]
        spn = b[0] | (b[1] << 8) | ((b[2] >> 5) << 16)
        fmi = b[2] & 0x1F
        oc = b[3] & 0x7F
        if not (spn == 0 and fmi == 0 and oc == 0):
            out.append((spn, fmi, oc))
        i += 4
    return out


def lamps(payload: bytes) -> dict[str, int]:
    """Amber warning and red stop lamp states of a DM1/DM2 payload."""
    if len(payload) < 2:
        return {"awl": 3, "rsl": 3}
    return {"awl": (payload[0] >> 2) & 3, "rsl": (payload[0] >> 4) & 3}


def name_function(name: bytes) -> int:
    """The function field of an 8-byte NAME."""
    return name[5]


def parse_candump(line: str) -> tuple[float, int, bytes] | None:
    """`(seconds) iface ID#DATA` → (t, id, data) for extended data frames."""
    parts = line.split()
    if len(parts) < 3 or not parts[0].startswith("(") or not parts[0].endswith(")"):
        return None
    try:
        t = float(parts[0][1:-1])
        ident, sep, data = parts[2].partition("#")
        if sep != "#" or len(ident) != 8 or data.startswith("R"):
            return None
        return t, int(ident, 16), bytes.fromhex(data)
    except ValueError:
        return None
