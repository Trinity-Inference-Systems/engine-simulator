"""The sample client's logic, independent of I/O (sensors design, Section 11.1).

`Client.feed` takes one received frame and returns the JSON records it produces;
`Client.check_stale` marks values stale; `Client.outgoing` holds frames the client wants to
send (address claim, requests, CTS and end-of-message acknowledgements), which the live
runner writes and the file runner discards. Seeded bugs (Section 11.2) are selected by
name.
"""

from __future__ import annotations

import statistics
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from .groups import (
    GROUPS,
    PGN_ADDRESS_CLAIMED,
    PGN_DM1,
    PGN_DM2,
    PGN_REQUEST,
    PGN_TP_CM,
    PGN_TP_DT,
    Group,
)
from .j1939 import GLOBAL, classify, lamps, make_id, name_function, parse_dtcs, raw_value, split_id

BUGS = ("stale", "scaling", "offset", "dm1_clear", "bam_len", "bam_seq", "address", "error_value")

# The client's own address: off-board diagnostic-service tool #1 (NMFTA p.65).
OWN_ADDRESS = 0xF9
# Its NAME: identity 0x1F9, function 129 (off-board service tool), arbitrary-address capable.
OWN_NAME = (0x1F9 | (129 << 40) | (1 << 63)).to_bytes(8, "little")
T1_S = 0.750
STALE_PERIODS = 3.0
# The client's own rule for DM1: an active fault list that is not repeated for three DM1
# periods (three missed one-second periods) has ended, and the client clears it. Reason: an
# engine may send no DM1 at all while no fault is active, and need not send an all-clear
# DM1 when the last fault heals (a Deere engine controller does neither; whether it sends
# the all-clear is not published, J20), so a client that waited for an all-clear DM1 would
# keep a healed fault forever.
DM1_PERIOD_S = 1.0
MIN_REQUEST_GAP_S = 0.5


@dataclass
class Reassembly:
    """One transport session being reassembled."""

    pgn: int
    size: int
    packets: int
    last: float
    expected_seq: int = 1
    max_packets_per_cts: int = 255
    window_end: int = 0
    data: dict[int, bytes] = field(default_factory=dict)
    order: list[bytes] = field(default_factory=list)


@dataclass
class Value:
    """Last reported state of one parameter."""

    value: float | None
    status: str
    t_last: float
    period: float
    unit: str


class Client:
    """The J1939 client state machine."""

    def __init__(self, bug: str | None = None, periods: dict[int, float] | None = None) -> None:
        if bug is not None and bug not in BUGS:
            raise ValueError(f"unknown bug {bug!r}; one of {', '.join(BUGS)}")
        self.bug = bug
        self._period_overrides: dict[int, float] = dict(periods or {})
        self._pgn_last_t: dict[tuple[int, int], float] = {}
        self._pgn_intervals: dict[tuple[int, int], deque[float]] = {}
        self.names: dict[int, bytes] = {}
        self.values: dict[tuple[int, int], Value] = {}
        self.bam: dict[int, Reassembly] = {}
        self.rts: dict[int, Reassembly] = {}
        self.dm1: dict[int, tuple[list[tuple[int, int, int]], dict[str, int]]] = {}
        self.dm1_t: dict[int, float] = {}
        self.outgoing: list[tuple[int, bytes]] = []
        self.last_request = -1.0e9

    # ---- engine identity ---------------------------------------------------------------

    def is_engine(self, sa: int) -> bool:
        """Whether `sa` is the engine: the node whose NAME has function 0 (bug `address`:
        source 0, whatever claims)."""
        if self.bug == "address":
            return sa == 0
        name = self.names.get(sa)
        return name is not None and name_function(name) == 0

    def engine_address(self) -> int | None:
        """The engine's current address, if known."""
        if self.bug == "address":
            return 0
        for sa, name in self.names.items():
            if name_function(name) == 0:
                return sa
        return None

    # ---- outgoing ---------------------------------------------------------------------

    def start(self) -> None:
        """Claim the client's address and ask every node for its claim."""
        self.outgoing.append((make_id(6, PGN_ADDRESS_CLAIMED, GLOBAL, OWN_ADDRESS), OWN_NAME))
        self.outgoing.append(
            (make_id(6, PGN_REQUEST, GLOBAL, OWN_ADDRESS), bytes([0x00, 0xEE, 0x00]))
        )

    def request(self, t: float, pgn: int) -> bool:
        """Queue a request for `pgn` to the engine (or global); at most 2 per second."""
        if t - self.last_request < MIN_REQUEST_GAP_S:
            return False
        da = self.engine_address()
        da = GLOBAL if da is None else da
        self.outgoing.append((make_id(6, PGN_REQUEST, da, OWN_ADDRESS), pgn.to_bytes(3, "little")))
        self.last_request = t
        return True

    # ---- incoming ---------------------------------------------------------------------

    def _forget_sa(self, sa: int) -> None:
        self.names.pop(sa, None)
        for key in [k for k in self.values if k[0] == sa]:
            del self.values[key]
        for key in [k for k in self._pgn_last_t if k[0] == sa]:
            del self._pgn_last_t[key]
        for key in [k for k in self._pgn_intervals if k[0] == sa]:
            del self._pgn_intervals[key]
        self.dm1.pop(sa, None)
        self.dm1_t.pop(sa, None)
        self.bam.pop(sa, None)
        self.rts.pop(sa, None)

    def feed(self, t: float, can_id: int, data: bytes) -> list[dict[str, Any]]:
        """Processes one received frame at time `t` (s); returns the records it produces."""
        ident = split_id(can_id)
        out: list[dict[str, Any]] = []
        self._expire(t)
        if ident.pgn == PGN_ADDRESS_CLAIMED and len(data) == 8:
            if ident.sa != 0xFE:
                # A node that claims an address holds it; a NAME claiming elsewhere moves.
                for sa in [s for s, n in self.names.items() if n == data and s != ident.sa]:
                    self._forget_sa(sa)
                self.names[ident.sa] = data
            else:
                for sa in [s for s, n in self.names.items() if n == data]:
                    self._forget_sa(sa)
            return out
        if ident.pgn == PGN_TP_CM and len(data) == 8:
            self._tp_cm(t, ident.sa, ident.da, data)
            return out
        if ident.pgn == PGN_TP_DT and len(data) >= 1:
            done = self._tp_dt(t, ident.sa, ident.da, data)
            if done is not None:
                pgn, payload = done
                out += self._group(t, ident.sa, pgn, payload, single=False)
            return out
        if ident.pgn == PGN_REQUEST:
            return out
        return self._group(t, ident.sa, ident.pgn, data, single=True)

    def _expire(self, t: float) -> None:
        for sa in [s for s, r in self.bam.items() if t - r.last > T1_S]:
            del self.bam[sa]
        for sa in [s for s, r in self.rts.items() if t - r.last > T1_S]:
            del self.rts[sa]

    def _tp_cm(self, t: float, sa: int, da: int, d: bytes) -> None:
        pgn = d[5] | (d[6] << 8) | (d[7] << 16)
        size = d[1] | (d[2] << 8)
        packets = d[3]
        if d[0] == 0x20 and da == GLOBAL:
            if packets < 1 or size <= 0 or size > 7 * packets:
                return
            self.bam[sa] = Reassembly(pgn, size, packets, t)
        elif d[0] == 0x10 and da == OWN_ADDRESS:
            max_per_cts = d[4]
            if packets < 1 or size <= 0 or size > 7 * packets or max_per_cts == 0:
                return
            grant = packets if max_per_cts == 0xFF else min(packets, max_per_cts)
            self.rts[sa] = Reassembly(
                pgn,
                size,
                packets,
                t,
                expected_seq=1,
                max_packets_per_cts=grant,
                window_end=grant,
            )
            cts = bytes([0x11, grant, 1, 0xFF, 0xFF]) + pgn.to_bytes(3, "little")
            self.outgoing.append((make_id(7, PGN_TP_CM, sa, OWN_ADDRESS), cts))
        elif d[0] == 0xFF and da == OWN_ADDRESS:
            self.rts.pop(sa, None)

    def _tp_dt(self, t: float, sa: int, da: int, d: bytes) -> tuple[int, bytes] | None:
        sessions = self.bam if da == GLOBAL else self.rts if da == OWN_ADDRESS else None
        if sessions is None or sa not in sessions:
            return None
        r = sessions[sa]
        r.last = t
        seq, chunk = d[0], bytes(d[1:8])
        if self.bug == "bam_seq":
            r.order.append(chunk)
            complete = seq == r.packets
        else:
            if seq != r.expected_seq or seq > r.packets:
                del sessions[sa]
                return None
            r.data[seq] = chunk
            r.expected_seq += 1
            complete = seq == r.packets
            if not complete and da == OWN_ADDRESS and seq == r.window_end:
                remaining = r.packets - seq
                grant = min(remaining, r.max_packets_per_cts)
                r.window_end = seq + grant
                cts = bytes([0x11, grant, seq + 1, 0xFF, 0xFF]) + r.pgn.to_bytes(3, "little")
                self.outgoing.append((make_id(7, PGN_TP_CM, sa, OWN_ADDRESS), cts))
        if not complete:
            return None
        del sessions[sa]
        if self.bug == "bam_seq":
            payload = b"".join(r.order)
        else:
            payload = b"".join(r.data[i] for i in range(1, r.packets + 1))
            if len(payload) < r.size:
                return None
        if self.bug != "bam_len":
            payload = payload[: r.size]
        if da == OWN_ADDRESS:
            eom = bytes([0x13, r.size & 0xFF, r.size >> 8, r.packets, 0xFF]) + r.pgn.to_bytes(
                3, "little"
            )
            self.outgoing.append((make_id(7, PGN_TP_CM, sa, OWN_ADDRESS), eom))
        return r.pgn, payload

    def _group(
        self, t: float, sa: int, pgn: int, payload: bytes, single: bool
    ) -> list[dict[str, Any]]:
        if not self.is_engine(sa):
            return []
        if pgn in (PGN_DM1, PGN_DM2):
            return self._dm(t, sa, pgn, payload, single)
        g = GROUPS.get(pgn)
        if g is None:
            return []
        return self._params(t, sa, pgn, g, payload)

    def _period_for(self, sa: int, pgn: int, g: Group, t: float) -> float:
        base = self._period_overrides.get(pgn, g.period_s)
        if base <= 0.0:
            return 0.0
        if pgn in self._period_overrides:
            return base
        key = (sa, pgn)
        prev = self._pgn_last_t.get(key)
        self._pgn_last_t[key] = t
        intervals = self._pgn_intervals.setdefault(key, deque(maxlen=11))
        if prev is not None:
            dt = t - prev
            if 0.0 < dt <= 2.5 * base:
                intervals.append(dt)
        if len(intervals) >= 3:
            return statistics.median(intervals)
        return base

    def _params(
        self, t: float, sa: int, pgn: int, g: Group, payload: bytes
    ) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        period = self._period_for(sa, pgn, g, t)
        for p in g.params:
            raw = raw_value(payload, p)
            if raw is None:
                continue
            status = classify(raw, p.bits)
            res, off = p.resolution, p.offset
            if self.bug == "scaling" and p.spn == 190:
                res = 0.25
            if self.bug == "offset" and p.spn == 110:
                off = 0.0
            if self.bug == "error_value" and status == "error":
                status = "ok"
            value: float | None = raw * res + off if status == "ok" else None
            if p.unit == "state" and status == "ok":
                value = float(raw)
            key = (sa, p.spn)
            prev = self.values.get(key)
            self.values[key] = Value(value, status, t, period, p.unit)
            if prev is None or prev.value != value or prev.status != status:
                out.append(record(t, sa, p.spn, value, p.unit, status))
        return out

    def _dm(
        self, t: float, sa: int, pgn: int, payload: bytes, single: bool
    ) -> list[dict[str, Any]]:
        if len(payload) < 2:
            return []
        dtcs = parse_dtcs(payload)
        lamp = lamps(payload)
        if pgn == PGN_DM2:
            return [{"t": t, "sa": sa, "dm2": [list(d) for d in dtcs], "lamps": lamp}]
        if self.bug == "dm1_clear" and single and not dtcs:
            return []
        prev = self.dm1.get(sa)
        self.dm1[sa] = (dtcs, lamp)
        self.dm1_t[sa] = t
        if prev is not None and prev == (dtcs, lamp):
            return []
        return [{"t": t, "sa": sa, "dm1": [list(d) for d in dtcs], "lamps": lamp}]

    def check_stale(self, t: float) -> list[dict[str, Any]]:
        """Marks every periodic value without an instance for 3 periods as stale, and ends
        an active fault list that was not repeated for 3 DM1 periods."""
        out: list[dict[str, Any]] = []
        if self.bug != "dm1_clear":
            for sa, (dtcs, lamp) in self.dm1.items():
                expired = t - self.dm1_t[sa] > STALE_PERIODS * DM1_PERIOD_S
                if (dtcs or any(lamp.values())) and expired:
                    off = dict.fromkeys(lamp, 0)
                    self.dm1[sa] = ([], off)
                    out.append({"t": round(t, 6), "sa": sa, "dm1": [], "lamps": off})
        if self.bug == "stale":
            return out
        for (sa, spn), v in self.values.items():
            if v.period > 0 and v.status != "stale" and t - v.t_last > STALE_PERIODS * v.period:
                v.status = "stale"
                out.append(record(t, sa, spn, v.value, v.unit, "stale"))
        return out


def record(
    t: float, sa: int, spn: int, value: float | None, unit: str, status: str
) -> dict[str, Any]:
    """One JSON record of a parameter."""
    return {"t": round(t, 6), "sa": sa, "spn": spn, "value": value, "unit": unit, "status": status}


def run_frames(
    frames: list[tuple[float, int, bytes]], client: Client, emit: Callable[[dict[str, Any]], None]
) -> None:
    """Feeds candump frames through `client` (file mode); staleness is checked at every
    frame's time."""
    for t, can_id, data in frames:
        for r in client.check_stale(t):
            emit(r)
        for r in client.feed(t, can_id, data):
            emit(r)
        client.outgoing.clear()
