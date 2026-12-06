"""J1708/J1587 messages, written independently of the simulator's Rust node, for decoding
`j1708.log` captures and for clients on the J1708 pseudo-terminal (sensors design,
Section 8; datalink reference, Sections 3.1-3.3)."""

from __future__ import annotations

from dataclasses import dataclass

MAX_MESSAGE = 21


@dataclass(frozen=True)
class Param:
    """One parameter block: PID (page 2 as 256-511) and its data characters."""

    pid: int
    data: bytes


@dataclass(frozen=True)
class Code:
    """One PID 194 diagnostic code."""

    sid: bool
    ident: int
    fmi: int
    active: bool
    count: int | None


def checksum(body: bytes) -> int:
    """Two's complement of the 8-bit sum of MID and data."""
    return (-sum(body)) & 0xFF


def frame(mid: int, data: bytes) -> bytes:
    """A message with its checksum."""
    if not 0 <= mid <= 0xFF:
        raise ValueError("mid")
    body = bytes([mid]) + data
    if len(body) + 1 > MAX_MESSAGE:
        raise ValueError("length")
    return body + bytes([checksum(body)])


def parse(message: bytes) -> tuple[int, list[Param]]:
    """MID and parameter blocks of one message; ValueError for a bad checksum, length or
    block."""
    if not 2 <= len(message) <= MAX_MESSAGE:
        raise ValueError("length")
    if sum(message) & 0xFF:
        raise ValueError("checksum")
    data = message[1:-1]
    out: list[Param] = []
    i = 0
    while i < len(data):
        page = 0
        if data[i] == 255:
            page, i = 256, i + 1
            if i >= len(data):
                raise ValueError("truncated")
        pid = data[i]
        i += 1
        if pid <= 127:
            n = 1
        elif pid <= 191:
            n = 2
        elif pid <= 253:
            if i >= len(data):
                raise ValueError("truncated")
            n = data[i]
            i += 1
        else:
            n = len(data) - i
        if i + n > len(data):
            raise ValueError("truncated")
        out.append(Param(page + pid, bytes(data[i : i + n])))
        i += n
    return message[0], out


def value(data: bytes, resolution: float, signed: bool = False) -> float:
    """A little-endian raw value times its resolution."""
    return int.from_bytes(data, "little", signed=signed) * resolution


def codes(data: bytes) -> list[Code]:
    """The standard codes of a PID 194 parameter."""
    out: list[Code] = []
    i = 0
    while i < len(data):
        if i + 1 >= len(data):
            raise ValueError("truncated")
        a, b = data[i], data[i + 1]
        i += 2
        count = None
        if b & 0x80:
            if i >= len(data):
                raise ValueError("truncated")
            count = data[i]
            i += 1
        if b & 0x20:
            out.append(Code(bool(b & 0x10), a, b & 0x0F, not (b & 0x40), count))
    return out


class Pid192Reassembler:
    """Reassembles SAE J1587 PID 192 multi-section parameters (e.g. PID 194 with >= 6 codes)."""

    def __init__(self, timeout_s: float = 2.0) -> None:
        self._timeout_s = timeout_s
        self._pid: int = 0
        self._total: int = 0
        self._next: int = 0
        self._last: int = 0
        self._last_t: float | None = None
        self._buf: bytearray = bytearray()

    def _reset(self) -> None:
        self._next = 0
        self._last = 0
        self._last_t = None
        self._buf.clear()

    def feed(self, data: bytes, t: float | None = None) -> tuple[int, bytes] | None:
        if (
            t is not None
            and self._next > 0
            and self._last_t is not None
            and t - self._last_t > self._timeout_s
        ):
            self._reset()
        if len(data) < 2:
            return None
        pid, ctrl = data[0], data[1]
        cur, last = ctrl >> 4, ctrl & 0x0F
        if cur > last:
            self._reset()
            return None
        if cur == 0:
            if len(data) < 3:
                return None
            self._pid = pid
            self._total = data[2]
            self._next = 1
            self._last = last
            self._last_t = t
            self._buf = bytearray(data[3:])
        elif cur == self._next and pid == self._pid and last == self._last:
            self._next += 1
            self._last_t = t
            self._buf.extend(data[2:])
        else:
            self._reset()
            return None
        if cur == last:
            total = self._total
            out_pid = self._pid
            payload = bytes(self._buf)
            self._reset()
            if len(payload) == total:
                return (out_pid, payload)
        return None


def parse_log(text: str) -> list[tuple[float, bytes]]:
    """The messages of a `j1708.log`: `(t) j1708 <hex>` per line."""
    out: list[tuple[float, bytes]] = []
    for lineno, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line:
            continue
        if not line.startswith("(") or ")" not in line:
            raise ValueError(f"j1708.log line {lineno}: missing timestamp")
        t_str, rest = line[1:].split(")", 1)
        parts = rest.split()
        if len(parts) != 2 or parts[0] != "j1708":
            raise ValueError(f"j1708.log line {lineno}: expected '(t) j1708 <hex>'")
        out.append((float(t_str), bytes.fromhex(parts[1])))
    return out


J1587_BUGS = ("checksum", "inactive_code", "stale", "scaling")


class J1587Client:
    """Reference J1587 client state machine with optional seeded bugs for harness scoring:

    - `checksum`: ignores bad J1708 checksums and decodes corrupted frames anyway.
    - `inactive_code`: treats inactive PID 194 codes as still active.
    - `stale`: never expires stale periodic PIDs after 3 periods of silence.
    - `scaling`: applies 0.5 rpm/bit instead of 0.25 rpm/bit to PID 190 (Engine Speed).
    """

    def __init__(
        self,
        specs: dict[int, tuple[float, bool, float]],
        mid: int = 128,
        bug: str | None = None,
    ) -> None:
        if bug is not None and bug not in J1587_BUGS:
            raise ValueError(f"unknown J1587 bug {bug!r}; one of {', '.join(J1587_BUGS)}")
        self.specs = specs  # pid -> (resolution, signed, period_s)
        self.mid = mid
        self.bug = bug
        self.values: dict[int, tuple[float | None, str, float]] = {}
        self.active_codes: set[tuple[bool, int, int]] = set()
        self._reasm = Pid192Reassembler()

    def _parse_lenient(self, raw: bytes) -> tuple[int, list[Param]]:
        if self.bug == "checksum" and len(raw) >= 2:
            fixed = raw[:-1] + bytes([checksum(raw[:-1])])
            return parse(fixed)
        return parse(raw)

    def _apply_codes(
        self, t: float, msg_mid: int, data: bytes, out: list[dict[str, object]]
    ) -> None:
        try:
            parsed = codes(data)
        except ValueError:
            return
        prev = frozenset(self.active_codes)
        if not parsed:
            if self.bug != "inactive_code":
                self.active_codes.clear()
        else:
            for c in parsed:
                key = (c.sid, c.ident, c.fmi)
                if c.active or self.bug == "inactive_code":
                    self.active_codes.add(key)
                else:
                    self.active_codes.discard(key)
        if frozenset(self.active_codes) != prev:
            out.append(
                {
                    "t": t,
                    "mid": msg_mid,
                    "codes": sorted(self.active_codes),
                }
            )

    def feed(self, t: float, raw: bytes) -> list[dict[str, object]]:
        """Process one J1708 message at time `t` (s) and return emitted records."""
        out: list[dict[str, object]] = []
        try:
            msg_mid, params = self._parse_lenient(raw)
        except ValueError:
            return out
        if msg_mid != self.mid:
            return out
        for p in params:
            if p.pid == 192:
                done = self._reasm.feed(p.data, t)
                if done is not None and done[0] == 194:
                    self._apply_codes(t, msg_mid, done[1], out)
            elif p.pid == 194:
                self._apply_codes(t, msg_mid, p.data, out)
            elif p.pid in self.specs:
                res, signed, _period = self.specs[p.pid]
                if self.bug == "scaling" and p.pid == 190:
                    res = 0.5
                val = value(p.data, res, signed)
                prev_val = self.values.get(p.pid)
                self.values[p.pid] = (val, "ok", t)
                if prev_val is None or prev_val[0] != val or prev_val[1] != "ok":
                    out.append({"t": t, "mid": msg_mid, "pid": p.pid, "value": val, "status": "ok"})
        return out

    def check_stale(self, t: float) -> list[dict[str, object]]:
        """Mark periodic PIDs stale after 3 periods without an update."""
        if self.bug == "stale":
            return []
        out: list[dict[str, object]] = []
        for pid, (val, status, t_last) in list(self.values.items()):
            period = self.specs[pid][2]
            if period > 0.0 and status == "ok" and t - t_last > 3.0 * period:
                self.values[pid] = (val, "stale", t_last)
                out.append({"t": t, "mid": self.mid, "pid": pid, "value": val, "status": "stale"})
        return out
