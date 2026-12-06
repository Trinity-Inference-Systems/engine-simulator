"""`esim-busclient`: the sample client on a live SocketCAN interface or a candump file.

    esim-busclient --iface vcan0 [--duration 120] [--bug NAME]
    esim-busclient --file bus.log [--bug NAME]

Output: JSON lines on stdout, one per decoded parameter change and per DTC-list change.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from typing import Any

from .client import BUGS, Client, run_frames
from .groups import PGN_DM2, PGN_HOURS
from .j1939 import parse_candump

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
# SO_TIMESTAMPNS from asm-generic/socket.h (the socket module may not export it).
SO_TIMESTAMPNS: int = getattr(socket, "SO_TIMESTAMPNS", 35)
CAN_FRAME = struct.Struct("=IB3x8s")
HOURS_EVERY_S = 10.0


def emit(r: dict[str, Any]) -> None:
    try:
        sys.stdout.write(json.dumps(r) + "\n")
        sys.stdout.flush()
    except BrokenPipeError:
        sys.exit(0)


def _flush_outgoing(sock: socket.socket, client: Client) -> None:
    for can_id, data in client.outgoing:
        sock.send(CAN_FRAME.pack(can_id | CAN_EFF_FLAG, len(data), data.ljust(8, b"\0")))
    client.outgoing.clear()


def run_file(path: str, bug: str | None) -> None:
    frames = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            p = parse_candump(line)
            if p is not None:
                frames.append(p)
    run_frames(frames, Client(bug), emit)


def run_live(iface: str, duration: float, bug: str | None) -> None:
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.bind((iface,))
        s.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        s.settimeout(0.05)
        client = Client(bug)
        client.start()
        mono0 = time.monotonic()
        wall0 = time.time()
        last_t = wall0
        t_end = mono0 + duration
        dm2_done = False
        next_hours = 0.0
        while time.monotonic() < t_end:
            now = max(last_t, wall0 + (time.monotonic() - mono0))
            last_t = now
            if client.engine_address() is not None:
                if not dm2_done:
                    dm2_done = client.request(now, PGN_DM2)
                elif now >= next_hours and client.request(now, PGN_HOURS):
                    next_hours = now + HOURS_EVERY_S
            _flush_outgoing(s, client)
            for r in client.check_stale(now):
                emit(r)
            try:
                raw, anc, _, _ = s.recvmsg(CAN_FRAME.size, socket.CMSG_SPACE(16))
            except TimeoutError:
                continue
            if len(raw) != CAN_FRAME.size:
                continue
            can_id, dlc, data = CAN_FRAME.unpack(raw)
            if not (can_id & CAN_EFF_FLAG) or (can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) or dlc > 8:
                continue
            t = now
            for level, kind, payload in anc:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(payload) >= 16:
                    sec, nsec = struct.unpack("=qq", payload[:16])
                    t = max(last_t, sec + nsec * 1e-9)
            last_t = t
            for r in client.feed(t, can_id & 0x1FFFFFFF, data[:dlc]):
                emit(r)
            _flush_outgoing(s, client)
        _flush_outgoing(s, client)


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(prog="esim-busclient", description=__doc__)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--iface", help="SocketCAN interface (live)")
    src.add_argument("--file", help="candump log file")
    ap.add_argument("--duration", type=float, default=120.0, help="live run time (s)")
    ap.add_argument("--bug", choices=BUGS, help="seeded bug for client-testing studies")
    a = ap.parse_args(argv)
    if a.file:
        run_file(a.file, a.bug)
    else:
        run_live(a.iface, a.duration, a.bug)
