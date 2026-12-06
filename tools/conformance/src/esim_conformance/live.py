"""Live-bus helpers: a raw-socket recorder with kernel receive timestamps (the role of
`candump -l`) and a kernel J1939 socket in promiscuous mode (sensors design, 9.4, 10.3)."""

from __future__ import annotations

import socket
import struct
import threading

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
# SO_TIMESTAMPNS from asm-generic/socket.h (the socket module may not export it).
SO_TIMESTAMPNS: int = getattr(socket, "SO_TIMESTAMPNS", 35)
CAN_FRAME = struct.Struct("=IB3x8s")
# SOL_CAN_J1939 = SOL_CAN_BASE (100) + CAN_J1939 (7), linux/can/j1939.h.
SOL_CAN_J1939 = 100 + socket.CAN_J1939


def decode_can_frame(raw: bytes) -> tuple[int, bytes] | None:
    """Unpacks a raw SocketCAN frame; returns `(can_id_29bit, data)` for extended data frames."""
    if len(raw) != CAN_FRAME.size:
        return None
    can_id, dlc, data = CAN_FRAME.unpack(raw)
    if not (can_id & CAN_EFF_FLAG) or (can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) or dlc > 8:
        return None
    return can_id & 0x1FFFFFFF, data[:dlc]


class Recorder(threading.Thread):
    """Records every extended frame on `iface` with its kernel receive time (ns)."""

    def __init__(self, iface: str) -> None:
        super().__init__(daemon=True)
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            sock.bind((iface,))
            sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            sock.settimeout(0.1)
        except BaseException:
            sock.close()
            raise
        self.sock = sock
        self.frames: list[tuple[int, int, bytes]] = []
        self.stopping = threading.Event()
        self.error: BaseException | None = None

    def run(self) -> None:
        try:
            while not self.stopping.is_set():
                try:
                    raw, anc, _, _ = self.sock.recvmsg(CAN_FRAME.size, socket.CMSG_SPACE(16))
                except TimeoutError:
                    continue
                decoded = decode_can_frame(raw)
                if decoded is None:
                    continue
                can_id, payload_bytes = decoded
                t = 0
                for level, kind, payload in anc:
                    if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(payload) >= 16:
                        sec, nsec = struct.unpack("=qq", payload[:16])
                        t = sec * 1_000_000_000 + nsec
                self.frames.append((t, can_id, payload_bytes))
        except BaseException as exc:
            self.error = exc

    def stop(self) -> None:
        self.stopping.set()
        self.join()
        self.sock.close()
        if self.error is not None:
            raise self.error


class J1939Listener(threading.Thread):
    """A kernel J1939 socket in promiscuous mode with broadcast: the kernel's transport
    reassembles BAM payloads; records (PGN, source, payload)."""

    def __init__(self, iface: str) -> None:
        super().__init__(daemon=True)
        s = socket.socket(socket.PF_CAN, socket.SOCK_DGRAM, socket.CAN_J1939)
        try:
            s.setsockopt(SOL_CAN_J1939, socket.SO_J1939_PROMISC, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.bind((iface, socket.J1939_NO_NAME, socket.J1939_NO_PGN, socket.J1939_NO_ADDR))
            s.settimeout(0.1)
        except BaseException:
            s.close()
            raise
        self.sock = s
        self.messages: list[tuple[int, int, bytes]] = []
        self.stopping = threading.Event()
        self.error: BaseException | None = None

    def run(self) -> None:
        try:
            while not self.stopping.is_set():
                try:
                    data, addr = self.sock.recvfrom(1785)
                except TimeoutError:
                    continue
                _, _, pgn, sa = addr
                self.messages.append((pgn, sa, data))
        except BaseException as exc:
            self.error = exc

    def stop(self) -> None:
        self.stopping.set()
        self.join()
        self.sock.close()
        if self.error is not None:
            raise self.error
