"""Send test data to the busOBC through PiDaemon.

test_both.py can hand its torque-sensor samples and its camera video to the
"network" process of PiDaemon (https://github.com/rutgers-star/PiDaemon), which
frames them for the RS-422 link to the busOBC. This module only speaks the
local IPC to the daemon; "network" builds the real ICD frames (APID 0x031 for
force-torque, 0x032 for video).

Wire format mirrored here (PiDaemon Daemon/include/daemon/proto.h and
Network/include/net_ipc.h): AF_UNIX stream socket, native byte order and native
struct layout, so the ctypes structures below match what the C code built.
Needs daemond and network running on this Pi. Stop the dummy payload_app first,
or its fake data is interleaved with the real data.
"""

from __future__ import annotations

import ctypes
import os
import select
import socket
import sys
import time
from pathlib import Path

DAEMON_NAME_MAX = 32
SOCKET_PATH_DEFAULT = "/run/piobc/daemond.sock"

DMSG_REGISTER = 1
DMSG_REGISTER_OK = 2
DMSG_SEND = 6
DMSG_ERROR = 8

NETWORK_NAME = "network"
CTRL_BULK_UPLOAD = 0xF000
CTRL_SEND_FT_DATA = 0xF006
BULK_UPLOAD_PATH_MAX = 256
MAX_FT_ENTRIES_PER_CALL = 16

# Rough UART payload rate at 115200 baud 8N1, for the video time estimate only.
LINK_BYTES_PER_S = 11_000


class ObcLinkError(Exception):
    """The daemon could not be reached or refused us."""


class _Hdr(ctypes.Structure):
    _fields_ = [("length", ctypes.c_uint32), ("type", ctypes.c_uint16)]


class _Name(ctypes.Structure):
    _fields_ = [("name", ctypes.c_char * DAEMON_NAME_MAX)]


class _NetHdr(ctypes.Structure):
    _fields_ = [("apid", ctypes.c_uint16), ("len", ctypes.c_uint16)]


class _FtEntry(ctypes.Structure):
    _fields_ = [("mission_time", ctypes.c_uint64),
                ("force_vector", ctypes.c_float * 3),
                ("torque_vector", ctypes.c_float * 3)]


class _FtData(ctypes.Structure):
    _fields_ = [("num_entries", ctypes.c_uint32),
                ("entries", _FtEntry * MAX_FT_ENTRIES_PER_CALL)]


class _BulkUpload(ctypes.Structure):
    _fields_ = [("transfer_id", ctypes.c_uint32),
                ("file_path", ctypes.c_char * BULK_UPLOAD_PATH_MAX)]


class ObcLink:
    """A registered client of daemond that can send to the "network" process."""

    def __init__(self, name: str = "sys_int_test"):
        self.name = name
        self._sock: socket.socket | None = None
        self.errors: list[int] = []  # daemon_err_t codes noticed after sends

    def connect(self, attempts: int = 5, retry_delay: float = 0.3) -> None:
        path = os.environ.get("PIOBC_SOCKET_PATH", SOCKET_PATH_DEFAULT)
        last: Exception | None = None
        for _ in range(attempts):
            try:
                sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                sock.connect(path)
                self._sock = sock
                self._write(DMSG_REGISTER,
                            bytes(_Name(name=self.name.encode()[:DAEMON_NAME_MAX - 1])))
                msg_type, _ = self._read()
                if msg_type != DMSG_REGISTER_OK:
                    self.close()
                    raise ObcLinkError(f"daemon rejected registration as '{self.name}' "
                                       f"(reply type {msg_type}; is the name already in use?)")
                return
            except OSError as e:
                last = e
                self.close()
                time.sleep(retry_delay)
        raise ObcLinkError(f"cannot reach daemond at {path}: {last}. "
                           "Is daemond running, and can you read the socket?")

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def _write(self, msg_type: int, payload: bytes) -> None:
        self._sock.sendall(bytes(_Hdr(length=len(payload), type=msg_type)) + payload)

    def _recv_exact(self, n: int) -> bytes:
        out = b""
        while len(out) < n:
            chunk = self._sock.recv(n - len(out))
            if not chunk:
                raise ObcLinkError("daemon closed the connection")
            out += chunk
        return out

    def _read(self) -> tuple[int, bytes]:
        hdr = _Hdr.from_buffer_copy(self._recv_exact(ctypes.sizeof(_Hdr)))
        return hdr.type, (self._recv_exact(hdr.length) if hdr.length else b"")

    def _poll_errors(self) -> None:
        """Sends are fire-and-forget; a bad destination comes back later as an error."""
        while self._sock and select.select([self._sock], [], [], 0)[0]:
            msg_type, payload = self._read()
            if msg_type == DMSG_ERROR and len(payload) >= 4:
                self.errors.append(int.from_bytes(payload[:4], sys.byteorder))

    def _send_control(self, ctrl: int, body: bytes) -> None:
        dest = bytes(_Name(name=NETWORK_NAME.encode()))
        net = bytes(_NetHdr(apid=ctrl, len=len(body)))
        self._write(DMSG_SEND, dest + net + body)
        self._poll_errors()

    def send_ft(self, entries: list[tuple[int, tuple[float, float, float],
                                          tuple[float, float, float]]]) -> None:
        """entries: (mission_time, (fx, fy, fz) N, (tx, ty, tz) Nm), at most 16 per call."""
        if not 0 < len(entries) <= MAX_FT_ENTRIES_PER_CALL:
            raise ValueError(f"send_ft takes 1 to {MAX_FT_ENTRIES_PER_CALL} entries")
        data = _FtData(num_entries=len(entries))
        for i, (t, force, torque) in enumerate(entries):
            data.entries[i].mission_time = t
            data.entries[i].force_vector[:] = force
            data.entries[i].torque_vector[:] = torque
        self._send_control(CTRL_SEND_FT_DATA, bytes(data))

    def send_video(self, path: Path, transfer_id: int) -> None:
        """Ask "network" to read the file itself and send it as a bulk video transfer.

        The path must be absolute, under 256 bytes, and readable by the network process.
        """
        path_bytes = str(Path(path).resolve()).encode()
        if len(path_bytes) >= BULK_UPLOAD_PATH_MAX:
            raise ValueError(f"path too long for a bulk upload: {path}")
        req = _BulkUpload(transfer_id=transfer_id, file_path=path_bytes)
        self._send_control(CTRL_BULK_UPLOAD, bytes(req))


class FtSender:
    """Rate-limits sensor frames and sends them to the OBC in batches of 16.

    Use on_frame as log_sensor's on_frame hook, then call flush() at the end.
    mission_time is sent as whole milliseconds of MET (seconds since camera
    launch). PiDaemon's header does not state the unit; confirm it with ICD 5.8.2.
    """

    def __init__(self, link: ObcLink, hz: float = 10.0):
        self.link = link
        self.period = 1.0 / hz
        self.sent = 0
        self.dropped_by_rate = 0
        self._next = 0.0
        self._pending: list = []

    def on_frame(self, met_s: float, force, torque) -> None:
        if met_s < self._next:
            self.dropped_by_rate += 1
            return
        self._next = met_s + self.period
        self._pending.append((max(int(met_s * 1000), 0), tuple(force), tuple(torque)))
        if len(self._pending) >= MAX_FT_ENTRIES_PER_CALL:
            self.flush()

    def flush(self) -> None:
        if self._pending:
            self.link.send_ft(self._pending)
            self.sent += len(self._pending)
            self._pending = []


def video_time_estimate_s(path: Path) -> float:
    return Path(path).stat().st_size / LINK_BYTES_PER_S
