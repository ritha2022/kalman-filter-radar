"""SecOC-style authentication for the tracker's output message.

This follows the *idea* of AUTOSAR SecOC (secured I-PDU = payload +
truncated freshness value + truncated MAC, AES-128 CMAC over
Data ID | payload | full freshness). It is a teaching model, not a
certified implementation: no key management, no HSM, simplified resync.

Why it exists: the tracker's object list goes on a bus that, on its own,
trusts every sender. Without authentication an attacker on the bus can
send "road is clear" to the brake function.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

from cryptography.hazmat.primitives.ciphers import algorithms
from cryptography.hazmat.primitives.cmac import CMAC

MAC_BYTES = 3          # 24-bit truncated MAC (SecOC profile 1 uses 24 bits)
FV_TRUNC_BYTES = 1     # 8 freshness bits on the wire (profile 1)
FV_FULL_BYTES = 8      # full freshness counter used inside the MAC
MAX_JUMP = 128         # accept at most this many lost frames in a row


def cmac(key: bytes, data: bytes) -> bytes:
    """AES-128-CMAC (NIST SP 800-38B / RFC 4493)."""
    c = CMAC(algorithms.AES(key))
    c.update(data)
    return c.finalize()


def pack_track(range_m: float, speed_mps: float, track_id: int = 1, status: int = 1) -> bytes:
    """6-byte object message: range in 0.01 m, speed in 0.01 m/s."""
    return struct.pack(">HhBB", round(range_m * 100), round(speed_mps * 100), track_id, status)


def unpack_track(payload: bytes) -> tuple[float, float, int, int]:
    r, v, tid, st = struct.unpack(">HhBB", payload)
    return r / 100.0, v / 100.0, tid, st


def _mac_input(data_id: int, payload: bytes, fv_full: int) -> bytes:
    return struct.pack(">H", data_id) + payload + fv_full.to_bytes(FV_FULL_BYTES, "big")


class SecOCSender:
    def __init__(self, key: bytes, data_id: int, start_fv: int = 0):
        assert len(key) == 16, "AES-128 key"
        self.key, self.data_id, self.fv = key, data_id, start_fv

    def protect(self, payload: bytes) -> bytes:
        """payload | freshness (low 8 bits) | MAC (first 3 bytes)."""
        self.fv += 1                                   # never reuse a freshness value
        mac = cmac(self.key, _mac_input(self.data_id, payload, self.fv))[:MAC_BYTES]
        fv_wire = (self.fv & 0xFF).to_bytes(FV_TRUNC_BYTES, "big")
        return payload + fv_wire + mac


@dataclass
class Verdict:
    ok: bool
    reason: str
    payload: bytes | None = None


class SecOCReceiver:
    def __init__(self, key: bytes, data_id: int, payload_len: int = 6, start_fv: int = 0):
        assert len(key) == 16
        self.key, self.data_id, self.payload_len = key, data_id, payload_len
        self.last_fv = start_fv

    def verify(self, frame: bytes) -> Verdict:
        n = self.payload_len
        if len(frame) != n + FV_TRUNC_BYTES + MAC_BYTES:
            return Verdict(False, "bad length")
        payload = frame[:n]
        fv_low = frame[n]
        mac_rx = frame[n + FV_TRUNC_BYTES:]

        # Rebuild the full freshness from the 8 bits on the wire.
        # Distance forward from the last accepted value, modulo 256.
        d = (fv_low - (self.last_fv & 0xFF)) & 0xFF
        if d == 0 or d > MAX_JUMP:
            return Verdict(False, "stale freshness (replay)")
        fv_full = self.last_fv + d

        expected = cmac(self.key, _mac_input(self.data_id, payload, fv_full))[:MAC_BYTES]
        if not _const_time_equal(expected, mac_rx):
            return Verdict(False, "MAC mismatch (forged or tampered)")
        self.last_fv = fv_full                          # only advance on success
        return Verdict(True, "ok", payload)


def _const_time_equal(a: bytes, b: bytes) -> bool:
    """Compare without stopping at the first difference (timing side channel)."""
    if len(a) != len(b):
        return False
    diff = 0
    for x, y in zip(a, b):
        diff |= x ^ y
    return diff == 0


class PlainReceiver:
    """What a bus without authentication does: it accepts anything well-formed."""

    def __init__(self, payload_len: int = 6):
        self.payload_len = payload_len

    def verify(self, frame: bytes) -> Verdict:
        if len(frame) < self.payload_len:
            return Verdict(False, "bad length")
        return Verdict(True, "accepted (no authentication)", frame[: self.payload_len])
