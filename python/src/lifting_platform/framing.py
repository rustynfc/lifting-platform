"""Framing layer: COBS + CRC-32 (identical to the firmware, see firmware/src/framing.rs).

frame = COBS(payload || crc32_le(payload)) || 0x00
"""
from __future__ import annotations

import zlib
from collections.abc import Iterator

__all__ = ["cobs_encode", "cobs_decode", "encode_frame", "decode_frame", "FrameReader", "FrameError"]


class FrameError(ValueError):
    """Corrupted frame (COBS or CRC)."""


def cobs_encode(data: bytes) -> bytes:
    out = bytearray(b"\x00")
    code_idx = 0
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code = 1
            code_idx = len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code = 1
                code_idx = len(out)
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        if code == 0:
            raise FrameError("zero byte inside COBS block")
        i += 1
        end = i + code - 1
        if end > n:
            raise FrameError("COBS block runs past the end of the frame")
        block = data[i:end]
        if 0 in block:
            raise FrameError("zero byte inside COBS block")
        out += block
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode_frame(payload: bytes) -> bytes:
    """Payload -> complete frame including CRC and trailing 0x00."""
    crc = zlib.crc32(payload).to_bytes(4, "little")
    return cobs_encode(payload + crc) + b"\x00"


def decode_frame(frame: bytes) -> bytes:
    """Frame content (without 0x00) -> payload. Checks the CRC."""
    raw = cobs_decode(frame)
    if len(raw) < 4:
        raise FrameError("frame too short")
    payload, crc = raw[:-4], raw[-4:]
    if zlib.crc32(payload) != int.from_bytes(crc, "little"):
        raise FrameError("CRC mismatch")
    return payload


class FrameReader:
    """Collects bytes from the stream and yields valid payloads.

    Corrupted or oversized frames are discarded and counted (``errors``).
    """

    def __init__(self, max_frame: int = 512) -> None:
        self._buf = bytearray()
        self._max = max_frame
        self._overflow = False
        self.errors = 0

    def feed(self, data: bytes) -> Iterator[bytes]:
        for b in data:
            if b == 0:
                if self._buf and not self._overflow:
                    try:
                        yield decode_frame(bytes(self._buf))
                    except FrameError:
                        self.errors += 1
                elif self._overflow:
                    self.errors += 1
                self._buf.clear()
                self._overflow = False
            elif len(self._buf) < self._max:
                self._buf.append(b)
            else:
                self._overflow = True
