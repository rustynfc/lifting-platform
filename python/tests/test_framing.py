"""Tests of the framing layer (run without a device and without protobuf)."""
import importlib.util
import random
import sys
from pathlib import Path

# load framing.py directly, without importing the package (and thus protobuf/pyserial)
_path = Path(__file__).resolve().parents[1] / "src" / "lifting_platform" / "framing.py"
_spec = importlib.util.spec_from_file_location("framing", _path)
framing = importlib.util.module_from_spec(_spec)
sys.modules["framing"] = framing
_spec.loader.exec_module(framing)


def test_cobs_known_vectors():
    # examples from the COBS specification (Cheshire/Baker)
    assert framing.cobs_encode(b"\x00") == b"\x01\x01"
    assert framing.cobs_encode(b"\x00\x00") == b"\x01\x01\x01"
    assert framing.cobs_encode(b"\x11\x22\x00\x33") == b"\x03\x11\x22\x02\x33"
    assert framing.cobs_encode(b"\x11\x22\x33\x44") == b"\x05\x11\x22\x33\x44"
    data = bytes(range(1, 255))  # 254 bytes without zero
    enc = framing.cobs_encode(data)
    assert enc[0] == 0xFF and len(enc) == 256 and enc[-1] == 0x01


def test_cobs_roundtrip_random():
    rnd = random.Random(1)
    for n in list(range(0, 600)) + [1000, 2000]:
        data = bytes(rnd.choice([0, 0, 1, 255, rnd.randrange(256)]) for _ in range(n))
        enc = framing.cobs_encode(data)
        assert 0 not in enc
        assert framing.cobs_decode(enc) == data


def test_frame_crc_detects_errors():
    payload = b"\x08\x01\x2a\x00"
    frame = framing.encode_frame(payload)
    assert frame.endswith(b"\x00") and 0 not in frame[:-1]
    assert framing.decode_frame(frame[:-1]) == payload
    broken = bytearray(frame[:-1])
    broken[2] ^= 0x10
    try:
        framing.decode_frame(bytes(broken))
    except framing.FrameError:
        pass
    else:
        raise AssertionError("CRC error not detected")


def test_reader_resyncs_after_garbage():
    r = framing.FrameReader()
    good = framing.encode_frame(b"hello")
    stream = b"\x13\x37\xff" + b"\x00" + good + good[:3] + b"\x00" + good
    out = list(r.feed(stream))
    assert out == [b"hello", b"hello"]
    assert r.errors == 2
