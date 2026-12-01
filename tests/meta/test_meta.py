"""Unit tests for vbi.meta wire layout and helpers."""

from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path

_PYTHON_DIR = str(Path(__file__).resolve().parents[2] / "python")
if _PYTHON_DIR not in sys.path:
    sys.path.insert(0, _PYTHON_DIR)

from vbi.meta import (  # noqa: E402
    IOX2_TYPE_NAME,
    MSG_HEADER_SIZE,
    MSG_HEADER_STRUCT,
    MSG_MAGIC,
    MSG_VERSION,
    MsgHeader,
    ServiceDescriptor,
    fnv1a_64,
    now_boottime_ns,
    pack_header,
    unpack_header,
    valid_header,
)


class MetaTests(unittest.TestCase):
    def test_header_constants_and_size(self) -> None:
        self.assertEqual(MSG_MAGIC, 0x56424932)
        self.assertEqual(MSG_VERSION, 1)
        self.assertEqual(MSG_HEADER_SIZE, 64)
        self.assertEqual(MSG_HEADER_STRUCT.size, 64)
        self.assertEqual(IOX2_TYPE_NAME, "vbi.MsgHeader.v1")

    def test_pack_unpack_roundtrip_and_wire_offsets(self) -> None:
        hdr = MsgHeader(
            flags=0x0003,
            seq=42,
            sensor_ts_ns=1_000_000_007,
            pub_ts_ns=2_000_000_011,
            trace_id=0x1122334455667788,
            source_hash=fnv1a_64("cam0"),
            payload_bytes=256,
            reserved0=0xAABBCCDD,
            reserved1=0xCAFEBABEDEADBEEF,
        )
        raw = pack_header(hdr)
        self.assertEqual(len(raw), 64)
        self.assertEqual(raw[0:4], b"2IBV")
        self.assertEqual(struct.unpack_from("<H", raw, 4)[0], 1)
        self.assertEqual(struct.unpack_from("<H", raw, 6)[0], 0x0003)
        self.assertEqual(struct.unpack_from("<Q", raw, 8)[0], 42)
        self.assertEqual(struct.unpack_from("<Q", raw, 16)[0], 1_000_000_007)
        self.assertEqual(struct.unpack_from("<Q", raw, 24)[0], 2_000_000_011)
        self.assertEqual(struct.unpack_from("<Q", raw, 32)[0], 0x1122334455667788)
        self.assertEqual(struct.unpack_from("<I", raw, 48)[0], 256)
        self.assertEqual(struct.unpack_from("<I", raw, 52)[0], 0xAABBCCDD)
        self.assertEqual(struct.unpack_from("<Q", raw, 56)[0], 0xCAFEBABEDEADBEEF)

        decoded = unpack_header(raw)
        self.assertEqual(decoded, hdr)
        self.assertTrue(decoded.is_valid())

        buf = bytearray(80)
        hdr.pack_into(buf, offset=8)
        self.assertEqual(unpack_header(buf, offset=8), hdr)

    def test_valid_header_rejects_bad_magic_or_version(self) -> None:
        self.assertTrue(valid_header(MsgHeader()))
        self.assertFalse(valid_header(MsgHeader(magic=0x12345678)))
        self.assertFalse(valid_header(MsgHeader(version=2)))

    def test_fnv1a_64_matches_cpp_vectors(self) -> None:
        self.assertEqual(fnv1a_64(""), 0xCBF29CE484222325)
        self.assertEqual(fnv1a_64("foobar"), 0x85944171F73967E8)
        self.assertEqual(fnv1a_64(b"foobar"), 0x85944171F73967E8)

    def test_now_boottime_ns_monotonic(self) -> None:
        t1 = now_boottime_ns()
        t2 = now_boottime_ns()
        self.assertGreater(t1, 0)
        self.assertGreaterEqual(t2, t1)

    def test_service_descriptor(self) -> None:
        desc = ServiceDescriptor(encoding="pod", schema="vbi.BallObs.v1", schema_hash="abc123")
        self.assertEqual(desc.encoding, "pod")
        self.assertEqual(desc.schema, "vbi.BallObs.v1")
        self.assertEqual(desc.schema_hash, "abc123")


if __name__ == "__main__":
    unittest.main()
