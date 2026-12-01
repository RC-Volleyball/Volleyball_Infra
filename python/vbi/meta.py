"""Binary MsgHeader wire format and service metadata matching C++ vbi/meta.hpp."""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass

MSG_MAGIC: int = 0x56424932
MSG_VERSION: int = 1
MSG_HEADER_SIZE: int = 64
IOX2_TYPE_NAME: str = "vbi.MsgHeader.v1"

FNV1A_64_OFFSET_BASIS: int = 14695981039346656037
FNV1A_64_PRIME: int = 1099511628211

ATTR_ENCODING: str = "vbi.encoding"
ATTR_SCHEMA: str = "vbi.schema"
ATTR_SCHEMA_HASH: str = "vbi.schema_hash"

MSG_HEADER_STRUCT: struct.Struct = struct.Struct("<IHHQQQQQIIQ")
assert MSG_HEADER_STRUCT.size == MSG_HEADER_SIZE


@dataclass(slots=True)
class MsgHeader:
    """Fixed 64-byte out-of-band sample header matching vbi::MsgHeader."""

    magic: int = MSG_MAGIC
    version: int = MSG_VERSION
    flags: int = 0
    seq: int = 0
    sensor_ts_ns: int = 0
    pub_ts_ns: int = 0
    trace_id: int = 0
    source_hash: int = 0
    payload_bytes: int = 0
    reserved0: int = 0
    reserved1: int = 0

    def pack(self) -> bytes:
        """Serialize header to 64 little-endian bytes."""
        return MSG_HEADER_STRUCT.pack(
            self.magic,
            self.version,
            self.flags,
            self.seq,
            self.sensor_ts_ns,
            self.pub_ts_ns,
            self.trace_id,
            self.source_hash,
            self.payload_bytes,
            self.reserved0,
            self.reserved1,
        )

    def pack_into(self, buffer: bytearray | memoryview, offset: int = 0) -> None:
        """Serialize header directly into an existing writable buffer."""
        MSG_HEADER_STRUCT.pack_into(
            buffer,
            offset,
            self.magic,
            self.version,
            self.flags,
            self.seq,
            self.sensor_ts_ns,
            self.pub_ts_ns,
            self.trace_id,
            self.source_hash,
            self.payload_bytes,
            self.reserved0,
            self.reserved1,
        )

    @classmethod
    def unpack(cls, data: bytes | bytearray | memoryview, offset: int = 0) -> MsgHeader:
        """Deserialize 64 little-endian bytes into a MsgHeader."""
        fields = MSG_HEADER_STRUCT.unpack_from(data, offset)
        return cls(*fields)

    def is_valid(self) -> bool:
        """Return True if magic and version match the v1 contract."""
        return valid_header(self)


@dataclass(frozen=True, slots=True)
class ServiceDescriptor:
    """Static service metadata stored in iceoryx2 service attributes."""

    encoding: str = ""
    schema: str = ""
    schema_hash: str = ""


def fnv1a_64(data: str | bytes | bytearray | memoryview) -> int:
    """Compute 64-bit FNV-1a hash matching C++ vbi::fnv1a_64."""
    raw = data.encode("utf-8") if isinstance(data, str) else memoryview(data).tobytes()
    h = FNV1A_64_OFFSET_BASIS
    for byte in raw:
        h ^= byte
        h = (h * FNV1A_64_PRIME) & 0xFFFFFFFFFFFFFFFF
    return h


UNIX_EPOCH_THRESHOLD_NS: int = 1_000_000_000_000_000_000


def now_boottime_ns() -> int:
    """Return current CLOCK_BOOTTIME timestamp in nanoseconds (MONOTONIC fallback)."""
    clk = getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)
    return time.clock_gettime_ns(clk)


def now_realtime_ns() -> int:
    """Return current CLOCK_REALTIME timestamp in nanoseconds."""
    return time.clock_gettime_ns(time.CLOCK_REALTIME)


def boottime_to_realtime_offset_ns() -> int:
    """Estimate (CLOCK_REALTIME - CLOCK_BOOTTIME) offset in nanoseconds."""
    bt0 = now_boottime_ns()
    rt = now_realtime_ns()
    bt1 = now_boottime_ns()
    if rt == 0 or bt0 == 0 or bt1 < bt0:
        return 0
    bt_mid = bt0 + ((bt1 - bt0) // 2)
    return rt - bt_mid


def boottime_to_realtime_ns(bt_ns: int) -> int:
    """Convert CLOCK_BOOTTIME nanoseconds to CLOCK_REALTIME nanoseconds."""
    if bt_ns == 0 or bt_ns >= UNIX_EPOCH_THRESHOLD_NS:
        return bt_ns
    return max(0, bt_ns + boottime_to_realtime_offset_ns())


def realtime_to_boottime_ns(rt_ns: int) -> int:
    """Convert CLOCK_REALTIME nanoseconds to CLOCK_BOOTTIME nanoseconds."""
    if rt_ns == 0 or rt_ns < UNIX_EPOCH_THRESHOLD_NS:
        return rt_ns
    return max(0, rt_ns - boottime_to_realtime_offset_ns())


def valid_header(header: MsgHeader) -> bool:
    """Return True if header carries expected magic and protocol version."""
    return header.magic == MSG_MAGIC and header.version == MSG_VERSION


def pack_header(header: MsgHeader) -> bytes:
    """Pack a MsgHeader into 64 bytes."""
    return header.pack()


def unpack_header(data: bytes | bytearray | memoryview, offset: int = 0) -> MsgHeader:
    """Unpack 64 bytes into a MsgHeader."""
    return MsgHeader.unpack(data, offset)
