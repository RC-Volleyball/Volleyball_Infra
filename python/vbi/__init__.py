"""VBI Toolkit v2 Python metadata, tracing, control, and native IPC utilities."""

from __future__ import annotations

import os
from importlib import metadata
from pathlib import Path

from vbi.meta import (
    ATTR_ENCODING,
    ATTR_SCHEMA,
    ATTR_SCHEMA_HASH,
    FNV1A_64_OFFSET_BASIS,
    FNV1A_64_PRIME,
    IOX2_TYPE_NAME,
    MSG_HEADER_SIZE,
    MSG_HEADER_STRUCT,
    MSG_MAGIC,
    MSG_VERSION,
    MsgHeader,
    ServiceDescriptor,
    boottime_to_realtime_ns,
    fnv1a_64,
    now_boottime_ns,
    now_realtime_ns,
    pack_header,
    realtime_to_boottime_ns,
    unpack_header,
    valid_header,
)


def _load_version() -> str:
    here = Path(__file__).resolve()
    candidates: list[Path] = []
    sdk_prefix = os.environ.get("VBI_SDK_PREFIX")
    if sdk_prefix:
        candidates.append(Path(sdk_prefix) / "VERSION")
    if len(here.parents) > 2:
        candidates.append(here.parents[2] / "VERSION")
    if len(here.parents) > 4:
        candidates.append(here.parents[4] / "VERSION")
    candidates.append(Path("/opt/vbi/VERSION"))
    for path in candidates:
        if path.is_file():
            text = path.read_text(encoding="utf-8").strip()
            if text:
                return text
    try:
        return metadata.version("vbi")
    except metadata.PackageNotFoundError:
        return "0.0.0"


__version__ = _load_version()

__all__ = [
    "__version__",
    "ATTR_ENCODING",
    "ATTR_SCHEMA",
    "ATTR_SCHEMA_HASH",
    "FNV1A_64_OFFSET_BASIS",
    "FNV1A_64_PRIME",
    "IOX2_TYPE_NAME",
    "MSG_HEADER_SIZE",
    "MSG_HEADER_STRUCT",
    "MSG_MAGIC",
    "MSG_VERSION",
    "MsgHeader",
    "ServiceDescriptor",
    "boottime_to_realtime_ns",
    "fnv1a_64",
    "now_boottime_ns",
    "now_realtime_ns",
    "pack_header",
    "realtime_to_boottime_ns",
    "unpack_header",
    "valid_header",
]
