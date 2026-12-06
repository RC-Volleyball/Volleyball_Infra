"""Native Python zero-copy-header IPC wrapper backed by libvbi_control_c.so (iceoryx2)."""

from __future__ import annotations

import ctypes
import ctypes.util
import os
from pathlib import Path
from typing import Any, Generic, Protocol, TypeVar

from vbi.control import (
    SCHEMA_BALL_OBS,
    SCHEMA_CHASSIS_STATE,
    SCHEMA_CONTROL_CMD,
    SCHEMA_SYSTEM_STATS,
    TOPIC_BALL_OBS,
    TOPIC_CHASSIS_STATE,
    TOPIC_CONTROL_CMD,
    TOPIC_SYSTEM_STATS,
    BallObservation3D,
    ChassisState,
    ControlCommand,
    SystemStats,
)
from vbi.meta import MSG_HEADER_SIZE, MsgHeader, ServiceDescriptor


class _PackablePod(Protocol):
    def pack(self) -> bytes: ...

    @classmethod
    def unpack(cls, data: bytes | bytearray | memoryview, offset: int = 0) -> Any: ...


_TPod = TypeVar("_TPod", bound=_PackablePod)


def _find_control_c_library() -> Path:
    env_path = os.environ.get("VBI_CONTROL_C_LIB")
    if env_path:
        p = Path(env_path)
        if p.is_file():
            return p
        raise FileNotFoundError(f"VBI_CONTROL_C_LIB does not exist: {env_path}")

    candidates: list[Path] = []
    sdk_prefix = os.environ.get("VBI_SDK_PREFIX")
    if sdk_prefix:
        candidates.append(Path(sdk_prefix) / "lib" / "libvbi_control_c.so")

    here = Path(__file__).resolve()
    if len(here.parents) > 3:
        candidates.append(here.parents[3] / "libvbi_control_c.so")
    if len(here.parents) > 4:
        candidates.append(here.parents[4] / "lib" / "libvbi_control_c.so")
    candidates.append(Path("/opt/vbi/lib/libvbi_control_c.so"))

    cwd = Path.cwd().resolve()
    for anchor in (here, cwd):
        for root in (anchor, *anchor.parents):
            candidates.append(root / "build" / "vbi-v2" / "libs" / "vbi_control" / "libvbi_control_c.so")
            build_dir = root / "build"
            if build_dir.is_dir():
                for child in sorted(build_dir.glob("*/libs/vbi_control/libvbi_control_c.so")):
                    candidates.append(child)
            candidates.append(root / "lib" / "libvbi_control_c.so")

    candidates.extend(
        [
            Path("/usr/local/lib/libvbi_control_c.so"),
            Path("/usr/lib/libvbi_control_c.so"),
        ]
    )

    for candidate in candidates:
        if candidate.is_file():
            return candidate

    found = ctypes.util.find_library("vbi_control_c")
    if found:
        return Path(found)

    raise FileNotFoundError(
        "Unable to locate libvbi_control_c.so; build vbi_control_c or set VBI_CONTROL_C_LIB"
    )


class _LibBinding:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib

        lib.vbi_ipc_node_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p]
        lib.vbi_ipc_node_create.restype = ctypes.c_void_p

        lib.vbi_ipc_node_destroy.argtypes = [ctypes.c_void_p]
        lib.vbi_ipc_node_destroy.restype = None

        lib.vbi_ipc_node_wait_ms.argtypes = [ctypes.c_void_p, ctypes.c_uint64]
        lib.vbi_ipc_node_wait_ms.restype = ctypes.c_int

        lib.vbi_ipc_pub_open.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
        ]
        lib.vbi_ipc_pub_open.restype = ctypes.c_void_p

        lib.vbi_ipc_pub_destroy.argtypes = [ctypes.c_void_p]
        lib.vbi_ipc_pub_destroy.restype = None

        lib.vbi_ipc_pub_send.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_uint64,
            ctypes.c_uint64,
            ctypes.POINTER(ctypes.c_uint64),
        ]
        lib.vbi_ipc_pub_send.restype = ctypes.c_int

        send_with_ts = getattr(lib, "vbi_ipc_pub_send_with_ts", None)
        if send_with_ts is not None:
            send_with_ts.argtypes = [
                ctypes.c_void_p,
                ctypes.c_void_p,
                ctypes.c_size_t,
                ctypes.c_uint64,
                ctypes.c_uint64,
                ctypes.c_uint64,
                ctypes.POINTER(ctypes.c_uint64),
            ]
            send_with_ts.restype = ctypes.c_int
        self.pub_send_with_ts = send_with_ts

        lib.vbi_ipc_sub_open.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_uint64,
        ]
        lib.vbi_ipc_sub_open.restype = ctypes.c_void_p

        lib.vbi_ipc_sub_destroy.argtypes = [ctypes.c_void_p]
        lib.vbi_ipc_sub_destroy.restype = None

        lib.vbi_ipc_sub_receive.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_size_t),
        ]
        lib.vbi_ipc_sub_receive.restype = ctypes.c_int

        lib.vbi_trace_init.argtypes = [ctypes.c_int, ctypes.c_size_t]
        lib.vbi_trace_init.restype = ctypes.c_int

        lib.vbi_trace_export_pending.argtypes = [ctypes.c_size_t]
        lib.vbi_trace_export_pending.restype = ctypes.c_size_t

        lib.vbi_trace_shutdown.argtypes = []
        lib.vbi_trace_shutdown.restype = None


_CACHED_LIB: _LibBinding | None = None


def _get_lib() -> _LibBinding:
    global _CACHED_LIB
    if _CACHED_LIB is None:
        lib_path = _find_control_c_library()
        _CACHED_LIB = _LibBinding(ctypes.CDLL(str(lib_path)))
    return _CACHED_LIB


class RawPublisher:
    """Native iceoryx2 raw payload publisher with VBI 64-byte MsgHeader."""

    def __init__(
        self,
        node: IpcNode,
        topic: str,
        *,
        descriptor: ServiceDescriptor | None = None,
        source_name: str = "vbi_py",
        initial_max_slice_len: int = 4096,
        subscriber_max_buffer_size: int = 16,
    ) -> None:
        self._binding = _get_lib()
        self._topic = topic
        desc = descriptor if descriptor is not None else ServiceDescriptor(encoding="raw")
        handle = self._binding.lib.vbi_ipc_pub_open(
            node.handle,
            topic.encode("utf-8"),
            desc.encoding.encode("utf-8"),
            desc.schema.encode("utf-8"),
            desc.schema_hash.encode("utf-8"),
            source_name.encode("utf-8"),
            initial_max_slice_len,
            subscriber_max_buffer_size,
        )
        if not handle:
            raise RuntimeError(f"Failed to open iceoryx2 publisher for '{topic}'")
        self._handle: int | None = int(handle)

    @property
    def topic(self) -> str:
        return self._topic

    def send(
        self,
        payload: bytes | bytearray | memoryview,
        *,
        sensor_ts_ns: int = 0,
        pub_ts_ns: int = 0,
        trace_id: int = 0,
    ) -> int:
        if self._handle is None:
            raise RuntimeError("Publisher is closed")
        raw = bytes(payload) if not isinstance(payload, bytes) else payload
        seq_out = ctypes.c_uint64(0)
        ptr = ctypes.c_char_p(raw) if raw else None
        if self._binding.pub_send_with_ts is not None:
            ok = self._binding.pub_send_with_ts(
                self._handle,
                ptr,
                len(raw),
                sensor_ts_ns,
                pub_ts_ns,
                trace_id,
                ctypes.byref(seq_out),
            )
        else:
            if pub_ts_ns != 0:
                raise RuntimeError("libvbi_control_c.so lacks vbi_ipc_pub_send_with_ts")
            ok = self._binding.lib.vbi_ipc_pub_send(
                self._handle,
                ptr,
                len(raw),
                sensor_ts_ns,
                trace_id,
                ctypes.byref(seq_out),
            )
        if ok != 1:
            raise RuntimeError(f"Failed to send sample on '{self._topic}'")
        return int(seq_out.value)

    def close(self) -> None:
        if self._handle is not None:
            self._binding.lib.vbi_ipc_pub_destroy(self._handle)
            self._handle = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


class RawSubscriber:
    """Native iceoryx2 raw payload subscriber verifying VBI 64-byte MsgHeader."""

    def __init__(
        self,
        node: IpcNode,
        topic: str,
        *,
        descriptor: ServiceDescriptor | None = None,
        subscriber_max_buffer_size: int = 16,
        max_payload_bytes: int = 65536,
    ) -> None:
        if max_payload_bytes <= 0:
            raise ValueError("max_payload_bytes must be positive")
        self._binding = _get_lib()
        self._topic = topic
        desc = descriptor if descriptor is not None else ServiceDescriptor()
        handle = self._binding.lib.vbi_ipc_sub_open(
            node.handle,
            topic.encode("utf-8"),
            desc.encoding.encode("utf-8"),
            desc.schema.encode("utf-8"),
            desc.schema_hash.encode("utf-8"),
            subscriber_max_buffer_size,
        )
        if not handle:
            raise RuntimeError(f"Failed to open iceoryx2 subscriber for '{topic}'")
        self._handle: int | None = int(handle)
        self._hdr_buf = (ctypes.c_uint8 * MSG_HEADER_SIZE)()
        self._payload_cap = max_payload_bytes
        self._payload_buf = (ctypes.c_uint8 * max_payload_bytes)()
        self._payload_len = ctypes.c_size_t(0)

    @property
    def topic(self) -> str:
        return self._topic

    def receive(self) -> tuple[MsgHeader, bytes] | None:
        if self._handle is None:
            raise RuntimeError("Subscriber is closed")
        rc = int(
            self._binding.lib.vbi_ipc_sub_receive(
                self._handle,
                self._hdr_buf,
                self._payload_buf,
                self._payload_cap,
                ctypes.byref(self._payload_len),
            )
        )
        if rc == 0:
            return None
        if rc == -2:
            needed = int(self._payload_len.value)
            raise BufferError(
                f"Sample on '{self._topic}' ({needed} B) exceeds max_payload_bytes={self._payload_cap}"
            )
        if rc < 0:
            raise RuntimeError(f"Receive failed on '{self._topic}' (rc={rc})")
        nbytes = int(self._payload_len.value)
        hdr = MsgHeader.unpack(bytes(self._hdr_buf))
        data = bytes(memoryview(self._payload_buf)[:nbytes])
        return hdr, data

    def drain(self, limit: int = 256) -> list[tuple[MsgHeader, bytes]]:
        out: list[tuple[MsgHeader, bytes]] = []
        for _ in range(limit):
            item = self.receive()
            if item is None:
                break
            out.append(item)
        return out

    def close(self) -> None:
        if self._handle is not None:
            self._binding.lib.vbi_ipc_sub_destroy(self._handle)
            self._handle = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


class PodPublisher(Generic[_TPod]):
    """Typed POD publisher matching C++ vbi::control::PodPublisher<T>."""

    def __init__(self, raw_pub: RawPublisher) -> None:
        self._raw = raw_pub

    @property
    def topic(self) -> str:
        return self._raw.topic

    def publish(
        self,
        value: _TPod,
        *,
        sensor_ts_ns: int = 0,
        pub_ts_ns: int = 0,
        trace_id: int = 0,
    ) -> int:
        return self._raw.send(
            value.pack(),
            sensor_ts_ns=sensor_ts_ns,
            pub_ts_ns=pub_ts_ns,
            trace_id=trace_id,
        )

    def close(self) -> None:
        self._raw.close()


class PodSubscriber(Generic[_TPod]):
    """Typed POD subscriber matching C++ vbi::control::PodSubscriber<T>."""

    def __init__(self, raw_sub: RawSubscriber, model_cls: type[_TPod], wire_size: int) -> None:
        self._raw = raw_sub
        self._model_cls = model_cls
        self._wire_size = wire_size

    @property
    def topic(self) -> str:
        return self._raw.topic

    def receive(self) -> tuple[MsgHeader, _TPod] | None:
        item = self._raw.receive()
        if item is None:
            return None
        hdr, payload = item
        if len(payload) < self._wire_size:
            return None
        return hdr, self._model_cls.unpack(payload)

    def drain(self, limit: int = 256) -> list[tuple[MsgHeader, _TPod]]:
        out: list[tuple[MsgHeader, _TPod]] = []
        for _ in range(limit):
            item = self.receive()
            if item is None:
                break
            out.append(item)
        return out

    def close(self) -> None:
        self._raw.close()


class IpcNode:
    """Native iceoryx2 IPC node owner."""

    def __init__(self, *, root_path: str = "", node_name: str = "vbi_py_node") -> None:
        self._binding = _get_lib()
        handle = self._binding.lib.vbi_ipc_node_create(
            root_path.encode("utf-8") if root_path else b"",
            node_name.encode("utf-8") if node_name else b"",
        )
        if not handle:
            raise RuntimeError(f"Failed to create iceoryx2 node (root_path={root_path!r})")
        self._handle: int | None = int(handle)
        self._owned_ports: list[Any] = []

    @property
    def handle(self) -> int:
        if self._handle is None:
            raise RuntimeError("IpcNode is closed")
        return self._handle

    def wait_ms(self, millis: int) -> bool:
        if self._handle is None:
            return False
        return bool(self._binding.lib.vbi_ipc_node_wait_ms(self._handle, max(0, millis)) == 1)

    def track_port(self, port: Any) -> Any:
        self._owned_ports.append(port)
        return port

    def close(self) -> None:
        for port in reversed(self._owned_ports):
            port.close()
        self._owned_ports.clear()
        if self._handle is not None:
            self._binding.lib.vbi_ipc_node_destroy(self._handle)
            self._handle = None

    def __enter__(self) -> IpcNode:
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


def _normalize_prefix(prefix: str) -> str:
    clean = prefix.rstrip("/")
    if clean and not clean.startswith("/"):
        clean = "/" + clean
    return clean


class ControlBus:
    """Typed Python ControlBus mirroring C++ vbi::control::ControlBus over native iceoryx2 SHM."""

    def __init__(
        self,
        *,
        root_path: str = "",
        topic_prefix: str = "",
        node_name: str = "vbi_control_py",
        source_name: str = "vbi_control_py",
        subscriber_max_buffer_size: int = 16,
        enable_perfetto: bool = False,
    ) -> None:
        self._topic_prefix = _normalize_prefix(topic_prefix)
        self._source_name = source_name
        self._sub_buf = subscriber_max_buffer_size
        self._node = IpcNode(root_path=root_path, node_name=node_name)
        self._perfetto_enabled = False
        if enable_perfetto:
            rc = int(_get_lib().lib.vbi_trace_init(0, 16384))
            self._perfetto_enabled = rc == 1

    def resolve_topic(self, base_topic: str) -> str:
        if not self._topic_prefix:
            return base_topic
        if base_topic.startswith("/"):
            return self._topic_prefix + base_topic
        return self._topic_prefix + "/" + base_topic

    def wait_ms(self, millis: int) -> bool:
        ok = self._node.wait_ms(millis)
        if self._perfetto_enabled:
            _get_lib().lib.vbi_trace_export_pending(256)
        return ok

    def _open_pub(
        self, topic: str, model_cls: type[_TPod], desc: ServiceDescriptor, wire_size: int
    ) -> PodPublisher[_TPod]:
        raw = RawPublisher(
            self._node,
            self.resolve_topic(topic),
            descriptor=desc,
            source_name=self._source_name,
            initial_max_slice_len=max(64, wire_size),
            subscriber_max_buffer_size=self._sub_buf,
        )
        self._node.track_port(raw)
        return PodPublisher(raw)

    def _open_sub(
        self, topic: str, model_cls: type[_TPod], desc: ServiceDescriptor, wire_size: int
    ) -> PodSubscriber[_TPod]:
        raw = RawSubscriber(
            self._node,
            self.resolve_topic(topic),
            descriptor=desc,
            subscriber_max_buffer_size=self._sub_buf,
            max_payload_bytes=max(4096, wire_size),
        )
        self._node.track_port(raw)
        return PodSubscriber(raw, model_cls, wire_size)

    def open_ball_obs_pub(self) -> PodPublisher[BallObservation3D]:
        return self._open_pub(
            TOPIC_BALL_OBS,
            BallObservation3D,
            ServiceDescriptor("pod", SCHEMA_BALL_OBS, "152b_v1"),
            152,
        )

    def open_ball_obs_sub(self) -> PodSubscriber[BallObservation3D]:
        return self._open_sub(
            TOPIC_BALL_OBS,
            BallObservation3D,
            ServiceDescriptor("pod", SCHEMA_BALL_OBS, "152b_v1"),
            152,
        )

    def open_chassis_state_pub(self) -> PodPublisher[ChassisState]:
        return self._open_pub(
            TOPIC_CHASSIS_STATE,
            ChassisState,
            ServiceDescriptor("pod", SCHEMA_CHASSIS_STATE, "144b_v1"),
            144,
        )

    def open_chassis_state_sub(self) -> PodSubscriber[ChassisState]:
        return self._open_sub(
            TOPIC_CHASSIS_STATE,
            ChassisState,
            ServiceDescriptor("pod", SCHEMA_CHASSIS_STATE, "144b_v1"),
            144,
        )

    def open_cmd_pub(self) -> PodPublisher[ControlCommand]:
        return self._open_pub(
            TOPIC_CONTROL_CMD,
            ControlCommand,
            ServiceDescriptor("pod", SCHEMA_CONTROL_CMD, "88b_v1"),
            88,
        )

    def open_cmd_sub(self) -> PodSubscriber[ControlCommand]:
        return self._open_sub(
            TOPIC_CONTROL_CMD,
            ControlCommand,
            ServiceDescriptor("pod", SCHEMA_CONTROL_CMD, "88b_v1"),
            88,
        )

    def open_sys_stats_pub(self) -> PodPublisher[SystemStats]:
        return self._open_pub(
            TOPIC_SYSTEM_STATS,
            SystemStats,
            ServiceDescriptor("pod", SCHEMA_SYSTEM_STATS, "64b_v1"),
            64,
        )

    def open_sys_stats_sub(self) -> PodSubscriber[SystemStats]:
        return self._open_sub(
            TOPIC_SYSTEM_STATS,
            SystemStats,
            ServiceDescriptor("pod", SCHEMA_SYSTEM_STATS, "64b_v1"),
            64,
        )

    def close(self) -> None:
        if getattr(self, "_perfetto_enabled", False):
            _get_lib().lib.vbi_trace_export_pending(16384)
            _get_lib().lib.vbi_trace_shutdown()
            self._perfetto_enabled = False
        self._node.close()

    def __enter__(self) -> ControlBus:
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()
