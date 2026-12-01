"""Lightweight Perfetto Chrome-trace JSON logger for Python VBI pipelines."""

from __future__ import annotations

import json
import os
import tempfile
import threading
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from vbi.meta import MsgHeader, now_boottime_ns

_CATEGORY_MAP: dict[str, str] = {
    "ipc": "vbi.ipc",
    "pipeline": "vbi.pipeline",
    "control": "vbi.control",
    "ros": "vbi.ros",
}


def normalize_category(category: str) -> str:
    """Map short VBI category aliases (e.g. 'pipeline') to canonical 'vbi.*' names."""
    if not category:
        return "vbi.pipeline"
    return _CATEGORY_MAP.get(category, category)


@dataclass(frozen=True, slots=True)
class TraceLoggerStats:
    """Counters for recorded, dropped, and buffered trace events."""

    recorded: int
    dropped_capacity: int
    buffered: int


class TraceLogger:
    """Thread-safe, bounded Perfetto Chrome-trace JSON logger.

    Emits standard Chrome-trace JSON (``ph`` = ``B``/``E``/``X`` + ``s``/``t`` flow
    events) compatible with Perfetto UI and ``trace_processor_shell``.
    """

    def __init__(
        self,
        output_path: str | Path | None = None,
        *,
        process_name: str | None = None,
        max_events: int = 65536,
        enabled: bool = True,
    ) -> None:
        if max_events <= 0:
            raise ValueError("max_events must be positive")
        self._output_path = Path(output_path) if output_path is not None else None
        self._max_events = max_events
        self._enabled = enabled
        self._pid = os.getpid()
        self._lock = threading.Lock()
        self._events: list[dict[str, Any]] = []
        self._started_flows: set[int] = set()
        self._recorded = 0
        self._dropped_capacity = 0
        self._last_ts_ns = 0

        if self._enabled and process_name:
            self._events.append(
                {
                    "ph": "M",
                    "cat": "__metadata",
                    "name": "process_name",
                    "pid": self._pid,
                    "tid": 0,
                    "args": {"name": process_name},
                }
            )

    @property
    def enabled(self) -> bool:
        """Return whether trace recording is active."""
        return self._enabled

    @property
    def stats(self) -> TraceLoggerStats:
        """Return a consistent snapshot of logger counters."""
        with self._lock:
            return TraceLoggerStats(
                recorded=self._recorded,
                dropped_capacity=self._dropped_capacity,
                buffered=len(self._events),
            )

    def _monotonic_ts_us_locked(self) -> float:
        ts_ns = now_boottime_ns()
        if ts_ns < self._last_ts_ns:
            ts_ns = self._last_ts_ns
        else:
            self._last_ts_ns = ts_ns
        return round(ts_ns / 1000.0, 3)

    def _append_flow_locked(self, trace_id: int, ts_us: float, pid: int, tid: int) -> None:
        if trace_id == 0:
            return
        if trace_id not in self._started_flows:
            if len(self._started_flows) >= self._max_events:
                self._started_flows.clear()
            self._started_flows.add(trace_id)
            phase = "s"
        else:
            phase = "t"
        self._events.append(
            {
                "ph": phase,
                "cat": "vbi.flow",
                "name": f"flow:{trace_id}",
                "ts": ts_us,
                "pid": pid,
                "tid": tid,
                "id": trace_id,
            }
        )

    def _record_entry(
        self,
        event: dict[str, Any],
        *,
        trace_id: int = 0,
        pid: int,
        tid: int,
        attach_flow: bool = True,
    ) -> bool:
        with self._lock:
            if self._recorded >= self._max_events:
                self._dropped_capacity += 1
                return False
            ts_us = self._monotonic_ts_us_locked()
            event["ts"] = ts_us
            self._events.append(event)
            self._recorded += 1
            if attach_flow and trace_id != 0:
                self._append_flow_locked(trace_id, ts_us, pid, tid)
            return True

    @contextmanager
    def scope(
        self,
        category: str,
        name: str,
        *,
        trace_id: int = 0,
        args: Mapping[str, Any] | None = None,
        pid: int | None = None,
        tid: int | None = None,
    ) -> Iterator[None]:
        """Record a duration slice around a ``with`` block."""
        if not self._enabled:
            yield
            return

        resolved_cat = normalize_category(category)
        event_pid = self._pid if pid is None else pid
        event_tid = threading.get_native_id() if tid is None else tid
        event_args: dict[str, Any] = dict(args) if args else {}
        if trace_id != 0:
            event_args["trace_id"] = trace_id

        begin_event: dict[str, Any] = {
            "ph": "B",
            "cat": resolved_cat,
            "name": name,
            "pid": event_pid,
            "tid": event_tid,
        }
        if event_args:
            begin_event["args"] = event_args

        entered = self._record_entry(begin_event, trace_id=trace_id, pid=event_pid, tid=event_tid)
        try:
            yield
        finally:
            if entered:
                end_event: dict[str, Any] = {
                    "ph": "E",
                    "cat": resolved_cat,
                    "name": name,
                    "pid": event_pid,
                    "tid": event_tid,
                }
                self._record_entry(end_event, pid=event_pid, tid=event_tid, attach_flow=False)

    def on_publish(
        self,
        topic: str,
        header: MsgHeader | None = None,
        *,
        trace_id: int = 0,
        seq: int = 0,
        sensor_ts_ns: int = 0,
        pub_ts_ns: int = 0,
        pid: int | None = None,
        tid: int | None = None,
    ) -> None:
        """Record a publish IPC event linked by ``trace_id``."""
        self._record_ipc("publish", topic, header, trace_id, seq, sensor_ts_ns, pub_ts_ns, pid, tid)

    def on_receive(
        self,
        topic: str,
        header: MsgHeader | None = None,
        *,
        trace_id: int = 0,
        seq: int = 0,
        sensor_ts_ns: int = 0,
        pub_ts_ns: int = 0,
        pid: int | None = None,
        tid: int | None = None,
    ) -> None:
        """Record a receive IPC event linked by ``trace_id``."""
        self._record_ipc("receive", topic, header, trace_id, seq, sensor_ts_ns, pub_ts_ns, pid, tid)

    def _record_ipc(
        self,
        direction: str,
        topic: str,
        header: MsgHeader | None,
        trace_id: int,
        seq: int,
        sensor_ts_ns: int,
        pub_ts_ns: int,
        pid: int | None,
        tid: int | None,
    ) -> None:
        if not self._enabled:
            return
        if header is not None:
            trace_id = header.trace_id
            seq = header.seq
            sensor_ts_ns = header.sensor_ts_ns
            pub_ts_ns = header.pub_ts_ns
        event_pid = self._pid if pid is None else pid
        event_tid = threading.get_native_id() if tid is None else tid
        event = {
            "ph": "X",
            "cat": "vbi.ipc",
            "name": f"{direction}:{topic}",
            "dur": 0.001,
            "pid": event_pid,
            "tid": event_tid,
            "args": {
                "topic": topic,
                "trace_id": trace_id,
                "seq": seq,
                "sensor_ts_ns": sensor_ts_ns,
                "pub_ts_ns": pub_ts_ns,
            },
        }
        self._record_entry(event, trace_id=trace_id, pid=event_pid, tid=event_tid)

    def to_dict(self) -> dict[str, Any]:
        """Return Chrome-trace JSON payload suitable for Perfetto UI and trace_processor_shell."""
        with self._lock:
            return {
                "traceEvents": list(self._events),
                "displayTimeUnit": "ns",
            }

    def flush(self, path: str | Path | None = None) -> Path | None:
        """Atomically write buffered Chrome-trace JSON to ``path`` or ``output_path``."""
        target = Path(path) if path is not None else self._output_path
        if target is None:
            return None
        target.parent.mkdir(parents=True, exist_ok=True)
        payload = json.dumps(self.to_dict(), separators=(",", ":"))
        fd, tmp_name = tempfile.mkstemp(prefix=".vbi_trace_", suffix=".tmp", dir=target.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(payload)
                handle.flush()
            os.replace(tmp_name, target)
        except BaseException:
            try:
                os.unlink(tmp_name)
            except OSError:
                pass
            raise
        return target

    def __enter__(self) -> TraceLogger:
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        if self._output_path is not None:
            self.flush()
