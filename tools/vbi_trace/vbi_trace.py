#!/usr/bin/env python3
"""VBI Perfetto trace capture, SQL analysis, and HTML report tool."""

from __future__ import annotations

import argparse
import contextlib
import csv
import html
import io
import json
import math
import os
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any


def find_sql_dir() -> Path:
    """Locate SQL query directory relative to source checkout or installed prefix."""
    script_dir = Path(__file__).resolve().parent
    candidates = [
        script_dir / "sql",
        script_dir.parent / "share" / "vbi" / "trace" / "sql",
    ]
    for candidate in candidates:
        if candidate.is_dir():
            return candidate
    raise FileNotFoundError("unable to locate vbi_trace SQL directory")


def find_tool(name: str, tools_dir: Path | None = None) -> Path:
    """Auto-discover Perfetto tool binary via --tools-dir, env, SDK prefix, or build cache."""
    search_dirs: list[Path] = []
    if tools_dir is not None:
        search_dirs.append(tools_dir)
    env_dir = os.environ.get("VBI_PERFETTO_TOOLS_DIR")
    if env_dir:
        search_dirs.append(Path(env_dir))
    sdk_prefix = os.environ.get("VBI_SDK_PREFIX")
    if sdk_prefix:
        search_dirs.append(Path(sdk_prefix) / "libexec" / "vbi")

    here = Path(__file__).resolve()
    if len(here.parents) > 3:
        search_dirs.append(here.parents[3] / "libexec" / "vbi")
    search_dirs.append(Path("/opt/vbi/libexec/vbi"))

    for base in (here, Path.cwd().resolve()):
        for parent in (base, *base.parents):
            candidate = parent / "build" / "m1-tools" / "bin"
            if candidate.is_dir() and candidate not in search_dirs:
                search_dirs.append(candidate)

    for directory in search_dirs:
        tool = directory / name
        if tool.is_file() and os.access(tool, os.X_OK):
            return tool

    on_path = shutil.which(name)
    if on_path:
        return Path(on_path)

    raise FileNotFoundError(
        f"cannot find '{name}' in PATH, VBI_PERFETTO_TOOLS_DIR, or build/m1-tools/bin"
    )


def _terminate_process(proc: subprocess.Popen[bytes], timeout: float = 3.0) -> None:
    if proc.poll() is not None:
        return
    with contextlib.suppress(ProcessLookupError):
        os.killpg(proc.pid, signal.SIGTERM)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=timeout)


def _existing_system_sockets(env: dict[str, str]) -> bool:
    prod = env.get("PERFETTO_PRODUCER_SOCK_NAME")
    cons = env.get("PERFETTO_CONSUMER_SOCK_NAME")
    if prod and cons:
        return Path(prod).exists() and Path(cons).exists()
    for base in (Path("/tmp"), Path("/dev/shm")):
        if (base / "perfetto-producer").exists() and (base / "perfetto-consumer").exists():
            return True
    return False


def _build_trace_config(duration_ms: int, buffer_kb: int, categories: list[str]) -> str:
    clean_cats = [c for c in categories if c]
    disabled_line = '      disabled_categories: "*"\n' if "*" not in clean_cats else ""
    cats = "\n".join(f'          enabled_categories: "{cat}"' for cat in clean_cats)
    return (
        f"buffers {{ size_kb: {buffer_kb} fill_policy: RING_BUFFER }}\n"
        f"duration_ms: {duration_ms}\n"
        f"write_into_file: true\n"
        f"file_write_period_ms: 200\n"
        f"flush_timeout_ms: 1000\n"
        f"data_source_stop_timeout_ms: 1000\n"
        f"data_sources {{\n"
        f"  config {{\n"
        f'    name: "track_event"\n'
        f"    track_event_config {{\n"
        f"{disabled_line}"
        f"{cats}\n"
        f"    }}\n"
        f"  }}\n"
        f"}}\n"
    )


def collect_trace(
    out_path: Path,
    *,
    duration_sec: float,
    buffer_kb: int,
    categories: list[str],
    spawn_traced: bool = False,
    socket_dir: Path | None = None,
    ready_file: Path | None = None,
    tools_dir: Path | None = None,
) -> dict[str, Any]:
    """Capture a bounded Perfetto trace to ``out_path``."""
    if duration_sec <= 0:
        raise ValueError("duration must be positive")
    if buffer_kb <= 0:
        raise ValueError("buffer-kb must be positive")

    perfetto_bin = find_tool("perfetto", tools_dir)
    out_path = out_path.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    partial_path = out_path.with_name(f".{out_path.name}.partial")
    partial_path.unlink(missing_ok=True)

    env = os.environ.copy()
    need_traced = spawn_traced or socket_dir is not None or not _existing_system_sockets(env)

    temp_sock_dir: tempfile.TemporaryDirectory[str] | None = None
    traced_proc: subprocess.Popen[bytes] | None = None
    perfetto_proc: subprocess.Popen[bytes] | None = None
    config_file: Path | None = None
    traced_log: Path | None = None
    consumer_log: Path | None = None

    try:
        if need_traced:
            traced_bin = find_tool("traced", tools_dir)
            if socket_dir is None:
                temp_sock_dir = tempfile.TemporaryDirectory(prefix="vbi_traced_")
                sock_root = Path(temp_sock_dir.name)
            else:
                sock_root = socket_dir.resolve()
                sock_root.mkdir(parents=True, exist_ok=True)

            prod_sock = sock_root / "producer"
            cons_sock = sock_root / "consumer"
            env["PERFETTO_PRODUCER_SOCK_NAME"] = str(prod_sock)
            env["PERFETTO_CONSUMER_SOCK_NAME"] = str(cons_sock)

            traced_log = sock_root / "traced.log"
            with traced_log.open("wb") as log_handle:
                traced_proc = subprocess.Popen(
                    [str(traced_bin)],
                    env=env,
                    stdout=log_handle,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )

            deadline = time.monotonic() + 5.0
            while not (prod_sock.exists() and cons_sock.exists()):
                if traced_proc.poll() is not None:
                    detail = traced_log.read_text(errors="replace") if traced_log.exists() else ""
                    raise RuntimeError(f"traced exited early ({traced_proc.returncode}): {detail}")
                if time.monotonic() >= deadline:
                    raise TimeoutError("timed out waiting for traced sockets")
                time.sleep(0.01)

        duration_ms = max(1, int(round(duration_sec * 1000.0)))
        cfg_fd, cfg_name = tempfile.mkstemp(prefix="vbi_cfg_", suffix=".pbtxt")
        config_file = Path(cfg_name)
        with os.fdopen(cfg_fd, "w", encoding="utf-8") as cfg_handle:
            cfg_handle.write(_build_trace_config(duration_ms, buffer_kb, categories))

        cons_fd, cons_name = tempfile.mkstemp(prefix="vbi_perfetto_", suffix=".log")
        os.close(cons_fd)
        consumer_log = Path(cons_name)

        read_fd, write_fd = os.pipe()
        cmd = [
            str(perfetto_bin),
            "--txt",
            "-c",
            str(config_file),
            "-o",
            str(partial_path),
            "--no-clobber",
            "--notify-fd",
            str(write_fd),
        ]
        try:
            with consumer_log.open("wb") as cons_handle:
                perfetto_proc = subprocess.Popen(
                    cmd,
                    env=env,
                    pass_fds=(write_fd,),
                    stdout=cons_handle,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
        finally:
            os.close(write_fd)

        try:
            ready, _, _ = select.select([read_fd], [], [], 5.0)
            ack = os.read(read_fd, 1) if ready else b""
        finally:
            os.close(read_fd)

        if ack != b"\0":
            detail = consumer_log.read_text(errors="replace") if consumer_log.exists() else ""
            raise RuntimeError(f"perfetto session failed to start: {detail}")

        if ready_file is not None:
            ready_file = ready_file.resolve()
            ready_file.parent.mkdir(parents=True, exist_ok=True)
            ready_tmp = ready_file.with_suffix(".tmp")
            ready_payload = {
                "producer_sock": env.get("PERFETTO_PRODUCER_SOCK_NAME", ""),
                "consumer_sock": env.get("PERFETTO_CONSUMER_SOCK_NAME", ""),
                "perfetto_pid": perfetto_proc.pid,
                "traced_pid": traced_proc.pid if traced_proc is not None else None,
            }
            ready_tmp.write_text(json.dumps(ready_payload) + "\n", encoding="utf-8")
            os.replace(ready_tmp, ready_file)

        def _forward_signal(signum: int, _frame: object) -> None:
            if perfetto_proc is not None and perfetto_proc.poll() is None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(perfetto_proc.pid, signum)

        prev_sigint = signal.signal(signal.SIGINT, _forward_signal)
        prev_sigterm = signal.signal(signal.SIGTERM, _forward_signal)
        try:
            wait_timeout = duration_sec + 15.0
            rc = perfetto_proc.wait(timeout=wait_timeout)
        finally:
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)

        if rc != 0:
            detail = consumer_log.read_text(errors="replace") if consumer_log.exists() else ""
            raise RuntimeError(f"perfetto exited with code {rc}: {detail}")
        if not partial_path.is_file() or partial_path.stat().st_size == 0:
            raise RuntimeError("perfetto produced an empty trace file")

        os.replace(partial_path, out_path)
        return {
            "status": "ok",
            "output": str(out_path),
            "bytes": out_path.stat().st_size,
            "duration_sec": duration_sec,
            "buffer_kb": buffer_kb,
            "categories": categories,
            "spawned_traced": need_traced,
        }
    finally:
        if perfetto_proc is not None:
            _terminate_process(perfetto_proc)
        if traced_proc is not None:
            _terminate_process(traced_proc)
        partial_path.unlink(missing_ok=True)
        if config_file is not None:
            config_file.unlink(missing_ok=True)
        if consumer_log is not None:
            consumer_log.unlink(missing_ok=True)
        if temp_sock_dir is not None:
            temp_sock_dir.cleanup()


def _run_sql_csv(processor: Path, trace_path: Path, sql_file: Path) -> list[dict[str, str]]:
    res = subprocess.run(
        [
            str(processor),
            "query",
            "--format",
            "csv",
            "--no-agent",
            "--quiet",
            "-f",
            str(sql_file),
            str(trace_path),
        ],
        capture_output=True,
        text=True,
        timeout=30.0,
        check=False,
    )
    if res.returncode != 0:
        raise RuntimeError(
            f"trace_processor_shell failed on {sql_file.name}: {res.stderr.strip()}"
        )
    return list(csv.DictReader(io.StringIO(res.stdout)))


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    rank = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = math.floor(rank)
    hi = math.ceil(rank)
    if lo == hi:
        return sorted_vals[lo]
    frac = rank - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def _summarize_values(values: list[float], prefix: str) -> dict[str, float]:
    if not values:
        return {
            f"min_{prefix}": 0.0,
            f"avg_{prefix}": 0.0,
            f"p50_{prefix}": 0.0,
            f"p95_{prefix}": 0.0,
            f"p99_{prefix}": 0.0,
            f"max_{prefix}": 0.0,
        }
    s = sorted(values)
    return {
        f"min_{prefix}": round(s[0], 3),
        f"avg_{prefix}": round(sum(s) / len(s), 3),
        f"p50_{prefix}": round(_percentile(s, 50.0), 3),
        f"p95_{prefix}": round(_percentile(s, 95.0), 3),
        f"p99_{prefix}": round(_percentile(s, 99.0), 3),
        f"max_{prefix}": round(s[-1], 3),
    }


def analyze_trace(
    trace_path: Path,
    *,
    tools_dir: Path | None = None,
    max_flows: int = 500,
) -> dict[str, Any]:
    """Run trace_processor_shell SQL queries and compute stages, flows, and integrity."""
    trace_path = trace_path.resolve()
    if not trace_path.is_file():
        raise FileNotFoundError(f"trace file not found: {trace_path}")

    processor = find_tool("trace_processor_shell", tools_dir)
    sql_dir = find_sql_dir()

    stage_rows = _run_sql_csv(processor, trace_path, sql_dir / "stage_latency.sql")
    flow_rows = _run_sql_csv(processor, trace_path, sql_dir / "flow_latency.sql")
    loss_rows = _run_sql_csv(processor, trace_path, sql_dir / "integrity_stats.sql")
    clock_rows = _run_sql_csv(processor, trace_path, sql_dir / "integrity_clocks.sql")

    stages = [
        {
            "name": row["name"],
            "count": int(row["count"]),
            "min_us": float(row["min_us"]),
            "avg_us": float(row["avg_us"]),
            "p50_us": float(row["p50_us"]),
            "p95_us": float(row["p95_us"]),
            "p99_us": float(row["p99_us"]),
            "max_us": float(row["max_us"]),
        }
        for row in stage_rows
    ]

    parsed_flows: list[dict[str, Any]] = []
    dispatch_vals: list[float] = []
    e2e_vals: list[float] = []
    cross_process_count = 0
    negative_deltas = 0

    for row in flow_rows:
        dispatch_us = float(row["dispatch_us"])
        e2e_us = float(row["e2e_us"])
        cross = bool(int(row["cross_process"]))
        if cross:
            cross_process_count += 1
        if dispatch_us < 0.0 or e2e_us < 0.0:
            negative_deltas += 1
        dispatch_vals.append(dispatch_us)
        e2e_vals.append(e2e_us)
        if len(parsed_flows) < max_flows:
            parsed_flows.append(
                {
                    "trace_id": int(row["trace_id"]),
                    "start_ts_ns": int(row["start_ts_ns"]),
                    "end_ts_ns": int(row["end_ts_ns"]),
                    "dispatch_us": dispatch_us,
                    "e2e_us": e2e_us,
                    "hops": int(row["hops"]),
                    "src_pid": int(row["src_pid"]) if row["src_pid"] else None,
                    "dst_pid": int(row["dst_pid"]) if row["dst_pid"] else None,
                    "cross_process": cross,
                }
            )

    flow_summary: dict[str, Any] = {
        "count": len(flow_rows),
        "cross_process_count": cross_process_count,
    }
    flow_summary.update(_summarize_values(dispatch_vals, "dispatch_us"))
    flow_summary.update(_summarize_values(e2e_vals, "e2e_us"))

    clocks: list[dict[str, Any]] = [
        {
            "clock_id": int(row["clock_id"]),
            "clock_name": row["clock_name"],
            "samples": int(row["samples"]),
        }
        for row in clock_rows
    ]
    has_boottime = any(
        "BOOTTIME" in str(item["clock_name"]).upper() or item["clock_id"] == 6
        for item in clocks
    )
    loss_events: list[dict[str, Any]] = [
        {
            "name": row["name"],
            "idx": int(row["idx"]),
            "severity": row["severity"],
            "source": row["source"],
            "value": int(row["value"]),
        }
        for row in loss_rows
    ]

    warnings: list[str] = []
    if not clocks:
        warnings.append(
            "no clock_snapshot records present (expected for JSON traces; "
            "verify host clock alignment)"
        )
    elif not has_boottime:
        warnings.append("BUILTIN_CLOCK_BOOTTIME not found in clock_snapshot")
    if loss_events:
        for ev in loss_events:
            warnings.append(
                f"trace loss/drop indicator: {ev['name']}={ev['value']} ({ev['severity']})"
            )
    if negative_deltas > 0:
        warnings.append(
            f"{negative_deltas} flow(s) observed negative cross-process delta "
            "(clock skew or reordering)"
        )
    if not stages:
        warnings.append("no slice events found in trace")

    return {
        "trace": str(trace_path),
        "bytes": trace_path.stat().st_size,
        "stages": stages,
        "flows": {
            "summary": flow_summary,
            "samples": parsed_flows,
        },
        "integrity": {
            "has_boottime_clock": has_boottime,
            "clocks": clocks,
            "loss_detected": bool(loss_events),
            "loss_events": loss_events,
            "negative_flow_deltas": negative_deltas,
            "warnings": warnings,
        },
    }


def _format_table(headers: list[str], rows: list[list[str]]) -> str:
    widths = [len(h) for h in headers]
    for row in rows:
        for idx, cell in enumerate(row):
            widths[idx] = max(widths[idx], len(cell))
    sep = "  "
    lines = [
        sep.join(h.ljust(widths[i]) for i, h in enumerate(headers)),
        sep.join("-" * widths[i] for i in range(len(headers))),
    ]
    for row in rows:
        lines.append(sep.join(cell.ljust(widths[i]) for i, cell in enumerate(row)))
    return "\n".join(lines)


def format_analysis_text(report: dict[str, Any]) -> str:
    """Format analysis dictionary as readable terminal tables."""
    lines = [f"Trace: {report['trace']} ({report['bytes']} bytes)", ""]

    lines.append("=== Stage Latency (us) ===")
    stages = report["stages"]
    if stages:
        headers = ["name", "count", "min_us", "avg_us", "p50_us", "p95_us", "p99_us", "max_us"]
        rows = [[str(row[col]) for col in headers] for row in stages]
        lines.append(_format_table(headers, rows))
    else:
        lines.append("(no slices)")

    lines.append("")
    lines.append("=== Cross-Process Flow Latency (us) ===")
    fs = report["flows"]["summary"]
    lines.append(
        f"flows={fs['count']} cross_process={fs['cross_process_count']} "
        f"dispatch(min/avg/p50/p95/p99/max)="
        f"{fs['min_dispatch_us']}/{fs['avg_dispatch_us']}/{fs['p50_dispatch_us']}/"
        f"{fs['p95_dispatch_us']}/{fs['p99_dispatch_us']}/{fs['max_dispatch_us']} "
        f"e2e(min/avg/p50/p95/p99/max)="
        f"{fs['min_e2e_us']}/{fs['avg_e2e_us']}/{fs['p50_e2e_us']}/"
        f"{fs['p95_e2e_us']}/{fs['p99_e2e_us']}/{fs['max_e2e_us']}"
    )

    lines.append("")
    lines.append("=== Trace Integrity ===")
    integ = report["integrity"]
    lines.append(
        f"boottime_clock={integ['has_boottime_clock']} "
        f"clocks={len(integ['clocks'])} "
        f"loss_detected={integ['loss_detected']}"
    )
    for warn in integ["warnings"]:
        lines.append(f"warning: {warn}")
    return "\n".join(lines)


def render_html_report(report: dict[str, Any], out_html: Path) -> Path:
    """Write a self-contained HTML summary report usable in headless environments."""
    out_html = out_html.resolve()
    out_html.parent.mkdir(parents=True, exist_ok=True)

    stage_rows_html = "\n".join(
        "<tr>"
        f"<td>{html.escape(str(s['name']))}</td>"
        f"<td>{s['count']}</td>"
        f"<td>{s['min_us']}</td>"
        f"<td>{s['avg_us']}</td>"
        f"<td>{s['p50_us']}</td>"
        f"<td>{s['p95_us']}</td>"
        f"<td>{s['p99_us']}</td>"
        f"<td>{s['max_us']}</td>"
        "</tr>"
        for s in report["stages"]
    ) or '<tr><td colspan="8">No slices recorded</td></tr>'

    fs = report["flows"]["summary"]
    flow_samples_html = "\n".join(
        "<tr>"
        f"<td>{f['trace_id']}</td>"
        f"<td>{f['src_pid'] if f['src_pid'] is not None else '-'}</td>"
        f"<td>{f['dst_pid'] if f['dst_pid'] is not None else '-'}</td>"
        f"<td>{'yes' if f['cross_process'] else 'no'}</td>"
        f"<td>{f['hops']}</td>"
        f"<td>{f['dispatch_us']}</td>"
        f"<td>{f['e2e_us']}</td>"
        "</tr>"
        for f in report["flows"]["samples"][:50]
    ) or '<tr><td colspan="7">No flows recorded</td></tr>'

    integ = report["integrity"]
    warnings_html = (
        "".join(f"<li>{html.escape(w)}</li>" for w in integ["warnings"])
        if integ["warnings"]
        else "<li>No warnings detected.</li>"
    )
    trace_esc = html.escape(report["trace"])
    doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>VBI Trace Report</title>
<style>
  body {{ font-family: system-ui, -apple-system, sans-serif; margin: 2rem; color: #1f2937; }}
  h1, h2 {{ color: #111827; }}
  .card {{
    background: #f9fafb; border: 1px solid #e5e7eb;
    border-radius: 8px; padding: 1rem; margin-bottom: 1.5rem;
  }}
  table {{ border-collapse: collapse; width: 100%; margin-top: 0.5rem; font-size: 0.9rem; }}
  th, td {{ border: 1px solid #d1d5db; padding: 0.45rem 0.65rem; text-align: left; }}
  th {{ background: #f3f4f6; }}
  code {{ background: #eef2ff; padding: 0.15rem 0.35rem; border-radius: 4px; }}
</style>
</head>
<body>
  <h1>VBI Perfetto Trace Report</h1>
  <div class="card">
    <p><strong>Trace File:</strong> <code>{trace_esc}</code> ({report['bytes']} bytes)</p>
    <p><strong>CLOCK_BOOTTIME Present:</strong> {integ['has_boottime_clock']} |
       <strong>Loss Detected:</strong> {integ['loss_detected']}</p>
    <ul>{warnings_html}</ul>
  </div>

  <h2>Stage Latency Breakdown (us)</h2>
  <table>
    <thead>
      <tr>
        <th>Name</th><th>Count</th><th>Min</th><th>Avg</th>
        <th>P50</th><th>P95</th><th>P99</th><th>Max</th>
      </tr>
    </thead>
    <tbody>{stage_rows_html}</tbody>
  </table>

  <h2>Cross-Process Flow Latency (us)</h2>
  <div class="card">
    <p><strong>Total Flows:</strong> {fs['count']} |
       <strong>Cross-Process Flows:</strong> {fs['cross_process_count']} |
       <strong>E2E (min / avg / p50 / p95 / p99 / max):</strong>
       {fs['min_e2e_us']} / {fs['avg_e2e_us']} / {fs['p50_e2e_us']} /
       {fs['p95_e2e_us']} / {fs['p99_e2e_us']} / {fs['max_e2e_us']} us</p>
  </div>
  <table>
    <thead>
      <tr>
        <th>Trace ID</th><th>Src PID</th><th>Dst PID</th>
        <th>Cross-Process</th><th>Hops</th><th>Dispatch (us)</th><th>E2E (us)</th>
      </tr>
    </thead>
    <tbody>{flow_samples_html}</tbody>
  </table>

  <h2>Inspect Full Timeline in Perfetto UI</h2>
  <div class="card">
    <ol>
      <li>Open <a href="https://ui.perfetto.dev">https://ui.perfetto.dev</a> and
          drag-and-drop <code>{trace_esc}</code> onto the page.</li>
      <li>Or stream locally for large traces:
          <code>trace_processor_shell --httpd {trace_esc}</code></li>
    </ol>
  </div>
</body>
</html>
"""
    tmp_path = out_html.with_suffix(".html.tmp")
    tmp_path.write_text(doc, encoding="utf-8")
    os.replace(tmp_path, out_html)
    return out_html


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="vbi-trace",
        description="VBI Perfetto trace collection, SQL latency analysis, and HTML viewer.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_collect = sub.add_parser("collect", help="Capture a bounded Perfetto .pftrace file")
    p_collect.add_argument(
        "--out", type=Path, default=Path("trace.pftrace"), help="Output .pftrace path"
    )
    p_collect.add_argument(
        "--duration", type=float, default=5.0, help="Capture duration in seconds"
    )
    p_collect.add_argument("--buffer-kb", type=int, default=8192, help="Ring buffer size in KB")
    p_collect.add_argument(
        "--categories",
        default="vbi.ipc,vbi.pipeline,vbi.control,vbi.ros",
        help="Comma-separated TrackEvent categories",
    )
    p_collect.add_argument(
        "--spawn-traced",
        action="store_true",
        help="Spawn an isolated temporary traced daemon with private sockets",
    )
    p_collect.add_argument(
        "--socket-dir", type=Path, default=None, help="Private traced socket directory"
    )
    p_collect.add_argument(
        "--ready-file", type=Path, default=None, help="Signal readiness JSON file"
    )
    p_collect.add_argument(
        "--tools-dir", type=Path, default=None, help="Directory with traced/perfetto"
    )
    p_collect.add_argument("--json", action="store_true", help="Print JSON summary")

    p_analyze = sub.add_parser("analyze", help="Analyze stage and cross-process flow latency")
    p_analyze.add_argument("trace", type=Path, help="Path to .pftrace or Chrome-trace .json file")
    p_analyze.add_argument("--json", action="store_true", help="Print JSON report")
    p_analyze.add_argument("--max-flows", type=int, default=500, help="Max sample flows in JSON")
    p_analyze.add_argument(
        "--tools-dir", type=Path, default=None, help="Directory with trace_processor_shell"
    )

    p_open = sub.add_parser("open", help="Generate self-contained HTML latency report")
    p_open.add_argument("trace", type=Path, help="Path to .pftrace or Chrome-trace .json file")
    p_open.add_argument("--out", type=Path, default=None, help="Output HTML path")
    p_open.add_argument(
        "--tools-dir", type=Path, default=None, help="Directory with trace_processor_shell"
    )
    p_open.add_argument("--json", action="store_true", help="Print JSON summary")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        if args.command == "collect":
            cats = [c.strip() for c in str(args.categories).split(",") if c.strip()]
            result = collect_trace(
                args.out,
                duration_sec=args.duration,
                buffer_kb=args.buffer_kb,
                categories=cats,
                spawn_traced=args.spawn_traced,
                socket_dir=args.socket_dir,
                ready_file=args.ready_file,
                tools_dir=args.tools_dir,
            )
            if args.json:
                print(json.dumps(result, indent=2))
            else:
                print(f"captured {result['output']} ({result['bytes']} bytes)")
            return 0

        if args.command == "analyze":
            report = analyze_trace(
                args.trace,
                tools_dir=args.tools_dir,
                max_flows=args.max_flows,
            )
            if args.json:
                print(json.dumps(report, indent=2))
            else:
                print(format_analysis_text(report))
            return 0

        if args.command == "open":
            report = analyze_trace(args.trace, tools_dir=args.tools_dir)
            out_html = args.out if args.out is not None else args.trace.with_suffix(".html")
            written = render_html_report(report, out_html)
            if args.json:
                print(json.dumps({"html": str(written), "report": report}, indent=2))
            else:
                print(f"wrote HTML report: {written}")
            return 0
    except Exception as exc:
        print(f"vbi-trace error: {exc}", file=sys.stderr)
        return 1
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
