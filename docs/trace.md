# `vbi::trace` — Bounded Perfetto Tracing & Latency Analysis

`vbi::trace` provides non-blocking cross-process tracing across `iceoryx2` IPC, ROS 2 bridge hops, Python pipelines, and C++ control loops on one `CLOCK_BOOTTIME` timeline.

- **Zero overhead when `VBI_ENABLE_TRACING=OFF`**: `vbi/trace.hpp` compiles to inline/constexpr no-ops (`VBI_TRACE_SCOPE`, `on_publish`, `on_receive`) with no Perfetto dependency, threads, or buffers.
- **Non-blocking hot path when `VBI_ENABLE_TRACING=ON`**: hot-path emits use `atomic_flag` `try_lock` + a bounded `kDrop` ring buffer (`1..65536`, default `16384`), never spinning or calling Perfetto SDK on critical loops. A control/background thread flushes records via `export_pending()`.

## C++ Instrumentation (`vbi/trace.hpp`)

`vbi::trace` depends publicly only on `vbi::meta` (`vbi/meta.hpp`), so pure algorithm and ROS 2 targets require no `iceoryx2` headers.

```cpp
#include "vbi/trace.hpp"

int main() {
    vbi::trace::init({.in_process = false, .ring_capacity = 16384});

    vbi::MsgHeader hdr{};
    hdr.seq = 1;
    hdr.trace_id = 5001;
    hdr.sensor_ts_ns = vbi::now_boottime_ns();

    {
        VBI_TRACE_SCOPE("vbi.pipeline", "infer_ball", hdr.trace_id);
        // inference work...
    }
    hdr.pub_ts_ns = vbi::now_boottime_ns();
    vbi::trace::on_publish("/control/ball_obs", hdr);

    // On control/background thread:
    vbi::trace::export_pending(4096);
    vbi::trace::shutdown();
}
```

- **Categories**: `"vbi.ipc"` (`"ipc"`), `"vbi.pipeline"` (`"pipeline"`), `"vbi.control"` (`"control"`), `"vbi.ros"` (`"ros"`).
- **Cross-process flow**: `on_publish`, `on_receive`, and `VBI_TRACE_SCOPE` attach `perfetto::Flow::Global(hdr.trace_id)`. `vbi-bridge`, `vbi_rl_sim_plant`, and `vbi_rl_controller` enable this via `--trace`, and `mujoco_sim_adapter.py --perfetto` exports via `libvbi_control_c.so`.
- **Diagnostics**: `statistics()` returns `{recorded, exported, dropped_capacity, dropped_contention}`.

## Python Tracing (`vbi.trace.TraceLogger`)

`python/vbi/trace.py` writes standard Perfetto Chrome-trace JSON (`B`/`E`/`X` slices + `s`/`t` flows) loadable directly in Perfetto UI and `trace_processor_shell`:

```python
from vbi.meta import MsgHeader, now_boottime_ns
from vbi.trace import TraceLogger

with TraceLogger("run.json", process_name="perception") as tracer:
    hdr = MsgHeader(seq=1, sensor_ts_ns=now_boottime_ns(), trace_id=77)
    with tracer.scope("pipeline", "infer", trace_id=77):
        tracer.on_publish("/ball", hdr)
```

## CLI Workflow (`vbi-trace` / `tools/vbi_trace/vbi_trace.py`)

`vbi-trace` auto-discovers `traced`, `perfetto`, and `trace_processor_shell` in `build/m1-tools/bin` or `PATH`:

```bash
# 1. Capture a bounded 5s trace (spawns isolated traced if no system daemon is running)
vbi-trace collect --out run.pftrace --duration 5 --buffer-kb 8192 --spawn-traced

# 2. Compute stage latency (min/avg/p50/p95/p99/max us), cross-process flows, & integrity
vbi-trace analyze run.pftrace
vbi-trace analyze run.pftrace --json

# 3. Generate a self-contained HTML summary (safe in headless environments)
vbi-trace open run.pftrace --out run_report.html
```

## Building & Testing

```bash
# Tracing OFF (default, zero Perfetto dependency)
cmake --preset vbi-v2-release
cmake --build --preset vbi-v2-release
ctest --preset vbi-v2-release -R trace --output-on-failure

# Tracing ON (compiles offline Perfetto SDK + E2E cross-process IPC test)
cmake --preset vbi-v2-trace
cmake --build --preset vbi-v2-trace
ctest --preset vbi-v2-trace -R trace --output-on-failure
```
