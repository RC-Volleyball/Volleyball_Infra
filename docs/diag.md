# `vbi-sys` & `vbi-diag` — Host Telemetry & Native IPC Diagnostics

`tools/vbi_diag` ([CMakeLists.txt](../tools/vbi_diag/CMakeLists.txt)) provides two read-only diagnostic binaries without custom control daemons or UDS sockets.

## `vbi-sys` — Host & Process Telemetry

Samples `/proc/stat`, `/proc/meminfo`, optional `--pid PID` (`/proc/<pid>/stat` + `/proc/<pid>/status` `VmRSS`), and optional Jetson/Linux sysfs (`/sys/devices/gpu.0/load`, `/sys/class/thermal/thermal_zone*/temp`), publishing `vbi::control::SystemStats` onto `/sys/stats` over native `iceoryx2`.

Unavailable metrics always emit explicit sentinels (never fake `0`):

| Metric | Unavailable Sentinel |
| :--- | :--- |
| `cpu_total_pct`, `cpu_proc_pct`, `gpu_util_pct` | `-1.0` (`kUnavailablePct`) |
| `mem_used_bytes`, `mem_total_bytes`, `proc_rss_bytes` | `UINT64_MAX` (`kUnavailableBytes`) |
| `thermal_mc` | `INT32_MIN` (`kUnavailableThermalMc`) |
| `pid` | `-1` (`kNoPid`) |

```bash
# Single local JSON snapshot for a specific process
./build/vbi-v2-release/tools/vbi_diag/vbi-sys --once --json --pid $$

# Stream SystemStats to /sys/stats at 5 Hz
./build/vbi-v2-release/tools/vbi_diag/vbi-sys --root-path /tmp/vbi_rl --interval-ms 200 --pid $$
```

## `vbi-diag` — SHM, Native Discovery & Bundles

- `shm [--prefix iox2_] [--json]`: Read-only scan of `/dev/shm` and `/proc/<pid>/maps` (`O_NOFOLLOW | O_DIRECTORY`, `start_ticks` PID-reuse guard) classifying `active`, `orphaned`, and ` (deleted)` mapped SHM segments.
- `topics [--root-path DIR] [--prefix iox2_] [--topic-prefix P] [--json]`: Lists native `iceoryx2` services via `iox2::Service<Ipc>::list`, reporting `vbi.encoding`, `vbi.schema`, and QoS limits.
- `nodes [--root-path DIR] [--prefix iox2_] [--json]`: Lists `iceoryx2` nodes via `iox2::Node<Ipc>::list` (`alive`/`dead`, `pid`, `name`, `executable`).
- `bundle --out DIR [--shm] [--topics] [--nodes] [--sys] [--max-bytes N] [--json]`: Writes bounded JSON snapshots and `manifest.json` with byte sizes and FNV-1a checksums.

```bash
./build/vbi-v2-release/tools/vbi_diag/vbi-diag shm --prefix iox2_ --json
./build/vbi-v2-release/tools/vbi_diag/vbi-diag topics --root-path /tmp/vbi_rl --json
./build/vbi-v2-release/tools/vbi_diag/vbi-diag nodes --root-path /tmp/vbi_rl --json
./build/vbi-v2-release/tools/vbi_diag/vbi-diag bundle --out /tmp/vbi_bundle --shm --topics --root-path /tmp/vbi_rl --json
```
