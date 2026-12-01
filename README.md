# VBI Toolkit v2

Zero-copy shared-memory transport and robotics tooling built directly on native Eclipse iceoryx2 (`v0.10.0`).

Instead of wrapping `iceoryx2` inside an opaque topic manager, every module uses native `iox2::Node`, `iox2::Publisher`, and `iox2::Subscriber` with `iox2::bb::Slice<uint8_t>` payloads and a fixed 64-byte `vbi::MsgHeader` out-of-band `user_header`.

## Architecture

| Component | Targets / Binaries | Role |
| :--- | :--- | :--- |
| `libs/vbi_meta` | `vbi::meta_core`, `vbi::meta` | 64 B `MsgHeader`, FNV-1a, boottime clock (`meta_core`), plus `iox2` POD helpers (`meta`) |
| `libs/vbi_mcap` | `vbi::mcap` | Chunked MCAP v0 (`ZSTD` optional, CRC-32, indexes), YAML profile parser |
| `libs/vbi_cdr` | `vbi::cdr` | Strict `CDR_LE` codec and ROS 2 `.msg` schema registry (`schemas/`) |
| `libs/vbi_trace` | `vbi::trace` | Non-blocking Perfetto trace ring (`VBI_ENABLE_TRACING=ON\|OFF`) |
| `libs/vbi_control` | `vbi::control`, `vbi::control_c`, `vbi::ipc_c` | POD wire types, deterministic `SafetyGate`, `ControlBus`, C ABI `.so` |
| `python/vbi/` | `meta`, `trace`, `control`, `ipc`, `adapters` | Binary parity codecs, SHM bindings, `SimControlAdapter`, `RealChassisAdapter` |
| `schemas/ros2_pkgs/` | `volleyball_interfaces`, `motor_control_ros2` | `ament_cmake` ROS 2 message packages for `colcon build` |
| `tools/vbi_bag` | `vbi-bag` | `record` (continuous / `SIGUSR1` event window), `info`, `play`, `export-*` |
| `tools/vbi_trace` | `vbi-trace` | Perfetto `collect`, `analyze`, and HTML `open` CLI |
| `tools/vbi_bridge` | `vbi-bridge-sim`, `vbi-bridge` | YAML-routed `iceoryx2` <-> ROS 2 CDR bridge (`stamp_mode`, QoS, `--ros-args`) |
| `tools/vbi_diag` | `vbi-sys`, `vbi-diag` | Host telemetry publisher (`/sys/stats`) and SHM/topic/node diagnostics |
| `examples/` | `vbi_stereo_{pub,sub}`, `vbi_rl_*`, `mujoco_sim_adapter.py` | Stereo RGB (~2.76 MB) + ball obs and 100 Hz MuJoCo/C++ RL loops |

## Quickstart (Offline Build & Test)

Offline caches live under `build/provider-install` (`iceoryx2-cxx 0.10`), `build/deps/` (`nlohmann_json 3.12.0`, `googletest`), and `build/m1-tools/sdk` (Perfetto SDK).

```bash
cmake --preset vbi-v2-release
cmake --build --preset vbi-v2-release
ctest --preset vbi-v2-release
```

Enable Perfetto tracing instrumentation (`VBI_ENABLE_TRACING=ON`):

```bash
cmake --preset vbi-v2-trace
cmake --build --preset vbi-v2-trace
ctest --preset vbi-v2-trace
```

Run Python unit tests:

```bash
python3 -m unittest discover -s tests/meta -p "test_*.py" -v
python3 -m unittest discover -s tests/trace -p "test_*.py" -v
python3 -m unittest discover -s tests/control_diag -p "test_*.py" -v
```

## CLI Tools & Package Consumption

- `vbi-bag`: record, inspect, replay, split/merge, and export CSV/images (`docs/mcap.md`).
- `vbi-trace`: capture `.pftrace`, query latency flows, and render HTML (`docs/trace.md`).
- `vbi-bridge-sim` / `vbi-bridge`: route CDR topics between `iceoryx2` and ROS 2 (`docs/ros-bridge.md`).
- `vbi-sys` / `vbi-diag`: publish `/sys/stats` and inspect SHM/topics/nodes (`docs/diag.md`).
- Install via `dpkg -i vbi-sdk_2.2.0_amd64.deb` + `source /opt/vbi/setup.bash`, or `cmake --install` + `find_package(vbi CONFIG REQUIRED)` (`vbi::meta_core`, `vbi::meta`, `vbi::mcap`, `vbi::cdr`, `vbi::trace`, `vbi::control`, `vbi::control_c`, `vbi::ipc_c`).

## Documentation

- [Meta Wire Contract & iceoryx2 Helpers](docs/meta.md)
- [MCAP Recording, Replay & Export (`vbi::mcap`, `vbi-bag`)](docs/mcap.md)
- [Perfetto Tracing & Latency Analysis (`vbi::trace`, `vbi-trace`)](docs/trace.md)
- [ROS 2 / CDR Bridge (`vbi::cdr`, `vbi-bridge`)](docs/ros-bridge.md)
- [RL Control Loop & Safety Gate (`vbi::control`)](docs/control-layer.md)
- [Host Telemetry & Native Diagnostics (`vbi-sys`, `vbi-diag`)](docs/diag.md)
- [SDK & Debian Packaging (`vbi-sdk`)](docs/sdk-packaging.md)
