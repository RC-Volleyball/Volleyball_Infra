# VBI Toolkit v2

Zero-copy shared-memory transport and tooling built directly on native Eclipse iceoryx2 (`v0.10.0`).

Instead of wrapping `iceoryx2` inside an opaque topic manager, every component uses native `iox2::Node`, `iox2::Publisher`, and `iox2::Subscriber` with `iox2::bb::Slice<uint8_t>` payloads and a fixed 64-byte `vbi::MsgHeader` out-of-band `user_header`.

## Architecture

| Component | Target | Role |
| :--- | :--- | :--- |
| `libs/vbi_meta` | `vbi::meta` | `MsgHeader` (64 B), FNV-1a, boottime clock, `iox2` attribute & POD helpers |
| `python/vbi/meta.py` | — | Binary `MsgHeader` pack/unpack (`<IHHQQQQQIIQ`) matching C++ |
| `examples/stereo_observation` | `vbi_stereo_pub`, `vbi_stereo_sub` | Zero-copy 256 B ball obs + 1280x720x3 (~2.76 MB) stereo RGB demo |

Optional Wave 2 hooks are pre-wired in root [CMakeLists.txt](CMakeLists.txt) for `vbi_cdr`, `vbi_mcap`, `vbi_trace`, `vbi_control`, CLI tools (`vbi_bag`, `vbi_trace`, `vbi_bridge`, `vbi_diag`), and their tests.

## Quickstart (Offline Build & Test)

Offline caches live under `build/provider-install` (`iceoryx2-cxx 0.10`), `build/deps/` (`nlohmann_json 3.12.0`, `googletest`), and `build/m1-tools/sdk` (Perfetto SDK).

```bash
cmake --preset vbi-v2-release
cmake --build --preset vbi-v2-release
ctest --preset vbi-v2-release
```

Run the 2-process stereo observation example:

```bash
./build/vbi-v2-release/examples/stereo_observation/vbi_stereo_sub --count 5 &
./build/vbi-v2-release/examples/stereo_observation/vbi_stereo_pub --count 5
```

Run the Python metadata tests:

```bash
python3 -m unittest discover -s tests/meta -p "test_*.py" -v
```

## CMake Options & Presets

- `vbi-v2-release`: Release build (`VBI_ENABLE_TRACING=OFF`, `VBI_ENABLE_ROS2=OFF`).
- `vbi-v2-trace`: RelWithDebInfo with `VBI_ENABLE_TRACING=ON` and offline Perfetto SDK.
- `find_package(vbi CONFIG REQUIRED)` exports `vbi::meta` after `cmake --install`.

## Documentation

- [Meta Wire Contract & iceoryx2 Helpers](docs/meta.md)
