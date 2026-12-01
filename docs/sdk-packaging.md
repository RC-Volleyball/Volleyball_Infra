# `vbi-sdk` — Prebuilt Toolchain & Debian Packaging

`vbi-sdk` (`2.2.0`) packages VBI as a self-contained SDK installed to `/opt/vbi` (`vbi-sdk_2.2.0_amd64.deb`) so downstream robot, vision, and RL repositories link C++ targets, import `vbi`, and invoke CLI tools without vendoring VBI sources or `iceoryx2`.

## Build & Install `.deb`

```bash
# Inside Ubuntu 22.04 + ROS 2 Humble (or host toolchain):
./packaging/build_deb.sh
sudo dpkg -i build/deb/vbi-sdk_2.2.0_amd64.deb
source /opt/vbi/setup.bash
```

Key CMake options (`cmake/VbiPackaging.cmake`):
- `-DCMAKE_INSTALL_PREFIX=/opt/vbi`: relocatable SDK layout (`$ORIGIN/../lib` RPATH).
- `-DVBI_BUNDLE_ICEORYX2=ON` (with `-DVBI_ICEORYX2_PREFIX=...`): bundles static `iceoryx2-cxx` libraries/headers inside the SDK.
- `-DVBI_PACKAGE_PERFETTO_TOOLS=ON` (with `-DVBI_PERFETTO_TOOLS_DIR=...`): bundles `traced`, `perfetto`, and `trace_processor_shell` into `/opt/vbi/libexec/vbi`.

## Downstream Usage

### 1. C++ via `find_package(vbi CONFIG REQUIRED)`
```cmake
find_package(vbi CONFIG REQUIRED)
target_link_libraries(trace_only_app PRIVATE vbi::trace)   # zero iceoryx2 dep
target_link_libraries(full_node PRIVATE vbi::meta vbi::mcap vbi::cdr vbi::control vbi::ipc_c)
```
- `vbi::trace` links `vbi::meta_core` (`MsgHeader` + clock + FNV-1a only), pulling zero `iceoryx2` symbols.
- `vbi::ipc_c` aliases `vbi::control_c` for pure C/Python ABI integration (`ControlBus` SHM).

### 2. Python & Global CLI Tools
- After `source /opt/vbi/setup.bash` (`VBI_SDK_PREFIX=/opt/vbi`, `PYTHONPATH`, `LD_LIBRARY_PATH`, `PATH`), Python 3.10+ imports `vbi` directly from `/opt/vbi/lib/python3/dist-packages` and auto-discovers `/opt/vbi/lib/libvbi_control_c.so`.
- CLI entrypoints on `PATH`: `vbi-bag`, `vbi-trace` (auto-uses `/opt/vbi/libexec/vbi` when `--spawn-traced` or `analyze` runs), `vbi-diag`, `vbi-sys`, and `vbi-bridge`.

## Dependency & Runtime Guarantees

- Debian `Depends`: `libc6`, `libstdc++6`, `libzstd1`, `libzstd-dev`, `python3 (>= 3.10)`; `Recommends`: `ros-humble-rclcpp` when `VBI_ENABLE_ROS2=ON`.
- Business logic (PyTorch/TRT policies, MuJoCo assets, motor CAN drivers) stays outside `vbi-sdk`.
