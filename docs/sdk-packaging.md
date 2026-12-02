# `vbi-sdk` — Prebuilt Toolchain, Packaging & Release

`vbi-sdk` packages VBI into a relocatable `/opt/vbi` toolchain (`amd64` & `arm64` for Ubuntu 22.04 + ROS 2 Humble) with single-source versioning (`VERSION`).

## 1. One-Click Install (Recommended)

```bash
# Auto-detect arch (amd64/arm64), verify SHA256SUMS.txt, and apt-install:
curl -fsSL https://raw.githubusercontent.com/RC-Volleyball/Volleyball_Infra/main/packaging/install.sh | bash
# Or manual verified install:
sha256sum -c SHA256SUMS.txt --ignore-missing && sudo apt install -y ./vbi-sdk_2.2.0-1~jammy_$(dpkg --print-architecture).deb
```

- **Zero-`source` CLI & system Python**: `.deb` post-install links `/usr/bin/vbi-{bag,trace,diag,sys,bridge,bridge-sim}` (`vbi-bridge` auto-sources ROS 2 if needed) and `/usr/lib/python3/dist-packages/vbi-sdk.pth`.
- **CMake & venv/conda activation**: run `source /opt/vbi/setup.bash` (or `setup.zsh`), then `find_package(vbi CONFIG REQUIRED)` (`vbi::meta_core`, `vbi::meta`, `vbi::mcap`, `vbi::cdr`, `vbi::trace`, `vbi::control`, `vbi::ipc_c`). `vbi::trace` pulls zero `iceoryx2` symbols.
- **Rootless tarball**: pass `--method tarball --prefix ~/opt/vbi` or extract `vbi-sdk_*.tar.gz` and `source <prefix>/setup.bash`.

## 2. Manual Source Build & Docker Packaging

```bash
./packaging/bootstrap_deps.sh                 # fetches/verifies locked deps (packaging/deps.lock)
cmake --preset vbi-v2-trace && cmake --build --preset vbi-v2-trace && ctest --preset vbi-v2-trace
./packaging/build_deb_docker.sh --arch arm64  # reproducible amd64/arm64 Jammy+Humble .deb + verify
```

Manual flags remain supported (`-DVBI_ENABLE_ROS2`, `-DVBI_ENABLE_TRACING`, `-DVBI_ICEORYX2_PREFIX`, `-DVBI_PERFETTO_SDK`).

## 3. Versioning, Release & Rollback

- Root `VERSION` feeds CMake (`vbi/version.hpp`), Python (`vbi.__version__`), `.deb` (`<ver>-1~jammy`), and `/opt/vbi/share/vbi/build-receipt.json`.
- Pushing `git tag vX.Y.Z` (matching `VERSION`) triggers `.github/workflows/release.yml` to build, verify, and atomically publish `amd64`/`arm64` `.deb`, `.tar.gz`, receipts, and `SHA256SUMS.txt`.
- Rollback: `sudo apt install -y --allow-downgrades ./vbi-sdk_<old>_<arch>.deb`.

## 4. Verification Boundary

- CI verifies native `amd64`/`arm64` Jammy Humble builds, `ctest`, Python suites, zero-`source` CLI/Python, `vbi::trace` zero-`iceoryx2`, ZSTD `vbi-bag`, `vbi-trace`, live ROS 2 `vbi-bridge`, `.tar.gz`, and `dpkg -r`.
- Hardware load testing (Jetson TRT concurrency, real USB2CAN/cameras) remains out of CI scope.
