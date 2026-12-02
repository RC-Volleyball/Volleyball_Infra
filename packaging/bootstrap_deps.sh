#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=deps.lock
source "${ROOT_DIR}/packaging/deps.lock"

normalize_arch() {
    case "${1}" in
        x86_64|amd64) echo "amd64" ;;
        aarch64|arm64) echo "arm64" ;;
        *)
            echo "Unsupported architecture: ${1}" >&2
            exit 2
            ;;
    esac
}

ARCH="$(normalize_arch "$(uname -m)")"
DOWNLOADS_DIR="${VBI_DOWNLOADS_DIR:-${ROOT_DIR}/build/m1-tools/downloads}"
SKIP_PERFETTO=0
SKIP_GTEST=0
FORCE=0

while [ $# -gt 0 ]; do
    case "$1" in
        --arch)
            ARCH="$(normalize_arch "${2:?--arch requires a value}")"
            shift 2
            ;;
        --downloads-dir)
            DOWNLOADS_DIR="${2:?--downloads-dir requires a value}"
            shift 2
            ;;
        --skip-perfetto)
            SKIP_PERFETTO=1
            shift
            ;;
        --skip-gtest)
            SKIP_GTEST=1
            shift
            ;;
        --force)
            FORCE=1
            shift
            ;;
        -h|--help)
            cat <<'EOF'
Usage: packaging/bootstrap_deps.sh [options]
  --arch amd64|arm64       Target architecture for Perfetto binaries (default: uname -m)
  --downloads-dir DIR      Cache/offline download directory (default: build/m1-tools/downloads)
  --skip-perfetto          Skip Perfetto SDK and CLI binaries
  --skip-gtest             Skip cloning GoogleTest
  --force                  Rebuild/re-extract cached dependencies
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

verify_sha256() {
    local file_path="$1"
    local expected="$2"
    local actual
    actual="$(sha256sum "${file_path}" | awk '{print $1}')"
    if [ "${actual}" != "${expected}" ]; then
        echo "SHA256 mismatch for ${file_path}: expected ${expected}, got ${actual}" >&2
        return 1
    fi
}

fetch_verified() {
    local url="$1"
    local dest="$2"
    local expected_sha="$3"
    local cached="${DOWNLOADS_DIR}/$(basename "${dest}")"

    mkdir -p "$(dirname "${dest}")" "${DOWNLOADS_DIR}"
    if [ -f "${cached}" ] && verify_sha256 "${cached}" "${expected_sha}" 2>/dev/null; then
        if [ "${cached}" != "${dest}" ]; then
            cp -f "${cached}" "${dest}"
        fi
        return 0
    fi

    local tmp="${dest}.part.$$"
    rm -f "${tmp}"
    echo "[fetch] ${url}"
    curl -fsSL --retry 3 --retry-delay 2 -o "${tmp}" "${url}"
    verify_sha256 "${tmp}" "${expected_sha}"
    mv -f "${tmp}" "${dest}"
    if [ "${cached}" != "${dest}" ]; then
        cp -f "${dest}" "${cached}"
    fi
}

ensure_rust() {
    if [ -f "${HOME}/.cargo/env" ]; then
        # shellcheck disable=SC1091
        source "${HOME}/.cargo/env"
    fi
    if ! command -v cargo >/dev/null 2>&1; then
        echo "[rust] Installing Rust ${RUST_TOOLCHAIN} via rustup..."
        curl -fsSL --proto '=https' --tlsv1.2 https://sh.rustup.rs | \
            sh -s -- -y --profile minimal --default-toolchain "${RUST_TOOLCHAIN}"
        # shellcheck disable=SC1091
        source "${HOME}/.cargo/env"
    fi
}

NLOHMANN_HEADER="${ROOT_DIR}/build/deps/nlohmann-${NLOHMANN_JSON_VERSION}/nlohmann/json.hpp"
if [ "${FORCE}" -eq 1 ] || [ ! -f "${NLOHMANN_HEADER}" ] || \
   ! verify_sha256 "${NLOHMANN_HEADER}" "${NLOHMANN_JSON_SHA256}" 2>/dev/null; then
    fetch_verified "${NLOHMANN_JSON_URL}" "${NLOHMANN_HEADER}" "${NLOHMANN_JSON_SHA256}"
    echo "[ok] nlohmann_json ${NLOHMANN_JSON_VERSION}"
else
    echo "[skip] nlohmann_json ${NLOHMANN_JSON_VERSION} already cached"
fi

GTEST_DIR="${ROOT_DIR}/build/deps/googletest-52eb8108"
if [ "${SKIP_GTEST}" -eq 0 ]; then
    if [ "${FORCE}" -eq 1 ] || [ ! -f "${GTEST_DIR}/CMakeLists.txt" ]; then
        rm -rf "${GTEST_DIR}"
        mkdir -p "$(dirname "${GTEST_DIR}")"
        git clone --filter=blob:none "${GTEST_REPO}" "${GTEST_DIR}"
        git -C "${GTEST_DIR}" switch --detach "${GTEST_COMMIT}"
        echo "[ok] googletest ${GTEST_COMMIT}"
    else
        echo "[skip] googletest ${GTEST_COMMIT} already cached"
    fi
fi

PROVIDER_PREFIX="${ROOT_DIR}/build/provider-install"
IOX2_CFG="${PROVIDER_PREFIX}/lib/cmake/iceoryx2-cxx/iceoryx2-cxxConfig.cmake"
if [ "${FORCE}" -eq 1 ] || [ ! -f "${IOX2_CFG}" ]; then
    ensure_rust
    IOX2_SRC="${ROOT_DIR}/build/deps/iceoryx2-135d09dd"
    if [ "${FORCE}" -eq 1 ] || [ ! -d "${IOX2_SRC}/.git" ]; then
        rm -rf "${IOX2_SRC}"
        mkdir -p "$(dirname "${IOX2_SRC}")"
        git clone --filter=blob:none "${ICEORYX2_REPO}" "${IOX2_SRC}"
        git -C "${IOX2_SRC}" switch --detach "${ICEORYX2_COMMIT}"
    fi

    export CARGO_HOME="${CARGO_HOME:-${ROOT_DIR}/build/cargo-home}"
    export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-${ROOT_DIR}/build/provider-rust}"
    mkdir -p "${CARGO_HOME}" "${CARGO_TARGET_DIR}"

    echo "[build] iceoryx2-ffi-c (${ICEORYX2_COMMIT})"
    cargo build --release --package iceoryx2-ffi-c --manifest-path "${IOX2_SRC}/Cargo.toml"

    cmake -S "${IOX2_SRC}/iceoryx2-cmake-modules" -B "${ROOT_DIR}/build/provider-cmake/modules" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${PROVIDER_PREFIX}"
    cmake --install "${ROOT_DIR}/build/provider-cmake/modules"

    cmake -S "${IOX2_SRC}/iceoryx2-c" -B "${ROOT_DIR}/build/provider-cmake/c" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="${PROVIDER_PREFIX}" \
        -DCMAKE_PREFIX_PATH="${PROVIDER_PREFIX}" \
        -DBUILD_TESTING=OFF \
        -DRUST_BUILD_ARTIFACT_PATH="${CARGO_TARGET_DIR}/release"
    cmake --build "${ROOT_DIR}/build/provider-cmake/c" --parallel
    cmake --install "${ROOT_DIR}/build/provider-cmake/c"

    cmake -S "${IOX2_SRC}/iceoryx2-bb/cxx" -B "${ROOT_DIR}/build/provider-cmake/bb" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF \
        -DCMAKE_INSTALL_PREFIX="${PROVIDER_PREFIX}" \
        -DCMAKE_PREFIX_PATH="${PROVIDER_PREFIX}"
    cmake --build "${ROOT_DIR}/build/provider-cmake/bb" --parallel
    cmake --install "${ROOT_DIR}/build/provider-cmake/bb"

    cmake -S "${IOX2_SRC}/iceoryx2-cxx" -B "${ROOT_DIR}/build/provider-cmake/cxx" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF \
        -DIOX2_FEATURE_FLATBUFFERS=OFF \
        -DCMAKE_INSTALL_PREFIX="${PROVIDER_PREFIX}" \
        -DCMAKE_PREFIX_PATH="${PROVIDER_PREFIX}"
    cmake --build "${ROOT_DIR}/build/provider-cmake/cxx" --parallel
    cmake --install "${ROOT_DIR}/build/provider-cmake/cxx"
    echo "[ok] iceoryx2-cxx installed to ${PROVIDER_PREFIX}"
else
    echo "[skip] iceoryx2-cxx already installed at ${PROVIDER_PREFIX}"
fi

if [ "${SKIP_PERFETTO}" -eq 0 ]; then
    SDK_DIR="${ROOT_DIR}/build/m1-tools/sdk"
    if [ "${FORCE}" -eq 1 ] || [ ! -f "${SDK_DIR}/perfetto.h" ] || [ ! -f "${SDK_DIR}/perfetto.cc" ]; then
        SDK_ZIP="${DOWNLOADS_DIR}/perfetto-cpp-sdk-src.zip"
        fetch_verified "${PERFETTO_SDK_URL}" "${SDK_ZIP}" "${PERFETTO_SDK_SHA256}"
        mkdir -p "${SDK_DIR}"
        python3 - "${SDK_ZIP}" "${SDK_DIR}" <<'PYEOF'
import pathlib, sys, zipfile
zip_path, out_dir = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
with zipfile.ZipFile(zip_path) as zf:
    for info in zf.infolist():
        if info.is_dir():
            continue
        name = pathlib.Path(info.filename).name
        if name in {"perfetto.h", "perfetto.cc", "LICENSE"}:
            (out_dir / name).write_bytes(zf.read(info))
PYEOF
        echo "[ok] Perfetto C++ SDK ${PERFETTO_VERSION} ready"
    else
        echo "[skip] Perfetto C++ SDK already present"
    fi

    BIN_DIR="${ROOT_DIR}/build/m1-tools/bin"
    if [ "${FORCE}" -eq 1 ] || [ ! -x "${BIN_DIR}/traced" ] || \
       [ ! -x "${BIN_DIR}/perfetto" ] || [ ! -x "${BIN_DIR}/trace_processor_shell" ]; then
        if [ "${ARCH}" = "amd64" ]; then
            TOOLS_URL="${PERFETTO_AMD64_URL}"
            TOOLS_SHA="${PERFETTO_AMD64_SHA256}"
            TOOLS_ZIP="${DOWNLOADS_DIR}/linux-amd64.zip"
        else
            TOOLS_URL="${PERFETTO_ARM64_URL}"
            TOOLS_SHA="${PERFETTO_ARM64_SHA256}"
            TOOLS_ZIP="${DOWNLOADS_DIR}/perfetto-${PERFETTO_VERSION}-linux-arm64.zip"
        fi
        fetch_verified "${TOOLS_URL}" "${TOOLS_ZIP}" "${TOOLS_SHA}"
        mkdir -p "${BIN_DIR}"
        python3 - "${TOOLS_ZIP}" "${BIN_DIR}" <<'PYEOF'
import os, pathlib, sys, zipfile
zip_path, out_dir = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
with zipfile.ZipFile(zip_path) as zf:
    for info in zf.infolist():
        if info.is_dir():
            continue
        name = pathlib.Path(info.filename).name
        if not name:
            continue
        target = out_dir / name
        target.write_bytes(zf.read(info))
        if name not in {"LICENSE"} and not name.endswith(".so"):
            os.chmod(target, 0o755)
        elif name.endswith(".so"):
            os.chmod(target, 0o755)
PYEOF
        echo "[ok] Perfetto CLI tools (${ARCH}) ready in ${BIN_DIR}"
    else
        echo "[skip] Perfetto CLI tools already present"
    fi
fi
