#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${VBI_DEB_BUILD_DIR:-${ROOT_DIR}/build/deb}"
OUT_DIR="${VBI_DEB_OUT_DIR:-}"
PREFIX="${VBI_SDK_INSTALL_PREFIX:-/opt/vbi}"
ENABLE_ROS2="${VBI_ENABLE_ROS2:-AUTO}"
DEB_DISTRO="${VBI_DEB_DISTRO:-}"
DEB_REVISION="${VBI_DEB_REVISION:-1}"
DEB_VERSION_OVERRIDE="${VBI_DEB_VERSION_OVERRIDE:-}"

if [ "${ENABLE_ROS2}" = "AUTO" ]; then
    if [ -n "${AMENT_PREFIX_PATH:-}" ] || [ -n "${ROS_DISTRO:-}" ]; then
        ENABLE_ROS2="ON"
    else
        ENABLE_ROS2="OFF"
    fi
fi

ICEORYX2_PREFIX="${VBI_ICEORYX2_PREFIX:-${ROOT_DIR}/build/provider-install}"
PREFIX_PATHS="${ICEORYX2_PREFIX}"
if [ -n "${CMAKE_PREFIX_PATH:-}" ]; then
    PREFIX_PATHS="${PREFIX_PATHS};${CMAKE_PREFIX_PATH}"
fi

CMAKE_ARGS=(
    -S "${ROOT_DIR}"
    -B "${BUILD_DIR}"
    -G Ninja
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_CXX_STANDARD=17
    -DCMAKE_INSTALL_PREFIX="${PREFIX}"
    -DCMAKE_PREFIX_PATH="${PREFIX_PATHS}"
    -DVBI_ENABLE_ROS2="${ENABLE_ROS2}"
    -DVBI_ENABLE_TRACING=ON
    -DVBI_MCAP_ENABLE_ZSTD=ON
    -DVBI_BUNDLE_ICEORYX2=ON
    -DVBI_ICEORYX2_PREFIX="${ICEORYX2_PREFIX}"
    -DVBI_PACKAGE_PERFETTO_TOOLS=ON
    -DVBI_PERFETTO_SDK="${VBI_PERFETTO_SDK:-${ROOT_DIR}/build/m1-tools/sdk}"
    -DVBI_PERFETTO_TOOLS_DIR="${VBI_PERFETTO_TOOLS_DIR:-${ROOT_DIR}/build/m1-tools/bin}"
    -DVBI_DEB_REVISION="${DEB_REVISION}"
    -DBUILD_TESTING="${VBI_DEB_RUN_TESTS:-ON}"
)

if [ -n "${DEB_DISTRO}" ]; then
    CMAKE_ARGS+=(-DVBI_DEB_DISTRO="${DEB_DISTRO}")
fi
if [ -n "${DEB_VERSION_OVERRIDE}" ]; then
    CMAKE_ARGS+=(-DVBI_DEB_VERSION_OVERRIDE="${DEB_VERSION_OVERRIDE}")
fi

cmake "${CMAKE_ARGS[@]}"
cmake --build "${BUILD_DIR}" --parallel

if [ "${VBI_DEB_RUN_TESTS:-ON}" = "ON" ]; then
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

(cd "${BUILD_DIR}" && cpack -G "DEB;TGZ")

ARCH="$(dpkg --print-architecture 2>/dev/null || uname -m)"
cp -f "${BUILD_DIR}/build-receipt.json" "${BUILD_DIR}/build-receipt-${ARCH}.json"
(
    cd "${BUILD_DIR}"
    sha256sum vbi-sdk_*.deb vbi-sdk_*.tar.gz > SHA256SUMS.txt
)

if [ -n "${OUT_DIR}" ]; then
    mkdir -p "${OUT_DIR}"
    cp -f "${BUILD_DIR}"/vbi-sdk_*.deb "${OUT_DIR}/"
    cp -f "${BUILD_DIR}"/vbi-sdk_*.tar.gz "${OUT_DIR}/"
    cp -f "${BUILD_DIR}/build-receipt-${ARCH}.json" "${OUT_DIR}/"
    cp -f "${BUILD_DIR}/SHA256SUMS.txt" "${OUT_DIR}/"
    ls -lh "${OUT_DIR}"
else
    ls -lh "${BUILD_DIR}"/vbi-sdk_*.deb "${BUILD_DIR}"/vbi-sdk_*.tar.gz
fi
