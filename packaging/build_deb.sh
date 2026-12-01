#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${VBI_DEB_BUILD_DIR:-${ROOT_DIR}/build/deb}"
PREFIX="${VBI_SDK_INSTALL_PREFIX:-/opt/vbi}"
ENABLE_ROS2="${VBI_ENABLE_ROS2:-AUTO}"

if [ "${ENABLE_ROS2}" = "AUTO" ]; then
    if [ -n "${AMENT_PREFIX_PATH:-}" ] || [ -n "${ROS_DISTRO:-}" ]; then
        ENABLE_ROS2="ON"
    else
        ENABLE_ROS2="OFF"
    fi
fi

PREFIX_PATHS="${ROOT_DIR}/build/provider-install"
if [ -n "${CMAKE_PREFIX_PATH:-}" ]; then
    PREFIX_PATHS="${PREFIX_PATHS};${CMAKE_PREFIX_PATH}"
fi

cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_STANDARD=17 \
    -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
    -DCMAKE_PREFIX_PATH="${PREFIX_PATHS}" \
    -DVBI_ENABLE_ROS2="${ENABLE_ROS2}" \
    -DVBI_ENABLE_TRACING=ON \
    -DVBI_MCAP_ENABLE_ZSTD=ON \
    -DVBI_BUNDLE_ICEORYX2=ON \
    -DVBI_PACKAGE_PERFETTO_TOOLS=ON \
    -DBUILD_TESTING="${VBI_DEB_RUN_TESTS:-ON}"

cmake --build "${BUILD_DIR}" --parallel
if [ "${VBI_DEB_RUN_TESTS:-ON}" = "ON" ]; then
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

(cd "${BUILD_DIR}" && cpack -G DEB)
ls -lh "${BUILD_DIR}"/vbi-sdk*.deb
