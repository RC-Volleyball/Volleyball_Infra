#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="amd64"
VERIFY=1
OUT_DIR=""

while [ $# -gt 0 ]; do
    case "$1" in
        --arch) ARCH="${2:?--arch requires amd64|arm64}"; shift 2 ;;
        --out-dir) OUT_DIR="${2:?--out-dir requires a path}"; shift 2 ;;
        --no-verify) VERIFY=0; shift ;;
        -h|--help)
            cat <<'EOF'
Usage: packaging/build_deb_docker.sh [--arch amd64|arm64] [--out-dir DIR] [--no-verify]
Runs reproducible Ubuntu 22.04 + ROS 2 Humble build/package/verify inside Docker.
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

case "${ARCH}" in
    amd64) PLATFORM="linux/amd64" ;;
    arm64) PLATFORM="linux/arm64" ;;
    *) echo "Unsupported --arch: ${ARCH}" >&2; exit 2 ;;
esac

OUT_DIR="${OUT_DIR:-${ROOT_DIR}/build/deb-out-${ARCH}}"
mkdir -p "${OUT_DIR}"

docker run --rm --platform "${PLATFORM}" --shm-size=1g \
    -v "${ROOT_DIR}:/work/Volleyball_Infra" \
    -v "${OUT_DIR}:/work/out" \
    -w /work/Volleyball_Infra \
    ros:humble-ros-base-jammy \
    bash -lc "
        set -euo pipefail
        apt-get update
        DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
            build-essential cmake ninja-build git curl ca-certificates unzip pkg-config \
            libssl-dev libzstd-dev python3-venv python3-pip \
            ros-humble-sensor-msgs ros-humble-std-msgs
        ./packaging/bootstrap_deps.sh --arch ${ARCH}
        set +u
        source /opt/ros/humble/setup.bash
        set -u
        VBI_DEB_BUILD_DIR=/tmp/vbi-build-${ARCH} VBI_DEB_OUT_DIR=/work/out ./packaging/build_deb.sh
        if [ '${VERIFY}' -eq 1 ]; then
            ./packaging/verify_deb.sh \
                --deb /work/out/vbi-sdk_*_${ARCH}.deb \
                --tgz /work/out/vbi-sdk_*_${ARCH}.tar.gz \
                --expect-ros2 1 --test-remove 1
        fi
    "
