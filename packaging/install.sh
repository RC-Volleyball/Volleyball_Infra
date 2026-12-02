#!/usr/bin/env bash
set -euo pipefail

REPO="RC-Volleyball/Volleyball_Infra"
VERSION="latest"
ARCH=""
DISTRO="jammy"
METHOD="deb"
PREFIX="${HOME}/opt/vbi"
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --version) VERSION="${2:?--version requires a value}"; shift 2 ;;
        --arch) ARCH="${2:?--arch requires a value}"; shift 2 ;;
        --distro) DISTRO="${2:?--distro requires a value}"; shift 2 ;;
        --method) METHOD="${2:?--method requires deb|tarball}"; shift 2 ;;
        --prefix) PREFIX="${2:?--prefix requires a path}"; shift 2 ;;
        --repo) REPO="${2:?--repo requires owner/repo}"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help)
            cat <<'EOF'
Usage: install.sh [options]
  --version <X.Y.Z|latest>   Release version to install (default: latest)
  --arch <amd64|arm64>       Package architecture (default: host arch)
  --distro <codename>        Distro suffix (default: jammy)
  --method <deb|tarball>     Install system .deb or extract portable .tar.gz (default: deb)
  --prefix <dir>             Install target for tarball mode (default: ~/opt/vbi)
  --repo <owner/repo>        GitHub repo (default: RC-Volleyball/Volleyball_Infra)
  --dry-run                  Print resolved release URL and exit
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

if [ -z "${ARCH}" ]; then
    case "$(uname -m)" in
        x86_64|amd64) ARCH="amd64" ;;
        aarch64|arm64) ARCH="arm64" ;;
        *)
            ARCH="$(dpkg --print-architecture 2>/dev/null || true)"
            ;;
    esac
fi
if [ "${ARCH}" != "amd64" ] && [ "${ARCH}" != "arm64" ]; then
    echo "Unsupported architecture: ${ARCH}" >&2
    exit 2
fi

if [ "${VERSION}" = "latest" ]; then
    VERSION="$(curl -fsSL "https://api.github.com/repos/${REPO}/releases/latest" | \
        python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"].lstrip("v"))')"
fi
VERSION="${VERSION#v}"
BASE_URL="https://github.com/${REPO}/releases/download/v${VERSION}"
EXT="deb"
if [ "${METHOD}" = "tarball" ]; then
    EXT="tar.gz"
elif [ "${METHOD}" != "deb" ]; then
    echo "Invalid --method '${METHOD}' (expected deb or tarball)" >&2
    exit 2
fi

ASSET="vbi-sdk_${VERSION}-1~${DISTRO}_${ARCH}.${EXT}"
echo "Resolved asset: ${BASE_URL}/${ASSET}"
if [ "${DRY_RUN}" -eq 1 ]; then
    exit 0
fi

TMP_DIR="$(mktemp -d /tmp/vbi_install_XXXXXX)"
trap 'rm -rf "${TMP_DIR}"' EXIT

curl -fsSL -o "${TMP_DIR}/SHA256SUMS.txt" "${BASE_URL}/SHA256SUMS.txt"
curl -fsSL -o "${TMP_DIR}/${ASSET}" "${BASE_URL}/${ASSET}"
(
    cd "${TMP_DIR}"
    grep -E "[ *]${ASSET}\$" SHA256SUMS.txt | sha256sum -c -
)

if [ "${METHOD}" = "deb" ]; then
    if [ "$(id -u)" -eq 0 ]; then
        apt-get update && apt-get install -y --reinstall "${TMP_DIR}/${ASSET}"
    else
        sudo apt-get update && sudo apt-get install -y --reinstall "${TMP_DIR}/${ASSET}"
    fi
    echo "Installed vbi-sdk ${VERSION} (${ARCH}). Run e.g. 'vbi-sys --once' or 'source /opt/vbi/setup.bash' for CMake."
else
    mkdir -p "${PREFIX}"
    tar -xzf "${TMP_DIR}/${ASSET}" --strip-components=1 -C "${PREFIX}"
    echo "Extracted vbi-sdk ${VERSION} (${ARCH}) to ${PREFIX}. Activate with: source ${PREFIX}/setup.bash"
fi
