#!/usr/bin/env bash
# Build the pinned libdatachannel and install it into the project-local prefix
# used by robot_webrtc's CMake.  No sudo is required; the installed files stay
# under deps/libdatachannel (git-ignored).
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
case "$(uname -m)" in
  aarch64|arm64) DEPS_ARCH=aarch64 ;;
  *) DEPS_ARCH=x86_64 ;;
esac
PREFIX="${ROBOT_WEBRTC_LIBDATACHANNEL_PREFIX:-${ROOT_DIR}/deps/libdatachannel/${DEPS_ARCH}}"
SRC_DIR="${ROBOT_WEBRTC_LIBDATACHANNEL_SRC:-${ROOT_DIR}/deps/src/libdatachannel}"
BUILD_DIR="${ROBOT_WEBRTC_LIBDATACHANNEL_BUILD:-${ROOT_DIR}/deps/build/libdatachannel}"
REF="${ROBOT_WEBRTC_LIBDATACHANNEL_REF:-v0.24.1}"
REPO="${ROBOT_WEBRTC_LIBDATACHANNEL_REPO:-https://github.com/paullouisageneau/libdatachannel.git}"

if ! command -v cmake >/dev/null 2>&1; then
  echo "cmake is required" >&2
  exit 1
fi

mkdir -p "$(dirname "$SRC_DIR")" "$(dirname "$PREFIX")"
if [ ! -d "${SRC_DIR}/.git" ]; then
  git clone --depth 1 --branch "$REF" --recurse-submodules --shallow-submodules \
    "$REPO" "$SRC_DIR"
else
  git -C "$SRC_DIR" fetch --depth 1 origin "refs/tags/${REF}:refs/tags/${REF}" || true
  git -C "$SRC_DIR" checkout "$REF"
  git -C "$SRC_DIR" submodule update --init --recursive --depth 1
fi

cmake -S "$SRC_DIR" -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$PREFIX" \
  -DNO_EXAMPLES=1 \
  -DNO_TESTS=1
cmake --build "$BUILD_DIR" -j"$(nproc)"
cmake --install "$BUILD_DIR"

if [ -f "${SRC_DIR}/LICENSE" ]; then
  cp "${SRC_DIR}/LICENSE" "${PREFIX}/LICENSE"
fi

echo "libdatachannel ${REF} installed under ${PREFIX}"
echo "robot_webrtc CMake searches ${PREFIX} automatically (ROBOT_WEBRTC_DEPS_DIR)."
