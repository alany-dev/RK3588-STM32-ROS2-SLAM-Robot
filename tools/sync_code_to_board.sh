#!/usr/bin/env bash
# Synchronize robot_webrtc code from the local workstation checkout to an
# isolated RK3588 workspace, then (by default) build it with Jazzy and run its
# smoke gtests. This is the canonical code sync to the networked LubanCat-5
# board; edit locally, sync with this script, and do not upload files one-by-one.
# Environment rules: docs/development/DEVELOPMENT-ENVIRONMENTS.md.
#
# Synced trees:
#   app/src/               -> $REMOTE_ROOT/src/ (all workspace packages:
#                             robot_webrtc, robot_calibration, robot_bringup,
#                             robot_can_gateway, robot_description, robot_sim,
#                             robot_ydlidar)
#   web/                   -> $REMOTE_ROOT/web/
#   tools/webrtc/          -> $REMOTE_ROOT/tools/webrtc/ (acceptance drivers,
#                             fixtures, results and benchmark tools)
#   tools/npu/yolo26/models/ -> $REMOTE_ROOT/models/ (deployment RKNN models)
#   deploy/board/          -> $REMOTE_ROOT/deploy/board/ (systemd units,
#                             deployment gate/install/rollback scripts)
#   deploy/vps/            -> $REMOTE_ROOT/deploy/vps/ (signaling/coturn/web
#                             compose files, used for board-side demo tests)
#
# Usage:
#   bash tools/sync_code_to_board.sh                 # sync + build + gtest
#   bash tools/sync_code_to_board.sh --sync-only     # sync code only
#   ROBOT_BOARD_WORKSPACE=/home/cat/work/robot-webrtc \
#     ROBOT_WEBRTC_AUDIO_SOAK_SECONDS=600 bash tools/sync_code_to_board.sh
#
# Optional soak: ROBOT_WEBRTC_AUDIO_SOAK_SECONDS=<seconds> runs the real
# ALSA/Opus/APM full-duplex soak for the ticket 10 acceptance (600 = 10 min).
# The speaker jack on this board is broken, so this validates the ALSA
# playback stream and pipeline stability, never audible output.
set -eo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD_HOST="${ROBOT_BOARD_HOST:-192.168.188.6}"
BOARD_USER="${ROBOT_BOARD_USER:-cat}"
BOARD_KEY="${ROBOT_BOARD_KEY:-$HOME/.ssh/robot_can_gateway_lubancat_ed25519}"
REMOTE_ROOT="${ROBOT_BOARD_WORKSPACE:-/home/${BOARD_USER}/work/robot-webrtc}"
AUDIO_SOAK="${ROBOT_WEBRTC_AUDIO_SOAK_SECONDS:-0}"
SYNC_ONLY=0

for arg in "$@"; do
  case "$arg" in
    --sync-only) SYNC_ONLY=1 ;;
    -h|--help)
      sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) printf 'Unknown argument: %s\n' "$arg" >&2; exit 2 ;;
  esac
done

[[ -r "$BOARD_KEY" ]] || { printf 'SSH key is not readable: %s\n' "$BOARD_KEY" >&2; exit 2; }
[[ -d "$ROOT_DIR/app/src/robot_webrtc" ]] || { printf 'robot_webrtc package not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/app/src/robot_calibration" ]] || { printf 'robot_calibration package not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/web" ]] || { printf 'web console directory not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/tools/webrtc" ]] || { printf 'tools/webrtc not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/tools/npu/yolo26/models" ]] || { printf 'tools/npu/yolo26/models not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/deploy/board" ]] || { printf 'deploy/board not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -d "$ROOT_DIR/deploy/vps" ]] || { printf 'deploy/vps not found under %s\n' "$ROOT_DIR" >&2; exit 2; }

SSH=(ssh -i "$BOARD_KEY" -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=20)
RSYNC=(-e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8")
REMOTE="$BOARD_USER@$BOARD_HOST"

printf '==> sync robot_webrtc code to %s:%s\n' "$REMOTE" "$REMOTE_ROOT"
"${SSH[@]}" "$REMOTE" REMOTE_ROOT="$REMOTE_ROOT" bash -s setup <<'BOARD_SCRIPT'
set -eu
marker="$REMOTE_ROOT/.dsh-robot-webrtc-workspace"
if [ ! -e "$REMOTE_ROOT" ]; then
  mkdir -p "$REMOTE_ROOT/src" "$REMOTE_ROOT/audio-deps" "$REMOTE_ROOT/web" "$REMOTE_ROOT/tools/webrtc" "$REMOTE_ROOT/models" "$REMOTE_ROOT/deploy/board" "$REMOTE_ROOT/deploy/vps"
  printf '%s\n' 'robot_webrtc board sync workspace v2' > "$marker"
elif [ ! -f "$marker" ] || [ "$(cat "$marker")" != 'robot_webrtc board sync workspace v2' ]; then
  echo "Refusing to use existing unmarked workspace: $REMOTE_ROOT" >&2
  exit 3
else
  mkdir -p "$REMOTE_ROOT/src" "$REMOTE_ROOT/audio-deps" "$REMOTE_ROOT/web" "$REMOTE_ROOT/tools/webrtc" "$REMOTE_ROOT/models" "$REMOTE_ROOT/deploy/board" "$REMOTE_ROOT/deploy/vps"
fi
BOARD_SCRIPT

rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/app/src/" "$REMOTE:$REMOTE_ROOT/src/"
rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/web/" "$REMOTE:$REMOTE_ROOT/web/"
rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/tools/webrtc/" "$REMOTE:$REMOTE_ROOT/tools/webrtc/"
rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/tools/npu/yolo26/models/" "$REMOTE:$REMOTE_ROOT/models/"
rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/deploy/board/" "$REMOTE:$REMOTE_ROOT/deploy/board/"
rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/deploy/vps/" "$REMOTE:$REMOTE_ROOT/deploy/vps/"

if (( SYNC_ONLY )); then
  printf '==> sync-only requested; skipping audio deps, build and tests\n'
  printf '\nrobot_webrtc code synced to %s (%s): src/*, web, tools/webrtc, models, deploy/board, deploy/vps.\n' \
    "$REMOTE" "$REMOTE_ROOT"
  exit 0
fi

printf '==> prepare board audio dependencies\n'
"${SSH[@]}" "$REMOTE" REMOTE_ROOT="$REMOTE_ROOT" bash -s deps <<'BOARD_SCRIPT'
set -eu
deps="$REMOTE_ROOT/audio-deps"
if [ ! -f "$deps/usr/include/opus/opus.h" ] || \
   [ ! -f "$deps/usr/include/webrtc_audio_processing/webrtc/modules/audio_processing/include/audio_processing.h" ]; then
  if [ -d /home/cat/work/audio-bench/deps/usr ]; then
    mkdir -p "$deps"
    cp -a /home/cat/work/audio-bench/deps/usr "$deps/usr"
  else
    mkdir -p "$deps"
    (cd "$deps" && apt-get download libopus-dev libwebrtc-audio-processing-dev \
      && for deb in libopus-dev_*.deb libwebrtc-audio-processing-dev_*.deb; do \
        dpkg-deb -x "$deb" .; done)
  fi
fi
for pair in 'libopus.so.0:libopus.so' \
            'libwebrtc_audio_processing.so.1:libwebrtc_audio_processing.so'; do
  src="/usr/lib/aarch64-linux-gnu/${pair%%:*}"
  link="$deps/usr/lib/aarch64-linux-gnu/${pair##*:}"
  mkdir -p "$(dirname "$link")"
  [ -e "$link" ] || ln -sf "$src" "$link"
done
test -f "$deps/usr/include/opus/opus.h"
test -f "$deps/usr/include/webrtc_audio_processing/webrtc/modules/audio_processing/include/audio_processing.h"
test -e "$deps/usr/lib/aarch64-linux-gnu/libopus.so"
test -e "$deps/usr/lib/aarch64-linux-gnu/libwebrtc_audio_processing.so"
BOARD_SCRIPT

printf '==> build and test on board\n'
"${SSH[@]}" "$REMOTE" REMOTE_ROOT="$REMOTE_ROOT" bash -s build <<'BOARD_SCRIPT'
set -e
cd "$REMOTE_ROOT"
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select robot_webrtc robot_calibration \
  --cmake-args -DBUILD_TESTING=ON \
  -DROBOT_WEBRTC_AUDIO_DEPS_DIR="$REMOTE_ROOT/audio-deps"
ctest --test-dir build/robot_webrtc --output-on-failure -R 'test_audio|test_capabilities'
ctest --test-dir build/robot_calibration --output-on-failure
BOARD_SCRIPT

if [[ "$AUDIO_SOAK" =~ ^[0-9]+$ ]] && (( AUDIO_SOAK > 0 )); then
  printf '==> %ss board audio soak (ALSA stream only, speaker jack broken)\n' "$AUDIO_SOAK"
  "${SSH[@]}" "$REMOTE" REMOTE_ROOT="$REMOTE_ROOT" AUDIO_SOAK="$AUDIO_SOAK" bash -s soak <<'BOARD_SCRIPT'
set -e
cd "$REMOTE_ROOT"
source /opt/ros/jazzy/setup.bash
for node in pcmC0D0p pcmC0D0c controlC0; do
  if command -v fuser >/dev/null 2>&1 && fuser "/dev/snd/$node" >/dev/null 2>&1; then
    echo "/dev/snd/$node is held by another process; free it before the soak" >&2
    exit 4
  fi
done
ROBOT_WEBRTC_AUDIO_SOAK_SECONDS="$AUDIO_SOAK" \
  LD_LIBRARY_PATH="$REMOTE_ROOT/audio-deps/usr/lib/aarch64-linux-gnu" \
  ctest --test-dir build/robot_webrtc -R '^test_audio_board$' --output-on-failure
BOARD_SCRIPT
fi

printf '\nrobot_webrtc synced, built and tested on %s (%s): src/*, web, tools/webrtc, models, deploy/board, deploy/vps.\n' \
  "$REMOTE" "$REMOTE_ROOT"
