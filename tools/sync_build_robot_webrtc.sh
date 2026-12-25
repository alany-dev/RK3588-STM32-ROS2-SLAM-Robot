#!/usr/bin/env bash
# Synchronize the robot_webrtc package to an isolated RK3588 workspace, build
# it there with Jazzy and run the gtest suite. Board audio dev headers/libs
# (Opus, libwebrtc-audio-processing) are unpacked per-user with no root.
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
REMOTE_ROOT="${ROBOT_BOARD_WORKSPACE:-/home/${BOARD_USER}/work/robot-webrtc-t10}"
AUDIO_SOAK="${ROBOT_WEBRTC_AUDIO_SOAK_SECONDS:-0}"

[[ -r "$BOARD_KEY" ]] || { printf 'SSH key is not readable: %s\n' "$BOARD_KEY" >&2; exit 2; }
[[ -d "$ROOT_DIR/app/src/robot_webrtc" ]] || { printf 'robot_webrtc package not found under %s\n' "$ROOT_DIR" >&2; exit 2; }

SSH=(ssh -i "$BOARD_KEY" -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=20)
RSYNC=(-e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8")
REMOTE="$BOARD_USER@$BOARD_HOST"

printf '==> sync robot_webrtc to %s:%s\n' "$REMOTE" "$REMOTE_ROOT"
"${SSH[@]}" "$REMOTE" REMOTE_ROOT="$REMOTE_ROOT" bash -s setup <<'BOARD_SCRIPT'
set -eu
marker="$REMOTE_ROOT/.dsh-robot-webrtc-workspace"
if [ ! -e "$REMOTE_ROOT" ]; then
  mkdir -p "$REMOTE_ROOT/src" "$REMOTE_ROOT/audio-deps"
  printf '%s\n' 'robot_webrtc board sync workspace v1' > "$marker"
elif [ ! -f "$marker" ] || [ "$(cat "$marker")" != 'robot_webrtc board sync workspace v1' ]; then
  echo "Refusing to use existing unmarked workspace: $REMOTE_ROOT" >&2
  exit 3
fi
BOARD_SCRIPT

rsync -a --delete "${RSYNC[@]}" \
  "$ROOT_DIR/app/src/robot_webrtc/" "$REMOTE:$REMOTE_ROOT/src/robot_webrtc/"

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
colcon build --base-paths src --packages-select robot_webrtc \
  --cmake-args -DBUILD_TESTING=ON \
  -DROBOT_WEBRTC_AUDIO_DEPS_DIR="$REMOTE_ROOT/audio-deps"
ctest --test-dir build/robot_webrtc --output-on-failure -R 'test_audio|test_capabilities'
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

printf '\nrobot_webrtc synced, built and tested on %s (%s).\n' "$REMOTE" "$REMOTE_ROOT"
