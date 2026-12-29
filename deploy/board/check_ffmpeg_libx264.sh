#!/usr/bin/env bash
# Deployment gate (ticket 22): software H.264 fallback depends on an FFmpeg
# build with libx264.  Missing libx264 is a deployment error, not a runtime
# degradation: the unit must fail before starting the AV node.
set -eo pipefail

FFMPEG_BIN="${ROBOT_WEBRTC_FFMPEG:-}"
if [[ -z "$FFMPEG_BIN" ]]; then
  if [[ -x /home/cat/local/bin/ffmpeg ]]; then
    FFMPEG_BIN=/home/cat/local/bin/ffmpeg
  else
    FFMPEG_BIN="$(command -v ffmpeg || true)"
  fi
fi
if [[ -z "$FFMPEG_BIN" || ! -x "$FFMPEG_BIN" ]]; then
  echo "deployment error: ffmpeg binary not found (set ROBOT_WEBRTC_FFMPEG)" >&2
  exit 1
fi
ENCODERS="$("$FFMPEG_BIN" -hide_banner -encoders 2>/dev/null || true)"
if ! printf '%s\n' "$ENCODERS" | grep -E '[[:space:]]libx264[[:space:]]' >/dev/null; then
  echo "deployment error: $FFMPEG_BIN does not provide the libx264 encoder" >&2
  exit 1
fi
# Also verify the libavcodec shared library used by the AV build exposes
# libx264; a mismatched FFmpeg prefix is the other way this gate fails.
LIB="$(ldconfig -p 2>/dev/null | awk '/libavcodec\.so\.60 /{print $NF; exit}' || true)"
if [[ -n "$LIB" && -f "$LIB" ]] && command -v strings >/dev/null 2>&1; then
  LIB_STRINGS="$(strings "$LIB" 2>/dev/null || true)"
  if ! printf '%s\n' "$LIB_STRINGS" | grep -E 'libx264' >/dev/null; then
    echo "deployment error: $LIB lacks libx264 support" >&2
    exit 1
  fi
fi
exit 0
