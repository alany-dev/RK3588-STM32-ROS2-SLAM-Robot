#!/usr/bin/env bash
# Switch robot_webrtc to a previous release and restart its services.
# Persistent data (calibration/maps/config) is never touched.
set -euo pipefail

ROOT=""
DATA_DIR=""
USER_MODE=0
TARGET=""
PREVIOUS=0
LIST=0
NO_RESTART=0

usage() {
  cat <<'EOF'
Usage: rollback_release.sh [--to VERSION | --previous] [options]
  --to VERSION      switch current to releases/VERSION
  --previous        switch current to the release recorded in previous
  --list            list installed releases and current target
  --root DIR        release root (default /opt/robot_webrtc, --user: ~/.local/share/robot_webrtc)
  --data-dir DIR    persistent data dir (accepted for symmetry; never modified/deleted)
  --user            use systemctl --user
  --no-restart      switch symlink only; do not restart services
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --to) TARGET="$2"; shift 2 ;;
    --previous) PREVIOUS=1; shift ;;
    --list) LIST=1; shift ;;
    --root) ROOT="$2"; shift 2 ;;
    --data-dir) DATA_DIR="$2"; shift 2 ;;
    --user) USER_MODE=1; shift ;;
    --no-restart) NO_RESTART=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ "$USER_MODE" -eq 1 ]]; then
  ROOT="${ROOT:-${ROBOT_WEBRTC_ROOT:-$HOME/.local/share/robot_webrtc}}"
else
  ROOT="${ROOT:-${ROBOT_WEBRTC_ROOT:-/opt/robot_webrtc}}"
fi
RELEASES_DIR="$ROOT/releases"
CURRENT_LINK="$ROOT/current"
PREVIOUS_LINK="$ROOT/previous"

if [[ "$LIST" -eq 1 ]]; then
  echo "releases:"
  if [[ -d "$RELEASES_DIR" ]]; then
    find "$RELEASES_DIR" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' | sort
  fi
  echo "current: $(readlink -f "$CURRENT_LINK" 2>/dev/null || echo none)"
  echo "previous: $(readlink -f "$PREVIOUS_LINK" 2>/dev/null || echo none)"
  exit 0
fi

if [[ "$PREVIOUS" -eq 1 ]]; then
  if [[ ! -L "$PREVIOUS_LINK" ]]; then
    echo "no previous release recorded" >&2
    exit 3
  fi
  TARGET_DIR="$(readlink -f "$PREVIOUS_LINK")"
elif [[ -n "$TARGET" ]]; then
  if [[ ! "$TARGET" =~ ^[A-Za-z0-9._-]+$ ]]; then
    echo "invalid version: $TARGET" >&2
    exit 2
  fi
  TARGET_DIR="$RELEASES_DIR/$TARGET"
else
  echo "specify --to VERSION, --previous or --list" >&2
  exit 2
fi
if [[ ! -d "$TARGET_DIR" ]]; then
  echo "release directory not found: $TARGET_DIR" >&2
  exit 4
fi
if [[ ! -f "$TARGET_DIR/install/setup.bash" ]]; then
  echo "release is incomplete (no install/setup.bash): $TARGET_DIR" >&2
  exit 4
fi

if [[ -L "$CURRENT_LINK" ]]; then
  old_target="$(readlink -f "$CURRENT_LINK" || true)"
  if [[ -n "$old_target" && "$old_target" != "$TARGET_DIR" && -d "$old_target" ]]; then
    ln -sfn "$old_target" "$PREVIOUS_LINK"
  fi
fi
ln -sfn "$TARGET_DIR" "$CURRENT_LINK.tmp.$$"
mv -Tf "$CURRENT_LINK.tmp.$$" "$CURRENT_LINK"

if [[ "$NO_RESTART" -ne 1 ]]; then
  if [[ "$USER_MODE" -eq 1 ]]; then
    systemctl --user daemon-reload
    systemctl --user restart robot_webrtc_data.service robot_webrtc_av.service
  else
    systemctl daemon-reload
    systemctl restart robot_webrtc_data.service robot_webrtc_av.service
  fi
fi
echo "current -> $(readlink -f "$CURRENT_LINK")"
echo "previous -> $(readlink -f "$PREVIOUS_LINK" 2>/dev/null || echo none)"
