#!/usr/bin/env bash
# Switch the VPS stack back to a previous image tag without rebuilding and
# without touching persistent volumes.  The recorded mode (dev/prod) is
# preserved from the previous release marker.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/_release_common.sh

TAG="${1:-}"
MODE="${2:-${VPS_MODE:-}}"
if [[ -z "$TAG" ]]; then
  read_marker .release_previous
  TAG="$MARKER_TAG"
  MODE="${MODE:-${MARKER_MODE}}"
  if [[ -z "$TAG" ]]; then
    echo "no previous release recorded; pass a tag explicitly" >&2
    exit 3
  fi
fi
if [[ -z "$MODE" ]]; then
  read_marker .release_previous
  MODE="$MARKER_MODE"
fi
MODE="${MODE:-dev}"
if [[ ! "$TAG" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "invalid tag: $TAG" >&2
  exit 2
fi
validate_mode "$MODE"
detect_compose
mode_files "$MODE"
if [[ -f .release_current ]]; then
  read_marker .release_current
  if [[ "$MARKER_TAG" != "$TAG" || "$MARKER_MODE" != "$MODE" ]]; then
    write_marker "$MARKER_TAG" "$MARKER_MODE" .release_previous
  fi
fi
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" up -d --no-build signaling coturn caddy
write_marker "$TAG" "$MODE" .release_current
echo "VPS rolled back to image tag $TAG ($MODE) (volumes preserved)"
