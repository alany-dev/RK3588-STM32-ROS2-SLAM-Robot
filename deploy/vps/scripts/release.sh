#!/usr/bin/env bash
# Build and deploy a tagged VPS stack release.  Volumes (signaling_data,
# coturn_certs, caddy_data/caddy_config) are preserved across releases.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/_release_common.sh

TAG="${1:-}"
MODE="${2:-${VPS_MODE:-dev}}"
if [[ -z "$TAG" ]]; then
  echo "usage: release.sh <tag> [dev|prod]" >&2
  exit 2
fi
if [[ ! "$TAG" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "invalid tag: $TAG" >&2
  exit 2
fi
validate_mode "$MODE"
if [[ ! -f .env ]]; then
  echo "deploy/vps/.env is required (copy .env.example and fill secrets)" >&2
  exit 3
fi
detect_compose
mode_files "$MODE"
if [[ -f .release_current ]]; then
  cp .release_current .release_previous
fi
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" build signaling
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" up -d signaling coturn caddy
write_marker "$TAG" "$MODE" .release_current
echo "VPS release $TAG ($MODE) is live (previous: $(cat .release_previous 2>/dev/null || echo none))"
