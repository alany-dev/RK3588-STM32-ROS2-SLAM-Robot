#!/usr/bin/env bash
# Build and deploy a tagged VPS stack release.  Volumes (signaling_data,
# coturn_certs, caddy_data/caddy_config) are preserved across releases.
set -euo pipefail
cd "$(dirname "$0")/.."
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
if [[ ! -f .env ]]; then
  echo "deploy/vps/.env is required (copy .env.example and fill secrets)" >&2
  exit 3
fi
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  compose=(docker compose)
elif command -v docker-compose >/dev/null 2>&1; then
  compose=(docker-compose)
else
  echo "docker compose is not available" >&2
  exit 1
fi
files=(-f docker-compose.yml)
if [[ "$MODE" == "prod" ]]; then
  files+=(-f docker-compose.prod.yml)
else
  files+=(-f docker-compose.dev.yml)
fi
if [[ -f .release_current ]]; then
  cp .release_current .release_previous
fi
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" build signaling
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" up -d signaling coturn caddy
printf '%s\n' "$TAG" > .release_current
echo "VPS release $TAG is live (previous: $(cat .release_previous 2>/dev/null || echo none))"
