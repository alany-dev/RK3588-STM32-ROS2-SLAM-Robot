#!/usr/bin/env bash
# Switch the VPS stack back to a previous image tag without rebuilding and
# without touching persistent volumes.
set -euo pipefail
cd "$(dirname "$0")/.."
TAG="${1:-}"
MODE="${2:-${VPS_MODE:-dev}}"
if [[ -z "$TAG" ]]; then
  if [[ -f .release_previous ]]; then
    TAG="$(cat .release_previous)"
  else
    echo "no previous release recorded; pass a tag explicitly" >&2
    exit 3
  fi
fi
if [[ ! "$TAG" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "invalid tag: $TAG" >&2
  exit 2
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
  current="$(cat .release_current)"
  if [[ "$current" != "$TAG" ]]; then
    printf '%s\n' "$current" > .release_previous
  fi
fi
ROBOT_VPS_IMAGE_TAG="$TAG" "${compose[@]}" "${files[@]}" up -d --no-build signaling coturn caddy
printf '%s\n' "$TAG" > .release_current
echo "VPS rolled back to image tag $TAG (volumes preserved)"
