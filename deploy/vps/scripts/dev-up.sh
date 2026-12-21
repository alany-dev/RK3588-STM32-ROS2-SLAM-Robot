#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
if [ ! -f .env ]; then
  bash scripts/gen-dev-env.sh
fi
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  compose=(docker compose)
elif command -v docker-compose >/dev/null 2>&1; then
  compose=(docker-compose)
else
  echo "docker compose is not available" >&2
  exit 1
fi
exec "${compose[@]}" -f docker-compose.yml -f docker-compose.dev.yml up -d --build "$@"
