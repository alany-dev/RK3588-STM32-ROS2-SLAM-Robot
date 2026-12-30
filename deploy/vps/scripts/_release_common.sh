#!/usr/bin/env bash
# Shared helpers for deploy/vps release and rollback scripts.
# Callers must cd to deploy/vps first.

detect_compose() {
  if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
    compose=(docker compose)
  elif command -v docker-compose >/dev/null 2>&1; then
    compose=(docker-compose)
  else
    echo "docker compose is not available" >&2
    exit 1
  fi
}

mode_files() {
  local mode="$1"
  files=(-f docker-compose.yml)
  if [[ "$mode" == "prod" ]]; then
    files+=(-f docker-compose.prod.yml)
  else
    files+=(-f docker-compose.dev.yml)
  fi
}

read_marker() {
  local path="$1"
  local line=""
  if [[ -f "$path" ]]; then
    IFS= read -r line < "$path" || true
  fi
  MARKER_TAG=""
  MARKER_MODE=""
  if [[ -n "$line" ]]; then
    read -r MARKER_TAG MARKER_MODE <<< "$line"
    MARKER_MODE="${MARKER_MODE:-dev}"
  fi
}

write_marker() {
  printf '%s %s\n' "$1" "$2" > "$3"
}

validate_mode() {
  if [[ "$1" != "dev" && "$1" != "prod" ]]; then
    echo "mode must be dev or prod: $1" >&2
    exit 2
  fi
}
