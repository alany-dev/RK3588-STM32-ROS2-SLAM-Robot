#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"

docker build \
	--platform linux/amd64 \
	--file "$SCRIPT_DIR/Dockerfile" \
	--tag robot-jazzy-harmonic:local \
	"$APP_DIR"
