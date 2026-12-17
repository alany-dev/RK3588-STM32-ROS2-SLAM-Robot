#!/usr/bin/env bash
# Passively estimate twist.linear.x variance; does not publish /cmd_vel.
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$ROOT_DIR/tools/calib_odom_covariance.py" \
  --field linear --samples "${1:-100}" --topic "${2:-/odom}"
