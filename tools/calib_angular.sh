#!/usr/bin/env bash
# Passively estimate twist.angular.z variance; does not publish /cmd_vel.
set -euo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$ROOT_DIR/tools/calib_odom_covariance.py" \
  --field angular --samples "${1:-100}" --topic "${2:-/odom}"
