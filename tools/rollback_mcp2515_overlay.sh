#!/usr/bin/env bash
# Remove only the project overlay installed by install_mcp2515_overlay.sh.
set -euo pipefail

WORKSPACE="${ROBOT_BOARD_WORKSPACE:-/home/cat/work/robot-can-gateway}"
OVERLAY="$WORKSPACE/artifacts/mcp2515-spi0-m1-overlay.dtbo"
TARGET=/boot/firmware/dtb/overlay/mcp2515-spi0-m1-v1-overlay.dtbo

if [[ $EUID -ne 0 ]]; then
  echo 'Run this script from the board with sudo.' >&2
  exit 2
fi
[[ -r "$OVERLAY" && -f "$TARGET" ]] || {
  printf 'Expected installed and staged overlay are required: %s\n' "$TARGET" >&2
  exit 2
}
cmp -s "$OVERLAY" "$TARGET" || {
  printf 'Refusing to remove an overlay that differs from the staged project artifact: %s\n' "$TARGET" >&2
  exit 3
}

rm -- "$TARGET"
sync
printf 'Removed %s. Reboot to return to the previous boot configuration.\n' "$TARGET"
