#!/usr/bin/env bash
# Install the already-built MCP2515 overlay on the current LubanCat-5 system.
# Run this on the board as root only after reviewing the sync/build output.
set -euo pipefail

WORKSPACE="${ROBOT_BOARD_WORKSPACE:-/home/cat/work/robot-can-gateway}"
OVERLAY="$WORKSPACE/artifacts/mcp2515-spi0-m1-overlay.dtbo"
ROLLBACK="$WORKSPACE/rollback_mcp2515_overlay.sh"
BASE_DTB=/boot/firmware/dtbs/rockchip/rk3588-lubancat-5.dtb
UENV=/boot/firmware/uEnv/uEnv-lubancat-5.txt
OVERLAY_DIR=/boot/firmware/dtb/overlay
OVERLAY_NAME=mcp2515-spi0-m1-v1-overlay.dtbo
TARGET="$OVERLAY_DIR/$OVERLAY_NAME"

if [[ $EUID -ne 0 ]]; then
  echo 'Run this script from the board with sudo.' >&2
  exit 2
fi
[[ "$(uname -r)" == 6.1.172 ]] || { printf 'Unexpected kernel: %s\n' "$(uname -r)" >&2; exit 2; }
[[ -r "$OVERLAY" ]] || { printf 'Built overlay not found: %s\n' "$OVERLAY" >&2; exit 2; }
[[ -r "$ROLLBACK" ]] || { printf 'Rollback script not found: %s\n' "$ROLLBACK" >&2; exit 2; }
[[ -r "$BASE_DTB" && -r "$UENV" ]] || { echo 'Active LubanCat-5 DTB/uEnv not readable.' >&2; exit 2; }
[[ ! -e "$TARGET" ]] || { printf 'Refusing to overwrite existing overlay: %s\n' "$TARGET" >&2; exit 3; }
[[ "$(grep -Fxc "dtoverlay=/dtb/overlay/$OVERLAY_NAME" "$UENV")" == 1 ]] || {
  printf 'Expected active uEnv entry not found: %s\n' "$OVERLAY_NAME" >&2
  exit 3
}

MODULE_RELEASE="$(modinfo -F vermagic mcp251x | cut -d' ' -f1)"
[[ "$MODULE_RELEASE" == "$(uname -r)" ]] || {
  printf 'mcp251x module release %s does not match running kernel %s\n' "$MODULE_RELEASE" "$(uname -r)" >&2
  exit 3
}

CHECK_DTB="$(mktemp /tmp/lubancat-mcp2515-check.XXXXXX.dtb)"
TEMP_OVERLAY="$OVERLAY_DIR/.$OVERLAY_NAME.tmp.$$"
trap 'rm -f "$CHECK_DTB" "$TEMP_OVERLAY"' EXIT
fdtoverlay -i "$BASE_DTB" -o "$CHECK_DTB" "$OVERLAY"
[[ "$(fdtget -t s "$CHECK_DTB" /spi@feb00000 status)" == okay ]]
[[ "$(fdtget -t s "$CHECK_DTB" /spi@feb00000/mcp2515@0 compatible)" == microchip,mcp2515 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 spi-max-frequency)" == 1e8480 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /mcp2515-oscillator clock-frequency)" == 7a1200 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 interrupts)" == 'e 2' ]]
GPIO4_PATH="$(fdtget -t s "$CHECK_DTB" /__symbols__ gpio4)"
GPIO4_PHANDLE="$(fdtget -t x "$CHECK_DTB" "$GPIO4_PATH" phandle)"
MCP_IRQ_PARENT="$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 interrupt-parent)"
[[ "$MCP_IRQ_PARENT" == "$GPIO4_PHANDLE" ]]

install -d -m 0755 -o cat -g cat "$WORKSPACE/artifacts"
BACKUP="$(mktemp -d "$WORKSPACE/artifacts/pre-mcp2515-$(date +%Y%m%d-%H%M%S).XXXXXX")"
chown cat:cat "$BACKUP"
install -m 0644 -o cat -g cat "$UENV" "$BACKUP/uEnv-lubancat-5.txt"
install -m 0644 -o cat -g cat "$BASE_DTB" "$BACKUP/rk3588-lubancat-5.dtb"
cmp -s "$UENV" "$BACKUP/uEnv-lubancat-5.txt"
cmp -s "$BASE_DTB" "$BACKUP/rk3588-lubancat-5.dtb"
printf 'kernel=%s\nmodule=%s\noverlay_target=%s\n' "$(uname -r)" "$MODULE_RELEASE" "$TARGET" > "$BACKUP/install-context.txt"
chown cat:cat "$BACKUP/install-context.txt"
install -m 0644 "$OVERLAY" "$TEMP_OVERLAY"
mv "$TEMP_OVERLAY" "$TARGET"
sync

printf 'Installed %s\n' "$TARGET"
printf 'Backups: %s\n' "$BACKUP"
echo 'No reboot was performed. The existing uEnv will load this overlay on the next boot.'
printf "Rollback before reboot: sudo bash '%s'\n" "$ROLLBACK"
echo 'Review this output, then reboot deliberately and verify the MCP2515/SPI/CAN probe.'
