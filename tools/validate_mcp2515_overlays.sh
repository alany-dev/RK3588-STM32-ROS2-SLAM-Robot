#!/usr/bin/env bash
# Merge every active uEnv overlay, substituting the staged MCP2515 overlay,
# then validate the resulting SPI, IRQ, and oscillator properties.
set -euo pipefail

WORKSPACE="${ROBOT_BOARD_WORKSPACE:-/home/cat/work/robot-can-gateway}"
BASE_DTB=/boot/firmware/dtbs/rockchip/rk3588-lubancat-5.dtb
UENV=/boot/firmware/uEnv/uEnv-lubancat-5.txt
OVERLAY_NAME=mcp2515-spi0-m1-v1-overlay.dtbo
STAGED_OVERLAY="$WORKSPACE/artifacts/mcp2515-spi0-m1-overlay.dtbo"
CHECK_DTB="$WORKSPACE/artifacts/rk3588-lubancat-5-mcp2515-full-boot-test.dtb"

[[ -r "$BASE_DTB" && -r "$UENV" && -r "$STAGED_OVERLAY" ]] || {
  echo 'Base DTB, uEnv, or staged MCP2515 overlay is missing.' >&2
  exit 2
}

ACTIVE_OVERLAYS=()
MCP_ENTRY_COUNT=0
while IFS= read -r overlay_path; do
  [[ -n "$overlay_path" ]] || continue
  if [[ "$overlay_path" == "/dtb/overlay/$OVERLAY_NAME" ]]; then
    ACTIVE_OVERLAYS+=("$STAGED_OVERLAY")
    MCP_ENTRY_COUNT=$((MCP_ENTRY_COUNT + 1))
  else
    overlay_file="/boot/firmware$overlay_path"
    [[ -r "$overlay_file" ]] || {
      printf 'Active uEnv overlay is missing: %s\n' "$overlay_file" >&2
      exit 3
    }
    ACTIVE_OVERLAYS+=("$overlay_file")
  fi
done < <(sed -nE 's/^[[:space:]]*dtoverlay[[:space:]]*=[[:space:]]*([^[:space:]#]+)[[:space:]]*(#.*)?$/\1/p' "$UENV" | tr -d '\r')

[[ "$MCP_ENTRY_COUNT" == 1 ]] || {
  printf 'Expected exactly one active MCP2515 uEnv entry, found %s.\n' "$MCP_ENTRY_COUNT" >&2
  exit 3
}
(( ${#ACTIVE_OVERLAYS[@]} > 0 ))

fdtoverlay -i "$BASE_DTB" -o "$CHECK_DTB" "${ACTIVE_OVERLAYS[@]}"
[[ "$(fdtget -t s "$CHECK_DTB" /spi@feb00000 status)" == okay ]]
[[ "$(fdtget -t s "$CHECK_DTB" /spi@feb00000/mcp2515@0 compatible)" == microchip,mcp2515 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 spi-max-frequency)" == 1e8480 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /mcp2515-oscillator clock-frequency)" == 7a1200 ]]
[[ "$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 interrupts)" == 'e 2' ]]
GPIO4_PATH="$(fdtget -t s "$CHECK_DTB" /__symbols__ gpio4)"
GPIO4_PHANDLE="$(fdtget -t x "$CHECK_DTB" "$GPIO4_PATH" phandle)"
MCP_IRQ_PARENT="$(fdtget -t x "$CHECK_DTB" /spi@feb00000/mcp2515@0 interrupt-parent)"
[[ "$MCP_IRQ_PARENT" == "$GPIO4_PHANDLE" ]]

printf 'Merged %s active uEnv overlays; SPI0=okay, MCP2515 CS0, GPIO4 IRQ line 14 falling-edge, SPI max=2MHz, oscillator=8MHz.\n' "${#ACTIVE_OVERLAYS[@]}"
printf 'Merged DTB: %s\n' "$CHECK_DTB"
