#!/usr/bin/env bash
# Synchronize only the ROS 2 CAN gateway package and MCP overlay sources,
# build on LubanCat-5, run the protocol test, and validate the overlay merge.
set -eo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD_HOST="${ROBOT_BOARD_HOST:-192.168.188.6}"
BOARD_USER="${ROBOT_BOARD_USER:-cat}"
BOARD_KEY="${ROBOT_BOARD_KEY:-$HOME/.ssh/robot_can_gateway_lubancat_ed25519}"
REMOTE_ROOT="${ROBOT_BOARD_WORKSPACE:-/home/${BOARD_USER}/work/robot-can-gateway}"
REMOTE_ARTIFACTS="$REMOTE_ROOT/artifacts"
MARKER='.dsh-robot-can-gateway-workspace'

[[ -r "$BOARD_KEY" ]] || { printf 'SSH key is not readable: %s\n' "$BOARD_KEY" >&2; exit 2; }
[[ -d "$ROOT_DIR/app/src/robot_can_gateway" ]] || { printf 'Gateway package not found under %s\n' "$ROOT_DIR" >&2; exit 2; }
[[ -f "$ROOT_DIR/targets/lubancat-5/overlays/mcp2515-spi0-m1-overlay.dts" ]] || { echo 'MCP2515 overlay source is missing' >&2; exit 2; }

SSH=(ssh -i "$BOARD_KEY" -o BatchMode=yes -o ConnectTimeout=8 -o ServerAliveInterval=20)
REMOTE="$BOARD_USER@$BOARD_HOST"
"${SSH[@]}" "$REMOTE" "set -e; root='$REMOTE_ROOT'; marker=\"\$root/$MARKER\"; if [ ! -e \"\$root\" ]; then mkdir -p \"\$root/src/robot_can_gateway\" \"\$root/targets/lubancat-5/overlays\" \"\$root/artifacts\"; printf '%s\\n' 'robot_can_gateway sync workspace v1' > \"\$marker\"; elif [ ! -f \"\$marker\" ] || [ \"\$(cat \"\$marker\")\" != 'robot_can_gateway sync workspace v1' ]; then echo 'Refusing to use existing unmarked workspace: ' \"\$root\" >&2; exit 3; else mkdir -p \"\$root/artifacts\"; fi"

rsync -a --delete -e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8" \
  "$ROOT_DIR/app/src/robot_can_gateway/" "$REMOTE:$REMOTE_ROOT/src/robot_can_gateway/"
rsync -a --delete -e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8" \
  "$ROOT_DIR/targets/lubancat-5/overlays/" "$REMOTE:$REMOTE_ROOT/targets/lubancat-5/overlays/"
for script in install_mcp2515_overlay.sh rollback_mcp2515_overlay.sh validate_mcp2515_overlays.sh; do
  rsync -a -e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8" \
    "$ROOT_DIR/tools/$script" "$REMOTE:$REMOTE_ROOT/$script"
done
rsync -a -e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8" \
  "$ROOT_DIR/tools/sudoers/robot-can0" "$REMOTE:$REMOTE_ROOT/robot-can0.sudoers"
rsync -a -e "ssh -i $BOARD_KEY -o BatchMode=yes -o ConnectTimeout=8" \
  "$ROOT_DIR/tools/robot_calibration.py" "$REMOTE:$REMOTE_ROOT/robot_calibration.py"

"${SSH[@]}" "$REMOTE" "cd '$REMOTE_ROOT' && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-up-to robot_can_gateway && ctest --test-dir '$REMOTE_ROOT/build/robot_can_gateway' -R '^can_protocol$' --output-on-failure && dtc -@ -I dts -O dtb -o '$REMOTE_ARTIFACTS/mcp2515-spi0-m1-overlay.dtbo' '$REMOTE_ROOT/targets/lubancat-5/overlays/mcp2515-spi0-m1-overlay.dts' && bash '$REMOTE_ROOT/validate_mcp2515_overlays.sh' && visudo -c -f '$REMOTE_ROOT/robot-can0.sudoers'"
printf '\nBuilt robot_can_gateway, passed can_protocol, and merged every active uEnv overlay with the MCP overlay on %s (%s).\n' "$REMOTE" "$REMOTE_ROOT"
