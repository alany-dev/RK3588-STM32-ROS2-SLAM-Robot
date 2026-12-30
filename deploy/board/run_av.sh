#!/usr/bin/env bash
set -eo pipefail
CURRENT="${ROBOT_WEBRTC_CURRENT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
source /opt/ros/jazzy/setup.bash
if [[ -f "$CURRENT/install/setup.bash" ]]; then
  source "$CURRENT/install/setup.bash"
fi
for lib_dir in /home/cat/.local/lib /home/cat/local/lib; do
  if [[ -d "$lib_dir" ]]; then
    export LD_LIBRARY_PATH="$lib_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
done
DATA_DIR="${ROBOT_WEBRTC_DATA_DIR:-/var/lib/robot_webrtc}"
CAL_FILE="${ROBOT_WEBRTC_CALIBRATION_FILE:-$DATA_DIR/calibration/calibration.yaml}"
ARGS=(
  use_av:=true
  use_data:=false
  robot_id:="${ROBOT_ID:-robot}"
)
if [[ -f "$CAL_FILE" ]]; then
  ARGS+=(calibration_file:="$CAL_FILE")
fi
if [[ -n "${ROBOT_WEBRTC_SIGNALING_URL:-}" ]]; then
  ARGS+=(signaling_url:="$ROBOT_WEBRTC_SIGNALING_URL")
fi
if [[ -n "${ROBOT_WEBRTC_AV_DEVICE_ID:-}" ]]; then
  ARGS+=(av_device_id:="$ROBOT_WEBRTC_AV_DEVICE_ID")
fi
if [[ -n "${ROBOT_WEBRTC_AV_DEVICE_SECRET:-}" ]]; then
  ARGS+=(av_device_secret:="$ROBOT_WEBRTC_AV_DEVICE_SECRET")
fi
if [[ -n "${ROBOT_WEBRTC_ICE_SERVERS:-}" ]]; then
  ARGS+=(ice_servers:="$ROBOT_WEBRTC_ICE_SERVERS")
fi
exec ros2 launch robot_webrtc robot_webrtc.launch.py "${ARGS[@]}"
