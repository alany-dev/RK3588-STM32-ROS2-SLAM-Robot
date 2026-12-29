#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
if [[ -f /opt/robot_webrtc/current/install/setup.bash ]]; then
  source /opt/robot_webrtc/current/install/setup.bash
fi
if [[ -d /home/cat/local/lib ]]; then
  export LD_LIBRARY_PATH="/home/cat/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec ros2 launch robot_webrtc robot_webrtc.launch.py \
  use_av:=true use_data:=false robot_id:="${ROBOT_ID:-robot}"
