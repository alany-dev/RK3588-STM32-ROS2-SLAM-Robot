#!/usr/bin/env bash
# Versioned board installation for robot_webrtc + robot_calibration.
#
# Layout (root mode):
#   /opt/robot_webrtc/releases/<version>/{install,bin,deploy,models,release.json}
#   /opt/robot_webrtc/current -> releases/<version>
#   /opt/robot_webrtc/previous -> releases/<old version>
#   /var/lib/robot_webrtc/{calibration,maps,config}   (persistent, never deleted)
#
# User mode (--user) installs user systemd units and keeps the same layout under
# $HOME/.local/share/robot_webrtc with data in $HOME/.local/share/robot_webrtc-data
# unless --root/--data-dir are given.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT=""
DATA_DIR=""
SOURCE_WORKSPACE="${ROBOT_BOARD_WORKSPACE:-/home/cat/work/robot-webrtc}"
VERSION=""
MODELS_DIR=""
USER_MODE=0
NO_SYSTEMD=0
NO_RESTART=0
NO_ENABLE=0
FORCE=0

usage() {
  sed -n '2,17p' "$0" | sed 's/^# \{0,1\}//'
  cat <<'EOF'
Options:
  --version VERSION          release name (default UTC timestamp)
  --source-workspace DIR     colcon workspace with install/ (default /home/cat/work/robot-webrtc)
  --root DIR                 release root (default /opt/robot_webrtc, --user: ~/.local/share/robot_webrtc)
  --data-dir DIR             persistent data dir (default /var/lib/robot_webrtc)
  --models-dir DIR           model directory to install into releases/<v>/models
  --user                     install user systemd units (systemctl --user)
  --no-systemd               do not install units or reload systemd
  --no-restart               install files/symlink only; do not restart services
  --no-enable                do not enable units
  --force                    replace an existing release directory
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --version) VERSION="$2"; shift 2 ;;
    --source-workspace) SOURCE_WORKSPACE="$2"; shift 2 ;;
    --root) ROOT="$2"; shift 2 ;;
    --data-dir) DATA_DIR="$2"; shift 2 ;;
    --models-dir) MODELS_DIR="$2"; shift 2 ;;
    --user) USER_MODE=1; shift ;;
    --no-systemd) NO_SYSTEMD=1; shift ;;
    --no-restart) NO_RESTART=1; shift ;;
    --no-enable) NO_ENABLE=1; shift ;;
    --force) FORCE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ "$USER_MODE" -eq 1 ]]; then
  ROOT="${ROOT:-${ROBOT_WEBRTC_ROOT:-$HOME/.local/share/robot_webrtc}}"
  DATA_DIR="${DATA_DIR:-${ROBOT_WEBRTC_DATA_DIR:-$HOME/.local/share/robot_webrtc-data}}"
else
  ROOT="${ROOT:-${ROBOT_WEBRTC_ROOT:-/opt/robot_webrtc}}"
  DATA_DIR="${DATA_DIR:-${ROBOT_WEBRTC_DATA_DIR:-/var/lib/robot_webrtc}}"
fi
if [[ -z "$VERSION" ]]; then
  VERSION="$(date -u +%Y%m%dT%H%M%SZ)"
fi
if [[ ! "$VERSION" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "invalid version: $VERSION" >&2
  exit 2
fi
if [[ ! -f "$SOURCE_WORKSPACE/install/setup.bash" ]]; then
  echo "source workspace has no install/setup.bash: $SOURCE_WORKSPACE" >&2
  exit 3
fi
if [[ -z "$MODELS_DIR" ]]; then
  if [[ -d "$SOURCE_WORKSPACE/models" ]]; then
    MODELS_DIR="$SOURCE_WORKSPACE/models"
  elif [[ -d "$SOURCE_WORKSPACE/tools/npu/yolo26/models" ]]; then
    MODELS_DIR="$SOURCE_WORKSPACE/tools/npu/yolo26/models"
  fi
fi

RELEASES_DIR="$ROOT/releases"
RELEASE_DIR="$RELEASES_DIR/$VERSION"
CURRENT_LINK="$ROOT/current"
PREVIOUS_LINK="$ROOT/previous"
if [[ -e "$RELEASE_DIR" ]]; then
  if [[ "$FORCE" -ne 1 ]]; then
    echo "release already exists: $RELEASE_DIR (use --force to replace)" >&2
    exit 4
  fi
  rm -rf -- "$RELEASE_DIR"
fi

mkdir -p "$RELEASE_DIR/bin" "$RELEASE_DIR/deploy" "$RELEASE_DIR/models"
cp -a "$SOURCE_WORKSPACE/install" "$RELEASE_DIR/install"
cp -a "$SCRIPT_DIR" "$RELEASE_DIR/deploy/board"
install -m 0755 "$SCRIPT_DIR/run_av.sh" "$SCRIPT_DIR/run_data.sh" \
  "$SCRIPT_DIR/check_ffmpeg_libx264.sh" "$RELEASE_DIR/bin/"
if [[ -n "$MODELS_DIR" && -d "$MODELS_DIR" ]]; then
  cp -a "$MODELS_DIR"/. "$RELEASE_DIR/models/"
fi

# Persistent data: created if missing, never removed by install/rollback.
mkdir -p "$DATA_DIR/calibration" "$DATA_DIR/maps" "$DATA_DIR/config"
cat > "$RELEASE_DIR/release.json" <<EOF
{
  "version": "$VERSION",
  "installed_at": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "source_workspace": "$SOURCE_WORKSPACE",
  "root": "$ROOT",
  "data_dir": "$DATA_DIR",
  "models_dir": "$MODELS_DIR",
  "packages": ["robot_webrtc", "robot_calibration", "robot_bringup", "robot_can_gateway", "robot_description", "robot_sim", "robot_ydlidar"]
}
EOF

# Preserve the old release pointer so rollback --previous works.
if [[ -L "$CURRENT_LINK" ]]; then
  old_target="$(readlink -f "$CURRENT_LINK" || true)"
  if [[ -n "$old_target" && "$old_target" != "$RELEASE_DIR" && -d "$old_target" ]]; then
    ln -sfn "$old_target" "$PREVIOUS_LINK"
  fi
fi
ln -sfn "$RELEASE_DIR" "$CURRENT_LINK.tmp.$$"
mv -Tf "$CURRENT_LINK.tmp.$$" "$CURRENT_LINK"

install_units() {
  local unit_src="$RELEASE_DIR/deploy/board"
  local env_dir
  if [[ "$USER_MODE" -eq 1 ]]; then
    local unit_dir="$HOME/.config/systemd/user"
    mkdir -p "$unit_dir"
    env_dir="$HOME/.config/robot_webrtc"
    mkdir -p "$env_dir"
    if [[ ! -f "$env_dir/robot_webrtc.env" ]]; then
      printf 'ROBOT_ID=robot\nROBOT_WEBRTC_DATA_DIR=%s\n' "$DATA_DIR" > "$env_dir/robot_webrtc.env"
      chmod 600 "$env_dir/robot_webrtc.env"
    fi
    for name in robot_webrtc_data.service robot_webrtc_av.service; do
      sed -e '/^User=/d' -e '/^Group=/d' -e '/^SupplementaryGroups=/d' \
        -e 's/^WantedBy=multi-user.target$/WantedBy=default.target/' \
        -e "s#/opt/robot_webrtc#$ROOT#g" \
        -e "s#/etc/robot_webrtc/robot_webrtc.env#$env_dir/robot_webrtc.env#g" \
        "$unit_src/$name" > "$unit_dir/$name"
    done
    systemctl --user daemon-reload
    if [[ "$NO_ENABLE" -ne 1 ]]; then
      systemctl --user enable robot_webrtc_data.service robot_webrtc_av.service >/dev/null
    fi
    if [[ "$NO_RESTART" -ne 1 ]]; then
      systemctl --user restart robot_webrtc_data.service robot_webrtc_av.service
    fi
  else
    env_dir="/etc/robot_webrtc"
    mkdir -p "$env_dir"
    if [[ ! -f "$env_dir/robot_webrtc.env" ]]; then
      printf 'ROBOT_ID=robot\nROBOT_WEBRTC_DATA_DIR=%s\n' "$DATA_DIR" > "$env_dir/robot_webrtc.env"
      chmod 600 "$env_dir/robot_webrtc.env"
    fi
    for name in robot_webrtc_data.service robot_webrtc_av.service; do
      sed -e "s#/opt/robot_webrtc#$ROOT#g" \
        -e "s#/etc/robot_webrtc/robot_webrtc.env#$env_dir/robot_webrtc.env#g" \
        "$unit_src/$name" > "/etc/systemd/system/$name"
    done
    if [[ -f "$unit_src/robot_webrtc_rkaiq.sudoers" && -d /etc/sudoers.d ]]; then
      install -m 0440 "$unit_src/robot_webrtc_rkaiq.sudoers" /etc/sudoers.d/robot_webrtc_rkaiq
    fi
    if [[ -d "$unit_src/udev" ]]; then
      for rule in "$unit_src"/udev/*.rules; do
        [[ -f "$rule" ]] || continue
        install -m 0644 "$rule" "/etc/udev/rules.d/$(basename "$rule")"
      done
      if [[ -f "$unit_src/udev/robot-camera-imu-direct.conf" ]]; then
        install -m 0644 "$unit_src/udev/robot-camera-imu-direct.conf" \
          /etc/modprobe.d/robot-camera-imu-direct.conf
      fi
      if [[ -f "$unit_src/udev/robot-imu-direct-prepare" ]]; then
        install -m 0755 "$unit_src/udev/robot-imu-direct-prepare" \
          /usr/local/sbin/robot-imu-direct-prepare
      fi
      if [[ -f "$unit_src/udev/robot-imu-direct-prepare.service" ]]; then
        install -m 0644 "$unit_src/udev/robot-imu-direct-prepare.service" \
          /etc/systemd/system/robot-imu-direct-prepare.service
        systemctl daemon-reload
        systemctl enable robot-imu-direct-prepare.service >/dev/null
        systemctl start robot-imu-direct-prepare.service || true
      fi
      if command -v udevadm >/dev/null 2>&1; then
        udevadm control --reload-rules || true
      fi
    fi
    systemctl daemon-reload
    if [[ "$NO_ENABLE" -ne 1 ]]; then
      systemctl enable robot_webrtc_data.service robot_webrtc_av.service >/dev/null
    fi
    if [[ "$NO_RESTART" -ne 1 ]]; then
      systemctl restart robot_webrtc_data.service robot_webrtc_av.service
    fi
  fi
}

if [[ "$NO_SYSTEMD" -ne 1 ]]; then
  install_units
fi

echo "installed release $VERSION at $RELEASE_DIR"
echo "current -> $(readlink -f "$CURRENT_LINK")"
echo "persistent data: $DATA_DIR (calibration, maps, config)"
