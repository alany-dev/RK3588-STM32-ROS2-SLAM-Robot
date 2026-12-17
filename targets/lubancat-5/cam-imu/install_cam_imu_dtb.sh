#!/usr/bin/env bash
# Statically merge I2C3 + MPU6050 + cam0 IMX415 overlays into the active
# LubanCat-5 DTB (U-Boot does not apply uEnv dtoverlay entries on this board).
# Run on the board; backups the current DTB before replacing it.
#
# Usage: sudo ./install_cam_imu_dtb.sh [--reboot]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
MPU_OVERLAY_SRC="${MPU_OVERLAY_SRC:-$HERE/../overlays/mpu6050-i2c3-overlay.dts}"
TARGET=/boot/firmware/dtbs/rockchip/rk3588-lubancat-5.dtb
VENDOR_OVERLAY_DIR=/boot/firmware/dtb/overlay
I2C3_OVERLAY="$VENDOR_OVERLAY_DIR/rk3588-lubancat-i2c3-m0-overlay.dtbo"
CAM0_OVERLAY="$VENDOR_OVERLAY_DIR/rk3588-lubancat-5-cam0-imx415-1920x1080-60fps-overlay.dtbo"
HEADERS=/usr/src/linux-headers-$(uname -r)/include
WORK="$(mktemp -d /tmp/lubancat-cam-imu.XXXXXX)"
trap 'rm -rf "$WORK"' EXIT

[[ $EUID -eq 0 ]] || { echo 'Run as root (sudo).' >&2; exit 2; }
for f in "$TARGET" "$I2C3_OVERLAY" "$CAM0_OVERLAY" "$MPU_OVERLAY_SRC"; do
  [[ -r "$f" ]] || { echo "missing $f" >&2; exit 2; }
done

cpp -nostdinc -I"$HEADERS" -undef -x assembler-with-cpp "$MPU_OVERLAY_SRC" 2>/dev/null \
  | dtc -@ -I dts -O dtb -o "$WORK/mpu6050-i2c3-overlay.dtbo" - 2>/dev/null
fdtoverlay -i "$TARGET" -o "$WORK/merged.dtb" \
  "$I2C3_OVERLAY" "$CAM0_OVERLAY" "$WORK/mpu6050-i2c3-overlay.dtbo"

[[ "$(fdtget -t s "$WORK/merged.dtb" /i2c@feab0000 status)" == okay ]]
[[ "$(fdtget -t s "$WORK/merged.dtb" /i2c@feab0000/mpu_acc@68 compatible)" == mpu6500_acc ]]
[[ "$(fdtget -t s "$WORK/merged.dtb" /i2c@feab0000/mpu_gyro@68 compatible)" == mpu6500_gyro ]]
[[ "$(fdtget -t s "$WORK/merged.dtb" /i2c@fea90000/dcphy0-imx415@1a status)" == okay ]]

STAMP="$(date +%Y%m%d-%H%M%S)"
BACKUP="/home/cat/work/robot-can-gateway/artifacts/cam-imu/pre-cam-imu-$STAMP"
install -d -m 0755 "$BACKUP"
cp -p "$TARGET" "$BACKUP/rk3588-lubancat-5.dtb"
cmp -s "$TARGET" "$BACKUP/rk3588-lubancat-5.dtb"
install -m 0644 "$WORK/merged.dtb" "$TARGET"
cmp -s "$WORK/merged.dtb" "$TARGET"
sync
echo "backup=$BACKUP"
echo "installed=$TARGET"
if [[ "${1:-}" == "--reboot" ]]; then
  echo 'rebooting...'
  reboot
fi
