#!/usr/bin/env bash
# Install camera-back MPU6050 direct I2C access on LubanCat-5 (ticket 02).
# - udev rule: /dev/i2c-3 root:cat 0660
# - oneshot service: unbind Rockchip sensor-framework clients at I2C3 0x68
# - modprobe blacklist: keep the drivers from auto-loading/binding on boot
# The Rockchip mpu6500_* drivers keep the device in raw 0x68 mode; userspace
# (robot_webrtc AV) now configures FSR/DLPF/SMPLRT_DIV directly over I2C.
# Usage: sudo ./install_imu_direct.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
[[ $EUID -eq 0 ]] || { echo 'Run as root (sudo).' >&2; exit 2; }

install -m 0644 "$HERE/98-robot-imu-i2c.rules" /etc/udev/rules.d/98-robot-imu-i2c.rules
install -m 0755 "$HERE/robot-imu-direct-prepare" /usr/local/sbin/robot-imu-direct-prepare
install -m 0644 "$HERE/robot-imu-direct-prepare.service" /etc/systemd/system/robot-imu-direct-prepare.service
install -m 0644 "$HERE/robot-camera-imu-direct.conf" /etc/modprobe.d/robot-camera-imu-direct.conf

# Keep the old Rockchip-driver module load from racing the direct-access path.
if [ -e /etc/modules-load.d/robot-camera-imu.conf ]; then
  mv /etc/modules-load.d/robot-camera-imu.conf /etc/modules-load.d/robot-camera-imu.conf.disabled
fi

systemctl daemon-reload
systemctl enable robot-imu-direct-prepare.service
systemctl start robot-imu-direct-prepare.service
udevadm control --reload-rules
udevadm trigger --subsystem-match=i2c-dev --action=change
udevadm trigger --subsystem-match=i2c --action=change 2>/dev/null || true
update-initramfs -u >/dev/null 2>&1 || true
sleep 0.5

echo 'installed: /etc/udev/rules.d/98-robot-imu-i2c.rules'
echo 'installed: /usr/local/sbin/robot-imu-direct-prepare'
echo 'installed: /etc/systemd/system/robot-imu-direct-prepare.service'
echo 'installed: /etc/modprobe.d/robot-camera-imu-direct.conf'
ls -l /dev/i2c-3
