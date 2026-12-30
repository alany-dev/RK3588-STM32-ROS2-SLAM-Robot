# robot_calibration

LubanCat-5（IMX415 cam0 + 相机背部 MPU6050）标定工具与版本化标定记录。轻量包：
不拥有运行时硬件，不打开相机/IMU；采集由 `robot_webrtc_av` 的标定/调试模式提供。

完整步骤见 [`docs/hardware/CAMERA-IMU-CALIBRATION.md`](../../../docs/hardware/CAMERA-IMU-CALIBRATION.md)。

## 组件

| 工具 | 用途 |
|---|---|
| `make_checkerboard.py` | 生成 9×6 内角点、25 mm 方格的可打印标定板 |
| `calibrate_camera.py` | 订阅 `/robot_webrtc/av/image_raw` 标定相机内参，输出 `camera_info.yaml` + `camera_calibration.yaml`（含 RMS）；支持 `--from-images` / `--self-test` |
| `calibrate_imu.py` | 订阅 `/robot_webrtc/av/imu_debug` 做静态零偏（`--mode static`）与六面标定（`--mode sixpos`），输出 `imu_calibration.yaml` |
| `calibrate_camera_imu.py` | 从 rosbag2 的 Image+Imu 记录计算 `time_offset_sec`、`axis_rotation`、`R_optical_imu`，输出 `camera_imu.yaml`；支持 `--self-test` |
| `build_calibration_record.py` | 合并上述 YAML（或旧版 `eis_calibration_record.json` 基线）为版本化 `calibration.yaml`（schema `robot-calibration-v1`） |
| `show_calibration.py` | 打印标定版本、是否完整与缺失字段 |
| `install_imu_direct.sh` | root 安装直读 I2C 资产（udev 规则、modprobe 黑名单、`robot-imu-direct-prepare` oneshot 服务）；对应文件也在 `config/` 与 `deploy/board/udev/` |

## 标定数据流

1. 停止运行时 AV 服务（标定模式与运行时共用同一个 `robot_webrtc_av` 进程锁，不能并行）：
   `sudo systemctl stop robot_webrtc_av.service`（或用户态 `systemctl --user stop robot_webrtc_av`）。
2. 启动 AV 标定/调试模式：
   `ros2 launch robot_webrtc calibration.launch.py calibration_file:=/path/to/calibration.yaml`。
   该模式强制关闭编码/感知/音频/WebRTC/EIS，仅按 `image_publish_fps` 发布
   `/robot_webrtc/av/image_raw`、`/robot_webrtc/av/camera_info`，并发布
   `/robot_webrtc/av/imu_debug`（正常运行时绝不发布 IMU 调试话题）。
3. 用本包工具产出 `camera_info.yaml` / `imu_calibration.yaml` / `camera_imu.yaml`，
   再用 `build_calibration_record.py` 合并成 `calibration.yaml`（自动带
   `calibration_version`；也可 `--version` 指定）。
4. 把 `calibration.yaml` 放到持久数据目录（默认
   `/var/lib/robot_webrtc/calibration/calibration.yaml`，用户态可用
   `~/robot-calibration/calibration.yaml`），在 AV 启动参数 `calibration_file`
   或 `eis_calibration_file` 中指向它。标定版本在 AV `/diagnostics` 的
   `calibration.version` / `frame.calibration_version` 与 Data `telemetry-state`
   的 `health.calibration_version` 可见。

## 设备权限与直读 I2C

`config/98-robot-imu-i2c.rules` 给 cat 用户 `/dev/i2c-3` 直读权限（安装到
`/etc/udev/rules.d/` 后 `udevadm control --reload-rules`）。`config/robot-camera-imu-direct.conf`、
`config/robot-imu-direct-prepare`、`config/robot-imu-direct-prepare.service` 与
`scripts/install_imu_direct.sh` 是直读 I2C 的 modules-load/黑名单与 oneshot 解绑服务
（`deploy/board/udev/` 有同一份副本，root 安装脚本会部署）。MPU6050 直读前需确保
Rockchip sensor-framework 驱动未占用（见标定手册前置检查）。旧版 `camera_imu.yaml` 只作为迁移参考保存在 `config/legacy_camera_imu.yaml`。

## 自检

```bash
ros2 run robot_calibration calibrate_camera.py --self-test
ros2 run robot_calibration calibrate_camera_imu.py --self-test
python3 -m pytest test/test_calibration_record.py
```
