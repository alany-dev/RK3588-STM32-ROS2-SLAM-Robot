# 板端 systemd 托管、版本化安装与回滚（票 22 / 23）

两个独立单元：

- `robot_webrtc_data.service`：控制/仲裁/E-stop/遥测；
- `robot_webrtc_av.service`：采集/ISP/EIS/编码/音频/感知/WebRTC（以及标定/调试模式）。

两者都是 `Restart=on-failure`、`RestartSec=2`、60 秒内最多 5 次启动
（`StartLimitIntervalSec=60`、`StartLimitBurst=5`）；AV 通过
`After=robot_webrtc_data.service` 与 `Wants=robot_webrtc_data.service` 在
Data 之后启动，保证端点注册顺序；AV 崩溃不会停止 Data，Data 崩溃由
`systemd` 重启且 AV 继续存活（浏览器经 Data 断连提示 `data_offline`）。

## 版本化目录与持久数据

```text
/opt/robot_webrtc/releases/<version>/install/   # colcon install 结果
/opt/robot_webrtc/releases/<version>/bin/       # run_av.sh/run_data.sh/check_ffmpeg_libx264.sh
/opt/robot_webrtc/releases/<version>/deploy/    # deploy/board 原文（含 unit/udev）
/opt/robot_webrtc/releases/<version>/models/    # yolo26n-seg/depth RKNN 模型
/opt/robot_webrtc/releases/<version>/release.json
/opt/robot_webrtc/current  -> releases/<version>
/opt/robot_webrtc/previous -> releases/<old version>
/var/lib/robot_webrtc/calibration/              # 持久数据：标定 YAML（不随回滚删除）
/var/lib/robot_webrtc/maps/                     # 持久数据：地图（不随回滚删除）
/var/lib/robot_webrtc/config/                   # 持久数据：部署配置
```

- 升级：构建新版本 → `deploy/board/install_release.sh --version <v2>` → 脚本创建新
  release 目录、保留 `previous`、原子切换 `current` 软链、安装/重载 systemd 并重启服务。
- 回滚：`deploy/board/rollback_release.sh --previous`（或 `--to <v1>`）→ 只切换
  `current` 并重启服务；`calibration/`、`maps/`、`config/` 不会被删除或改写。
  `--list` 可查看已安装版本与 current/previous 指向。
- 标定文件默认路径 `/var/lib/robot_webrtc/calibration/calibration.yaml`：存在时
  `run_av.sh` 自动传 `calibration_file:=...`；可用 `ROBOT_WEBRTC_CALIBRATION_FILE`
  覆盖，`ROBOT_WEBRTC_DATA_DIR` 改持久数据根。
- 模型安装：`install_release.sh` 把 `tools/npu/yolo26/models/*.rknn` 复制到
  `releases/<version>/models/`，默认参数指向 `/opt/robot_webrtc/current/models/`，
  回滚时模型随版本一起切换。
- 安装脚本默认运行 root 系统级单元；`--user` 安装用户态 `systemctl --user` 单元
  （用于无 root 的板端验证，路径/环境文件自动重写）；`--no-systemd` / `--no-restart`
  可只做文件安装与软链切换。

## 安装与启停（板端 root）

```bash
# 1) 在工作区构建全部 7 个包（同步用 bash tools/sync_code_to_board.sh --sync-only）
cd /home/cat/work/robot-webrtc
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select robot_webrtc robot_calibration robot_bringup \
  robot_can_gateway robot_description robot_sim robot_ydlidar

# 2) 版本化安装 + systemd（自动安装 udev 规则与 rkaiq sudoers，重启服务）
sudo deploy/board/install_release.sh --version v1 \
  --source-workspace /home/cat/work/robot-webrtc

# 3) 启停/状态/重启
systemctl status robot_webrtc_data robot_webrtc_av
systemctl restart robot_webrtc_av          # 只重启 AV，Data 不中断
systemctl stop robot_webrtc_data           # 控制链接断开；AV 继续推流

# 4) 升级 v2 并回滚到 v1（持久数据保留）
sudo deploy/board/install_release.sh --version v2
sudo deploy/board/rollback_release.sh --previous
deploy/board/rollback_release.sh --list
```

无 root 的板端验证（用户态 systemd + 独立目录）：

```bash
deploy/board/install_release.sh --user --version v1 \
  --root /tmp/robot_webrtc_test --data-dir /tmp/robot_webrtc_data
deploy/board/rollback_release.sh --user --previous \
  --root /tmp/robot_webrtc_test --data-dir /tmp/robot_webrtc_data
```

## 部署校验

AV 单元的 `ExecStartPre` 和安装脚本都运行 `check_ffmpeg_libx264.sh`：
默认优先使用 `/home/cat/local/bin/ffmpeg`，否则找 `PATH` 里的 `ffmpeg`；
执行 `ffmpeg -encoders` 必须包含 `libx264`，并且 `libavcodec.so.60` 必须
带 `libx264` 支持。任一缺失即打印 `deployment error` 并以非零退出，系统不允许
启动 AV 节点。可通过 `ROBOT_WEBRTC_FFMPEG` 指定其他带 libx264 的 FFmpeg。

## 设备权限与标定

- `udev/98-robot-imu-i2c.rules`：`/dev/i2c-3` 归 `cat` 组 0660（MPU6050 直读）；
  安装脚本在 root 模式安装到 `/etc/udev/rules.d/` 并重载 udev。规则副本也随
  `robot_calibration/config/98-robot-imu-i2c.rules` 提供。
- `udev/robot-camera-imu-direct.conf`、`udev/robot-imu-direct-prepare` 与
  `udev/robot-imu-direct-prepare.service`：直读 I2C 的 modprobe 黑名单与 oneshot 解绑服务；
  root 安装脚本会装入 `/etc/modprobe.d/`、`/usr/local/sbin/`、`/etc/systemd/system/`
  并启用该服务（`robot_calibration/config/` 有同一份副本）。用户态 `--user` 安装只写
  `~/.config/systemd/user/*.service`（`WantedBy=default.target`），不触碰系统目录。
- `robot_webrtc_rkaiq.sudoers`：允许 AV 服务重启 `rkaiq_3A.service`（票 22 兜底）。
- 标定/调试模式先停 `robot_webrtc_av.service`（AV 节点持独占设备锁，运行时与标定
  不会同时打开相机/IMU），步骤见 `docs/hardware/CAMERA-IMU-CALIBRATION.md`。

## 密钥与安全（环境注入）

仓库和部署文件不包含真实密钥/证书/私钥。`run_av.sh` / `run_data.sh` 从部署环境文件
（`/etc/robot_webrtc/robot_webrtc.env` 或 `~/.config/robot_webrtc/robot_webrtc.env`，
root 模式 0600，不入库）读取非敏感项与部署注入项：

| 变量 | 用途 |
|---|---|
| `ROBOT_ID` | 信令 `robot_id`（默认 `robot`） |
| `ROBOT_WEBRTC_SIGNALING_URL` | 如 `ws://host:8000/ws` / `wss://.../ws`；空则不连信令 |
| `ROBOT_WEBRTC_AV_DEVICE_ID` / `ROBOT_WEBRTC_AV_DEVICE_SECRET` | AV 端点设备凭据（部署注入） |
| `ROBOT_WEBRTC_DATA_DEVICE_ID` / `ROBOT_WEBRTC_DATA_DEVICE_SECRET` | Data 端点设备凭据（部署注入） |
| `ROBOT_WEBRTC_JWT_SECRET` | 与 VPS `SIGNALING_JWT_SECRET` 一致的会话校验密钥（部署注入） |
| `ROBOT_WEBRTC_ICE_SERVERS` | 可选 ICE/TURN URI 列表（TURN 短期凭据由信令 `ready` 下发） |
| `ROBOT_WEBRTC_DATA_DIR` | 持久数据根（默认 `/var/lib/robot_webrtc`） |
| `ROBOT_WEBRTC_CALIBRATION_FILE` | 标定 YAML 路径（默认 `$ROBOT_WEBRTC_DATA_DIR/calibration/calibration.yaml`） |

信令/TURN 的服务端密钥只在 VPS 部署 `.env` 注入（见 `deploy/vps/README.md`）。

## 故障验证

杀进程触发自动重启（例如 `sudo systemctl kill -s SIGABRT robot_webrtc_data`）
必须由 systemd 在 2 秒后拉起；手动 `systemctl stop` 不触发重启。部署验收脚本
在 `tools/webrtc/ticket22/systemd_check.sh`（静态 + `--live` root；无 root 时可用
`--user-live` 在用户态 systemd 上验证启停/自动重启/Data 先于 AV 语义）；票 23 的
退场/回滚执行记录在 `tools/webrtc/ticket23/results/`。
