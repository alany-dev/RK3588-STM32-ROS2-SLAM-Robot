# 板端 systemd 托管与部署校验（票 22）

两个独立单元：

- `robot_webrtc_data.service`：控制/仲裁/E-stop/遥测；
- `robot_webrtc_av.service`：采集/ISP/EIS/编码/音频/感知/WebRTC。

两者都是 `Restart=on-failure`、`RestartSec=2`、60 秒内最多 5 次启动
（`StartLimitIntervalSec=60`、`StartLimitBurst=5`）；AV 通过
`After=robot_webrtc_data.service` 与 `Wants=robot_webrtc_data.service` 在
Data 之后启动，保证端点注册顺序；AV 崩溃不会停止 Data，Data 崩溃由
`systemd` 重启且 AV 继续存活（浏览器经 Data 断连提示 `data_offline`）。

## 发布目录与回滚

产物安装在带版本号的目录，`current` 指向当前版本：

```text
/opt/robot_webrtc/releases/<version>/install/   # colcon install 结果
/opt/robot_webrtc/releases/<version>/bin/       # run_av.sh/run_data.sh/check_ffmpeg_libx264.sh
/opt/robot_webrtc/releases/<version>/deploy/    # deploy/board 原文
/opt/robot_webrtc/current -> releases/<version>
```

回滚只需把 `current` 指回旧版本并 `systemctl restart robot_webrtc_data
robot_webrtc_av`。

## 部署校验

AV 单元的 `ExecStartPre` 和安装脚本都运行 `check_ffmpeg_libx264.sh`：
默认优先使用 `/home/cat/local/bin/ffmpeg`，否则找 `PATH` 里的 `ffmpeg`；
执行 `ffmpeg -encoders` 必须包含 `libx264`，并且 `libavcodec.so.60` 必须
带 `libx264` 支持。任一缺失即打印 `deployment error` 并以非零退出，系统不允许
启动 AV 节点。可通过 `ROBOT_WEBRTC_FFMPEG` 指定其他带 libx264 的 FFmpeg。

## 安装（需要板端 root）

```bash
sudo install -d -m 0755 /opt/robot_webrtc/releases/<version>
sudo cp -a deploy/board /opt/robot_webrtc/releases/<version>/deploy
sudo install -d /opt/robot_webrtc/releases/<version>/bin
sudo install -m 0755 deploy/board/run_av.sh deploy/board/run_data.sh \
  deploy/board/check_ffmpeg_libx264.sh /opt/robot_webrtc/releases/<version>/bin/
sudo ln -sfn /opt/robot_webrtc/releases/<version> /opt/robot_webrtc/current
/opt/robot_webrtc/current/bin/check_ffmpeg_libx264.sh
sudo install -m 0644 deploy/board/robot_webrtc_data.service \
  deploy/board/robot_webrtc_av.service /etc/systemd/system/
sudo install -d -m 0755 /etc/robot_webrtc
printf 'ROBOT_ID=robot\n' | sudo tee /etc/robot_webrtc/robot_webrtc.env >/dev/null
sudo install -m 0440 deploy/board/robot_webrtc_rkaiq.sudoers \
  /etc/sudoers.d/robot_webrtc_rkaiq
sudo systemctl daemon-reload
sudo systemctl enable --now robot_webrtc_data.service robot_webrtc_av.service
```

## 启停与故障验证

```bash
systemctl status robot_webrtc_data robot_webrtc_av
systemctl restart robot_webrtc_av          # 只重启 AV，Data 不中断
systemctl stop robot_webrtc_data           # 控制链接断开；AV 继续推流
systemctl show robot_webrtc_av -p After -p Wants -p Restart -p RestartSec
```

杀进程触发自动重启（例如 `sudo systemctl kill -s SIGABRT robot_webrtc_data`）
必须由 systemd 在 2 秒后拉起；手动 `systemctl stop` 不触发重启。部署验收脚本
在 `tools/webrtc/ticket22/systemd_check.sh`（静态 + `--live` root；无 root 时可用
`--user-live` 在用户态 systemd 上验证启停/自动重启/Data 先于 AV 语义）。
