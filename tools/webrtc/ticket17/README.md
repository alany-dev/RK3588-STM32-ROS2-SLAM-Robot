# 票 17 控制台地图 / 遥测 / 感知渲染验收

`console_acceptance.py` 是板端浏览器验收驱动（Python 3 + `websockets` + Chromium DevTools Protocol）。
它在真实 Chromium 中打开控制台，连接真实 `robot_webrtc_data` 的 `telemetry-state` / `telemetry-map` 流，
并用 `fake_telemetry_env.py` 从 ROS 侧发布全局地图（PNG）、局部代价地图（raw_u8）、位姿、路径、目标、轮廓和电池；
随后通过仅 `?debug=1` 暴露的调试钩子注入 `av-perception` schema v1 二进制夹具，验证匹配采集帧叠加、
TTL、2/8 px 门控、地图版本替换、重连快照和角色/令牌撤销。

## 运行（板端 + VM）

0. **VMware 仓库根目录同步代码到板端**（VMware 与 RK3588 组网，统一走同步脚本，不要逐文件上传）：
   ```bash
   bash tools/sync_code_to_board.sh --sync-only
   ```
   同步脚本把 `app/src/robot_webrtc/`、`web/`、`tools/webrtc/` 放到板端
   `/home/cat/work/robot-webrtc/`；下文板端命令均在该工作区内执行（本票不改 C++ 时用 `--sync-only`，
   需要重建时去掉该选项）。验收脚本与共享 CDP 辅助（`tools/webrtc/common/cdp_console.py`）由同步脚本
   一并带到板端，不再手工拷贝 `/tmp`。
1. VM 启动信令/静态 Web 容器（`deploy/vps/signaling` 镜像 + Caddy HTTPS 反代），静态根指向仓库 `web/`，
   `SIGNALING_ALLOWED_ORIGINS` 包含 `https://192.168.188.5:18443`；设备节点用 `ws://192.168.188.5:18000/ws`。
   共享夹具支持 `--no-goal-pose` 关闭 `/goal_pose` 回显、`--map-to-odom=x,y,yaw` 设置静态 map→odom（票 18 使用）；默认仍发布 `/goal_pose` 且 map→odom 为单位变换。
2. 板端启动 `fake_telemetry_env.py`（`/map`、`/local_costmap/costmap`、`/odom`、`/plan`、
   `/local_costmap/published_footprint`、`/goal_pose`、`/battery_state` 和静态 TF `map→odom`）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket17/fake_telemetry_env.py
   ```
3. 板端启动 `robot_webrtc_data`（`jwt_secret` 与信令一致、`nav2_actions_enabled:=false`）和
   `robot_webrtc_av`（`capture_enabled:=false encode_enabled:=false audio_enabled:=true`，
   当前板端无相机/编码器）；启动 headless Chromium（`--remote-debugging-port=9222 --use-fake-ui-for-media-stream
   --use-fake-device-for-media-stream --ignore-certificate-errors --autoplay-policy=no-user-gesture-required`）。
4. 用 admin 引导码运行（板端同步后的路径；`common/` 与 `ticket17/` 保持同级即可解析共享模块）：
   ```bash
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket17/console_acceptance.py \
     --cdp=http://127.0.0.1:9222 --base=https://192.168.188.5:18443 \
     --admin_code=<引导码> --out=/tmp/t17-console-acceptance.json
   ```

注入的 perception 夹具使用 `window.__robotConsole.feedFrameMeta` / `feedPerception` / `setPerceptionMode`
（仅 URL 带 `debug` 时存在），地图与遥测链路本身使用真实机器人节点，不经过调试注入。

## 2026-12-26 板端实测结果

证据：[`results/console_acceptance_board.json`](results/console_acceptance_board.json)。

- 环境：Embedfire LubanCat-5（RK3588，8 核），Ubuntu 24.04.5，内核 6.1.172，
  Chromium 151.0.7922.169 headless；浏览器与 Data/AV 节点同机（host candidates），信令经 VM LAN。
- 地图（真实 Data 节点 `telemetry-map`，由 `fake_telemetry_env.py` 的 ROS 话题驱动）：
  全局占用地图 100×80 @0.05 m/格 PNG（v1）与局部代价地图 60×60 @0.05 m/格 raw_u8
  （验收期间版本 657→658 持续替换）均被分块重组并解码，`maps.stats` 为 accepted=5 / complete=5 /
  stale=0 / rejected=0 / decodeErrors=0；全局地图 Canvas 132,577 个亮像素，局部代价地图 30,596 个彩色像素；
  位姿/轮廓/路径/目标/感知 3D 目标叠加由 `map-renderer.js` 不变量与板端 Canvas 像素共同覆盖。
- 遥测面板：板端 DOM 中 pose/nav/health/services/latency/telemetry 文本与 `telemetry-state` 一致
  （`帧 map | x 0.57 y 0.33 ...`、`accepted | goal — | source rviz | waypoints 1 | index 0 | path 5 点`、
  `CPU 15.7% NPU 0% 内存 1069/7915 MB ...`、`services: av=degraded data=ok rkaiq=disabled ...`）；
  health 只在 1 Hz tick 内嵌，控制台保留最近一次 health，10 Hz tick 期间不闪烁；
  `degraded_reason=av=degraded`（验收时 AV capture 关闭）显示为降级横幅与状态行，角色徽标和 E-stop 横幅常驻。
- 感知夹具（`av-perception` schema v1，与票 20 的 `av_perception_codec` 对齐）：
  匹配采集帧模式默认绘制 2D 框 + image-space RLE mask + uint16 mm 深度（`drawable=true, matched=true,
  drawMasks=true, drawDepth=true`，OSD 亮像素从关闭叠加时的 6,459 增至 29,340）；
  超过 TTL 300 ms 后 `expired=true, drawable=false, reason=expired`；
  实时门控模式在 z=10 m（残差 5 px）`gate=warn` 可画，在 z=5 m（残差 10 px）`reason=residual` 不画；
  τ=0.5 s 衰减、1.0 s 停止预测、无速度/遮挡/出视场/lost/无位姿/无标定不画由 `web/perception.test.mjs` 11 项单测覆盖；
  无位姿/无标定/无 EIS/标定版本不一致时按票 11 §6 退回匹配采集帧 2D 并报 degraded；最近邻帧回退的 RTP 不确定度
  会进入 live 残差（`web/frame-meta-buffer.js` 与 perception 单测覆盖）。
- 重连快照：通过 `rebuildData` 触发新 PeerConnection 后，Data 会话重新认证并重发遥测与地图分块
  （assembler complete 6→7，全局 v1 / 局部 v664 均重新解码，Canvas 重新绘制，telemetry seq 恢复）。
- 角色/令牌撤销：admin 把 operator 角色改为 viewer 后，operator 页面立即隐藏控制按钮/语音上行（`controlHidden=true,
  `audioUplinkHidden=true`）、显示 `viewer 只读` 与 `当前角色只读`，绕过 UI 的 `rawRequest('estop_request')`
  被 Data 节点回 `forbidden` 且 `estop_latched=false`；admin 踢出该会话后页面立即回到登录层并显示
  `当前角色无权限 (kicked by admin)`。
- 主机单测：`node --test web/*.test.mjs` **61/61 通过**（新增 `map-snapshot` 6、`perception` 11、
  `map-renderer` 7、`telemetry-view` 6、`frame-meta-buffer` 最近邻回退 1 项）；两页（admin/operator）`console_errors_total = 0`。

## 边界（如实记录）

- `av-perception` 的发送端由票 20 在 AV 节点实现（当前 main 的 AV 节点会关闭浏览器新建的 `av-perception` 通道，
  控制台因此显示“通道未连接”）；本票按已定稿契约与票 20 的 schema v1 二进制格式实现解析/渲染，
  用夹具完成验证，真实感知帧经 DataChannel 的端到端联调待在票 20 合入后复跑。
- 板端无相机/编码器：视频轨已协商并挂到 `<video>`，但没有真实 H.264 帧解码；OSD 感知叠加是在真实
  Chromium Canvas 上验证（底板无视频内容），真实视频帧叠加沿用票 04/16 的视频播放证据。
- 全局/局部地图由 `fake_telemetry_env.py` 的 ROS 话题驱动（非真实 SLAM/Nav2 地图），但编码、32 KB 分块、
  WebRTC `telemetry-map` 传输与浏览器重组解码走真实 `robot_webrtc_data`。
- 验收中 `degraded_reason=av=degraded` 来自板端 AV `capture_enabled=false` 的诊断，不是故障注入；
  真实部署无相机时也应显示降级。
- 感知夹具的时间戳取控制台 `av-control` 时钟偏移估算的机器人当前单调时间；真实板端 `av-control` 时钟偏移
  在验收时已收敛（ping/pong 样本有效）。
- 本票不包含地图点击/目标点/巡航点发送与取消交互（票 18），目标点面板仅为只读状态回显与票 18 占位。
