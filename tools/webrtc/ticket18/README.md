# 票 18 Web 地图目标点/巡航点交互与取消验收

`console_acceptance.py` 是板端浏览器验收驱动（Python 3 + 共享 `websockets` CDP 辅助）。
它在真实 Chromium 中打开控制台，经真实 `control` DataChannel 向 `robot_webrtc_data` 发送
`nav_goal_request`/`nav_cancel_request`，验证地图点选（全局 map 与局部 odom 经 `map_to_odom`）、
草稿增删/排序/清空、单目标/巡航（1 点 / 2–64 点）发送、取消、按钮门控、
`nav_goal_result`/`nav_cancel_result` 配对与 `telemetry-state.nav` 回显、E-stop/viewer/角色撤销。

## 运行（板端 + VM）

0. **VMware 仓库根目录同步代码到板端**（统一走同步脚本）：
   ```bash
   # 只改 web/tools 时
   bash tools/sync_code_to_board.sh --sync-only
   # 本票包含 Data 节点 goal_id 线格式修复，需要重新构建时（新工作区 /home/cat/work/robot-webrtc）
   bash tools/sync_code_to_board.sh
   ```
   构建后板端可追加导航测试：`source /opt/ros/jazzy/setup.bash && source /home/cat/work/robot-webrtc/install/setup.bash && ctest --test-dir /home/cat/work/robot-webrtc/build/robot_webrtc -R 'test_nav_goal' --output-on-failure`。
   本票验收使用重新构建后的 `/home/cat/work/robot-webrtc/install` 二进制。
1. VM 启动信令/静态 Web 容器（与票 17 相同：`t18-signaling` 端口 18000 + `t18-caddy` HTTPS 18443，
   静态根指向本 worktree 的 `web/`，`SIGNALING_ALLOWED_ORIGINS` 含 `https://192.168.188.5:18443`）。
2. 板端启动假 ROS 环境与假 Nav2 action 服务（`navigate_to_pose` / `navigate_through_poses`）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   source /home/cat/work/robot-webrtc/install/setup.bash
   export LD_LIBRARY_PATH=/home/cat/local/lib:/home/cat/work/robot-webrtc/audio-deps/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket17/fake_telemetry_env.py --no-goal-pose --map-to-odom=0.5,-0.3,0.2 &
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket18/fake_nav2_actions.py &
   ```
   `--map-to-odom=0.5,-0.3,0.2` 让假环境发布非单位 `map→odom`（x=0.5, y=-0.3, yaw=0.2）；
   默认仍为单位变换，不改变票 17 夹具默认。`--no-goal-pose` 不发布 `/goal_pose`，让
   `telemetry-state.nav` 从 `idle` 开始。
   随后启动 `robot_webrtc_data`（`nav2_actions_enabled:=true`，否则 `nav_goals_` 不会创建）和
   `robot_webrtc_av`（`capture_enabled:=false encode_enabled:=false audio_enabled:=true`），
   以及 headless Chromium（`--remote-debugging-port=9222 --ignore-certificate-errors --use-fake-ui-for-media-stream --use-fake-device-for-media-stream`）。
3. 用 admin 引导码运行（从同步后的板端路径，共享 CDP 辅助在 `tools/webrtc/common/`）：
   ```bash
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket18/console_acceptance.py \
     --cdp=http://127.0.0.1:9222 --base=https://192.168.188.5:18443 \
     --admin_code=<引导码> --out=/tmp/t18-console-acceptance.json
   ```
   地图点击通过 CDP `Input.dispatchMouseEvent` 命中真实 canvas，点击坐标由 JSON 快照元数据复算
   `computeMapViewport` 得到；DOM 断言前调用 `window.__robotConsole.redraw()` 做确定性渲染。

## 2026-12-26 板端实测结果

证据：[`results/console_acceptance_board.json`](results/console_acceptance_board.json)。

- 环境：Embedfire LubanCat-5（RK3588，8 核），Ubuntu 24.04.5，内核 6.1.172，
  Chromium 151.0.7922.169 headless；浏览器与 Data/AV 节点同机（host candidates），信令经 VM LAN；
  全局/局部地图与假遥测由 `fake_telemetry_env.py` 驱动，Nav2 action 由 `fake_nav2_actions.py` 承接。
  验收步骤全部通过，`console_errors_total = 0`，10 个步骤：initial_gating / draft_edit / local_click /
  remote_rejection / single_goal / single_cancel / cruise / estop_gating / role_revocation / session_kick。
- 地图点选与草稿：全局地图中心 (0, 0) 点击落到 (-0.01, 0.01)，第二点 (0.8, 0.5) 落到
  (0.799, 0.501)；草稿列表显示 `#1`/`#2`，下移/上移恢复顺序、删除保留第二个点、清空后列表为空；
  点击地图外区域被拒（日志“点击位置不在地图范围内”）不增加点。局部代价地图 odom 点 (0.60, 0.45)
  经 `map_to_odom` (0.5, -0.3, yaw 0.2) 换算到 map 的期望 (0.9986, 0.2602)，实际 (0.9927, 0.2651)
  （容差 0.05），日志记录局部换算。
- 门控：初始 AUTO 时 `canEditNav=true / canNavCommand=true / canNavCancel=false`（取消原因“没有活动 Nav2 目标”），
  空草稿发送按钮禁用并显示“先在地图上添加目标点”；1 点发送目标按钮可用、发送巡航禁用；2 点反向；
  REMOTE 接管后发送/取消按钮与草稿编辑均禁用（`canEditNav=false`），原因“仅在 AUTO 且未接管时可下发目标点/取消导航”，绕过 UI 的
  `nav_goal_request` 收到配对 `nav_goal_result accepted:false reason:invalid_state detail:authority is REMOTE`；
  E-stop 锁存后 `navReason=navCancelReason=editNavReason=“E-stop 已锁存，需先解除”`，所有导航按钮禁用、`canEditNav=false`；
  viewer 时导航编辑区隐藏、`canEditNav=false`、点击地图不增加点并记录“当前角色只读”，
  绕过 UI 的请求收到 `nav_goal_result accepted:false reason:forbidden`，失败原因显示“目标点被拒绝: 当前角色无权限 (role viewer)”；
  admin 踢出后 operator 回到登录并显示 `当前角色无权限 (kicked by admin)`。
- 单目标：点击发送目标点后收到配对 `nav_goal_result accepted:true active_goal_id=d452e4c25d5f37f0cab0ef019a656ce0`
  （`waypoint_count=1`），`telemetry-state.nav` 回显 `state=executing / source=web / goal_id=d452… /
  waypoints=[{x:-0.01,y:0.0086,yaw:0}] / current_index=0`；DOM 显示 goal id/source web/goal 坐标、
  `#1/1 (-0.01, 0.01, yaw 0.00)`，草稿清空，发送按钮禁用原因“已有活动 Nav2 目标”，取消按钮可用。
  点击取消后收到配对 `nav_cancel_result accepted:true`（`nav_state=canceling`），
  `telemetry-state.nav.state=canceled`，失败/取消文本“导航已取消”，取消按钮禁用原因“没有活动 Nav2 目标”，
  草稿编辑恢复为可点击（`canEditNav=true`）。
- 巡航：三个有序点发送后收到配对 `nav_goal_result accepted:true waypoint_count=3 active_goal_id=50689c00fe60a4263b00ee33221cfc96`，
  `telemetry-state.nav` 回显 3 个 waypoints / source web / `state=executing`；活动目标期间
  `canEditNav=false`（原因“已有活动 Nav2 目标”）；假 Nav2 服务发
  `NavigateThroughPoses` feedback 后 `current_index=1`，DOM `#2/3 (0.89, 0.41, yaw 0.00)`、
  `waypoints 3 | current_index 1`。巡航进行中绕过 UI 的第二个请求收到配对 `nav_goal_result reason=busy`，
  失败原因显示“目标点被拒绝: 忙 (a Nav2 goal is already active)”；取消后回显 `canceled`。
- C++ 线格式修复：`nav_goal_result`/`nav_cancel_result` 的 `active_goal_id`（以及 Web 来源的
  `telemetry-state.nav.goal_id` echo）改为与遥测一致的 32 位小写十六进制 UUID。此前 `NavGoalService`
  直接把 16 字节原始 UUID 放进 JSON 文本，浏览器侧静默丢弃该消息导致发送请求超时；
  修复后 `test_nav_goal_service` 断言 32 位 hex，板端 `test_nav_goal_protocol/tracker/session/service` 4/4 通过，
  `sync_code_to_board.sh` 完整构建 + 音频/能力 gtest 5/5 通过。
- 主机验证：`node --check web/*.js` 通过；`node --test web/*.test.mjs` **69/69 通过**
  （票 17 的 61 项 + `nav-goals` 6 项 + `console-model` 能力门控 1 项 + `map-renderer` 草稿叠加 1 项）。

## 边界（如实记录）

- 板端无真实 Nav2：`fake_nav2_actions.py` 接受并保持 `navigate_to_pose`/`navigate_through_poses` 目标直到取消
  （或 90 s 后成功），只为 `NavigateThroughPoses` 发一次 `number_of_poses_remaining` feedback；没有路径规划、
  避障和真实执行。`telemetry-state.nav.path/goal` 仍由 `fake_telemetry_env.py` 的 ROS 话题驱动。
- 地图点选使用真实 Chromium canvas 点击事件与真实控制 DataChannel，但地图数据是桩数据；
  真实 SLAM/Nav2 地图与真实 Nav2 目标执行需在完整机器人栈上复测。
- `control` 状态 JSON 的 `nav_goal_state` 目前由仲裁器 `nav_goals()` 维护但节点的 Web/Nav2 目标路径未接线，
  会保持 `idle`；本票 UI 以 `telemetry-state.nav.state` 作为活动目标/Nav2 状态回显源，并同时参考
  `control.nav_goal_state`，取消/活动目标门控在板端验收中按 telemetry 回显工作。
- E-stop 锁存后按真实安全链不能由网页解除/重新武装，验收在 E-stop 步骤后结束导航操作，只验证门控与只读；
  viewer 测试中的角色撤销与踢出沿用票 16 流程。
- `fake_telemetry_env.py` 是票 17/18 共用的夹具：新增 `--no-goal-pose` 与 `--map-to-odom=x,y,yaw` 选项
  （票 18 传 `--map-to-odom=0.5,-0.3,0.2` 以覆盖局部代价地图点击换算）；默认不传参数时仍发布 `/goal_pose`
  且 `map→odom` 保持单位变换，票 17 的默认运行方式不变。
