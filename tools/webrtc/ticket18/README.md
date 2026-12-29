# 票 18 Web 地图目标点/巡航点交互与取消验收（真实 Nav2）

`console_acceptance.py` 是板端浏览器验收驱动（Python 3 + 共享 `websockets` CDP 辅助）。
它在真实 Chromium 中打开控制台，经真实 `control` DataChannel 向 `robot_webrtc_data` 发送
`nav_goal_request`/`nav_cancel_request`；板端运行**真实 Nav2 1.3.14 栈**（`map_server`、`planner_server`、
`controller_server`、`behavior_server`、`bt_navigator`、`lifecycle_manager`）提供
`navigate_to_pose`/`navigate_through_poses` action。验收覆盖地图点选（全局 map 与局部 odom 经
`map_to_odom`）、草稿增删/排序/清空、单目标/巡航发送、取消、按钮门控、
`nav_goal_result`/`nav_cancel_result` 配对与 `telemetry-state.nav` 回显、E-stop/viewer/角色撤销。

## 运行（板端 + VM）

0. **本机仓库根目录同步代码到板端**（统一走同步脚本；环境约定见 `docs/development/DEVELOPMENT-ENVIRONMENTS.md`）：
   ```bash
   # 只改 web/tools/验收脚本时
   bash tools/sync_code_to_board.sh --sync-only
   # 本票包含 Data 节点 goal_id 线格式修复 / 运行板端测试时（工作区 /home/cat/work/robot-webrtc）
   bash tools/sync_code_to_board.sh
   ```
   板端已安装 Nav2（`ros-jazzy-nav2-bringup` 1.3.14；`ros2 pkg list | grep nav2` 可见 `nav2_map_server`/
   `nav2_planner`/`nav2_controller`/`nav2_behaviors`/`nav2_bt_navigator`/`nav2_lifecycle_manager`）。
   板端可追加导航测试：`source /opt/ros/jazzy/setup.bash && source /home/cat/work/robot-webrtc/install/setup.bash && ctest --test-dir /home/cat/work/robot-webrtc/build/robot_webrtc -R 'test_nav_goal' --output-on-failure`。
1. VM 启动信令/静态 Web 容器（与票 17 相同：`t18-signaling` 端口 18000 + `t18-caddy` HTTPS 18443，
   静态根指向本 worktree 的 `web/`，`SIGNALING_ALLOWED_ORIGINS` 含 `https://192.168.188.5:18443`）。
2. 板端生成测试地图（100×80 @0.05 m/格，origin (-2.5,-2.0)，边界占用、内部空闲）：
   ```bash
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket18/make_nav2_map.py /tmp/t18_nav2_map
   ```
3. 板端启动**真实 Nav2** 与台架机器人运动模型（无实车底盘/电机，故用 `fake_robot_sim.py` 消费真实
   Nav2 的 `/cmd_vel` 并发布 `/odom` + `odom→base_link` TF；静态 `map→odom` 为 (0.5, -0.3, yaw 0.2)）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   source /home/cat/work/robot-webrtc/install/setup.bash
   export LD_LIBRARY_PATH=/home/cat/local/lib:/home/cat/work/robot-webrtc/audio-deps/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
   P=/home/cat/work/robot-webrtc/tools/webrtc/ticket18
   python3 $P/fake_robot_sim.py --ros-args -p map_to_odom_x:=0.5 -p map_to_odom_y:=-0.3 -p map_to_odom_yaw:=0.2 &
   ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/tmp/t18_nav2_map.yaml &
   sleep 1
   ros2 run nav2_planner planner_server --ros-args --params-file $P/nav2_params.yaml &
   ros2 run nav2_controller controller_server --ros-args --params-file $P/nav2_params.yaml &
   ros2 run nav2_behaviors behavior_server --ros-args --params-file $P/nav2_params.yaml &
   ros2 run nav2_bt_navigator bt_navigator --ros-args --params-file $P/nav2_params.yaml &
   ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p autostart:=true \
     -p "node_names:=['map_server', 'planner_server', 'controller_server', 'behavior_server', 'bt_navigator']" &
   sleep 8
   ros2 action list | grep -E 'navigate_(to_pose|through_poses)'
   ```
   `nav2_params.yaml` 使用真实 Nav2 的 `map_server` 静态地图 + `planner_server`（NavFn）+
   `controller_server`（RegulatedPurePursuit）+ `behavior_server` + `bt_navigator`；无激光/传感器，
   代价地图只用静态层/膨胀层；`bt_navigator` 的生命周期激活后 action 列表应出现
   `/navigate_to_pose` 与 `/navigate_through_poses`。
4. 启动 `robot_webrtc_data`（`nav2_actions_enabled:=true`）、`robot_webrtc_av`
   （`capture_enabled:=false encode_enabled:=false audio_enabled:=true`）与 headless Chromium
   （`--remote-debugging-port=9222 --ignore-certificate-errors --use-fake-ui-for-media-stream --use-fake-device-for-media-stream`），用 admin 引导码运行：
   ```bash
   python3 /home/cat/work/robot-webrtc/tools/webrtc/ticket18/console_acceptance.py \
     --cdp=http://127.0.0.1:9222 --base=https://192.168.188.5:18443 \
     --admin_code=<引导码> --out=/tmp/t18-console-acceptance.json
   ```
   地图点击通过 CDP `Input.dispatchMouseEvent` 命中真实 canvas，点击坐标由 JSON 快照元数据独立复算
   `computeMapViewport` 得到；DOM 断言前调用 `window.__robotConsole.redraw()` 做确定性渲染。

## 2026-12-26 板端实测结果（真实 Nav2）

证据：[`results/console_acceptance_board.json`](results/console_acceptance_board.json)。

- 环境：Embedfire LubanCat-5（RK3588，8 核），Ubuntu 24.04.5，内核 6.1.172，
  Chromium 151.0.7922.169 headless；真实 Nav2 1.3.14 节点全部 active（lifecycle `Managed nodes are active`），
  真实 `robot_webrtc_data`/`robot_webrtc_av`，浏览器与节点同机（host candidates），信令经 VM LAN；
  机器人运动由 `fake_robot_sim.py` 按真实 Nav2 `/cmd_vel` 积分（无实车底盘）。
  验收步骤全部通过（11 步：initial_gating / maps / draft_edit / local_click / remote_rejection /
  single_goal / single_cancel / cruise / estop_gating / role_revocation / session_kick），
  `console_errors_total = 0`。
- 真实 Nav2 地图：`telemetry-map` 全局地图来自 `nav2_map_server`（100×80 @0.05 m/格，origin (-2.5,-2.0)，
  frame map，PNG）；局部代价地图来自 Nav2 `local_costmap`（60×60 @0.05，origin (-1.4,-1.45)，frame odom，
  raw_u8，`map←odom=(0.5,-0.3,yaw 0.2)`）；两者均被 Data 节点分块编码、浏览器重组解码（`accepted=2 /
  complete=2 / stale=0 / rejected=0 / decodeErrors=0`）。
- 地图点选与草稿：全局地图中心 (0,0) 点击落到 (-0.01, 0.01)，第二点 (0.8, 0.5) 落到 (0.799, 0.501)；
  地图外点击被拒（日志“点击位置不在地图范围内”）不加点。局部代价地图 odom 点 (0.70, 0.50) 经
  `map_to_odom=(0.5,-0.3,yaw 0.2)` 换算到 map 的期望 (1.0867, 0.3291)、实际 (1.0808, 0.3340)，日志记录局部换算。
  草稿列表 `#1/#2` 下移、上移恢复顺序、删除保留第二个点、清空后 0 点。
- 门控：初始 AUTO 时 `canEditNav=true / canNavCommand=true / canNavCancel=false`（取消原因“没有活动 Nav2 目标”），
  空草稿发送按钮禁用并显示“先在地图上添加目标点”；1 点发送目标按钮可用、发送巡航禁用；2 点反向；
  REMOTE 接管后发送/取消按钮与草稿编辑均禁用（`canEditNav=false`），原因“仅在 AUTO 且未接管时可下发目标点/取消导航”，
  绕过 UI 的请求收到配对 `nav_goal_result accepted:false reason:invalid_state detail:authority is REMOTE`；
  E-stop 锁存后 `navReason=navCancelReason=editNavReason=“E-stop 已锁存，需先解除”`、`canEditNav=false`；
  viewer 时导航编辑区隐藏、`canEditNav=false`、点击地图不增加点并记录“当前角色只读”，
  绕过 UI 的请求收到配对 `nav_goal_result accepted:false reason:forbidden`，失败原因显示“目标点被拒绝: 当前角色无权限 (role viewer)”；
  admin 踢出后 operator 回到登录并显示 `当前角色无权限 (kicked by admin)`。
- 单目标（真实 Nav2）：点击发送目标点后收到配对
  `nav_goal_result accepted:true active_goal_id=7d4fff71de553b8f97a57388eb0b6da2`（`waypoint_count=1`），
  `telemetry-state.nav` 回显 `source=web / goal_id=7d4f… / state=accepted→executing / waypoints 1 /
  current_index=0`；`telemetry-state.nav.path` 是 Nav2 `planner_server` 生成的真实路径（26 点，
  从当前 map 位姿到 (-0.01, 0.0086)）；DOM 显示 goal id/source web、`#1/1 (-0.01, 0.01, yaw 0.00)`，
  草稿清空，发送按钮禁用原因“已有活动 Nav2 目标”，取消按钮可用。点击取消后收到配对
  `nav_cancel_result accepted:true`（`nav_state=canceling`），`telemetry-state.nav.state=canceled`，
  失败/取消文本“导航已取消”，取消按钮禁用原因“没有活动 Nav2 目标”，草稿编辑恢复（`canEditNav=true`）；
  Nav2 `bt_navigator`/`controller_server` 日志记录 `Client requested to cancel the goal` 与 `Goal canceled`。
- 巡航（真实 Nav2）：三个有序点发送后收到配对
  `nav_goal_result accepted:true waypoint_count=3 active_goal_id=ba681d66317d5566c6b7c88e8158d52f`，
  `telemetry-state.nav` 回显 3 个 waypoints / source web，`path` 是真实 Nav2 `ComputePathThroughPoses`
  生成的 43 点路径；活动目标期间 `canEditNav=false`（原因“已有活动 Nav2 目标”）；Nav2
  `NavigateThroughPoses` feedback 使 `current_index=1`，DOM `#2/3 (0.89, 0.41, yaw 0.00)`、
  `waypoints 3 | current_index 1`。第二个请求收到配对 `nav_goal_result reason=busy`；取消后回显
  `canceled`，`bt_navigator` 日志 `Goal canceled`。
- C++ 线格式修复：`nav_goal_result`/`nav_cancel_result` 的 `active_goal_id`（以及 Web 来源的
  `telemetry-state.nav.goal_id` echo）统一为 32 位小写十六进制 UUID（与真实 Nav2 action UUID/遥测一致）。
  此前直接把 16 字节原始 UUID 放进 JSON 文本，浏览器侧静默丢弃该消息导致发送请求超时；
  `test_nav_goal_service` 断言 32 位 hex，板端 `test_nav_goal_protocol/tracker/session/service` 4/4 通过，
  `sync_code_to_board.sh` 完整构建 + 音频/能力 gtest 5/5 通过。
- 主机验证：`node --check web/*.js` 通过；`node --test web/*.test.mjs` **69/69 通过**
  （票 17 的 61 项 + `nav-goals` 6 项 + `console-model` 能力门控 1 项 + `map-renderer` 草稿叠加 1 项）。

## 边界（如实记录）

- 板端运行**真实 Nav2 1.3.14**（`map_server`/`planner_server`/`controller_server`/`behavior_server`/
  `bt_navigator`/`lifecycle_manager`）；此前曾用假 action 服务作为过渡夹具，已删除 `fake_nav2_actions.py`，
  本 README 的结果来自真实 Nav2。
- 台架没有实车底盘/电机驱动器，所以用 `fake_robot_sim.py` 消费真实 Nav2 的 `/cmd_vel` 并积分发布
  `/odom` + `odom→base_link` TF；地图由 `make_nav2_map.py` 生成（空闲内部+占用边界，无激光/传感器，
  Nav2 代价地图只用静态层+膨胀层）。真实车辆的运动学、传感器避障、SLAM 地图与硬件执行需在完整机器人上复测。
- `control` 状态 JSON 的 `nav_goal_state` 目前由仲裁器 `nav_goals()` 维护但节点的 Web/Nav2 目标路径未接线，
  会保持 `idle`；本票 UI 以 `telemetry-state.nav.state` 作为活动目标/Nav2 状态回显与门控源，并同时参考
  `control.nav_goal_state`；真实 Nav2 验收按 telemetry 回显通过。
- E-stop 锁存后按真实安全链不能由网页解除/重新武装；验收在 E-stop 步骤后结束导航操作，只验证门控与只读；
  viewer 角色撤销与踢出沿用票 16 流程。
- 票 17 的 `fake_telemetry_env.py` 恢复原默认行为（`/goal_pose` 发布、`map→odom` 单位变换），
  本票不再使用该夹具；`fake_robot_sim.py`/`make_nav2_map.py`/`nav2_params.yaml` 是本票真实 Nav2 验收夹具。
