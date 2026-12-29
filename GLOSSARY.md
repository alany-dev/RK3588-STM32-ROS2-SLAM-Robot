# 术语表

## 运动权（Motion Authority）

机器人在某一时刻接受哪一来源的运动命令。同一时刻只有一个 active controller；其他控制端只能观察或等待。

## 自动模式（AUTO）

Nav2 拥有运动权的状态。只有新鲜且经过安全链的 Nav2 命令才能驱动底盘。

## 接管等待（WAITING_FOR_NAV2_CANCEL）

已请求接管，正在等待 Nav2 活动目标取消并确认机器人停稳的过渡状态。

## 远程模式（REMOTE）

已认证的远程操作员拥有运动权的状态。远程命令仍需经过速度平滑、碰撞监控和底盘网关校验。

## 安全停止（SAFE_STOP）

运动权被挂起、运动输出为零并锁存的状态。必须显式恢复，不会自动回到 AUTO 或 REMOTE。

## 接管（Takeover）

从 AUTO 显式取得运动权的过程；包含取消 Nav2 目标、等待停稳和进入 REMOTE。

## 归还（Release）

显式结束远程运动权并回到 AUTO 的过程；不会自动恢复此前的 Nav2 目标。

## 目标点命令（Navigation Goal）

由 Web 控制台地图或 RViz 提供、经 Nav2 执行的运动目标；与 WebRTC 直接运动控制分开，仅在 AUTO 模式下获得运动权。

## 巡航点（Cruise Waypoints）

Web 控制台在全局/局部地图上设置的有序目标点序列，经 Data 节点以 Nav2 `NavigateThroughPoses` 按顺序执行一次，结束于最后一个点。

## 直接运动控制（Direct Motion Control）

WebRTC DataChannel 上由已认证 operator 发送的归一化运动意图（`motion` 帧与 `control` 事件），在 REMOTE 模式下经仲裁后驱动底盘。

## 控制租约（Control Lease）

远程控制命令允许的最大陈旧时间。租约过期视为控制源失效，触发安全停止。

## 活跃控制端（Active Controller）

当前持有运动权的唯一控制端。租约有效期间，其他控制端的接管请求被拒绝；管理员可在 Web 控制台显式强制释放。

## 强制释放（Force Release）

管理员在 Web 控制台显式撤销当前活跃控制端的运动权，并使系统进入安全停止的动作。

## 重新武装（Re-arm）

急停解除后，显式恢复运动许可的动作。重新武装不会自动发生，也不等同于重新接管。

## 急停（E-STOP）

独立于运动权模式的锁存安全状态，只锁驱动电机；云台和转向的可用性沿用既有底盘语义。解除后运动不会自动恢复，需要显式重新武装。

## AV 节点（AV Node）

`robot_webrtc_av`：ROS 2 节点。拥有采集、ISP、缓冲池、EIS、编码、AI 推理、ALSA/Opus 音频、WebRTC 媒体连接、媒体时延统计和原生图像/感知发布，对应参考项目 `av_track` 的位置。

## Data 节点（Data Node）

`robot_webrtc_data`：ROS 2 节点。拥有 WebRTC 远程控制入口、控制仲裁、Web 目标点/巡航点下发 Nav2、遥测/地图 WebRTC 连接和板端状态采集，对应参考项目 `data_track` 的位置。

## 帧租约（Frame Lease）

对一帧缓冲区和其 sidecar 元数据的引用计数持有。最后一个租约释放后，缓冲区归还缓冲池或重新入队 V4L2。

## 帧元数据（Frame Meta）

随帧租约携带的 sidecar 信息，包括帧标识、采集与阶段时间戳、格式与步长、裁剪/EIS 变换和相机模型；它不随 DMA-BUF 自动传递。

## 电子防抖（EIS）

利用陀螺仪估计相机旋转并重采样画面，使输出视频相对稳定的处理。当前方案只做相对稳定，不做绝对水平锁定。

## 稳定帧（Stabilized Frame）

经过 EIS 变形后的 NV12 帧。编码与 AI 感知都消费稳定帧；EIS 关闭时稳定帧等同于采集帧。

## 卷帘快门校正（Rolling Shutter Correction）

按帧内每行/网格对应的不同时刻对画面做非刚性重采样，补偿卷帘快门造成的畸变。

## 前瞻（Lookahead）

EIS 为平滑轨迹而等待的未来帧数。前瞻帧越多越平滑，但会增加端到端延迟。

## 主操作员观众（Primary Operator Viewer）

当前持有控制权的 `operator` 的 AV 连接。没有 active controller 时回退到第一个已认证 `operator`；只有主操作员的链路质量驱动弱网降档。

## 弱网档位（Weak-network Level）

按码率、fps、分辨率同时缩放的五级画质阶梯。降档快、回升慢，无反馈时最多降到中间档位。

## AV 控制通道（av-control）

AV 连接上的可靠有序 DataChannel，承载媒体配置、关键帧请求、e2e 报告和媒体时延统计。

## AV 感知通道（av-perception）

AV 连接上的不可靠无序 latest-only DataChannel，承载结构化感知帧；旧帧可丢，不阻塞视频。

## 配对码（Pairing Code）

机器人本机生成或 admin 发放的一次性短时凭据，用于把浏览器客户端绑定到机器人并授予角色；单次使用，过期失效。

## 会话令牌（Session Token）

信令签发的短期 JWT，绑定设备、端点、角色和会话；用于认证 WebSocket 会话和签发 TURN 凭据，可刷新和吊销。

## 控制令牌（Control Token）

arbiter 在接管成功时签发给当前控制端的会话级令牌；控制帧必须携带它，释放、强制释放、租约过期或急停后立即吊销。

## 控制保持（Deadman）

表示操作员页面聚焦、已启用控制且连接有效。松开方向键只发零速并保持远程模式；失焦、标签页隐藏、显式停止或断开时解除控制保持并进入安全停止。

## 端到端时延（E2E Latency）

从采集帧起始（V4L2 SOF）到浏览器预计显示时刻（`expectedDisplayTime`）的时间估算；不包含 SOF 之前的曝光/读出和显示扫描输出，结果附带误差上界。

## 时钟偏移（Clock Offset）

机器人单调时钟与浏览器 `performance` 时钟之间的估计差值，通过 `av-control` 上的 ping/pong 最小 RTT 滤波得到；误差上界为最小 RTT/2 加样本离散度。

## 帧表（Frame Table）

AV 侧最近若干帧的关联表，包含 `frame_id`、RTP 时间戳、采集/EIS/编码/发送时间戳，用于把浏览器渲染帧对应回 `FrameMeta` 并给出分段明细。

## 按住说话（PTT / Push-to-Talk）

操作员按住界面按键时才把浏览器麦克风语音发送到机器人扬声器的模式；默认启用，可切换为全双工。

## 半双工（Half-duplex）

机器人扬声器出声时静音机器人麦克风的音频模式；用于 AEC 不可用或初始化失败时的降级。

## 感知融合（Perception Fusion）

把同一帧的分割、深度与跟踪结果结合相机模型投影成 3D 位置/框/速度等结构化结果的处理。

## 位姿补偿（Pose Compensation）

发布感知结果时用最新车辆位姿把 capture 时刻的 3D 结果变换到当前车辆视角，并可按跟踪速度预测目标在这段延迟内的运动。

## 共享帧环（Shared Frame Ring）

AV 节点内供 AI 使用的有界稳定帧队列，保留连续帧历史供跟踪与融合，并通过跳帧/丢帧背压避免阻塞音视频主链路。

## 对齐延迟（Alignment Latency）

`Δ_align = t_v − t_c`：浏览器当前显示视频帧的采集时刻与感知帧采集时刻之差。由 Web 用 rVFC 的 `rtpTimestamp` 与感知 `capture_ts` 在机器人单调时钟上直接计算，不依赖时钟偏移估计。

## 帧元数据流（frame_meta）

`av-control` 上随视频帧下发的轻量元数据（RTP 时间戳、采集时间、稳定内参版本、EIS 虚拟旋转/裁剪、自车位姿与相机外参），供 Web 保留最近 1–2 s 做实时帧对齐。

## 匹配采集帧叠加（Capture-frame Overlay）

把感知的 2D 框、mask、深度和 ID 叠加到 `frame_id` 对应的采集视频帧上，`Δ_align≈0`，像素精确；作为默认视频叠加模式。

## 门控实时帧叠加（Gated Live Overlay）

把预测后的 3D 目标重投影到最新显示视频帧的可选模式：按目标运动/补偿残差和速度有效性决定是否绘制，只画框/点/不确定度，不画采集时的 mask。

## 降级链（Degradation Chain）

某个硬件阶段失效时从主路径切换到的备用路径（如 RGA→CPU 转换、MPP→软件 H.264、EIS→旁路）。阶段降级独立发生，不重启节点，不影响控制/E-stop 链。

## 软件兜底（Software Fallback）

硬件加速不可用时用 CPU/OpenCV/FFmpeg 实现的最低可用路径；主线仍走原生零拷贝，软件兜底有严格的规格与资源上限。
