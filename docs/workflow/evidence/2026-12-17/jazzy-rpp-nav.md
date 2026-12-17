# Jazzy / Harmonic Ackermann navigation, SLAM and stop verification (2026-12-17)

- Workspace: `/home/yang/projects/robot/RK3588-STM32-ROS2-SLAM-Robot` (HEAD `fe16cc2`, pre-existing dirty tree preserved; no commit/push).
- Environment: VMware x86_64, `robot-jazzy-harmonic:local` (ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Nav2, slam_toolbox, ros_gz). Overlay built on top of the 2026-12-16 five-package overlay: `colcon build --packages-select robot_bringup robot_sim` (`Summary: 2 packages finished`).
- Runs below are **headless** (`gz sim -s`, `gui:=false`, `rviz:=false`) in `--network none`, non-root containers; no real CAN/USB device was exposed.

## 1. `/sim/imu` root cause and fix

- The Gazebo world loaded `gz-sim-sensors-system` but not the IMU system plugin. Sensor entries in the URDF created the SDF sensor, yet no Gazebo publisher existed for `/sim/imu`.
- `app/src/robot_sim/worlds/empty.world` now loads `gz-sim-imu-system` (`gz::sim::systems::Imu`).
- Isolated probe (`imu-probe-2026-12-16.log`, headless): `/sim/imu` 97.33 Hz, dt 0.0100 s, stationary `wz≈0`, `az≈9.8`; `/sim/odom` 48.67 Hz; `/odom` 48.67 Hz; `/scan` 10.00 Hz; `/joint_states` present. EKF yaw tracks `/sim/odom` yaw (≤0.03 rad during the probe; final yaw difference in later runs up to ~0.07 rad after stopping).

## 2. Why MPPI crawled (root cause, reproduced offline)

- Measured in the integrated run: `FollowPath` commanded a constant **vx≈0.0404 m/s** with `wz≈−0.0015 rad/s` although `vx_max=0.20`, `wz_max=0.45`; `/cmd_vel_nav`, `/cmd_vel_smoothed` and `/cmd_vel` matched each other and the robot tracked them (plant was not the limit). Parameter queries confirmed the YAML values were active (`motion_model=Ackermann`, `min_turning_r=0.5`, `temperature=0.3`, `vx_std=0.10`, `ax_min=−0.8`, `ax_max=0.5`).
- A faithful Python replica of the Nav2 Jazzy MPPI optimizer (1000×40 samples, fixed noise, Savitzky-Golay filter, Ackermann constraint, GoalCritic + ConstraintCritic + gamma term) reproduced the same **0.0406 m/s** equilibrium for the 1.0 m straight goal.
- Ablations in the replica: `ConstraintCritic=0` → 0.000; `GoalCritic=50` → 0.186; `temperature=0.1` → 0.092; `temperature=1.0` → 0.0005; symmetric `ax ±0.5` → 0.091; `vx_std=0.2` → 0.057; regenerated noise → 0.042. The softmax stayed flat (effective sample size ≈ 400/1000) and the asymmetric acceleration clipping (`ax_min=-0.8`, `ax_max=+0.5`) biased the sampled velocity distribution below the measured speed, so the fixed point stayed near the current speed. This is an optimizer-tuning/horizon mismatch for a 0.2 m/s Ackermann robot, not a sensor, bridge, EKF or actuator fault.
- MPPI was replaced by `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (deterministic, no sampling, not sensitive to the wall-rate loop period when simulation RTF < 1). `nav2_regulated_pure_pursuit_controller` added to `robot_bringup/package.xml`.

## 3. Controller / costmap configuration changes

- `app/src/robot_bringup/config/nav2_params.yaml`:
  - `FollowPath`: RPP, `desired_linear_vel=0.18`, `lookahead_dist=0.40`, `use_rotate_to_heading=false`, `allow_reversing=false`, `use_regulated_linear_velocity_scaling=true` (`min_radius=0.50`), `use_cost_regulated_linear_velocity_scaling=true`, `min_approach_linear_velocity=0.04`, `approach_velocity_scaling_dist=0.50`, `use_collision_detection=true`.
  - `general_goal_checker`: `xy_goal_tolerance=0.12`, `yaw_goal_tolerance=0.30` (was 0.15/0.50).
  - Planning clearance: `global_costmap.robot_radius=0.30`, `inflation_radius=0.45`; control footprint: `local_costmap.robot_radius=0.20`, `inflation_radius=0.30`. Rationale: with both costmaps at 0.20 the Smac Dubin path passed 0.28 m from the cylinder surface; RPP's footprint forward-arc check (footprint radius 0.20) then aborted with `detected collision ahead!`/`Controller patience exceeded` at (1.604, 0.188). The 0.10 m planning margin keeps the path clear of the pure-pursuit arc.
  - Planner stays `nav2_smac_planner::SmacPlannerHybrid` (DUBIN, `minimum_turning_radius=0.50`, 72 bins); the Ackermann minimum turning radius from the archived geometry is `0.218/tan(25°)≈0.468 m`, so 0.50 m is consistent.
- `app/src/robot_sim/launch/simulation.launch.py`: new `gui:=true/false` argument (`false` adds `-s` to `gz_args` for headless runs).
- `app/src/robot_sim/worlds/empty.world`: `gz-sim-imu-system` (see §1).

## 4. Verified runs (headless, oracle map `/verify/world-oracle/world.yaml`, 201×201 @0.05 m)

| Test | Result | Final ground truth (odom) | Final AMCL | Notes |
|---|---|---|---|---|
| `open_short` goal (1.0, 0.0, yaw 0) | SUCCEEDED (status 4), 12.4 s wall | (0.884, −0.003) err 0.116 m, yaw −0.036 | (0.887, 0.003) err 0.113 m, yaw −0.011 | max `/cmd_vel_nav` vx 0.180, wz 0.026; plan 15 poses |
| `obstacle_route` goal (3.0, 1.5, yaw 0) | SUCCEEDED (status 4), 36.8 s wall | (2.939, 1.489) err 0.062 m, yaw 0.098 | (2.881, 1.567) err 0.136 m, yaw 0.151 | max vx 0.180, wz 0.449; plan 41 poses around the cylinder; 0 RPP collision aborts |
| collision monitor StopZone (robot at x=3.0 facing east wall, `/cmd_vel_smoothed` 0.08 m/s) | STOP at sim 15.888 | x=0.6056 → 0.6127 after 1.5 s hold (7 mm after trigger) | — | front laser 0.2408 m ⇒ base-to-wall ≈0.326 m (StopZone front edge 0.32 m); `/cmd_vel` output 0.0 during stop |

Logs: `rpp-oracle-map-nav.log`, `rpp-oracle-launch.log`, `collision-monitor-stop.log`.

## 5. SLAM mapping, save/reload and Nav2 on the saved map (headless)

- Mapping: `simulation.launch.py slam:=true navigation:=false rviz:=false gui:=false`; fixed 6-waypoint loop driver (`/cmd_vel`, odom feedback): 20.10 m path, 164.3 s sim, all 6 waypoints reached; saved with `nav2_map_server map_saver_cli` (rc 0).
- Map: **158×158 cells @ 0.05 m, origin (−3.954, −3.954), occupied 961, free 23 829, unknown 174 (0.7%)**; occupied bounding box x/y −3.95…3.90; cylinder (≈45 cells) and box (≈40 cells) present; four walls appear as single lines (see `slam_map.png`). slam_toolbox did not log an explicit loop-closure event, so loop closure is **not** claimed; the map is a simulation-world map, not a product/site map.
- Reload + AMCL + Nav2 (`slam:=false navigation:=true map:=<slam_map.yaml>`): `open_short` SUCCEEDED, odom error 0.115 m, yaw 0.046, AMCL error 0.165 m; `obstacle_route` SUCCEEDED, odom error 0.085 m, yaw 0.129, AMCL error 0.131 m, yaw 0.168; no RPP collision aborts. Logs: `slam-drive.log`, `slam-launch.log`, `nav-on-slam-map.log`; map files `slam_map.yaml/.pgm/.png`.
- AMCL caveat: `update_min_d=0.1`/`update_min_a=0.1` means the map→odom correction updates in discrete steps; the stop-time goal check uses the current AMCL pose, and after stopping the reported AMCL error can grow above the 0.12 m tolerance (observed 0.165 m for `open_short`) while ground-truth odom error is 0.115 m. This is a localization-update granularity caveat, not a controller overshoot.

## 6. Limits / not verified here

- Headless runs only; Gazebo GUI/RViz interaction and GUI performance were not re-verified in this round.
- Oracle map is synthetic (SDF-derived) and is only used for control/planning verification; the SLAM map is a simulation-world map.
- Loop closure not explicitly verified; no real-robot motion; chassis geometry and min turning radius remain archive-derived.
- RPP has `use_rotate_to_heading=false`; goal yaw relies on the Smac path ending at the requested orientation. The 0.12 m/0.30 rad goal tolerance is measured against the AMCL pose.

## 7. 2026-12-17 second optimization round (supersedes §5/§6 caveats)

- **Default headless**: `app/src/robot_sim/launch/simulation.launch.py` now defaults `gui:=false` and `rviz:=false` (Gazebo runs `gz sim -s`); desktop use requires explicit `gui:=true rviz:=true`. The mapping run below launched with defaults only and needed no X11.
- **Physics step**: `app/src/robot_sim/worlds/empty.world` changed from 1 ms/1000 Hz to 2 ms/500 Hz (`<max_step_size>0.002</max_step_size>`, `<real_time_update_rate>500</real_time_update_rate>`). Robot-only headless RTF (from `/clock` rate): 1 ms → 0.745 (744.8 Hz at 1000 Hz publish); 2 ms → 0.995 (497.5 Hz at 500 Hz publish); 4 ms → 0.88 (220 Hz at 250 Hz publish). Reducing lidar samples 720→360 gave no further RTF gain (497.3 Hz) so 720 samples kept.
- **Nav2 composition**: `app/src/robot_bringup/launch/navigation.launch.py` now passes `use_composition:=True`; Nav2 nodes run in `component_container_isolated`. Full Nav2 (oracle map) RTF: before composition 0.43–0.49 (scan 4.3–4.9 Hz wall, IMU 43–48 Hz, odom 21–24 Hz); after composition 0.861–0.971 (scan 8.6–9.7 Hz, IMU 86–97 Hz, odom 43–49 Hz). A run without the test subscriber measured 0.845. Test subscriber itself consumed ~1 core (python rclpy), so the range is a lower bound for product use.
- **AMCL tuning**: `update_min_d/update_min_a` 0.1→0.05; `alpha1..4` 0.2→0.05 (simulated odometry is low-noise; re-tune for the real chassis later); `general_goal_checker` `xy_goal_tolerance` 0.12→0.10, `yaw_goal_tolerance` 0.30→0.25. Oracle-map run (`opt-headless-nav.log`): `open_short` SUCCEEDED, final odom error 0.094 m, AMCL error 0.111 m, yaw 0.006 rad; `obstacle_route` SUCCEEDED, final odom error 0.060 m, AMCL error 0.109 m, yaw 0.035 rad; max `/cmd_vel_nav` (0.180, 0.593); 0 RPP collision / 0 missed-rate / 0 patience warnings.
- **Loop closure (explicit evidence)**: default headless mapping run (`loop-closure-graph.log`), 20.11 m 6-waypoint loop, 166.2 s sim / 169.4 s wall (RTF 0.96); saved map 158×158@0.05 m, occupied 838, free 23 940, unknown 186 (0.47%) (`slam_map_closure.png/.pgm/.yaml`). `slam_toolbox/graph_visualization` at the end: 44 nodes, 48 edges (43 sequential, **5 non-sequential loop-closure constraints**: node pairs (1,35), (1,36), (2,37), (2,38), (2,39); max index gap 37). `slam_toolbox/serialize_map` returned rc 0 (`posegraph.posegraph/.data` in the run output, not committed). Loop closure is therefore evidenced by non-sequential graph constraints added when the robot revisited the start area; the map remains a simulation-world map.
- **Residual limits**: GUI/RViz interaction and GUI real-time rate still not re-verified (now off by default); AMCL parameters are tuned for low-noise simulated odometry and must be re-tuned for the real chassis; 2 ms physics step and 0.50 m min turning radius remain provisional geometry/dynamics assumptions; the SLAM map is not a product/site map; no real-robot motion.
