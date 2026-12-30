# Ticket 23 acceptance: package retirement, calibration migration, docs and deployment closure

This directory holds the board/host acceptance drivers and evidence for ticket 23.
All scripts are deterministic and produce JSON evidence under `results/`.

## Evidence

| Script | Evidence | Result |
|---|---|---|
| `calibration_acceptance.py` (board) | `results/calibration_board.json` | 27/27 checks; AV calibration/debug mode, topics, `/diagnostics`, IMU static calibration, versioned YAML build/load, device lock |
| `retirement_acceptance.py` (board) | `results/retirement_board.json` | 24/24 checks; 7-package workspace, no old packages, bringup/sim args, sim rejects AV, YOLO26n models, RKNN 2.3.2, zero old references |
| `deployment_rollback_acceptance.py` (board, systemd `--user`) | `results/deployment_rollback_board.json` | 29/29 checks; versioned install v1/v2, `current`/`previous`, start/restart/stop, rollback, persistent data intact |
| `demo_console_acceptance.py` (board) | `results/demo_console_board.json`, `results/demo_console.png` | 10/10 checks; real AV/Data + local signaling + headless Chromium admin login, video advancing, AV/Data WebRTC connected, telemetry calibration version visible |
| `retirement_static_check.py` (local/board) | `results/retirement_static.json` | 33/33 checks; package dirs, old refs, NPU assets, launch contract, deploy scripts, no hardcoded secrets |
| `vps_rollback_check.py` (local/board) | `results/vps_rollback.json`, `results/vps_rollback_board.json` | 15/15 checks; temporary deploy copy + recording docker shim verifies image tag build/rollback, preserved dev/prod mode, and preserved volumes |

### Reproduce on the RK3588 board

```bash
bash tools/sync_code_to_board.sh --sync-only
cd /home/cat/work/robot-webrtc
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH=/home/cat/.local/lib:/home/cat/local/lib:/opt/ros/jazzy/lib:/home/cat/work/robot-webrtc/audio-deps/usr/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH

python3 tools/webrtc/ticket23/calibration_acceptance.py \
  --workspace /home/cat/work/robot-webrtc \
  --output tools/webrtc/ticket23/results/calibration_board.json
python3 tools/webrtc/ticket23/retirement_acceptance.py \
  --workspace /home/cat/work/robot-webrtc \
  --output tools/webrtc/ticket23/results/retirement_board.json
XDG_RUNTIME_DIR=/run/user/$(id -u) python3 tools/webrtc/ticket23/deployment_rollback_acceptance.py \
  --workspace /home/cat/work/robot-webrtc \
  --output tools/webrtc/ticket23/results/deployment_rollback_board.json
python3 tools/webrtc/ticket23/demo_console_acceptance.py \
  --workspace /home/cat/work/robot-webrtc \
  --calibration-file /home/cat/robot-calibration/calibration.yaml \
  --output tools/webrtc/ticket23/results/demo_console_board.json
python3 tools/webrtc/ticket23/vps_rollback_check.py \
  --output tools/webrtc/ticket23/results/vps_rollback_board.json
```

`demo_console_acceptance.py` requires a local signaling Python environment with
`deploy/vps/signaling/requirements.txt` installed (used only for this acceptance
harness; it is not committed to the repository). In the recorded run a temporary venv
`/home/cat/work/t23-signaling-venv` was created on the board and the packages were
installed offline from a local wheelhouse because board PyPI downloads were flaky.

Local static checks:

```bash
python3 tools/webrtc/ticket23/retirement_static_check.py \
  --output tools/webrtc/ticket23/results/retirement_static.json
python3 tools/webrtc/ticket23/vps_rollback_check.py \
  --output tools/webrtc/ticket23/results/vps_rollback.json
```

## Recorded run (2026-12-29/30, LubanCat-5)

- Board `colcon build`: all 7 packages built; `ctest` for `robot_webrtc` and
  `robot_calibration` passed (targeted new/changed tests: `test_eis_calibration`,
  `test_av_node_calibration`, `test_av_node_audio`, `test_telemetry_state`,
  `test_telemetry_publisher`, `test_calibration_record`).
- Calibration run wrote persistent `/home/cat/robot-calibration/calibration.yaml`
  (`calibration_version: t23-20261230T030757Z`, schema `robot-calibration-v1`) and
  `imu_calibration.yaml` (static 10 s, 200 Hz via `/robot_webrtc/av/imu_debug`).
  The record is intentionally incomplete (camera intrinsics/extrinsics/timing and
  per-frame exposure are not physically calibrated yet), so EIS stays bypassed by design;
  full EIS enablement remains ticket 24.
- Demo console run: signaling `ws://127.0.0.1:18080/ws`, real `robot_webrtc_av` +
  `robot_webrtc_data`, real camera `/dev/video11` and MPU6050; Chromium
  `Chrome/151.0.7922.169`; video 1024x576 at 15 fps, `video.currentTime` 8.309 → 10.341 s;
  telemetry health carried `calibration_version: t23-20261230T030757Z`; services included
  `av=degraded` (EIS calibration incomplete), `data=ok`, `capture/encode/rknn/webrtc=ok`;
  console errors 0. Log tails are saved with JWT/pairing tokens redacted (`<redacted>`).

## Boundaries recorded honestly

- No physical checkerboard camera calibration or camera-IMU motion calibration was
  performed in this run; `calibrate_camera.py` and `calibrate_camera_imu.py` self-tests
  passed, and `calibrate_imu.py` ran for real against the camera-back MPU6050. Producing a
  complete physical calibration remains an operator task; EIS stays bypassed until then
  (ticket 24).
- Board services were exercised through `systemctl --user` because the board user has no
  root; the system-level install/systemd path was verified statically and with the same
  unit templates in a user systemd instance. The root install of `/opt/robot_webrtc` and
  `/var/lib/robot_webrtc` was not executed in this run.
- The VPS rollback check used a temporary copy of `deploy/vps` and a recording `docker`
  shim because Docker is not installed on the board/workstation; it verified the script
  invocations, tag propagation, marker rotation, and that rollback neither rebuilds nor
  deletes volumes.
- The demo console used a local HTTP signaling server (no HTTPS/Caddy, no coturn/TURN
  relay, no external network) and headless Chromium; it verified real WebRTC AV video/audio
  tracks and Data control/telemetry channels on loopback, not WAN TURN or long-duration
  stability.
- The simulation launch was verified statically (source/args reject `use_av:=true`); a
  live Gazebo run was attempted on the board and Gazebo segfaulted/OOM'd the board desktop
  environment, so it is not repeated by default (`retirement_acceptance.py` has an
  opt-in `--run-sim` only). The simulator remains intended for the VM Docker environment
  documented in `docs/hardware/VM-SIMULATION.md`.
