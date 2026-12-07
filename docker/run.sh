#!/usr/bin/env bash
# run.sh — 启动 ROS2 Jazzy 容器（带图形界面）
#
# 用法:
#   ./docker/run.sh                 # 交互式 shell
#   ./docker/run.sh bash -lc "ros2 launch robot_sim simulation.launch.py"
#   ./docker/run.sh rviz2
#
# 设计要点（避免残留与冲突）：
#   1. 容器名固定 + 启动前清理 -> 不会累积同名容器
#   2. --rm 退出即删 -> 不留垃圾容器
#   3. --ipc=host 解决 DDS 共享内存；网络仍隔离
#   4. ROS_DOMAIN_ID 默认 42，与宿主 humble(0) 隔离，不会串话题
#   5. 独立 XAUTHORITY 临时文件，不污染宿主 ~/.Xauthority
#   6. 以宿主 UID 运行 -> 工作区产物不变成 root 所有
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

IMAGE="${ROS_IMAGE:-robot-jazzy:latest}"
CONTAINER_NAME="${ROS_CONTAINER:-robot-jazzy}"
WORKSPACE="${PROJECT_DIR}/app"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# ── 1. 清理同名残留容器 ──────────────────────────────────────
if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
  echo "[run.sh] 清理残留容器 ${CONTAINER_NAME}"
  docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
fi

# ── 2. 准备 X11 授权（独立临时文件）──────────────────────────
XAUTH_FILE="$(mktemp /tmp/.docker.xauth.XXXXXX)"
cleanup() {
  rm -f "${XAUTH_FILE}"
  # 撤销临时授权，避免 xhost 累积
  xhost -SI:localuser:"$(id -un)" >/dev/null 2>&1 || true
}
trap cleanup EXIT

DISPLAY_VAL="${DISPLAY:-:0}"
if [ -n "${DISPLAY:-}" ]; then
  xhost +SI:localuser:"$(id -un)" >/dev/null 2>&1 || true
  xauth nlist "${DISPLAY_VAL}" 2>/dev/null | sed -e 's/^..../ffff/' | \
    xauth -f "${XAUTH_FILE}" nmerge - 2>/dev/null || true
  chmod 644 "${XAUTH_FILE}" 2>/dev/null || true
fi

# ── 3. 组装 docker run 参数 ──────────────────────────────────
DOCKER_ARGS=(
  --rm
  --name "${CONTAINER_NAME}"
  --hostname robot-jazzy
  --interactive --tty
  -e "DISPLAY=${DISPLAY_VAL}"
  -e QT_X11_NO_MITSHM=1
  -e XAUTHORITY=/tmp/.docker.xauth
  -v "${XAUTH_FILE}:/tmp/.docker.xauth:ro"
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw
  --ipc=host
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  -v "${WORKSPACE}:/workspace:rw"
  -w /workspace
  --user "$(id -u):$(id -g)"
  -e HOME=/tmp/ros-home
)

# DRI 设备存在才挂载（不存在时挂载会直接失败）
if [ -e /dev/dri ]; then
  DOCKER_ARGS+=(--device /dev/dri)
fi

# ── 4. 启动 ─────────────────────────────────────────────────
CMD=("$@")
if [ ${#CMD[@]} -eq 0 ]; then
  CMD=(bash)
fi

exec docker run "${DOCKER_ARGS[@]}" "${IMAGE}" "${CMD[@]}"
