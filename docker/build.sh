#!/usr/bin/env bash
# build.sh — 构建 ROS2 Jazzy 镜像
#
# 用法:
#   ./docker/build.sh              # 默认 tag: robot-jazzy:latest
#   ./docker/build.sh mytag        # 自定义 tag
#
# 说明:
#   基础镜像用 ubuntu:noble（小，国内镜像源稳定），ROS2 通过 apt 安装。
#   官方 ros:jazzy 镜像的大层在国内源上反复失败，不可靠。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

IMAGE="${1:-robot-jazzy:latest}"
BASE="${ROS_BASE_IMAGE:-docker.1panel.live/library/ubuntu:noble}"
BASE_LOCAL="ubuntu:noble"

# 1. 拉基础镜像（已在本地则跳过）
if ! docker image inspect "${BASE_LOCAL}" >/dev/null 2>&1; then
  if ! docker image inspect "${BASE}" >/dev/null 2>&1; then
    echo "[build.sh] 拉取基础镜像 ${BASE}"
    docker pull "${BASE}"
  fi
  docker tag "${BASE}" "${BASE_LOCAL}"
fi

# 2. 构建
echo "[build.sh] 构建 ${IMAGE}"
docker build \
  -f "${SCRIPT_DIR}/Dockerfile.jazzy" \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  --network host \
  -t "${IMAGE}" \
  "${SCRIPT_DIR}"

echo
echo "[build.sh] 完成: ${IMAGE}"
echo "  启动: ./docker/run.sh"
