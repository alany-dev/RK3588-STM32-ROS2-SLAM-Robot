#!/usr/bin/env bash
set -euo pipefail

IMAGE=robot-jazzy-harmonic:local
MANAGED_LABEL=org.robot-jazzy-sim.managed
MANAGED_VALUE=true
DISPLAY="${DISPLAY:-:0}"
X11_SOCKET=/tmp/.X11-unix/X0

if [[ "$DISPLAY" != ":0" && "$DISPLAY" != ":0.0" ]]; then
	echo "This VMware launcher requires DISPLAY=:0 (got: $DISPLAY)." >&2
	exit 1
fi
DISPLAY=:0

if [[ "$(id -u)" -eq 0 ]]; then
	echo "Run this script as the logged-in desktop user, not root." >&2
	exit 1
fi

if [[ ! -S "$X11_SOCKET" ]]; then
	echo "X11 socket not found: $X11_SOCKET" >&2
	exit 1
fi

if ! command -v xauth >/dev/null 2>&1; then
	echo "xauth is required on the VMware host to grant this container X11 access." >&2
	exit 1
fi

XAUTH_CANDIDATES=()
if [[ -n "${XAUTHORITY:-}" ]]; then
	XAUTH_CANDIDATES+=("$XAUTHORITY")
fi
if [[ -n "${HOME:-}" ]]; then
	XAUTH_CANDIDATES+=("$HOME/.Xauthority")
fi
for candidate in "/run/user/$(id -u)"/.mutter-Xwaylandauth.*; do
	[[ -e "$candidate" ]] && XAUTH_CANDIDATES+=("$candidate")
done

XAUTH_SOURCE=""
for candidate in "${XAUTH_CANDIDATES[@]}"; do
	[[ -r "$candidate" ]] || continue
	if [[ -n "$(xauth -f "$candidate" nlist "$DISPLAY" 2>/dev/null)" ]]; then
		XAUTH_SOURCE="$candidate"
		break
	fi
done
if [[ -z "$XAUTH_SOURCE" ]]; then
	echo "No readable Xauthority file contains an entry for $DISPLAY." >&2
	exit 1
fi

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
	echo "Image not found; build it first with: bash app/docker/build.sh" >&2
	exit 1
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
mkdir -p "$APP_DIR/maps"
XAUTH_FILE="$(mktemp "${TMPDIR:-/tmp}/robot-jazzy-xauth.XXXXXX")"
chmod 600 "$XAUTH_FILE"
trap 'rm -f -- "$XAUTH_FILE"' EXIT

if ! xauth -f "$XAUTH_SOURCE" nlist "$DISPLAY" \
	| sed 's/^..../ffff/' \
	| xauth -f "$XAUTH_FILE" nmerge -; then
	echo "Could not copy the current X11 authorization entry." >&2
	exit 1
fi
if [[ ! -s "$XAUTH_FILE" ]]; then
	echo "No X11 authorization entry found for $DISPLAY in $XAUTH_SOURCE." >&2
	exit 1
fi

CONTAINER_NAME="robot-jazzy-sim-$(cat /proc/sys/kernel/random/uuid)"
printf 'Container: %s\n' "$CONTAINER_NAME"
printf 'Use this name in another terminal to inspect or stop this run.\n'

docker run --rm --init --interactive --tty \
	--name "$CONTAINER_NAME" \
	--label "$MANAGED_LABEL=$MANAGED_VALUE" \
	--platform linux/amd64 \
	--network none \
	--security-opt no-new-privileges \
	--user "$(id -u):$(id -g)" \
	--workdir /workspace \
	--mount "type=bind,source=$APP_DIR,target=/workspace" \
	--mount "type=bind,source=$X11_SOCKET,target=$X11_SOCKET,readonly" \
	--mount "type=bind,source=$XAUTH_FILE,target=/tmp/container.Xauthority,readonly" \
	--env DISPLAY=:0 \
	--env XAUTHORITY=/tmp/container.Xauthority \
	--env HOME=/tmp \
	--env QT_X11_NO_MITSHM=1 \
	--env LIBGL_ALWAYS_SOFTWARE=1 \
	--env ROS_DOMAIN_ID=42 \
	--env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
	"$IMAGE" bash
