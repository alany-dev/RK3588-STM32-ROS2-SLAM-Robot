#!/usr/bin/env bash
set -euo pipefail

MANAGED_LABEL=org.robot-jazzy-sim.managed
MANAGED_VALUE=true

if [[ $# -ne 1 ]]; then
	echo "Usage: bash app/docker/stop.sh <container-name>" >&2
	exit 2
fi
CONTAINER_NAME=$1

if ! LABEL_VALUE="$(docker container inspect --format "{{ index .Config.Labels \"$MANAGED_LABEL\" }}" "$CONTAINER_NAME" 2>/dev/null)"; then
	echo "Container not found: $CONTAINER_NAME" >&2
	exit 1
fi
if [[ "$LABEL_VALUE" != "$MANAGED_VALUE" || "$CONTAINER_NAME" != robot-jazzy-sim-* ]]; then
	echo "Refusing to stop a container not created by app/docker/run.sh: $CONTAINER_NAME" >&2
	exit 1
fi

docker stop --time 10 "$CONTAINER_NAME"
echo "The run.sh-owned container will be removed by docker run --rm."
