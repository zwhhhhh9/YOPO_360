#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SCRIPT_DIR/.." && pwd)
CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
CONTAINER_IMAGE=${YOPO_CONTAINER_IMAGE:-ghcr.io/cn-ryw/yopo:sim-u2004-noetic-py38}

if docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  mount_source=$(docker inspect "$CONTAINER_NAME" --format \
    '{{range .Mounts}}{{if eq .Destination "/workspace/YOPO"}}{{.Source}}{{end}}{{end}}')
  [[ $mount_source == "$REPO_ROOT" ]] || {
    echo "ERROR: $CONTAINER_NAME mounts '$mount_source', expected '$REPO_ROOT'." >&2
    exit 1
  }
  if [[ $(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}') != true ]]; then
    docker start "$CONTAINER_NAME" >/dev/null
  fi
  echo "Container '$CONTAINER_NAME' is running."
  exit 0
fi

[[ -n ${DISPLAY:-} ]] || {
  echo "ERROR: DISPLAY is unset; RViz-capable container cannot be created." >&2
  exit 1
}
host_xauthority=${XAUTHORITY:-"$HOME/.Xauthority"}
[[ -r $host_xauthority ]] || {
  echo "ERROR: Xauthority is not readable: $host_xauthority" >&2
  exit 1
}

docker run -d \
  --name "$CONTAINER_NAME" \
  --gpus all \
  --network host \
  --workdir /workspace/YOPO \
  -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/tmp/.Xauthority \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v "$REPO_ROOT:/workspace/YOPO" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$host_xauthority:/tmp/.Xauthority:ro" \
  "$CONTAINER_IMAGE" sleep infinity >/dev/null
echo "Created and started container '$CONTAINER_NAME'."
