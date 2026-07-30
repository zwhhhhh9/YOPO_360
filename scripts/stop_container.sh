#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
remove=0
[[ ${1:-} == "--remove" ]] && remove=1

if ! docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "Container '$CONTAINER_NAME' does not exist."
  exit 0
fi

if [[ $(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}') == true ]]; then
  docker exec "$CONTAINER_NAME" \
    bash /workspace/YOPO/scripts/run_demo_in_container.sh stop >/dev/null 2>&1 || true
  docker stop "$CONTAINER_NAME" >/dev/null
  echo "Stopped container '$CONTAINER_NAME'."
else
  echo "Container '$CONTAINER_NAME' is already stopped."
fi

if [[ $remove -eq 1 ]]; then
  docker rm "$CONTAINER_NAME" >/dev/null
  echo "Removed container '$CONTAINER_NAME'. Repository files are preserved."
fi
