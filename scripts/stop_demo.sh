#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}

if ! docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "Container '$CONTAINER_NAME' does not exist; no YOPO demo was stopped."
  exit 0
fi

if [[ $(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}') != true ]]; then
  echo "Container '$CONTAINER_NAME' is stopped; no YOPO demo is running."
  exit 0
fi

docker exec "$CONTAINER_NAME" \
  bash /workspace/YOPO/scripts/run_demo_in_container.sh stop
