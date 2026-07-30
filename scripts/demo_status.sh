#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}

if ! docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "Container: $CONTAINER_NAME (missing)"
  exit 1
fi

RUNNING=$(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}')
echo "Container: $CONTAINER_NAME (running=$RUNNING)"
if [[ $RUNNING != true ]]; then
  exit 1
fi

docker exec "$CONTAINER_NAME" \
  bash /workspace/YOPO/scripts/run_demo_in_container.sh status
