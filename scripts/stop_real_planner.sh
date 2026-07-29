#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
if ! docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  echo "Container '$CONTAINER_NAME' does not exist; real planner is not running."
  exit 0
fi
if [[ $(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}') != true ]]; then
  echo "Container '$CONTAINER_NAME' is stopped; real planner is not running."
  exit 0
fi
docker exec "$CONTAINER_NAME" \
  bash /workspace/YOPO/scripts/run_real_planner_in_container.sh stop
