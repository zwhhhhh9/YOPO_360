#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
trial=${1:-54}
epoch=${2:-10}
config=${3:-x5_cruise15_18m_a12_mask.yaml}
depth_fps=${4:-33}

"$SCRIPT_DIR/start_container.sh"
docker exec "$CONTAINER_NAME" bash -lc "
  set -e
  source /opt/ros/noetic/setup.bash
  cd /workspace/YOPO/Simulator
  catkin_make -j\${YOPO_BUILD_JOBS:-2}
"
docker exec "$CONTAINER_NAME" bash -lc "
  set -e
  cd /workspace/YOPO/YOPO
  /opt/venv/bin/python eval_yopo_checkpoint.py \
    --trial 53 --epoch 10 \
    --config x5_cruise15_18m_a12_control.yaml \
    --output /workspace/YOPO/results/cruise15/offline_YOPO_53_epoch10.json
  /opt/venv/bin/python eval_yopo_checkpoint.py \
    --trial '$trial' --epoch '$epoch' \
    --config '$config' \
    --output /workspace/YOPO/results/cruise15/offline_YOPO_${trial}_epoch${epoch}.json
"
docker exec "$CONTAINER_NAME" \
  bash /workspace/YOPO/tools/eval_cruise15_matrix.sh \
    "$config" "$trial" "$epoch" 60 11400 "$depth_fps"
