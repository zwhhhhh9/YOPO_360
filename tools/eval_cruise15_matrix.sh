#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 3 ]]; then
  echo "Usage: $0 PROFILE TRIAL EPOCH [DURATION_S] [FIRST_PORT] [DEPTH_FPS]" >&2
  exit 2
fi

profile=$1
trial=$2
epoch=$3
duration=${4:-60}
first_port=${5:-11400}
depth_fps=${6:-33}
workspace=${YOPO_WORKSPACE:-/workspace/YOPO}
result_root=${YOPO_RESULT_ROOT:-$workspace/results/cruise15}

run=0
for scenario in clear sparse medium; do
  for seed in $(seq 0 9); do
    port=$((first_port + run))
    "$workspace/tools/eval_x5_candidate.sh" \
      "$profile" "$trial" "$epoch" "$duration" "$port" "$seed" "$scenario" \
      "$depth_fps"
    run=$((run + 1))
  done
done

/opt/venv/bin/python "$workspace/tools/summarize_cruise15.py" \
  "$result_root/YOPO_${trial}/epoch${epoch}/depth${depth_fps}hz" \
  --offline-control "$workspace/results/cruise15/offline_YOPO_53_epoch10.json" \
  --offline-candidate "$workspace/results/cruise15/offline_YOPO_${trial}_epoch${epoch}.json" \
  --check
