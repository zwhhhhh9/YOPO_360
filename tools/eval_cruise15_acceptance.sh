#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 3 ]]; then
  echo "Usage: $0 PROFILE TRIAL EPOCH [DURATION_S] [FIRST_PORT]" >&2
  exit 2
fi

profile=$1
trial=$2
epoch=$3
duration=${4:-60}
first_port=${5:-11600}
workspace=${YOPO_WORKSPACE:-/workspace/YOPO}
run=0

# Primary 15 Hz contract: 20 seeds for ordinary static obstacle fields.
for scenario in sparse medium; do
  for seed in $(seq 0 19); do
    "$workspace/tools/eval_x5_candidate.sh" \
      "$profile" "$trial" "$epoch" "$duration" \
      "$((first_port + run))" "$seed" "$scenario" 15
    run=$((run + 1))
  done
done

# Terminal contract: reachable dense goals must arrive; blocked goals must
# terminate as an explicit near-goal safe stop rather than false success.
for scenario in dense_reachable dense_blocked; do
  for seed in $(seq 0 9); do
    "$workspace/tools/eval_x5_candidate.sh" \
      "$profile" "$trial" "$epoch" "$duration" \
      "$((first_port + run))" "$seed" "$scenario" 15
    run=$((run + 1))
  done
done

/opt/venv/bin/python "$workspace/tools/summarize_dense_goals.py" \
  "$workspace/results/cruise15/YOPO_${trial}/epoch${epoch}/depth15hz" \
  --check
