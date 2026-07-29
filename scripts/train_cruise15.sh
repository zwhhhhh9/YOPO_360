#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
mode=${1:-}
action=${2:-start}

case "$mode" in
  control)
    trial=53
    config=x5_cruise15_18m_a12_control.yaml
    ;;
  mask)
    trial=54
    config=x5_cruise15_18m_a12_mask.yaml
    ;;
  *)
    echo "Usage: $0 {control|mask} [start|resume]" >&2
    exit 2
    ;;
esac
[[ $action == start || $action == resume ]] || {
  echo "Second argument must be start or resume." >&2
  exit 2
}

"$SCRIPT_DIR/start_container.sh"
docker exec "$CONTAINER_NAME" mkdir -p /workspace/YOPO/results/cruise15
docker exec "$CONTAINER_NAME" \
  /opt/venv/bin/python /workspace/YOPO/tools/check_sim_yopo_depth_match.py "$config"
if [[ $mode == mask ]]; then
  docker exec "$CONTAINER_NAME" \
    /opt/venv/bin/python /workspace/YOPO/tools/check_mask_augmentation.py \
      --config "$config" \
      --output /workspace/YOPO/results/cruise15/mask_augmentation_stats.json
fi

if [[ $action == start ]]; then
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_SAVE_INTERVAL=10 /opt/venv/bin/python train_yopo.py \
      --pretrained=1 --trial=52 --epoch=5 \
      --output_trial='$trial' --config='$config' \
      --additional-epochs=10 \
      2>&1 | tee /workspace/YOPO/results/cruise15/train_YOPO_${trial}_epoch10.log
  "
else
  checkpoint_dir="$SCRIPT_DIR/../YOPO/saved/YOPO_${trial}"
  latest_epoch=$(
    find "$checkpoint_dir" -maxdepth 1 -type f -name 'epoch*.pth' -printf '%f\n' \
      | sed -n 's/^epoch\([0-9][0-9]*\)\.pth$/\1/p' \
      | sort -n | tail -n 1
  )
  [[ -n $latest_epoch ]] || {
    echo "No resumable checkpoint found in $checkpoint_dir" >&2
    exit 1
  }
  marker="$SCRIPT_DIR/../results/cruise15/promotion_epoch${latest_epoch}.json"
  /usr/bin/python3 - "$marker" "$latest_epoch" <<'PY'
import json
import pathlib
import sys

path = pathlib.Path(sys.argv[1])
epoch = int(sys.argv[2])
if not path.is_file():
    raise SystemExit(
        f"Refusing resume: missing promotion decision for epoch{epoch}: {path}"
    )
decision = json.loads(path.read_text(encoding="utf-8"))
if decision.get("epoch") != epoch or decision.get("promote") is not True:
    raise SystemExit(
        f"Refusing resume: epoch{epoch} has not passed the promotion gate"
    )
print(f"Promotion gate passed for epoch{epoch}: {path}")
PY
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_RESUME=1 YOPO_SAVE_INTERVAL=10 /opt/venv/bin/python train_yopo.py \
      --output_trial='$trial' --config='$config' \
      --additional-epochs=10 \
      2>&1 | tee -a /workspace/YOPO/results/cruise15/train_YOPO_${trial}_resume.log
  "
fi
