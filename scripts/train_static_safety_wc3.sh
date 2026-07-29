#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
ACTION=${1:-start}
[[ $ACTION == start || $ACTION == resume ]] || {
  echo "Usage: $0 [start|resume]" >&2
  exit 2
}

"$SCRIPT_DIR/start_container.sh"
docker exec "$CONTAINER_NAME" \
  /opt/venv/bin/python /workspace/YOPO/tools/check_sim_yopo_depth_match.py \
    x5_cruise15_18m_a12_mask_wc3.yaml
if [[ $ACTION == start ]]; then
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_SAVE_INTERVAL=10 /opt/venv/bin/python train_yopo.py \
      --pretrained=1 --trial=54 --epoch=30 \
      --output_trial=55 \
      --config=x5_cruise15_18m_a12_mask_wc3.yaml \
      --finetune-reset-optimizer \
      --additional-epochs=10 \
      2>&1 | tee /workspace/YOPO/results/cruise15/train_YOPO_55_wc3_epoch10.log
  "
else
  marker="$SCRIPT_DIR/../results/cruise15/promotion_static_wc3_epoch10.json"
  /usr/bin/python3 - "$marker" <<'PY'
import json
import pathlib
import sys

path = pathlib.Path(sys.argv[1])
decision = json.loads(path.read_text(encoding="utf-8"))
if decision.get("epoch") != 10 or decision.get("promote") is not True:
    raise SystemExit(f"Refusing wc3 resume: promotion gate failed: {path}")
print(f"Static-safety promotion gate passed: {path}")
PY
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_RESUME=1 YOPO_SAVE_INTERVAL=10 /opt/venv/bin/python train_yopo.py \
      --output_trial=55 \
      --config=x5_cruise15_18m_a12_mask_wc3.yaml \
      --additional-epochs=10 \
      2>&1 | tee -a /workspace/YOPO/results/cruise15/train_YOPO_55_wc3_resume.log
  "
fi
