#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SCRIPT_DIR/.." && pwd)
CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}

usage() {
  cat <<'EOF'
Usage:
  scripts/train_planning_accel_candidate.sh start  s60|a14|a16|a14_accmix
  scripts/train_planning_accel_candidate.sh resume s60|a14|a16|a14_accmix [5|10]

start always trains 10 new epochs with a reset optimizer. a14 branches directly
from frozen YOPO_55/e10; a16/accmix require the a14 promotion marker.
EOF
}

[[ $# -ge 2 && $# -le 3 ]] || { usage >&2; exit 2; }
ACTION=$1
CANDIDATE=$2
EPOCHS=${3:-10}
[[ $ACTION == start || $ACTION == resume ]] || { usage >&2; exit 2; }
[[ $EPOCHS == 5 || $EPOCHS == 10 ]] || {
  echo "resume epochs must be 5 or 10" >&2
  exit 2
}

case "$CANDIDATE" in
  s60)
    TRIAL=64
    CONFIG=x5_cruise15_18m_a12_mask_wc3_s60.yaml
    PARENT_TRIAL=55
    PARENT_EPOCH=10
    EXPECTED_PARENT_SHA=4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6
    ;;
  a14)
    TRIAL=65
    CONFIG=x5_cruise15_18m_a14_mask_wc3.yaml
    PARENT_TRIAL=55
    PARENT_EPOCH=10
    EXPECTED_PARENT_SHA=4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6
    ;;
  a16)
    TRIAL=66
    CONFIG=x5_cruise15_18m_a16_mask_wc3.yaml
    MARKER=$REPO_ROOT/results/planning_accel/promotion_a14.json
    ;;
  a14_accmix)
    TRIAL=67
    CONFIG=x5_cruise15_18m_a14_mask_wc3_accmix.yaml
    MARKER=$REPO_ROOT/results/planning_accel/promotion_a14.json
    A16_MARKER=$REPO_ROOT/results/planning_accel/promotion_a16.json
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

if [[ $ACTION == start && ( $CANDIDATE == a16 || $CANDIDATE == a14_accmix ) ]]; then
  [[ -f $MARKER ]] || { echo "Missing parent promotion marker: $MARKER" >&2; exit 3; }
  read -r PARENT_TRIAL PARENT_EPOCH EXPECTED_PARENT_SHA < <(
    /usr/bin/python3 - "$MARKER" <<'PY'
import json, pathlib, sys
data = json.loads(pathlib.Path(sys.argv[1]).read_text(encoding="utf-8"))
if data.get("promote") is not True:
    raise SystemExit("parent candidate was not promoted")
print(data["trial"], data["epoch"], data["checkpoint_sha256"])
PY
  )
  if [[ $CANDIDATE == a14_accmix && -f $A16_MARKER ]]; then
    /usr/bin/python3 - "$A16_MARKER" <<'PY'
import json, pathlib, sys
data = json.loads(pathlib.Path(sys.argv[1]).read_text(encoding="utf-8"))
if data.get("promote") is True:
    raise SystemExit("a16 was promoted; a14_accmix is intentionally disabled")
PY
  fi
fi

"$SCRIPT_DIR/start_container.sh"
docker exec "$CONTAINER_NAME" \
  /opt/venv/bin/python /workspace/YOPO/tools/check_sim_yopo_depth_match.py \
  "$CONFIG"
docker exec "$CONTAINER_NAME" mkdir -p /workspace/YOPO/results/planning_accel

if [[ $ACTION == start ]]; then
  PARENT=/workspace/YOPO/YOPO/saved/YOPO_${PARENT_TRIAL}/epoch${PARENT_EPOCH}.pth
  ACTUAL_SHA=$(docker exec "$CONTAINER_NAME" sha256sum "$PARENT" | awk '{print $1}')
  [[ $ACTUAL_SHA == "$EXPECTED_PARENT_SHA" ]] || {
    echo "Parent checkpoint SHA mismatch: $ACTUAL_SHA" >&2
    exit 4
  }
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_SAVE_INTERVAL=5 /opt/venv/bin/python train_yopo.py \
      --pretrained=1 --trial='$PARENT_TRIAL' --epoch='$PARENT_EPOCH' \
      --output_trial='$TRIAL' --config='$CONFIG' \
      --learning-rate=3e-5 --finetune-reset-optimizer \
      --additional-epochs=10 \
      2>&1 | tee '/workspace/YOPO/results/planning_accel/train_${CANDIDATE}.log'
  "
else
  docker exec "$CONTAINER_NAME" bash -lc "
    set -o pipefail
    cd /workspace/YOPO/YOPO
    YOPO_RESUME=1 YOPO_SAVE_INTERVAL=5 /opt/venv/bin/python train_yopo.py \
      --output_trial='$TRIAL' --config='$CONFIG' \
      --learning-rate=3e-5 --additional-epochs='$EPOCHS' \
      2>&1 | tee -a '/workspace/YOPO/results/planning_accel/train_${CANDIDATE}.log'
  "
fi
