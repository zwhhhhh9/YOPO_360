#!/bin/bash
set -e

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 {train|eval} {E0|E2|E3|E4} [arguments...]" >&2
  exit 2
fi

mode=$1
experiment=$2
workspace=/workspace/YOPO
result_root=$workspace/results/yopo360_15ms_2day

case "$experiment" in
  E0)
    profile=x5_level_10m_a8.yaml
    trial=36
    epoch=20
    ;;
  E2)
    profile=x5_level_16m_a12.yaml
    trial=50
    epoch=5
    ;;
  E3)
    profile=x5_level_18m_a15.yaml
    trial=51
    epoch=5
    ;;
  E4)
    profile=x5_level_18m_a12.yaml
    trial=52
    epoch=5
    ;;
  *)
    echo "Unknown experiment: $experiment" >&2
    exit 2
    ;;
esac

run_dir=$result_root/$experiment
mkdir -p "$run_dir"
"/opt/venv/bin/python" "$workspace/tools/check_sim_yopo_depth_match.py" "$profile"
cp "$workspace/YOPO/config/$profile" "$run_dir/config_snapshot.yaml"

case "$mode" in
  train)
    if [ "$experiment" = E0 ]; then
      echo "E0 is the immutable YOPO_36 baseline and is not retrained." >&2
      exit 2
    fi
    additional_epochs=${3:-10}
    cd "$workspace/YOPO"
    if compgen -G "saved/YOPO_${trial}/epoch*.pth" >/dev/null; then
      if [ "${RESUME:-0}" != "1" ]; then
        echo "YOPO_${trial} already has checkpoints; set RESUME=1 to continue." >&2
        exit 3
      fi
      YOPO_RESUME=1 YOPO_SAVE_INTERVAL=10 \
        /opt/venv/bin/python train_yopo.py \
        --output_trial="$trial" --config="$profile" \
        --additional-epochs="$additional_epochs" \
        2>&1 | tee "$run_dir/train.log"
    else
      YOPO_SAVE_INTERVAL=10 \
        /opt/venv/bin/python train_yopo.py \
        --pretrained=1 --trial=36 --epoch=20 \
        --output_trial="$trial" --config="$profile" \
        --additional-epochs="$additional_epochs" \
        2>&1 | tee "$run_dir/train.log"
    fi
    ;;
  eval)
    duration=${3:-10}
    port=${4:-11350}
    seed=${5:-3}
    "$workspace/tools/eval_x5_candidate.sh" \
      "$profile" "$trial" "$epoch" "$duration" "$port" "$seed" \
      | tee "$run_dir/eval_seed${seed}.json"
    ;;
  *)
    echo "Unknown mode: $mode" >&2
    exit 2
    ;;
esac
