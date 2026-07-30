#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SCRIPT_DIR/.." && pwd)

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
TRIAL=55
EPOCH=10
CONFIG=x5_cruise15_18m_a12_mask_wc3.yaml
MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11311}
ODOM_TOPIC=/vins_estimator/imu_propagate
DEPTH_TOPIC=/depth_image
MASK_TOPIC=/depth_mask
CTRL_TOPIC=/so3_control/pos_cmd
CONTROL_RATE_HZ=200
START_RVIZ=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: scripts/start_real_planner.sh [options]

Starts only the YOPO planner against an already-running real ROS stack.
It does not start roscore, the camera driver, state estimator or flight controller.

Options:
  --trial N          Checkpoint trial number (default: 55)
  --epoch N          Checkpoint epoch number (default: 10)
  --config FILE      Config basename under YOPO/config
  --master-uri URI   Existing real ROS master (default: $ROS_MASTER_URI or :11311)
  --odom-topic TOPIC Real NWU odometry topic (default: /vins_estimator/imu_propagate)
  --depth-topic TOPIC  ERP depth topic (default: /depth_image)
  --mask-topic TOPIC   ERP validity-mask topic (default: /depth_mask)
  --ctrl-topic TOPIC   Position-command topic (default: /so3_control/pos_cmd)
  --control-rate-hz N  Trajectory command publish rate (default: 200)
  --rviz             Also start RViz (off by default to reduce onboard load)
  --dry-run          Validate local inputs and print the resolved configuration
  -h, --help         Show this help

The real camera/leveling pipeline should publish synchronized depth and mask at
15 Hz. The planner reports the measured rate but does not restrict startup based
on it, and it processes every accepted frame without resampling.
EOF
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

require_uint() {
  local name=$1
  local value=$2
  [[ $value =~ ^[0-9]+$ ]] || die "$name must be a non-negative integer: $value"
}

require_topic() {
  local name=$1
  local value=$2
  [[ $value =~ ^/[A-Za-z0-9_/]+$ ]] || die "$name is not a valid absolute ROS topic: $value"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --trial) TRIAL=${2:?}; shift 2 ;;
    --epoch) EPOCH=${2:?}; shift 2 ;;
    --config) CONFIG=${2:?}; shift 2 ;;
    --master-uri) MASTER_URI=${2:?}; shift 2 ;;
    --odom-topic) ODOM_TOPIC=${2:?}; shift 2 ;;
    --depth-topic) DEPTH_TOPIC=${2:?}; shift 2 ;;
    --mask-topic) MASK_TOPIC=${2:?}; shift 2 ;;
    --ctrl-topic) CTRL_TOPIC=${2:?}; shift 2 ;;
    --control-rate-hz) CONTROL_RATE_HZ=${2:?}; shift 2 ;;
    --rviz) START_RVIZ=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown option: $1" ;;
  esac
done

require_uint trial "$TRIAL"
require_uint epoch "$EPOCH"
(( TRIAL > 0 && EPOCH > 0 )) || die "trial and epoch must be greater than zero"
[[ $CONFIG == "$(basename -- "$CONFIG")" ]] ||
  die "--config must be a basename under YOPO/config"
[[ $CONFIG =~ ^[A-Za-z0-9_.-]+$ ]] || die "invalid config basename: $CONFIG"
[[ $MASTER_URI =~ ^http://[A-Za-z0-9._-]+:[0-9]+/?$ ]] ||
  die "--master-uri must look like http://HOST:PORT"
require_topic odom-topic "$ODOM_TOPIC"
require_topic depth-topic "$DEPTH_TOPIC"
require_topic mask-topic "$MASK_TOPIC"
require_topic ctrl-topic "$CTRL_TOPIC"
[[ $CONTROL_RATE_HZ =~ ^[0-9]+([.][0-9]+)?$ ]] ||
  die "control-rate-hz must be a positive number"
awk -v value="$CONTROL_RATE_HZ" 'BEGIN { exit !(value > 0.0) }' ||
  die "control-rate-hz must be greater than zero"

[[ -f "$REPO_ROOT/YOPO/config/$CONFIG" ]] ||
  die "config does not exist: $REPO_ROOT/YOPO/config/$CONFIG"
[[ -f "$REPO_ROOT/YOPO/saved/YOPO_${TRIAL}/epoch${EPOCH}.pth" ]] ||
  die "checkpoint does not exist: $REPO_ROOT/YOPO/saved/YOPO_${TRIAL}/epoch${EPOCH}.pth"

cat <<EOF
YOPO real-planner configuration
  mode       : real hardware
  repository : $REPO_ROOT
  container  : $CONTAINER_NAME
  policy     : YOPO_${TRIAL}/epoch${EPOCH}.pth
  config     : $CONFIG
  ROS master : $MASTER_URI
  odometry   : $ODOM_TOPIC
  depth/mask : $DEPTH_TOPIC + $MASK_TOPIC
  command    : $CTRL_TOPIC
  control rate: $CONTROL_RATE_HZ Hz
  depth target: 15 Hz (diagnostic only; does not gate startup)
  replanning : one inference per accepted depth frame
  RViz       : $([[ $START_RVIZ -eq 1 ]] && echo enabled || echo disabled)
EOF

if [[ $DRY_RUN -eq 1 ]]; then
  echo "Dry run complete; Docker and ROS state were not changed."
  exit 0
fi

bash "$SCRIPT_DIR/start_container.sh"
docker exec "$CONTAINER_NAME" \
  bash /workspace/YOPO/scripts/run_real_planner_in_container.sh start \
  --trial "$TRIAL" \
  --epoch "$EPOCH" \
  --config "$CONFIG" \
  --master-uri "$MASTER_URI" \
  --odom-topic "$ODOM_TOPIC" \
  --depth-topic "$DEPTH_TOPIC" \
  --mask-topic "$MASK_TOPIC" \
  --ctrl-topic "$CTRL_TOPIC" \
  --control-rate-hz "$CONTROL_RATE_HZ" \
  --rviz "$START_RVIZ"
