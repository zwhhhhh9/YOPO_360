#!/usr/bin/env bash
set -euo pipefail

WORKSPACE=/workspace/YOPO
SESSION=yopo-real
STATE_FILE=/tmp/yopo_real_planner_state

die() {
  echo "ERROR: $*" >&2
  exit 1
}

set +u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
set -u

wait_for_topic() {
  local topic=$1
  local timeout_s=$2
  local deadline=$((SECONDS + timeout_s))
  while (( SECONDS < deadline )); do
    if rostopic list 2>/dev/null | grep -Fxq "$topic"; then
      return 0
    fi
    sleep 0.25
  done
  die "required real-hardware topic did not appear: $topic"
}

launch_first_window() {
  local name=$1
  local command=$2
  local quoted
  printf -v quoted '%q' "$command"
  tmux new-session -d -s "$SESSION" -n "$name" "bash -lc $quoted"
  tmux set-option -t "$SESSION" remain-on-exit on
}

launch_window() {
  local name=$1
  local command=$2
  local quoted
  printf -v quoted '%q' "$command"
  tmux new-window -d -t "$SESSION" -n "$name" "bash -lc $quoted"
}

start_real() {
  local trial=55
  local epoch=10
  local config=x5_cruise15_18m_a12_mask_wc3.yaml
  local master_uri=http://127.0.0.1:11311
  local odom_topic=/vins_estimator/imu_propagate
  local depth_topic=/depth_image
  local mask_topic=/depth_mask
  local ctrl_topic=/so3_control/pos_cmd
  local control_rate_hz=200
  local start_rviz=0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --trial) trial=$2; shift 2 ;;
      --epoch) epoch=$2; shift 2 ;;
      --config) config=$2; shift 2 ;;
      --master-uri) master_uri=$2; shift 2 ;;
      --odom-topic) odom_topic=$2; shift 2 ;;
      --depth-topic) depth_topic=$2; shift 2 ;;
      --mask-topic) mask_topic=$2; shift 2 ;;
      --ctrl-topic) ctrl_topic=$2; shift 2 ;;
      --control-rate-hz) control_rate_hz=$2; shift 2 ;;
      --rviz) start_rviz=$2; shift 2 ;;
      *) die "unknown real-planner option: $1" ;;
    esac
  done

  [[ $trial =~ ^[0-9]+$ && $epoch =~ ^[0-9]+$ ]] ||
    die "trial and epoch must be integers"
  [[ $config =~ ^[A-Za-z0-9_.-]+$ ]] || die "invalid config basename"
  [[ $master_uri =~ ^http://[A-Za-z0-9._-]+:[0-9]+/?$ ]] ||
    die "invalid ROS master URI"
  local topic
  for topic in "$odom_topic" "$depth_topic" "$mask_topic" "$ctrl_topic"; do
    [[ $topic =~ ^/[A-Za-z0-9_/]+$ ]] || die "invalid ROS topic: $topic"
  done
  [[ $control_rate_hz =~ ^[0-9]+([.][0-9]+)?$ ]] ||
    die "control-rate-hz must be a positive number"
  awk -v value="$control_rate_hz" 'BEGIN { exit !(value > 0.0) }' ||
    die "control-rate-hz must be greater than zero"
  [[ $start_rviz == 0 || $start_rviz == 1 ]] || die "--rviz must be 0 or 1"
  [[ -f "$WORKSPACE/YOPO/config/$config" ]] || die "config is missing"
  [[ -f "$WORKSPACE/YOPO/saved/YOPO_${trial}/epoch${epoch}.pth" ]] ||
    die "checkpoint is missing"
  command -v tmux >/dev/null 2>&1 || die "tmux is not installed"
  tmux has-session -t "$SESSION" 2>/dev/null &&
    die "tmux session '$SESSION' already exists; run scripts/stop_real_planner.sh"

  export ROS_MASTER_URI=$master_uri
  rosparam list >/dev/null 2>&1 ||
    die "real ROS master is not reachable at $ROS_MASTER_URI"
  wait_for_topic "$odom_topic" 15
  wait_for_topic "$depth_topic" 15
  wait_for_topic "$mask_topic" 15

  local timestamp
  timestamp=$(date +%Y%m%d_%H%M%S)
  local log_dir="$WORKSPACE/logs/real/$timestamp"
  mkdir -p "$log_dir"
  {
    printf 'ROS_MASTER_URI=%q\n' "$ROS_MASTER_URI"
    printf 'TRIAL=%q\n' "$trial"
    printf 'EPOCH=%q\n' "$epoch"
    printf 'CONFIG=%q\n' "$config"
    printf 'CONTROL_RATE_HZ=%q\n' "$control_rate_hz"
    printf 'LOG_DIR=%q\n' "$log_dir"
  } > "$STATE_FILE"

  local ros_setup="source /opt/ros/noetic/setup.bash; export ROS_MASTER_URI='$ROS_MASTER_URI'"
  launch_first_window planner \
    "set -o pipefail; $ros_setup; cd '$WORKSPACE/YOPO'; export YOPO_CONFIG='$config'; /opt/venv/bin/python test_yopo_ros.py --trial='$trial' --epoch='$epoch' --leveled_depth=1 --runtime-mode=real --expected-depth-fps=15 --control-rate-hz='$control_rate_hz' --odom-topic='$odom_topic' --depth-topic='$depth_topic' --mask-topic='$mask_topic' --ctrl-topic='$ctrl_topic' --visualize=0 2>&1 | tee '$log_dir/planner.log'"

  if [[ $start_rviz == 1 ]]; then
    launch_window rviz \
      "set -o pipefail; $ros_setup; source '$WORKSPACE/Controller/devel/setup.bash'; cd '$WORKSPACE/YOPO'; rviz -d yopo.rviz 2>&1 | tee '$log_dir/rviz.log'"
  fi

  echo "YOPO real planner is starting."
  echo "  Required rate : synchronized depth/mask at 15 Hz"
  echo "  Control rate  : ${control_rate_hz} Hz"
  echo "  Diagnostics   : /yopo_net/flight_status"
  echo "  Logs          : $log_dir"
  echo "  Inspect       : docker exec -it yopo360 tmux attach -t $SESSION"
  echo "WARNING: this starts the planner only and does not approve 15 m/s real flight."
}

stop_real() {
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    tmux kill-session -t "$SESSION"
    echo "Stopped YOPO real-planner tmux session '$SESSION'."
  else
    echo "YOPO real-planner tmux session '$SESSION' is not running."
  fi
  rm -f "$STATE_FILE"
}

case "${1:-}" in
  start) shift; start_real "$@" ;;
  stop) stop_real ;;
  *) die "usage: run_real_planner_in_container.sh start [--control-rate-hz N] [options] | stop" ;;
esac
