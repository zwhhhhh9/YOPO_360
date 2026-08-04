#!/usr/bin/env bash
set -euo pipefail

WORKSPACE=/workspace/YOPO
SESSION=yopo-demo
STATE_FILE=/tmp/yopo_demo_state

die() {
  echo "ERROR: $*" >&2
  exit 1
}

[[ -f /opt/ros/noetic/setup.bash ]] ||
  die "ROS Noetic setup is missing: /opt/ros/noetic/setup.bash"
# shellcheck disable=SC1091
set +u
source /opt/ros/noetic/setup.bash
set -u

usage() {
  cat <<'EOF'
Usage:
  run_demo_in_container.sh start --trial N --epoch N --config FILE --seed N --master-port N --depth-fps N --control-rate-hz N --max-tilt-deg N
  run_demo_in_container.sh stop
  run_demo_in_container.sh status

This is the container-side helper. Run scripts/start_demo.sh from the host for normal use.
EOF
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

wait_for_master() {
  local timeout_s=$1
  local deadline=$((SECONDS + timeout_s))
  while (( SECONDS < deadline )); do
    if rosparam list >/dev/null 2>&1; then
      return 0
    fi
    sleep 0.25
  done
  die "ROS master did not become ready within ${timeout_s}s"
}

wait_for_topic() {
  local topic=$1
  local timeout_s=$2
  local deadline=$((SECONDS + timeout_s))
  while (( SECONDS < deadline )); do
    if rostopic list 2>/dev/null | grep -Fxq "$topic"; then
      return 0
    fi
    if ! tmux has-session -t "$SESSION" 2>/dev/null; then
      die "tmux session exited while waiting for $topic"
    fi
    sleep 0.25
  done
  die "topic $topic did not become ready within ${timeout_s}s"
}

load_state() {
  [[ -f $STATE_FILE ]] || die "demo state file is missing: $STATE_FILE"
  # The state file is written only by this script from validated scalar values.
  # shellcheck disable=SC1090
  source "$STATE_FILE"
  export ROS_MASTER_URI
}

start_demo() {
  local trial=55
  local epoch=10
  local config=x5_cruise15_18m_a12_mask_wc3.yaml
  local seed=3
  local master_port=11320
  local depth_fps=33
  local control_rate_hz=200
  local max_tilt_deg=60.0

  while [[ $# -gt 0 ]]; do
    case "$1" in
      --trial)
        trial=$2
        shift 2
        ;;
      --epoch)
        epoch=$2
        shift 2
        ;;
      --config)
        config=$2
        shift 2
        ;;
      --seed)
        seed=$2
        shift 2
        ;;
      --master-port)
        master_port=$2
        shift 2
        ;;
      --depth-fps)
        depth_fps=$2
        shift 2
        ;;
      --control-rate-hz)
        control_rate_hz=$2
        shift 2
        ;;
      --max-tilt-deg)
        max_tilt_deg=$2
        shift 2
        ;;
      *)
        die "unknown start option: $1"
        ;;
    esac
  done

  [[ $trial =~ ^[0-9]+$ && $epoch =~ ^[0-9]+$ &&
     $seed =~ ^[0-9]+$ && $master_port =~ ^[0-9]+$ &&
     $depth_fps =~ ^[0-9]+$ ]] ||
    die "trial, epoch, seed, master-port and depth-fps must be integers"
  [[ $depth_fps == 15 || $depth_fps == 33 || $depth_fps == 50 ]] ||
    die "depth-fps must be one of: 15, 33, 50"
  [[ $control_rate_hz =~ ^[0-9]+([.][0-9]+)?$ ]] ||
    die "control-rate-hz must be a positive number"
  awk -v value="$control_rate_hz" 'BEGIN { exit !(value > 0.0) }' ||
    die "control-rate-hz must be greater than zero"
  [[ $max_tilt_deg =~ ^[0-9]+([.][0-9]+)?$ ]] ||
    die "max-tilt-deg must be a positive number"
  awk -v value="$max_tilt_deg" \
    'BEGIN { exit !(value > 0.0 && value <= 60.0) }' ||
    die "max-tilt-deg must be in (0, 60]"
  [[ $config =~ ^[A-Za-z0-9_.-]+$ ]] || die "invalid config basename: $config"
  [[ -f "$WORKSPACE/YOPO/config/$config" ]] ||
    die "config is missing: YOPO/config/$config"
  [[ -f "$WORKSPACE/YOPO/saved/YOPO_${trial}/epoch${epoch}.pth" ]] ||
    die "checkpoint is missing: YOPO/saved/YOPO_${trial}/epoch${epoch}.pth"
  /opt/venv/bin/python "$WORKSPACE/tools/check_sim_yopo_depth_match.py" "$config"
  [[ -x "$WORKSPACE/Controller/devel/lib/yopo_rviz_plugins" ||
     -f "$WORKSPACE/Controller/devel/lib/libyopo_rviz_plugins.so" ]] ||
    die "Controller is not built; rerun without --skip-build"
  [[ -x "$WORKSPACE/Simulator/devel/lib/sensor_simulator/sensor_simulator_cuda" ]] ||
    die "Simulator is not built; rerun without --skip-build"
  command -v tmux >/dev/null 2>&1 || die "tmux is not installed in the container"

  if tmux has-session -t "$SESSION" 2>/dev/null; then
    die "tmux session '$SESSION' already exists; use scripts/stop_demo.sh first"
  fi

  export ROS_MASTER_URI="http://127.0.0.1:$master_port"
  if python3 -c '
import socket
import sys

sock = socket.socket()
sock.settimeout(0.2)
sys.exit(0 if sock.connect_ex(("127.0.0.1", int(sys.argv[1]))) == 0 else 1)
' "$master_port"; then
    die "TCP port $master_port is already in use"
  fi
  if rosparam list >/dev/null 2>&1; then
    die "a ROS master is already responding on port $master_port"
  fi

  local timestamp
  timestamp=$(date +%Y%m%d_%H%M%S)
  local log_dir="$WORKSPACE/logs/demo/$timestamp"
  mkdir -p "$log_dir/ros"

  {
    printf 'ROS_MASTER_URI=%q\n' "$ROS_MASTER_URI"
    printf 'TRIAL=%q\n' "$trial"
    printf 'EPOCH=%q\n' "$epoch"
    printf 'CONFIG=%q\n' "$config"
    printf 'SEED=%q\n' "$seed"
    printf 'LOG_DIR=%q\n' "$log_dir"
    printf 'DEPTH_FPS=%q\n' "$depth_fps"
    printf 'CONTROL_RATE_HZ=%q\n' "$control_rate_hz"
    printf 'MAX_TILT_DEG=%q\n' "$max_tilt_deg"
  } > "$STATE_FILE"

  local started=0
  cleanup_failed_start() {
    local code=$?
    if [[ $code -ne 0 && $started -eq 1 ]]; then
      tmux kill-session -t "$SESSION" 2>/dev/null || true
    fi
    if [[ $code -ne 0 ]]; then
      rm -f "$STATE_FILE"
      echo "Startup failed; logs were kept at $log_dir" >&2
    fi
  }
  trap cleanup_failed_start EXIT

  local ros_setup="source /opt/ros/noetic/setup.bash; export ROS_MASTER_URI='$ROS_MASTER_URI'; export ROS_LOG_DIR='$log_dir/ros'"
  launch_first_window roscore \
    "set -o pipefail; $ros_setup; roscore -p '$master_port' 2>&1 | tee '$log_dir/roscore.log'"
  started=1
  wait_for_master 15

  launch_window controller \
    "set -o pipefail; $ros_setup; source '$WORKSPACE/Controller/devel/setup.bash'; roslaunch so3_quadrotor_simulator simulator_attitude_control.launch control_rate_hz:='$control_rate_hz' max_tilt_deg:='$max_tilt_deg' 2>&1 | tee '$log_dir/controller.log'"
  launch_window sensor \
    "set -o pipefail; $ros_setup; source '$WORKSPACE/Simulator/devel/setup.bash'; cd '$WORKSPACE/Simulator'; rosrun sensor_simulator sensor_simulator_cuda _use_leveled_depth:=true _seed:='$seed' _depth_fps:='$depth_fps' 2>&1 | tee '$log_dir/sensor.log'"

  wait_for_topic /sim/odom 30
  wait_for_topic /depth_image 60

  launch_window planner \
    "set -o pipefail; $ros_setup; cd '$WORKSPACE/YOPO'; export YOPO_CONFIG='$config'; /opt/venv/bin/python test_yopo_ros.py --trial='$trial' --epoch='$epoch' --leveled_depth=1 --runtime-mode=simulator --expected-depth-fps='$depth_fps' --control-rate-hz='$control_rate_hz' 2>&1 | tee '$log_dir/planner.log'"

  wait_for_topic /so3_control/pos_cmd 60
  wait_for_topic /yopo_net/flight_status 60

  launch_window rviz \
    "set -o pipefail; $ros_setup; source '$WORKSPACE/Controller/devel/setup.bash'; cd '$WORKSPACE/YOPO'; rviz -d yopo.rviz 2>&1 | tee '$log_dir/rviz.log'"

  trap - EXIT
  echo "YOPO demo is ready."
  echo "  Policy : YOPO_${trial}/epoch${epoch}.pth"
  echo "  Config : $config"
  echo "  Rates  : depth=${depth_fps} Hz, control=${control_rate_hz} Hz, replanning is depth-driven"
  echo "  Tilt   : controller cap=${max_tilt_deg} deg"
  echo "  Logs   : $log_dir"
  echo "  Inspect: docker exec -it ${YOPO_CONTAINER_NAME:-yopo360} tmux attach -t $SESSION"
}

stop_demo() {
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    tmux kill-session -t "$SESSION"
    echo "Stopped YOPO demo tmux session '$SESSION'."
  else
    echo "YOPO demo tmux session '$SESSION' is not running."
  fi
  rm -f "$STATE_FILE"
}

status_demo() {
  if ! tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "Demo session: $SESSION (not running)"
    exit 1
  fi

  load_state
  echo "Demo session: $SESSION (running)"
  echo "Policy      : YOPO_${TRIAL}/epoch${EPOCH}.pth"
  echo "Config      : $CONFIG"
  echo "Rates       : depth=${DEPTH_FPS} Hz, control=${CONTROL_RATE_HZ} Hz, replanning is depth-driven"
  echo "Tilt cap    : ${MAX_TILT_DEG} deg"
  echo "ROS master  : $ROS_MASTER_URI"
  echo "Logs        : $LOG_DIR"
  echo
  echo "tmux windows:"
  tmux list-windows -t "$SESSION" -F '  #{window_name}: active=#{window_active} dead=#{pane_dead}'
  echo
  echo "key topics:"
  local topic
  for topic in /sim/odom /depth_image /depth_mask /so3_control/pos_cmd /yopo_net/flight_status; do
    if rostopic list 2>/dev/null | grep -Fxq "$topic"; then
      echo "  OK      $topic"
    else
      echo "  MISSING $topic"
    fi
  done
}

[[ $# -ge 1 ]] || {
  usage
  exit 2
}

COMMAND=$1
shift
case "$COMMAND" in
  start)
    start_demo "$@"
    ;;
  stop)
    stop_demo
    ;;
  status)
    status_demo
    ;;
  -h|--help)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
