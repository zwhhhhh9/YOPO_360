#!/bin/bash
set -e

if [ "$#" -lt 4 ]; then
  echo "Usage: $0 PROFILE TRIAL EPOCH DURATION_S [MASTER_PORT] [SEED] [SCENARIO] [DEPTH_FPS] [MAX_TILT_DEG] [CONTROL_RATE_HZ]" >&2
  echo "SCENARIO: clear | sparse | medium | dense_reachable | dense_blocked (default: sparse)" >&2
  exit 2
fi

profile=$1
trial=$2
epoch=$3
duration=$4
master_port=${5:-11320}
seed=${6:-3}
scenario=${7:-sparse}
depth_fps=${8:-33}
max_tilt_deg=${9:-60.0}
control_rate_hz=${10:-200}

[[ $depth_fps =~ ^[0-9]+$ ]] || {
  echo "DEPTH_FPS must be an integer." >&2
  exit 2
}
[[ $depth_fps == 15 || $depth_fps == 33 || $depth_fps == 50 ]] || {
  echo "DEPTH_FPS must be one of: 15, 33, 50." >&2
  exit 2
}
[[ $max_tilt_deg =~ ^[0-9]+([.][0-9]+)?$ ]] || {
  echo "MAX_TILT_DEG must be a positive number." >&2
  exit 2
}
awk -v value="$max_tilt_deg" \
  'BEGIN { exit !(value > 0.0 && value <= 60.0) }' || {
  echo "MAX_TILT_DEG must be in (0, 60]." >&2
  exit 2
}
[[ $control_rate_hz =~ ^[0-9]+([.][0-9]+)?$ ]] || {
  echo "CONTROL_RATE_HZ must be a positive number." >&2
  exit 2
}
awk -v value="$control_rate_hz" 'BEGIN { exit !(value > 0.0) }' || {
  echo "CONTROL_RATE_HZ must be greater than zero." >&2
  exit 2
}

workspace=/workspace/YOPO
result_root=${YOPO_RESULT_ROOT:-$workspace/results/cruise15}
run_dir=$result_root/YOPO_${trial}/epoch${epoch}/depth${depth_fps}hz/${scenario}/seed${seed}
mkdir -p "$run_dir"
"/opt/venv/bin/python" "$workspace/tools/check_sim_yopo_depth_match.py" "$profile"
export ROS_MASTER_URI=http://127.0.0.1:${master_port}

root_pid=""
sensor_pid=""
controller_pid=""
planner_pid=""
odom_pid=""
monitor_pid=""

case "$scenario" in
  clear)
    maze_type=2
    obstacle_number=0
    ;;
  sparse)
    maze_type=2
    obstacle_number=12
    ;;
  medium)
    maze_type=2
    obstacle_number=30
    ;;
  dense_reachable|dense_blocked)
    maze_type=2
    obstacle_number=30
    ;;
  *)
    echo "Unknown scenario '$scenario'." >&2
    exit 2
    ;;
esac

cleanup() {
  [ -n "$monitor_pid" ] && kill -- "-$monitor_pid" 2>/dev/null || true
  [ -n "$odom_pid" ] && kill -- "-$odom_pid" 2>/dev/null || true
  [ -n "$planner_pid" ] && kill -- "-$planner_pid" 2>/dev/null || true
  [ -n "$sensor_pid" ] && kill -- "-$sensor_pid" 2>/dev/null || true
  [ -n "$controller_pid" ] && kill -- "-$controller_pid" 2>/dev/null || true
  [ -n "$root_pid" ] && kill -- "-$root_pid" 2>/dev/null || true
}
trap cleanup EXIT

source /opt/ros/noetic/setup.bash
setsid roscore -p "$master_port" > "$run_dir/roscore.log" 2>&1 &
root_pid=$!
for _ in $(seq 1 40); do
  rosparam list >/dev/null 2>&1 && break
  sleep 0.25
done
rosparam list >/dev/null

setsid bash -lc "
  source '$workspace/Simulator/devel/setup.bash'
  exec rosrun sensor_simulator sensor_simulator_cuda \
    _use_leveled_depth:=true _seed:='$seed' \
    _depth_fps:='$depth_fps' \
    _maze_type:='$maze_type' _obstacle_number:='$obstacle_number' \
    _dynamic_obstacle_number:=0
" > "$run_dir/sensor.log" 2>&1 &
sensor_pid=$!

setsid bash -lc "
  source '$workspace/Controller/devel/setup.bash'
  exec roslaunch so3_quadrotor_simulator simulator_attitude_control.launch \
    max_tilt_deg:='$max_tilt_deg' control_rate_hz:='$control_rate_hz'
" > "$run_dir/controller.log" 2>&1 &
controller_pid=$!

setsid bash -lc "
  cd '$workspace/YOPO'
  export YOPO_CONFIG='$profile'
  exec /opt/venv/bin/python test_yopo_ros.py \
    --trial='$trial' --epoch='$epoch' --leveled_depth=1 \
    --runtime-mode=simulator --expected-depth-fps='$depth_fps' \
    --control-rate-hz='$control_rate_hz'
" > "$run_dir/planner.log" 2>&1 &
planner_pid=$!

for _ in $(seq 1 160); do
  topics=$(rostopic list 2>/dev/null || true)
  if echo "$topics" | grep -q '^/depth_image$' &&
     echo "$topics" | grep -q '^/so3_control/pos_cmd$' &&
     echo "$topics" | grep -q '^/yopo_net/flight_status$' &&
     echo "$topics" | grep -q '^/lidar_points$'; then
    break
  fi
  kill -0 "$planner_pid" 2>/dev/null || {
    tail -n 120 "$run_dir/planner.log"
    exit 4
  }
  sleep 0.25
done
kill -0 "$planner_pid" 2>/dev/null || {
  tail -n 120 "$run_dir/planner.log"
  exit 4
}
rostopic list | grep -q '^/yopo_net/flight_status$' || {
  echo "Planner diagnostics did not become ready." >&2
  tail -n 120 "$run_dir/planner.log"
  exit 4
}

goal_x=200.0
goal_y=0.0
goal_z=0.8
if [[ $scenario == dense_reachable || $scenario == dense_blocked ]]; then
  goal_mode=${scenario#dense_}
  goal_file="$run_dir/selected_goal.json"
  goal_values=$(
    /opt/venv/bin/python "$workspace/tools/select_dense_goal.py" \
      --mode "$goal_mode" --seed "$seed" --output "$goal_file"
  )
  read -r goal_x goal_y goal_z <<<"$goal_values"
fi

setsid /opt/venv/bin/python "$workspace/tools/monitor_x5_eval.py" \
  --output "$run_dir/result.json" \
  --scenario "$scenario" \
  --seed "$seed" \
  --goal "$goal_x" "$goal_y" "$goal_z" \
  > "$run_dir/monitor.log" 2>&1 &
monitor_pid=$!
sleep 0.5
rostopic pub -1 /yopo/goal_3d geometry_msgs/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: $goal_x, y: $goal_y, z: $goal_z}, orientation: {w: 1.0}}}" \
  >/dev/null
sleep "$duration"
kill -INT -- "-$monitor_pid" 2>/dev/null || true
wait "$monitor_pid"
monitor_pid=""

cat "$run_dir/result.json"
