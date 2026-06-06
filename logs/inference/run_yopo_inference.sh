#!/bin/bash
# Launch the YOPO RViz inference simulation inside the dzp_yopo container.
# Weights: saved/YOPO_${TRIAL}/epoch${EPOCH}.pth (default 17/20; pass TRIAL/EPOCH env to override).
# Stack: roscore -> sensor_simulator_cuda -> so3 quadrotor+controller -> YOPO planner -> rviz
# NOTE: ROS setup.bash profile scripts are not `set -u` safe, so we don't enable it.
WS=/workspace/YOPO
LOG=$WS/logs/inference
TRIAL=${TRIAL:-17}
EPOCH=${EPOCH:-20}
mkdir -p "$LOG"
export XAUTHORITY=${XAUTHORITY:-/tmp/.Xauthority}   # rviz X11 auth (容器重建若漏设此 env, rviz 会连不上 :1)
source /opt/ros/noetic/setup.bash

# 1. ROS master
nohup roscore > "$LOG/roscore.log" 2>&1 &
until rostopic list >/dev/null 2>&1; do sleep 0.5; done
echo "[run] roscore up"

# 2. Sensor simulator (CUDA 4-camera pinhole depth, dynamic pillar scene)
( source "$WS/Simulator/devel/setup.bash"
  cd "$WS/Simulator"
  nohup rosrun sensor_simulator sensor_simulator_cuda > "$LOG/simulator.log" 2>&1 & )
echo "[run] sensor_simulator_cuda launched"

# 3. Quadrotor simulator + SO3 network controller
( source "$WS/Controller/devel/setup.bash"
  cd "$WS/Controller"
  nohup roslaunch so3_quadrotor_simulator simulator_attitude_control.launch > "$LOG/controller.log" 2>&1 & )
echo "[run] simulator_attitude_control launched"

sleep 3
# 4. YOPO planner (network inference)
( cd "$WS/YOPO"
  nohup python3 test_yopo_ros.py --trial "$TRIAL" --epoch "$EPOCH" > "$LOG/planner.log" 2>&1 & )
echo "[run] test_yopo_ros.py --trial $TRIAL --epoch $EPOCH launched"

# 5. RViz visualization
( cd "$WS/YOPO"
  nohup rviz -d yopo.rviz > "$LOG/rviz.log" 2>&1 & )
echo "[run] rviz launched"

sleep 2
echo "[run] all components launched"
