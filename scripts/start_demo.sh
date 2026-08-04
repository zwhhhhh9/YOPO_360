#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SCRIPT_DIR/.." && pwd)

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
CONTAINER_IMAGE=${YOPO_CONTAINER_IMAGE:-ghcr.io/cn-ryw/yopo:sim-u2004-noetic-py38}
TRIAL=55
EPOCH=10
CONFIG=x5_cruise15_18m_a12_mask_wc3.yaml
SEED=3
MASTER_PORT=11320
DEPTH_FPS=33
CONTROL_RATE_HZ=200
MAX_TILT_DEG=60.0
SKIP_BUILD=0
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: scripts/start_demo.sh [options]

Options:
  --trial N          Checkpoint trial number (default: 55)
  --epoch N          Checkpoint epoch number (default: 10)
  --config FILE      Config basename under YOPO/config (default: x5_cruise15_18m_a12_mask_wc3.yaml)
  --seed N           Simulator random seed (default: 3)
  --master-port N    Dedicated ROS master port (default: 11320)
  --depth-fps N      Depth-driven planning rate: 15, 33 or 50 Hz (default: 33)
  --control-rate-hz N  Trajectory command and SO3 control rate (default: 200)
  --max-tilt-deg N   Controller total tilt cap in (0, 60] degrees (default: 60)
  --skip-build       Do not run incremental catkin builds
  --dry-run          Validate inputs and print the resolved launch configuration
  -h, --help         Show this help

Environment:
  YOPO_CONTAINER_NAME   Docker container name (default: yopo360)
  YOPO_CONTAINER_IMAGE  Image used when the container must be created
  YOPO_BUILD_JOBS       Parallel catkin build jobs (default: 2)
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

while [[ $# -gt 0 ]]; do
  case "$1" in
    --trial)
      [[ $# -ge 2 ]] || die "--trial requires a value"
      TRIAL=$2
      shift 2
      ;;
    --epoch)
      [[ $# -ge 2 ]] || die "--epoch requires a value"
      EPOCH=$2
      shift 2
      ;;
    --config)
      [[ $# -ge 2 ]] || die "--config requires a value"
      CONFIG=$2
      shift 2
      ;;
    --seed)
      [[ $# -ge 2 ]] || die "--seed requires a value"
      SEED=$2
      shift 2
      ;;
    --master-port)
      [[ $# -ge 2 ]] || die "--master-port requires a value"
      MASTER_PORT=$2
      shift 2
      ;;
    --depth-fps)
      [[ $# -ge 2 ]] || die "--depth-fps requires a value"
      DEPTH_FPS=$2
      shift 2
      ;;
    --control-rate-hz)
      [[ $# -ge 2 ]] || die "--control-rate-hz requires a value"
      CONTROL_RATE_HZ=$2
      shift 2
      ;;
    --max-tilt-deg)
      [[ $# -ge 2 ]] || die "--max-tilt-deg requires a value"
      MAX_TILT_DEG=$2
      shift 2
      ;;
    --skip-build)
      SKIP_BUILD=1
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "unknown option: $1"
      ;;
  esac
done

require_uint trial "$TRIAL"
require_uint epoch "$EPOCH"
require_uint seed "$SEED"
require_uint master-port "$MASTER_PORT"
require_uint depth-fps "$DEPTH_FPS"
(( TRIAL > 0 )) || die "trial must be greater than zero"
(( EPOCH > 0 )) || die "epoch must be greater than zero"
(( MASTER_PORT > 0 && MASTER_PORT < 65536 )) || die "master-port must be in 1..65535"
[[ $DEPTH_FPS == 15 || $DEPTH_FPS == 33 || $DEPTH_FPS == 50 ]] ||
  die "depth-fps must be one of: 15, 33, 50"
[[ $CONTROL_RATE_HZ =~ ^[0-9]+([.][0-9]+)?$ ]] ||
  die "control-rate-hz must be a positive number"
awk -v value="$CONTROL_RATE_HZ" 'BEGIN { exit !(value > 0.0) }' ||
  die "control-rate-hz must be greater than zero"
[[ $MAX_TILT_DEG =~ ^[0-9]+([.][0-9]+)?$ ]] ||
  die "max-tilt-deg must be a positive number"
awk -v value="$MAX_TILT_DEG" \
  'BEGIN { exit !(value > 0.0 && value <= 60.0) }' ||
  die "max-tilt-deg must be in (0, 60]"

[[ $CONFIG == "$(basename -- "$CONFIG")" ]] ||
  die "--config must be a basename under YOPO/config, not a path"
[[ $CONFIG =~ ^[A-Za-z0-9_.-]+$ ]] || die "invalid config basename: $CONFIG"

CONFIG_PATH="$REPO_ROOT/YOPO/config/$CONFIG"
CHECKPOINT_PATH="$REPO_ROOT/YOPO/saved/YOPO_${TRIAL}/epoch${EPOCH}.pth"
[[ -f $CONFIG_PATH ]] || die "config does not exist: $CONFIG_PATH"
[[ -f $CHECKPOINT_PATH ]] || die "checkpoint does not exist: $CHECKPOINT_PATH"
command -v docker >/dev/null 2>&1 || die "docker is not installed"

cat <<EOF
YOPO demo configuration
  mode       : simulator
  repository : $REPO_ROOT
  container  : $CONTAINER_NAME
  image      : $CONTAINER_IMAGE
  policy     : YOPO_${TRIAL}/epoch${EPOCH}.pth
  config     : $CONFIG
  seed       : $SEED
  leveled    : true (simulator and planner)
  ROS master : http://127.0.0.1:$MASTER_PORT
  depth rate : $DEPTH_FPS Hz
  control rate: $CONTROL_RATE_HZ Hz
  tilt cap   : $MAX_TILT_DEG deg
  replanning : one inference per accepted depth frame
  build      : $([[ $SKIP_BUILD -eq 1 ]] && echo skipped || echo incremental)
EOF

if [[ $DRY_RUN -eq 1 ]]; then
  echo "Dry run complete; Docker state was not changed."
  exit 0
fi

if ! docker inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
  [[ -n ${DISPLAY:-} ]] || die "DISPLAY is unset; cannot create an RViz-capable container"
  HOST_XAUTHORITY=${XAUTHORITY:-"$HOME/.Xauthority"}
  [[ -r $HOST_XAUTHORITY ]] ||
    die "Xauthority file is not readable: $HOST_XAUTHORITY"

  echo "Creating Docker container $CONTAINER_NAME..."
  docker run -d \
    --name "$CONTAINER_NAME" \
    --gpus all \
    --network host \
    --workdir /workspace/YOPO \
    -e DISPLAY="$DISPLAY" \
    -e XAUTHORITY=/tmp/.Xauthority \
    -e QT_X11_NO_MITSHM=1 \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v "$REPO_ROOT:/workspace/YOPO" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$HOST_XAUTHORITY:/tmp/.Xauthority:ro" \
    "$CONTAINER_IMAGE" sleep infinity >/dev/null
else
  MOUNT_SOURCE=$(docker inspect "$CONTAINER_NAME" --format \
    '{{range .Mounts}}{{if eq .Destination "/workspace/YOPO"}}{{.Source}}{{end}}{{end}}')
  [[ $MOUNT_SOURCE == "$REPO_ROOT" ]] ||
    die "$CONTAINER_NAME mounts '$MOUNT_SOURCE' at /workspace/YOPO, expected '$REPO_ROOT'"

  if [[ $(docker inspect "$CONTAINER_NAME" --format '{{.State.Running}}') != true ]]; then
    echo "Starting Docker container $CONTAINER_NAME..."
    docker start "$CONTAINER_NAME" >/dev/null
  fi
fi

if [[ $SKIP_BUILD -eq 0 ]]; then
  BUILD_JOBS=${YOPO_BUILD_JOBS:-2}
  require_uint YOPO_BUILD_JOBS "$BUILD_JOBS"
  (( BUILD_JOBS > 0 )) || die "YOPO_BUILD_JOBS must be greater than zero"
  echo "Running incremental ROS 1 builds..."
  docker exec "$CONTAINER_NAME" bash -lc "
    set -e
    source /opt/ros/noetic/setup.bash
    cd /workspace/YOPO/Controller
    catkin_make -j${BUILD_JOBS}
    cd /workspace/YOPO/Simulator
    catkin_make -j${BUILD_JOBS}
  "
fi

docker exec -e YOPO_CONTAINER_NAME="$CONTAINER_NAME" "$CONTAINER_NAME" \
  bash /workspace/YOPO/scripts/run_demo_in_container.sh start \
  --trial "$TRIAL" \
  --epoch "$EPOCH" \
  --config "$CONFIG" \
  --seed "$SEED" \
  --master-port "$MASTER_PORT" \
  --depth-fps "$DEPTH_FPS" \
  --control-rate-hz "$CONTROL_RATE_HZ" \
  --max-tilt-deg "$MAX_TILT_DEG"
