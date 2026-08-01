#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SCRIPT_DIR/.." && pwd)

CONTAINER_NAME=${YOPO_CONTAINER_NAME:-yopo360}
MASTER_URI=${ROS_MASTER_URI:-http://127.0.0.1:11320}
DRY_RUN=0

usage() {
  cat <<'EOF'
Usage: scripts/start_rviz.sh [options]

Starts only RViz in the YOPO Docker container. It does not start roscore,
the simulator, controller or planner.

Options:
  --master-uri URI  ROS master to connect to
                    (default: $ROS_MASTER_URI or http://127.0.0.1:11320)
  --dry-run         Validate inputs and print the resolved configuration
  -h, --help        Show this help

Environment:
  YOPO_CONTAINER_NAME  Docker container name (default: yopo360)
  ROS_MASTER_URI       ROS master used when --master-uri is omitted
EOF
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --master-uri)
      [[ $# -ge 2 ]] || die "--master-uri requires a value"
      MASTER_URI=$2
      shift 2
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

[[ $MASTER_URI =~ ^http://[A-Za-z0-9._-]+:[0-9]+/?$ ]] ||
  die "--master-uri must look like http://HOST:PORT"
[[ -f "$REPO_ROOT/YOPO/yopo.rviz" ]] ||
  die "RViz config does not exist: $REPO_ROOT/YOPO/yopo.rviz"
command -v docker >/dev/null 2>&1 || die "docker is not installed"

cat <<EOF
YOPO RViz configuration
  repository : $REPO_ROOT
  container  : $CONTAINER_NAME
  config     : YOPO/yopo.rviz
  ROS master : $MASTER_URI
EOF

if [[ $DRY_RUN -eq 1 ]]; then
  echo "Dry run complete; Docker and ROS state were not changed."
  exit 0
fi

[[ -n ${DISPLAY:-} ]] || die "DISPLAY is unset; cannot open RViz"

bash "$SCRIPT_DIR/start_container.sh"

docker exec "$CONTAINER_NAME" test -f /workspace/YOPO/Controller/devel/setup.bash ||
  die "Controller workspace is not built; build it with: cd Controller && catkin_make -j2"

if docker exec "$CONTAINER_NAME" pgrep -x rviz >/dev/null 2>&1; then
  echo "RViz is already running in container '$CONTAINER_NAME'; no new instance was started."
  exit 0
fi

if ! docker exec -e ROS_MASTER_URI="$MASTER_URI" "$CONTAINER_NAME" \
  bash -lc 'source /opt/ros/noetic/setup.bash; rosparam list >/dev/null 2>&1'; then
  echo "WARNING: ROS master is not reachable at $MASTER_URI; RViz will open and keep retrying." >&2
fi

timestamp=$(date +%Y%m%d_%H%M%S)
log_dir=/workspace/YOPO/logs/rviz
log_file="$log_dir/rviz_${timestamp}.log"
docker exec "$CONTAINER_NAME" mkdir -p "$log_dir"

docker exec -d \
  -e DISPLAY="$DISPLAY" \
  -e ROS_MASTER_URI="$MASTER_URI" \
  -w /workspace/YOPO/YOPO \
  "$CONTAINER_NAME" \
  bash -lc "source /opt/ros/noetic/setup.bash; source /workspace/YOPO/Controller/devel/setup.bash; exec rviz -d yopo.rviz > '$log_file' 2>&1"

for _ in {1..20}; do
  if docker exec "$CONTAINER_NAME" pgrep -x rviz >/dev/null 2>&1; then
    echo "RViz started successfully."
    echo "  Config : $REPO_ROOT/YOPO/yopo.rviz"
    echo "  Log    : $REPO_ROOT/logs/rviz/rviz_${timestamp}.log"
    exit 0
  fi
  sleep 0.25
done

echo "RViz exited during startup. Recent log output:" >&2
docker exec "$CONTAINER_NAME" tail -n 30 "$log_file" >&2 || true
exit 1
