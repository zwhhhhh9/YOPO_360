#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
DEPTH_FPS=33

usage() {
  cat <<'EOF'
Usage: scripts/start_yopo55_demo.sh [33|15] [start_demo options]

Start the fixed YOPO_55/e10 demo profile:
  trial  : 55
  epoch  : 10
  config : x5_cruise15_18m_a12_mask_wc3.yaml

Modes:
  33  Default simulator depth rate (may be omitted)
  15  Simulate the X5 real-camera depth rate for comparison

Examples:
  bash scripts/start_yopo55_demo.sh
  bash scripts/start_yopo55_demo.sh 15
  bash scripts/start_yopo55_demo.sh 15 --dry-run
  bash scripts/start_yopo55_demo.sh 33 --skip-build --seed 4

Other options are forwarded to start_demo.sh. The policy identity and depth rate
are fixed by this wrapper and cannot be overridden with forwarded options.
EOF
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

if [[ ${1:-} == "-h" || ${1:-} == "--help" ]]; then
  usage
  exit 0
fi

if [[ $# -gt 0 && $1 != --* ]]; then
  DEPTH_FPS=$1
  shift
fi

[[ $DEPTH_FPS == 33 || $DEPTH_FPS == 15 ]] ||
  die "mode must be 33 or 15 Hz: $DEPTH_FPS"

for option in "$@"; do
  case "$option" in
    --trial|--epoch|--config|--depth-fps|--trial=*|--epoch=*|--config=*|--depth-fps=*)
      die "$option is fixed by start_yopo55_demo.sh"
      ;;
  esac
done

exec "$SCRIPT_DIR/start_demo.sh" \
  --trial 55 \
  --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml \
  --depth-fps "$DEPTH_FPS" \
  "$@"
