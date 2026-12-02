#!/usr/bin/env bash
set -euo pipefail
SCRIPT="$1"
shift
source /home/car/uav_handover/tools/lab-env.sh raptor
exec /home/car/uav_handover/uav_lab/.local/venv/bin/python -u "$SCRIPT" "$@"
