#!/usr/bin/env bash
# Logs every raw IMU sample to a CSV until Ctrl+C. Keep the IMU still the whole time.
#   bash scripts/log_imu.sh COM6 [logs/imu_static.csv]
set -e
source "$(dirname "$0")/_python.sh"
cd "$(dirname "$0")/.."
PORT="${1:?usage: bash scripts/log_imu.sh PORT [CSV]}"
CSV="${2:-logs/imu_static.csv}"
if [ -e "$CSV" ]; then
    echo "$CSV already exists and would be overwritten. Delete it or give another name." >&2
    exit 1
fi
"$PYTHON" bno086.py --port "$PORT" --raw-log "$CSV"
