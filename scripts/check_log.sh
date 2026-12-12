#!/usr/bin/env bash
# Reports the sample count, rate and dropped samples of a log. Works while the log is still being written.
#   bash scripts/check_log.sh [logs/imu_static.csv]
source "$(dirname "$0")/_python.sh"
cd "$(dirname "$0")/.."
"$PYTHON" imu_log_check.py "${1:-logs/imu_static.csv}"
