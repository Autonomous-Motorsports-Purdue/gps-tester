#!/usr/bin/env bash
# Prints ACCEL_STDEV, GYRO_STDEV and BIAS_WALK_RATE_STDEV with 95 % confidence intervals, and saves the Allan plot.
# Works while the log is still being written, to see the values so far.
#   bash scripts/noise_values.sh [logs/imu_static.csv]
source "$(dirname "$0")/_python.sh"
cd "$(dirname "$0")/.."
"$PYTHON" imu_allan.py "${1:-logs/imu_static.csv}"
