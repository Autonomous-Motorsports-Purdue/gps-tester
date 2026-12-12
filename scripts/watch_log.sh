#!/usr/bin/env bash
# Shows rows of the log as they are written. Run in a second terminal while log_imu.sh is going. Ctrl+C to stop.
#   bash scripts/watch_log.sh [logs/imu_static.csv]
cd "$(dirname "$0")/.."
CSV="${1:-logs/imu_static.csv}"
head -n 1 "$CSV"
tail -n 5 -f "$CSV"
