#!/usr/bin/env bash
# Lists every serial port with its description, to find which COM port is the IMU.
source "$(dirname "$0")/_python.sh"
"$PYTHON" -m serial.tools.list_ports -v
