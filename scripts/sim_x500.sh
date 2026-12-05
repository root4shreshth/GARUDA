#!/bin/bash
# Start the stock PX4 x500 in Gazebo (with GUI), the Micro XRCE-DDS Agent and QGroundControl.
# The PX4 console (pxh>) stays in this terminal: try `commander takeoff`, `commander land`.
# Usage: bash ~/garuda_ws/scripts/sim_x500.sh          (add --no-qgc to skip QGroundControl)
set -uo pipefail
PX4_DIR=${PX4_DIR:-~/PX4-Autopilot}
QGC=${QGC:-~/apps/QGroundControl-x86_64.AppImage}

pkill -f MicroXRCEAgent; pkill -x px4; pkill -f "gz sim"; sleep 1
cleanup() { pkill -f MicroXRCEAgent; pkill -f "gz sim"; pkill -f QGroundControl; }
trap cleanup EXIT

MicroXRCEAgent udp4 -p 8888 > /tmp/xrce.log 2>&1 &
echo "Micro XRCE-DDS Agent started (log: /tmp/xrce.log)"

if [ "${1:-}" != "--no-qgc" ] && [ -x "$QGC" ]; then
  "$QGC" > /tmp/qgc.log 2>&1 &
  echo "QGroundControl started (log: /tmp/qgc.log)"
fi

cd "$PX4_DIR"
make px4_sitl gz_x500
