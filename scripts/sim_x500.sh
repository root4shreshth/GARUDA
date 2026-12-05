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

# Gazebo GUI: on WSL2 the NVIDIA (D3D12) driver cannot run the default Ogre2 renderer in the GUI
# (models never appear), so PX4 starts only the server (HEADLESS=1) and we open the GUI ourselves
# with the Ogre1 renderer, still on the GPU. Override with GZ_GUI_ENGINE=ogre2.
GZ_GUI_ENGINE=${GZ_GUI_ENGINE:-ogre}
(
  set +u   # gz_env.sh appends to possibly-unset variables
  export GZ_IP=127.0.0.1
  . "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
  for i in $(seq 1 120); do
    gz model --list 2>/dev/null | grep -q x500 && break
    sleep 2
  done
  gz sim -g --render-engine-gui "$GZ_GUI_ENGINE" > /tmp/gz_gui.log 2>&1 &
  GUI_PID=$!
  # PX4 asks the GUI to follow the drone at startup, but our GUI opens later, so ask again
  for i in $(seq 1 60); do
    gz service -l 2>/dev/null | grep -q '^/gui/follow$' && break
    sleep 2
  done
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
    --timeout 5000 --req 'data: "x500_0"' > /dev/null
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean \
    --timeout 5000 --req 'x: -2.0, y: -2.0, z: 2.0' > /dev/null
  wait $GUI_PID
) &
echo "Gazebo GUI will open once the drone is spawned (renderer: $GZ_GUI_ENGINE, log: /tmp/gz_gui.log)"

cd "$PX4_DIR"
HEADLESS=1 make px4_sitl gz_x500
