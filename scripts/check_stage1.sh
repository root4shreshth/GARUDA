#!/bin/bash
# Stage 1 check (headless): PX4 SITL + Gazebo Harmonic x500, Micro XRCE-DDS Agent,
# /fmu topics visible in ROS 2, and an automatic takeoff to 2.5 m and landing.
# Usage: bash ~/garuda_ws/scripts/check_stage1.sh
set -uo pipefail
set +u; source /opt/ros/jazzy/setup.bash; source ~/garuda_ws/install/setup.bash; set -u

PX4_DIR=${PX4_DIR:-~/PX4-Autopilot}
B=$PX4_DIR/build/px4_sitl_default
cleanup() { pkill -f MicroXRCEAgent; pkill -x px4; pkill -f "gz sim"; sleep 2; }
cleanup 2>/dev/null
trap 'cleanup 2>/dev/null' EXIT

MicroXRCEAgent udp4 -p 8888 > /tmp/xrce.log 2>&1 &

cd "$PX4_DIR"
# stdin kept open so the pxh> shell stays alive while running in the background
sleep infinity | HEADLESS=1 make px4_sitl gz_x500 > /tmp/px4.log 2>&1 &
PX4PID=$!

echo "Waiting for PX4 + Gazebo..."
for i in $(seq 1 120); do
  grep -q "uxrce_dds_client\] synchronized" /tmp/px4.log && break
  kill -0 $PX4PID 2>/dev/null || { echo "FAIL: PX4 exited early"; tail -30 /tmp/px4.log; exit 1; }
  sleep 3
done
sleep 5

N=$(ros2 topic list | grep -c '^/fmu/')
echo "ROS 2 /fmu topics: $N"
[ "$N" -gt 0 ] || { echo "FAIL: no /fmu topics"; exit 1; }

LP=$(ros2 topic list | grep -m1 '^/fmu/out/vehicle_local_position')
cd "$B"
# Headless only: no QGroundControl is connected, so skip the GCS-connection arming check.
./bin/px4-param set NAV_DLL_ACT 0
sleep 3
./bin/px4-commander takeoff
sleep 25
Z=$(timeout 15 ros2 topic echo --once "$LP" --field z | head -1)
echo "Height (NED z, negative = up): $Z m"
./bin/px4-commander land
sleep 15
./bin/px4-param reset NAV_DLL_ACT   # restore default GCS-loss failsafe

if awk "BEGIN{exit !($Z < -2.0)}"; then
  echo "PASS: Stage 1 toolchain works (PX4 + Gazebo + XRCE bridge + ROS 2, takeoff OK)"
else
  echo "FAIL: drone did not climb above 2 m"; grep -E "WARN|denied" /tmp/px4.log | tail -10; exit 1
fi
