#!/bin/bash
# Stage 2 check (headless): start PX4 SITL with the GARUDA airframe and run the physics tests.
# Usage: bash ~/garuda_ws/scripts/check_stage2.sh                 hover + stability + thrust-to-weight (~3 min)
#        bash ~/garuda_ws/scripts/check_stage2.sh --flight-time   hover until battery failsafe (~20 min)
set -uo pipefail
[ -f ~/.garuda_env.sh ] && { set +u; . ~/.garuda_env.sh; set -u; }
PX4_DIR=${PX4_DIR:-~/PX4-Autopilot}
B=$PX4_DIR/build/px4_sitl_default/bin
cleanup() { pkill -f MicroXRCEAgent; pkill -x px4; pkill -f "gz sim"; sleep 2; }
cleanup 2>/dev/null
trap 'cleanup 2>/dev/null' EXIT

MicroXRCEAgent udp4 -p 8888 > /tmp/xrce.log 2>&1 &
cd "$PX4_DIR"
sleep infinity | HEADLESS=1 make px4_sitl gz_garuda > /tmp/px4.log 2>&1 &
PX4PID=$!
echo "Waiting for PX4 + Gazebo (GARUDA)..."
for i in $(seq 1 150); do
  grep -q "uxrce_dds_client\] synchronized" /tmp/px4.log && break
  kill -0 $PX4PID 2>/dev/null || { echo "FAIL: PX4 exited early"; tail -30 /tmp/px4.log; exit 1; }
  sleep 2
done
grep -q "model: garuda_0" /tmp/px4.log || { echo "FAIL: garuda model not spawned"; exit 1; }
sleep 5

# Headless only: no QGroundControl is connected, so skip the GCS-connection arming check.
$B/px4-param set NAV_DLL_ACT 0 > /dev/null
sleep 2
python3 ~/garuda_ws/scripts/stage2_physics_test.py "$@"
RC=$?
$B/px4-param reset NAV_DLL_ACT > /dev/null   # restore Return-on-GCS-loss
echo "PX4 flight log: $(ls -t $PX4_DIR/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)"
exit $RC
