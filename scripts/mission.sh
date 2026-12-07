#!/bin/bash
# Full GARUDA mission in simulation:
#   PX4 SITL + Gazebo (disaster world, GARUDA model at the launch pad)
#   + ground back end (mission brain, MAVLink, FastAPI) + command center in the browser.
#
# Usage: bash ~/garuda_ws/scripts/mission.sh [--headless] [--no-browser] [--qgc] [--rover-speed N]
#   --headless       no Gazebo window (PX4 + physics still run)
#   --no-browser     do not open the command center automatically
#   --qgc            also start QGroundControl (it uses UDP 14550; the back end uses 14540)
#   --rover-speed N  shorten the Scout Rover sequence N times (default 1 = guide timings)
# Then press SPACE in the command center (http://localhost:8000) to start the mission.
set -uo pipefail
[ -f ~/.garuda_env.sh ] && { set +u; . ~/.garuda_env.sh; set -u; }
WS=$(cd "$(dirname "$0")/.." && pwd)
PX4_DIR=${PX4_DIR:-~/PX4-Autopilot}
QGC=${QGC:-~/apps/QGroundControl-x86_64.AppImage}
PORT=${PORT:-8000}
HEADLESS_GUI=0; BROWSER=1; WITH_QGC=0; ROVER_SPEED=1
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) HEADLESS_GUI=1 ;;
    --no-browser) BROWSER=0 ;;
    --qgc) WITH_QGC=1 ;;
    --rover-speed) ROVER_SPEED=$2; shift ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
  shift
done

# refuse to start a second session: it would stop the first one's PX4 and Gazebo
if curl -s -m 2 "http://localhost:$PORT/missions" > /dev/null 2>&1 || pgrep -f garuda_dashboard > /dev/null; then
  echo "A GARUDA session is already running (back end on port $PORT)."
  echo "Stop it first with Ctrl+C in its terminal (only one simulator can run at a time)."
  exit 1
fi

cleanup() {
  echo; echo "Stopping simulation..."
  [ -n "${BACKEND_PID:-}" ] && kill "$BACKEND_PID" 2>/dev/null
  pkill -x px4; pkill -f "gz sim"; pkill -f QGroundControl
}
pkill -x px4; pkill -f "gz sim"; sleep 1
trap cleanup EXIT INT TERM

# world and launch pose come from the scenario file; scenery meshes are generated, not committed
GW=$WS/src/garuda_worlds
if [ ! -f "$GW/models/disaster_site/meshes/buildings.obj" ] || [ "$GW/tools/make_world.py" -nt "$GW/models/disaster_site/meshes/buildings.obj" ]; then
  echo "Generating disaster world scenery ..."
  python3 "$GW/tools/make_world.py" "$GW/scenario/scenario.json" "$GW/scenario/site.json" "$GW/worlds/disaster.sdf" || exit 1
fi
WORLD_SRC=$GW/worlds/disaster.sdf
ln -sfn "$WORLD_SRC" "$PX4_DIR/Tools/simulation/gz/worlds/disaster.sdf"
ln -sfn "$GW/models/disaster_site" "$PX4_DIR/Tools/simulation/gz/models/disaster_site"
POSE=$(python3 -c "import json;s=json.load(open('$WS/src/garuda_worlds/scenario/scenario.json'));x,y=s['launch'];print(f'{x},{y},0,0,0,0')")

echo "Starting PX4 SITL + Gazebo (world: disaster, model: garuda at $POSE) ... log: /tmp/px4.log"
( cd "$PX4_DIR" && sleep infinity | PX4_GZ_WORLD=disaster PX4_GZ_MODEL_POSE="$POSE" HEADLESS=1 make px4_sitl gz_garuda > /tmp/px4.log 2>&1 ) &
for i in $(seq 1 150); do
  grep -q "model: garuda_0\|Spawning Gazebo model" /tmp/px4.log 2>/dev/null && grep -q "Gazebo world is ready" /tmp/px4.log && break
  sleep 2
done
grep -q "Gazebo world is ready" /tmp/px4.log || { echo "FAIL: Gazebo did not start, see /tmp/px4.log"; tail -20 /tmp/px4.log; exit 1; }

if [ "$HEADLESS_GUI" = 0 ]; then
  # same approach as sim.sh: on WSL2 open the GUI ourselves with the Ogre1 renderer, then follow the drone
  GZ_GUI_ENGINE=${GZ_GUI_ENGINE:-ogre}
  (
    set +u; export GZ_IP=127.0.0.1; . "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
    for i in $(seq 1 120); do gz model --list 2>/dev/null | grep -q "garuda_0" && break; sleep 2; done
    gz sim -g --render-engine-gui "$GZ_GUI_ENGINE" > /tmp/gz_gui.log 2>&1 &
    GUI_PID=$!
    for i in $(seq 1 60); do gz service -l 2>/dev/null | grep -q '^/gui/follow$' && break; sleep 2; done
    gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "garuda_0"' > /dev/null
    gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 5000 --req 'x: -12.0, y: -12.0, z: 9.0' > /dev/null
    wait $GUI_PID
  ) &
  echo "Gazebo window opening (renderer ${GZ_GUI_ENGINE:-ogre}, log /tmp/gz_gui.log)"
fi

if [ "$WITH_QGC" = 1 ] && [ -x "$QGC" ]; then
  "$QGC" > /tmp/qgc.log 2>&1 &
  echo "QGroundControl started"
fi

echo "Starting ground back end on http://localhost:$PORT ... log: /tmp/garuda_backend.log"
PYTHONPATH="$WS/src/garuda_dashboard:$WS/src/garuda_mission${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m garuda_dashboard --port "$PORT" --rover-speed "$ROVER_SPEED" > /tmp/garuda_backend.log 2>&1 &
BACKEND_PID=$!
for i in $(seq 1 30); do curl -s "http://localhost:$PORT/missions" > /dev/null && break; sleep 1; done
curl -s "http://localhost:$PORT/missions" > /dev/null || { echo "FAIL: back end did not start"; tail -20 /tmp/garuda_backend.log; exit 1; }

URL="http://localhost:$PORT"
if [ "$BROWSER" = 1 ]; then
  if grep -qi microsoft /proc/version 2>/dev/null && command -v cmd.exe > /dev/null; then
    cmd.exe /c start "" "$URL" > /dev/null 2>&1            # WSL: open in the Windows browser
  elif command -v chromium > /dev/null; then chromium --app="$URL" > /dev/null 2>&1 &
  elif command -v google-chrome > /dev/null; then google-chrome --app="$URL" > /dev/null 2>&1 &
  elif command -v xdg-open > /dev/null; then xdg-open "$URL" > /dev/null 2>&1 &
  fi
fi

echo
echo "  GARUDA command center:  $URL"
echo "  Press SPACE there to start the mission (RTL / ABORT buttons command PX4)."
echo "  Records: $WS/runs/*.sqlite      Logs: /tmp/px4.log  /tmp/garuda_backend.log"
echo "  Ctrl+C here stops everything."
wait "$BACKEND_PID"
