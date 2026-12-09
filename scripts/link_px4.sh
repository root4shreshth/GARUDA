#!/bin/bash
# Register GARUDA's models and airframe with a PX4-Autopilot checkout, then rebuild SITL.
# The files stay in this repo; PX4 only gets symlinks, so `git pull` here updates PX4 too.
# Usage: bash ~/garuda_ws/scripts/link_px4.sh      (run again after adding new models/airframes)
set -euo pipefail
WS=$(cd "$(dirname "$0")/.." && pwd)
PX4_DIR=${PX4_DIR:-~/PX4-Autopilot}
DESC=$WS/src/garuda_description

MODELS_DST=$PX4_DIR/Tools/simulation/gz/models
for m in "$DESC"/models/*/; do
  name=$(basename "$m")
  ln -sfn "$DESC/models/$name" "$MODELS_DST/$name"
  echo "model    $name -> $MODELS_DST/$name"
done

AF_DIR=$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes
for a in "$DESC"/px4/airframes/*; do
  name=$(basename "$a")
  ln -sfn "$a" "$AF_DIR/$name"
  if ! grep -q "^\s*$name\s*$" "$AF_DIR/CMakeLists.txt"; then
    # insert right after the stock x500 entry
    sed -i "/^\s*4001_gz_x500\s*$/a\\\t$name" "$AF_DIR/CMakeLists.txt"
  fi
  echo "airframe $name -> $AF_DIR/$name"
done

for m in "$WS"/src/garuda_worlds/models/*/; do
  [ -d "$m" ] || continue
  name=$(basename "$m")
  ln -sfn "$WS/src/garuda_worlds/models/$name" "$MODELS_DST/$name"
  echo "model    $name -> $MODELS_DST/$name"
done

WORLDS_DST=$PX4_DIR/Tools/simulation/gz/worlds
for wf in "$WS"/src/garuda_worlds/worlds/*.sdf; do
  [ -e "$wf" ] || continue
  name=$(basename "$wf")
  ln -sfn "$wf" "$WORLDS_DST/$name"
  echo "world    $name -> $WORLDS_DST/$name"
done

cd "$PX4_DIR"
make px4_sitl
echo "Done. Start GARUDA with:  cd $PX4_DIR && make px4_sitl gz_garuda"
