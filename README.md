# GARUDA – Autonomous Search-and-Rescue Drone (Simulation)

Team MetaMorphs-UU · SIH 2026 · Problem Statement 26177 · Team ID 149822

GARUDA searches a disaster area on its own, finds survivors and hazards with on-board AI,
sends geo-tagged alerts with no internet, and lowers a tethered Scout Rover with a UWB radar
to detect breathing under rubble. This repository holds the full simulation build.
See [docs/GARUDA - Simulation Build Guide.docx](docs/) for the complete plan.

## Simulation stack

| Need | Tool |
|---|---|
| OS | Ubuntu 24.04 LTS (WSL2 on Windows, or native) |
| Flight controller | PX4 SITL |
| 3D world + physics | Gazebo Harmonic |
| Robot software | ROS 2 Jazzy + ros_gz bridge + Micro XRCE-DDS Agent |
| Ground control | QGroundControl |
| AI training | Ultralytics YOLOv8 (Google Colab) |
| Dashboard | FastAPI + Leaflet + SQLite |

## Workspace layout

```
garuda_ws/                  <- this repository (colcon workspace root)
├── docs/                   build guide and design documents
└── src/
    ├── garuda_description/ drone, rover, tether and victim models
    ├── garuda_worlds/      disaster world
    ├── garuda_bringup/     launch files: everything in one command
    ├── garuda_nav/         grid planner, obstacle fusion, offboard control
    ├── garuda_vision/      YOLO, RGB-thermal fusion, geotagging
    ├── garuda_mission/     state machine, triage, SQLite, alerts
    ├── garuda_rover/       winch, rover driver, virtual UWB radar, breathing FFT
    └── garuda_dashboard/   FastAPI + Leaflet dashboard
```

`src/px4_msgs` and `src/px4_ros_com` are cloned separately (they are git-ignored).

## Setup on Windows (WSL2, everything on an external drive)

Our reference machine runs Ubuntu 24.04 inside WSL2 with the Linux disk image stored on
the external drive `F:` (`F:\WSL\Ubuntu-24.04\ext4.vhdx`), so nothing is installed on `C:`.

1. `%USERPROFILE%\.wslconfig`:
   ```ini
   [wsl2]
   memory=10GB
   swap=8GB
   swapFile=F:\\WSL\\swap.vhdx
   ```
2. Download the official image from
   `https://cloud-images.ubuntu.com/wsl/releases/24.04/current/` into `F:\WSL\downloads`, then:
   ```powershell
   wsl --import Ubuntu-24.04 F:\WSL\Ubuntu-24.04 F:\WSL\downloads\ubuntu-noble-wsl-amd64-wsl.rootfs.tar.gz --version 2
   ```
3. Do **not** install an NVIDIA driver inside WSL; the Windows driver is shared automatically.
4. Keep all source code and builds inside the Linux filesystem (`~/`), never on `/mnt/f` (NTFS).
5. Make Gazebo render on the NVIDIA GPU instead of the CPU (`llvmpipe`). On laptops with an
   AMD/Intel iGPU as well, pick the NVIDIA adapter explicitly. Put this in `~/.garuda_env.sh`
   and source it from the top of `~/.profile` and `~/.bashrc`:
   ```bash
   export GALLIUM_DRIVER=d3d12
   export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
   source /opt/ros/jazzy/setup.bash
   [ -f ~/garuda_ws/install/setup.bash ] && source ~/garuda_ws/install/setup.bash
   ```
   Check with `glxinfo -B | grep renderer` → `D3D12 (NVIDIA GeForce ...)`.

## Stage 1 toolchain

```bash
# PX4 + Gazebo Harmonic
cd ~ && git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
cd ~/PX4-Autopilot && make px4_sitl gz_x500

# ROS 2 Jazzy (after adding the ROS 2 apt source, see docs.ros.org)
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz python3-colcon-common-extensions

# PX4 <-> ROS 2 bridge
cd ~ && git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake .. && make && sudo make install && sudo ldconfig
cd ~/garuda_ws/src
git clone https://github.com/PX4/px4_msgs.git
git clone https://github.com/PX4/px4_ros_com.git
cd ~/garuda_ws && colcon build && source install/setup.bash
```

**Stage 1 check:** PX4 + Gazebo running, `MicroXRCEAgent udp4 -p 8888` in a second terminal,
and `ros2 topic list | grep fmu` shows `/fmu/out/vehicle_odometry`.

Tested versions: PX4 v1.18.0 (`px4_msgs` branch `release/1.18`), Gazebo Harmonic 8.x,
ROS 2 Jazzy, Micro XRCE-DDS Agent v2.4.3.

## Stage 2: the GARUDA model

The drone lives in this repo, not inside PX4:

| File | What |
|---|---|
| `src/garuda_description/models/garuda_base/` | 4.4 kg frame + 4 × 0.025 kg rotors, box inertia, 650 mm motor layout, flight-controller sensors (reuses x500 meshes) |
| `src/garuda_description/models/garuda/` | MN4014 KV400 + 15×5 motor models: k = 5.25e-5, 700 rad/s max |
| `src/garuda_description/px4/airframes/4050_gz_garuda` | PX4 airframe: geometry, motor range, thrust curve, 6S battery, failsafes |
| `docs/stage2_physics.md` | where every number comes from |

Register them with PX4 once (and after adding new models or airframes):
```bash
bash ~/garuda_ws/scripts/link_px4.sh       # symlinks into ~/PX4-Autopilot and rebuilds
cd ~/PX4-Autopilot && make px4_sitl gz_garuda
```

**Stage 2 check** (`scripts/check_stage2.sh`, flown automatically in Offboard mode):

| Test | Result | Target |
|---|---|---|
| Hover throttle | 43 % | 40–60 % ✔ |
| Stability (20 m step + 90° yaw step) | 44° peak tilt, settled in 2.9 s, body-rate RMS 0.009 rad/s | no oscillation ✔ |
| Thrust-to-weight | 2.33 : 1 | ≈ 2.9 : 1 ✘ (bench data limit, see `docs/stage2_physics.md`) |
| Flight time (hover until battery failsafe) | 16.3 min, then Return at 6.6 % | 15–18 min ✔ |

## Scripts

| Script | What it does |
|---|---|
| `scripts/sim.sh [garuda\|x500]` | Starts the XRCE agent, QGroundControl and PX4 + Gazebo (GUI). Default model: GARUDA. Type `commander takeoff` at `pxh>`. Add `--no-qgc` to skip QGC. |
| `scripts/link_px4.sh` | Symlinks GARUDA models + airframes into PX4 and rebuilds SITL. |
| `scripts/check_stage1.sh` | Headless Stage 1 test: `/fmu` topics in ROS 2, takeoff to 2.5 m, PASS/FAIL. |
| `scripts/check_stage2.sh` | Headless Stage 2 physics test (≈ 4 min). `--flight-time` hovers until the battery failsafe (≈ 20 min). |
| `scripts/mission.sh` | Full mission: PX4 + Gazebo in the disaster world, the mission brain and the command center. See below. |

## Full mission with the command center (Stages 4, 5 and 8, first working slice)

```bash
bash ~/garuda_ws/scripts/mission.sh            # Gazebo window + command center in the browser
bash ~/garuda_ws/scripts/mission.sh --headless # no Gazebo window
```
Open `http://localhost:8000` (the script opens it; on WSL it opens in the Windows browser) and press
**SPACE**. RTL and ABORT in the top bar command PX4. Ctrl+C in the terminal stops everything.

What runs:

| Piece | Where | What it does |
|---|---|---|
| Disaster world | `src/garuda_worlds/worlds/disaster.sdf` + `models/disaster_site/` | Detailed town: plastered houses with windows, shop shutters, balconies, parapets, water tanks and tin roofs; marked roads with kerbs; cars, auto-rickshaws and the rescue team's vehicles; poles with sagging wires; bridge; crops and trees. Burning house (600 K) with flames and smoke, collapsed building with slabs, rebar and the rubble gap, flood water, debris on Lane B, lying and waving people (306 K), a buried breathing victim, a 22 m tree across grid line 4, 11 kV line. Generated by `tools/make_world.py` (scenery merged into five meshes, ~82 k triangles, so Gazebo stays fast); the meshes are rebuilt by `mission.sh` when missing. |
| PX4 SITL | `make px4_sitl gz_garuda` | Flies the uploaded grid mission (AUTO.MISSION), Hold/Reposition, Return and Land. |
| Drone cameras (Stage 3, first part) | `garuda_description/models/garuda/model.sdf` | Downward survey camera (66°, 960×540 @ 15 Hz), Lepton-style thermal camera (160×120, 57°, 8.7 Hz, real temperatures), forward OAK-D view tilted 15° down. Shown as docked panels in the Gazebo window (`garuda_worlds/gui/drone_views.config`) and streamed by the back end as MJPEG (`/video/rgb.mjpg`, `/video/fpv.mjpg`, `/video/thermal.mjpg`); the command center switches to them by itself (Colour, Thermal and Pilot view tabs). The Gazebo window follows the drone 2.5 m behind; change it with `FOLLOW_OFFSET="x: -8, y: 0, z: 4" bash scripts/mission.sh`. |
| Mission brain | `src/garuda_mission/` | Grid planner (15.2 m spacing, Step 19), state machine TAKEOFF → GRID → INVESTIGATE (15 m) / ROVER DEPLOY (8 m) / obstacle detour → RTL (Step 32), triage (Step 33), heat-adaptive fusion (Step 24), Scout Rover sequence (Step 31) with the virtual UWB radar and the real breathing FFT detector (Steps 29–30), LoRa 24-byte packets with CRC-16 over UDP, Wi-Fi drill with SQLite store-and-forward. |
| Ground back end | `src/garuda_dashboard/` | FastAPI, WebSocket `/live`, `/missions`, `/events`, `/hazards`, `/drone/status`, `POST /wifi/{up\|down}`. Talks MAVLink to PX4 on UDP 14540 as a ground station (QGC can still use 14550). |
| Command center | `src/garuda_dashboard/web/index.html` | The operator screen. Everything on it comes from the back end. "Right now" card and phase strip say what the drone is doing; survivors listed as URGENT / NEEDS HELP SOON / STABLE; timeline, Scout Rover, system log and onboard systems are tabs at the bottom (the rover tab opens by itself during a drop). |

Records of every run: `runs/M-07_<date>_<time>.sqlite` (missions, events, hazard_zones, track, sync_queue).

**Honest limits of this slice.** The drone, its flight, battery, GPS and failsafes are PX4 + Gazebo. Until
Stage 3 sensors are on the model, camera detections and the 360° LiDAR are *emulated* from the scenario
geometry at the drone's real pose (`perception.py`), and the dashboard's camera views are rendered from
the same scenario. The Scout Rover and tether are not physical yet (Stage 7); the rover sequence runs on the
guide's timings with the virtual radar. Replace `VisionEmulator` with `/vision/detections` when Stage 6 lands.

Change the scenario (positions, Wi-Fi drill, heat): edit `scenario.json`, then
```bash
node src/garuda_worlds/tools/make_site.js src/garuda_dashboard/web/index.html src/garuda_worlds/scenario/scenario.json src/garuda_worlds/scenario/site.json
python3 src/garuda_worlds/tools/make_world.py src/garuda_worlds/scenario/scenario.json src/garuda_worlds/scenario/site.json src/garuda_worlds/worlds/disaster.sdf
```
(`make_site.js` needs Node.js; `site.json` is committed, so this is only needed after moving objects.)
New dependencies: `sudo apt install python3-fastapi python3-uvicorn python3-websockets` (pymavlink and numpy were already installed).

From Windows PowerShell:
```powershell
wsl -d Ubuntu-24.04 -- bash -l /home/garuda/garuda_ws/scripts/sim.sh
```

**Note for Offboard nodes (Step 18):** stop publishing `trajectory_setpoint` as soon as PX4 leaves
Offboard mode. The setpoints share PX4's internal topic, and stale ones hide the descent from the
land detector, so the drone never disarms after landing.
