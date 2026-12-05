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

## Scripts

| Script | What it does |
|---|---|
| `scripts/sim_x500.sh` | Starts the XRCE agent, QGroundControl and PX4 + Gazebo (GUI) with the stock x500. Type `commander takeoff` at `pxh>`. Add `--no-qgc` to skip QGC. |
| `scripts/check_stage1.sh` | Headless automatic Stage 1 test: counts `/fmu` topics in ROS 2, takes off to 2.5 m, lands, prints PASS/FAIL. |

From Windows PowerShell:
```powershell
wsl -d Ubuntu-24.04 -- bash -l /home/garuda/garuda_ws/scripts/sim_x500.sh
```
