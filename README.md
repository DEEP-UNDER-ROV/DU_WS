# DU_WS

ROS 2 workspace for the Deep Under ROV.

Tested on: **Ubuntu 24.04 + ROS 2 Jazzy**.


## Installation

### 1. Clone

```bash
mkdir -p ~/DU_WS && cd ~/DU_WS
git clone --recursive https://github.com/DEEP-UNDER-ROV/DU_WS.git .
```

If you already cloned without `--recursive`:

```bash
cd ~/DU_WS
git submodule update --init --recursive
```

### 2. System dependencies

Run `./setup.sh` for a one-command setup (initializes submodules, installs apt/Gazebo/GStreamer/OpenCV dependencies, runs `rosdep`, and installs Python packages and `MAVProxy`):

```bash
cd ~/DU_WS
./setup.sh
```

Or install ROS dependencies manually:

```bash
cd ~/DU_WS
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

If you run MAVROS (`rov.launch.xml` or `pilot_training.launch.xml use_mavros:=true`), install the GeographicLib geoid dataset (`egm96-5.pgm`) once:

```bash
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_dataset.sh
```

### 3. ArduSupri SITL (simulation only)

Install prereqs:

```bash
cd ~/DU_WS/src/rov_supri/thirdparty/Ardusupri
./Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

Build the sub target:

```bash
./waf configure --board sitl
./waf sub
```

### 4. Build

**Simulation-only build** (`rov_sim` builds the vendored `ArduPilotPlugin` directly; recommended if you do not need `orb_slam3_vendor` / `Pangolin` or do not have `libapriltag-dev` installed):

```bash
cd ~/DU_WS
colcon build --packages-select rov_mavros rov_sim rov_bringup \
  --packages-ignore apriltag_msgs apriltag_ros rov_vision
source install/setup.bash   # or setup.zsh
```

If ArduSub SITL is already built, append `--cmake-args -DBUILD_ARDUSUB_SITL=OFF` to skip re-running `waf` during fast rebuilds.

**Full workspace build** (also compiles `Pangolin` and `ORB-SLAM3` through `orb_slam3_vendor`, which takes longer and uses more RAM):

```bash
cd ~/DU_WS
MAKEFLAGS=-j4 colcon build
source install/setup.bash   # or setup.zsh
```


## Running

All top-level launch files live in `rov_bringup`, with their parameters in `rov_bringup/config/`.

<div align="center">

| Launch | Purpose |
|---|---|
| `rov.launch.xml` | Launch ROV base system (defaults to hardware `serial:///dev/ttyACM0:921600`) |
| `pilot_training.launch.xml` | 4-level underwater ROV pilot training environment |
| `perception.launch.xml` | Perception pipeline |
| `slam.launch.xml` | ORB-SLAM3 |

</div>

For simulation with Gazebo and ArduSub SITL, pass `use_sim:=true` to `rov.launch.xml` (MAVROS owns UDP `14550` and forwards GCS traffic to UDP `19555`):

```bash
ros2 launch rov_bringup rov.launch.xml use_sim:=true
ros2 launch rov_bringup perception.launch.xml
ros2 launch rov_bringup slam.launch.xml
```

List the available arguments of any launch file with:

```bash
ros2 launch rov_bringup slam.launch.xml --show-args
```

### Configuration

Parameters are kept in YAML under `rov_bringup/config/`:

```
config/
├── mavros/       MAVROS and bridge parameters
├── perception/   SLAM, stereo depth, AprilTag parameters
└── sim/          simulation parameters
```


## Pilot Training

`pilot_training.launch.xml` provides a 4-level underwater ROV pilot training environment (Gazebo Harmonic + ArduSub SITL + QGC RTP H.264 FPV stream + automated grading + hybrid sediment plumes + live water current + physical tether + procedural coral reefs & rocky terrain).

| World Overview (`level:=3 scale:=big ship_model:=fuel terrain_intensity:=aggressive`) | `udin_rov_pilot` ROV & Physical Tether |
|---|---|
| ![Pilot Training World (big, aggressive Fuel terrain & PBR shipwreck)](docs/images/pilot_training_world.jpg) | ![udin_rov_pilot ROV close-up](docs/images/pilot_training_rov.jpg) |

### Prerequisites

Install runtime dependencies (GStreamer `x264enc`, PyGObject, OpenCV, NumPy, `pymavlink`) via `./setup.sh`, then build the simulation packages (`rov_sim` builds the vendored `ArduPilotPlugin` directly; append `--cmake-args -DBUILD_ARDUSUB_SITL=OFF` on rebuilds once SITL is already built):

```bash
./setup.sh
colcon build --packages-select rov_mavros rov_sim rov_bringup \
  --packages-ignore apriltag_msgs apriltag_ros rov_vision \
  --cmake-args -DBUILD_ARDUSUB_SITL=OFF
source install/setup.bash   # or setup.zsh
```

If `ros-jazzy-ros-gz-bridge` overrides `GZ_CONFIG_PATH` and causes `gz sim` to exit `255`, prepend `/usr/share/gz` (handled automatically when using `.envrc`):

```bash
export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH:-}"
```

### Training Levels & World Scales

| Level | Mission | Default Visibility | Current | Tether | Sediment Plume | Par / Max Time (`mini` / `big`) |
|---|---|---|---|---|---|---|
| `1` | Rocks + subsea cable corridor (`4` gates) | `clear` | `0.0 m/s` | off | off | `120/240 s` / `150/300 s` |
| `2` | Sunken wreck 360° perimeter inspection | `murky` | `0.20 m/s` (`90°`) | off | on | `150/300 s` / `180/360 s` |
| `3` | Rock-ringed wreck orbit + tether unwind (`<= 0.6` turns) | `murky` | `0.25 m/s` (`90°`) | on | on | `180/360 s` / `220/420 s` |
| `4` | Full end-to-end mission: rocks/cable -> orbit -> return (`x <= 1.5 m`) | `heavy` | `0.35 m/s` + gust | on | on | `240/450 s` / `300/540 s` |

- `scale:=mini` *(default)*: compact arena (`10 m` wreck, `30–32 m` tether) with `uniform` tether link lengths.
- `scale:=big`: scaled-up arena (`18 m` / `1.8×` wreck, `45–55 m` tether) with `graded` tether links (`2.4 m` anchor end -> `0.9 m` ROV end).

### Terrain & Shipwreck Visuals

- `ship_model:=local|fuel`: `local` *(default)* uses a 100% offline lightweight shipwreck mesh; `fuel` extracts a PCA-aligned PBR hull once to `~/.cache/rov_sim/fuel_sunken_ship_v1.obj` from a locally cached OpenRobotics `OceanFloorShipwreck` model under `~/.gz/fuel` while keeping deterministic box colliders (zero runtime network downloads).
- `terrain:=auto|contour|fuel|flat`: `auto` *(default)* resolves to `fuel` when `ship_model:=fuel`, otherwise `contour`. `contour` generates procedural corridor hills, around-ship ridges, and `6.5–18 m` surrounding underwater mountains; `fuel` crops and caches `Ground` + `Rock` meshes (`~/.cache/rov_sim/fuel_terrain_v1_{ground,rock}.obj`) from the local `OceanFloorShipwreck` cache; `flat` uses a flat seabed plane for the lightest physics load. Course rocks, cable waypoints, and markers drape onto the active terrain automatically.
- `terrain_intensity:=auto|gentle|aggressive`: applies to **both** `contour` and `fuel` modes (`auto` resolves to `aggressive`). Steepens hills along the approach corridor, tightens the flat clearance pad around the wreck, and raises ridges inside the around-ship inspection orbit band; pass `terrain_intensity:=gentle` for flatter beginner relief (same mesh size and RTF as `aggressive`).

### Grading, Scoring & HUD

- **State machine:** `READY -> ACTIVE -> PASSED | FAILED` (or `FREE` when `grading:=false`).
- **Scoring:** starts at `100` (`A >= 90`, `B >= 75`, `C >= 60`, `FAIL < 60` or hard fail):
  - **Collisions:** `1.5 s` debounce, `-10 pts` per hit (`seabed`, `ship`, `rock`, `obstacle`); hard fail after `max_hits` (`5`, so the 6th hit fails).
  - **Overtime:** `-0.25 pt/s` past `par_time_s` (capped at `-20`); hard fail past `max_time_s`.
  - **Cable & gates (L1, L4):** sequential gate clearance plus cable RMS tracking error beyond the `0.8 m` free band (`-5 pt/m`, capped at `-15`).
  - **Wreck inspection (L2–L4):** 8-sector hull-OBB orbit within `1.5–6.0 m` standoff.
  - **Tether (L3–L4):** unwind to `<= 0.6` net turns (`-10 pts` if exceeded); snag stall warning at `8 s` and hard fail at `20 s`.
  - **Return-to-start (L4):** return inside `x <= 1.5 m`.
- **Telemetry & logs:** burned-in HUD on the QGC H.264 stream (`hud_overlay:=true`), MAVLink `STATUSTEXT` alerts (`compid=191`), and atomic per-run JSON + `summary.csv` reports saved to `~/.ros/pilot_training_runs/`.

### QGroundControl Setup

1. **Video:** Open **Application Settings → Video**, set **Video Source** to **UDP h.264 Video Stream**, and set **UDP Port** to `5600` (configurable via `qgc_video_port`). The `640×360 @ 20 Hz` stream is encoded with universal software `x264enc` and includes the burned-in scoring HUD (`hud_overlay:=true`).
2. **MAVLink:** With the default `use_mavros:=false`, QGC connects directly to ArduSub SITL on UDP `14550` and receives grader `STATUSTEXT` alerts on the same port. With `use_mavros:=true`, MAVROS owns UDP `14550` and forwards GCS traffic to UDP `19555` (`qgc_mavlink_port` automatically switches to `19555`).

### Key Launch Arguments

| Argument | Default | Options / Notes |
|---|---|---|
| `level` | `1` | `1` \| `2` \| `3` \| `4` |
| `scale` | `mini` | `mini` \| `big` |
| `visibility` | `""` | `clear` \| `murky` \| `heavy` (empty inherits level preset) |
| `current_speed` | `""` | Base water current speed in `m/s` (empty inherits level preset) |
| `current_dir` | `""` | Water current heading in degrees in world XY plane (empty defaults to `90.0`) |
| `current_gust` | `""` | `true` \| `false` (`±15%` slow sinusoidal gusts; empty inherits level preset) |
| `use_tether` | `""` | `true` \| `false` (enable physical tether chain; empty inherits level preset) |
| `tether_links` | `30` | Physics link budget, clamped to `[8, 60]` |
| `tether_mode` | `""` | `uniform` \| `graded` (empty inherits scale preset) |
| `tether_length`, `tether_seg_len` | `""` | Override total tether length or fixed segment length (`m`) |
| `depth_fog` | `false` | Opt-in Beer-Lambert RGB-D spectral depth fog |
| `hud_overlay` | `true` | Burned-in OpenCV scoring HUD on QGC stream |
| `sediment_plume` / `sediment_mode` | `auto` / `hybrid` | `auto\|true\|false`; `hybrid\|3d\|2d` |
| `grading` | `true` | Enable automated scoring, alerts, and run logs |
| `gui_mode` | `fpv_chase` | `fpv_chase` \| `chase` \| `headless` |
| `ship_model` | `local` | `local` (lightweight offline mesh) \| `fuel` (locally cached `OceanFloorShipwreck` PBR mesh) |
| `terrain` | `auto` | `auto` (`fuel` when `ship_model:=fuel`, else `contour`) \| `contour` \| `fuel` \| `flat` |
| `terrain_intensity` | `auto` | `auto` (`aggressive`) \| `gentle` \| `aggressive` (hills through corridor and around wreck in both `contour` & `fuel` modes) |
| `use_gz` / `use_sitl` / `use_mavros` | `true` / `true` / `false` | Split Gazebo vs SITL terminals or enable MAVROS |
| `qgc_video_port` / `qgc_mavlink_port` | `5600` / `auto` | `auto` resolves to `14550` direct or `19555` with MAVROS |
| `log_dir` | `""` | Output folder (empty defaults to `~/.ros/pilot_training_runs`) |

Run `ros2 launch rov_bringup pilot_training.launch.xml --show-args` for SITL/MAVProxy and parameter flags (`use_map`, `use_console`, `instance`, `sysid`, `param_dir`, `param_file`).

### Launch Examples

```bash
# Level 1 (rocks + cable corridor, clear water, no tether)
ros2 launch rov_bringup pilot_training.launch.xml level:=1

# Level 2 (sunken wreck inspection, murky water, 0.20 m/s current, sediment plume)
ros2 launch rov_bringup pilot_training.launch.xml level:=2

# Level 3 (rock-ringed wreck + physical tether, 0.25 m/s current)
ros2 launch rov_bringup pilot_training.launch.xml level:=3

# Level 4 (full mission, heavy visibility, gusting current, tether)
ros2 launch rov_bringup pilot_training.launch.xml level:=4

# Big world scale + Beer-Lambert RGB-D depth fog + headless Gazebo (fly via QGC)
ros2 launch rov_bringup pilot_training.launch.xml level:=4 scale:=big depth_fog:=true gui_mode:=headless

# Big world scale using the locally cached Fuel OceanFloorShipwreck PBR mesh + aggressive around-ship contours
ros2 launch rov_bringup pilot_training.launch.xml level:=3 scale:=big ship_model:=fuel terrain_intensity:=aggressive

# Aggressive contoured corridor hills (course assets drape cleanly over ridges)
ros2 launch rov_bringup pilot_training.launch.xml level:=1 terrain:=contour terrain_intensity:=aggressive

# Classic flat seabed plane (lightest physics load)
ros2 launch rov_bringup pilot_training.launch.xml level:=3 terrain:=flat

# Lower tether physics budget on modest hardware
ros2 launch rov_bringup pilot_training.launch.xml level:=3 tether_links:=20

# Split terminals: Terminal 1 (Gazebo + HUD + grader), Terminal 2 (ArduSub SITL only)
ros2 launch rov_bringup pilot_training.launch.xml level:=3 use_sitl:=false
ros2 launch rov_bringup pilot_training.launch.xml level:=3 use_gz:=false

# Enable MAVROS alongside QGC (QGC connects on UDP 19555)
ros2 launch rov_bringup pilot_training.launch.xml level:=2 use_mavros:=true

# List all launch arguments and defaults
ros2 launch rov_bringup pilot_training.launch.xml --show-args
```

### Hardware Tuning, Troubleshooting & Tests

- **Hardware tuning:** Default `L3`/`L4` with `tether_links:=30` runs around `0.63×` real-time headless on an 8-core laptop (Ryzen 7 PRO 6850U); pass `tether_links:=20`, `gui_mode:=headless` (fly via QGC), or `terrain:=flat` for higher RTF.
- **Troubleshooting:**
  - **`gz sim` exits `255`:** prepend `/usr/share/gz` to `GZ_CONFIG_PATH`.
  - **Full `colcon build` fails on `orb_slam3_vendor` / `Pangolin` or `rov_bringup` complains about missing `apriltag_msgs` / `apriltag_ros` / `rov_vision`:** build only the simulation stack with `colcon build --packages-select rov_mavros rov_sim rov_bringup --packages-ignore apriltag_msgs apriltag_ros rov_vision --cmake-args -DBUILD_ARDUSUB_SITL=OFF`.
  - **`mavros_node` `egm96-5.pgm` error:** install GeographicLib geoids (`sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_dataset.sh`).
  - **`mavros_node` `AUTOPILOT_VERSION` / `unicast request timeout`:** pass `use_sim:=true` to `rov.launch.xml`, ensure ArduSub SITL is running, and point QGC to UDP `19555` when MAVROS owns `14550`.
  - **`ship_model:=fuel` or `terrain:=fuel` cache-not-found error:** use the default `ship_model:=local` or cache `OceanFloorShipwreck` under `~/.gz/fuel` first.
- **Run reports:** JSON run logs and `summary.csv` are saved atomically to `~/.ros/pilot_training_runs/` (override with `log_dir:=/path/to/dir`).
- **Unit & integration tests:**

```bash
PYTHONPATH=src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test -v
```
