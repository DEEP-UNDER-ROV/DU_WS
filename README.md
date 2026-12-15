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

```bash
cd ~/DU_WS
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 3. ArduSupri SITL (simulation only)

Install prereqs

```bash
cd ~/DU_WS/src/rov_supri/thirdparty/Ardusupri
./Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile

```

build the sub
```bash
./waf configure --board sitl
./waf sub
```

### 4. Build

The first build compiles Pangolin and ORB-SLAM3 through `orb_slam3_vendor`, which takes a while and uses a lot of RAM:

```bash
cd ~/DU_WS
MAKEFLAGS=-j4 colcon build
source install/setup.zsh   # or setup.bash
```


## Running

All top-level launch files live in `rov_bringup`, with their parameters in `rov_bringup/config/`.

<div align="center">

| Launch | Purpose |
|---|---|
| `rov.launch.xml` | launch ROV base system |
| `pilot_training.launch.xml` | 4-level underwater ROV pilot training environment |
| `perception.launch.xml` | Perception pipeline |
| `slam.launch.xml` | ORB-SLAM3 |

</div>

use `use_sim:=true` to launch in sim

```bash
ros2 launch rov_bringup rov.launch.xml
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

`pilot_training.launch.xml` provides a 4-level underwater ROV pilot training environment (Gazebo Harmonic + ArduSub SITL + QGC RTP H.264 FPV stream + automated grading + hybrid sediment plumes + live water current + physical tether).

### Prerequisites

Install runtime dependencies (GStreamer `x264enc`, PyGObject, OpenCV, NumPy, `pymavlink`) via `./setup.sh`, then build `rov_sim` and `rov_bringup`:

```bash
./setup.sh
colcon build --packages-select rov_sim rov_bringup
source install/setup.bash   # or setup.zsh
```

If `ros-jazzy-ros-gz-bridge` overrides `GZ_CONFIG_PATH` and causes `gz sim` to exit `255`, prepend `/usr/share/gz` (already handled automatically when using `.envrc`):

```bash
export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH:-}"
```

### Training Levels & World Scales

| Level | Mission | Default Visibility | Current | Tether | Sediment Plume |
|---|---|---|---|---|---|
| `1` | Rocks + subsea cable corridor (`4` gates) | `clear` | `0.0 m/s` | off | off |
| `2` | Sunken wreck 360° perimeter inspection | `murky` | `0.20 m/s` (`90°`) | off | on |
| `3` | Rock-ringed wreck orbit + tether unwind (`<= 0.6` turns) | `murky` | `0.25 m/s` (`90°`) | on | on |
| `4` | Full end-to-end mission: rocks/cable -> orbit -> return (`x <= 1.5 m`) | `heavy` | `0.35 m/s` + gust | on | on |

- `scale:=mini` *(default)*: compact arena (`10 m` wreck, `30–32 m` tether) with `uniform` tether link lengths.
- `scale:=big`: scaled-up arena (`1.8×` wreck, `45–55 m` tether) with `graded` tether links (`2.4 m` anchor end -> `0.9 m` ROV end).

### QGroundControl Setup

1. **Video:** Open **Application Settings → Video**, set **Video Source** to **UDP h.264 Video Stream**, and set **UDP Port** to `5600` (configurable via `qgc_video_port`). The `640×360 @ 20 Hz` stream is encoded with universal software `x264enc` and includes the burned-in scoring HUD (`hud_overlay:=true`).
2. **MAVLink:** With the default `use_mavros:=false`, QGC connects directly to ArduSub SITL on UDP `14550` and receives grader `STATUSTEXT` alerts on the same port. With `use_mavros:=true`, MAVROS owns UDP `14550` and forwards GCS traffic to UDP `19555` (`qgc_mavlink_port` automatically switches to `19555`).

### Key Launch Arguments

| Argument | Default | Options / Notes |
|---|---|---|
| `level` | `1` | `1` \| `2` \| `3` \| `4` |
| `scale` | `mini` | `mini` \| `big` |
| `visibility` | `""` | `clear` \| `murky` \| `heavy` (empty inherits level preset) |
| `tether_links` | `30` | Physics link budget, clamped to `[8, 60]` |
| `tether_mode` | `""` | `uniform` \| `graded` (empty inherits scale preset) |
| `tether_length`, `tether_seg_len` | `""` | Override total tether length or fixed segment length (m) |
| `depth_fog` | `false` | Opt-in Beer-Lambert RGB-D spectral depth fog |
| `hud_overlay` | `true` | Burned-in OpenCV scoring HUD on QGC stream |
| `sediment_plume` / `sediment_mode` | `auto` / `hybrid` | `auto\|true\|false`; `hybrid\|3d\|2d` |
| `grading` | `true` | Enable automated scoring, alerts, and run logs |
| `gui_mode` | `fpv_chase` | `fpv_chase` \| `chase` \| `headless` |
| `ship_model` | `local` | `local` (lightweight offline mesh) \| `fuel` (locally cached `OceanFloorShipwreck` PBR mesh) |
| `terrain` | `auto` | `auto` (`fuel` when `ship_model:=fuel`, else `contour`) \| `contour` \| `fuel` \| `flat` |
| `terrain_intensity` | `auto` | `auto` (`gentle`) \| `gentle` \| `aggressive` (hills through corridor and around wreck in both `contour` & `fuel` modes) |
| `use_gz` / `use_sitl` / `use_mavros` | `true` / `true` / `false` | Split Gazebo vs SITL terminals or enable MAVROS |
| `qgc_video_port` / `qgc_mavlink_port` | `5600` / `auto` | `auto` resolves to `14550` direct or `19555` with MAVROS |
| `log_dir` | `""` | Output folder (empty defaults to `~/.ros/pilot_training_runs`) |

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

### Hardware Tuning, Run Logs & Tests

- **Hardware tuning:** Default `L3`/`L4` with `tether_links:=30` runs around `0.63×` real-time headless on an 8-core laptop (Ryzen 7 PRO 6850U); pass `tether_links:=20` or `gui_mode:=headless` (and fly via QGC) for higher RTF.
- **Run reports:** JSON run logs and `summary.csv` are saved atomically to `~/.ros/pilot_training_runs/` (override with `log_dir:=/path/to/dir`).
- **Unit & integration tests:**

```bash
PYTHONPATH=src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test -v
```
