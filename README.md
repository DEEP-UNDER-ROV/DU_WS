# DU_WS

<div align="center">

<img src="docs/images/rov_gazebo.png" width="800" alt="ROV in the Gazebo simulation">

</div>

ROS 2 workspace for the Deep Under ROV.

![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)

## Installation

### ROS 2 Jazzy

Add the ROS 2 apt repository ([official guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)), then:

```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
source /opt/ros/jazzy/setup.bash   # or setup.zsh
```

### Clone

```bash
sudo apt install -y git
mkdir -p ~/DU_WS && cd ~/DU_WS
git clone --recursive https://github.com/DEEP-UNDER-ROV/DU_WS.git .
```

### Dependencies

```bash
cd ~/DU_WS
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys "gz-cmake3 gz-sim8"
sudo apt install -y libgsl-dev gstreamer1.0-plugins-ugly python3-pexpect python3-pip
python3 -m pip install --user --break-system-packages "future>=1.0.0"
sudo ./src/thirdparty/mavros/mavros/scripts/install_geographiclib_datasets.sh
```

### Build

```bash
cd ~/DU_WS
source /opt/ros/jazzy/setup.bash   # or setup.zsh
touch src/rov_perception/thirdparty/ORB-SLAM3/COLCON_IGNORE
JOBS=2 MAKEFLAGS=-j2 colcon build --executor sequential --cmake-args -DBUILD_PANGOLIN_REALSENSE2=OFF
source install/setup.bash   # or setup.zsh
```

## Installation on Docker

If you want to use docker container, install [Docker](https://docs.docker.com/engine/install/ubuntu/), do the [Clone](#clone) step, then:

```bash
cd ~/DU_WS/docker
docker compose build
xhost +local:
docker compose up sim
```

## Running

Simulation:

```bash
ros2 launch rov_bringup rov_bringup.launch.xml use_sim:=true
```

Real ROV:

```bash
ros2 launch rov_bringup rov_bringup.launch.xml
```

<div align="center">

| Argument         | Default | Purpose                                         |
| ---------------- | ------- | ----------------------------------------------- |
| `use_sim`        | `false` | Gazebo and ArduSub SITL instead of the real ROV |
| `use_perception` | `true`  | perception pipeline                             |
| `use_slam`       | `false` | Underwater visual SLAM                          |
| `use_apriltag`   | `false` | AprilTag detection                              |
| `use_ibvs`       | `false` | IBVS controller                                 |
| `use_rviz`       | `false` | RViz, with `use_slam`                           |

</div>

Each part can also be launched alone:

<div align="center">

| Launch                         | Purpose                |
| ------------------------------ | ---------------------- |
| `rov.launch.xml`               | ROV base system        |
| `perception.launch.xml`        | perception pipeline    |
| `slam.launch.xml`              | underwater visual slam |
| `record_camera_imu.launch.xml` | record camera and IMU  |

</div>

List all arguments with:

```bash
ros2 launch rov_bringup rov_bringup.launch.xml --show-args
```

See here for further information: [DU WS wiki](https://github.com/DEEP-UNDER-ROV/DU_WS/wiki)
