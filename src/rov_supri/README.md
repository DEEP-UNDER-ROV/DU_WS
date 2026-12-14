# rov_supri

Packages to simulate and interface hardware--software to SUPRI ROV. This is an interface layer that connects the software system to the hardware system. This layer can be customized based on the hardware, while the upper layers like perception, planning, or control act as generic packages for arbitrary hardware.

## rov_mavros

Package to connect the upper layer with mavros. Currently it provides a bridge from slam to mavros and a launch file to launch mavros easily. This package can be used for both sim and real deployment.

Below are the available launches.

### rov_mavros.launch.xml

Runs mavros and the slam to mavros node.

<div align="center">

| argument | default | description |
|:---:|:---:|:---:|
| use_sim | false | set to true if using sim |
| param_dir | rov_mavros/config | directory path to config |
| pluginlists_file | apm_pluginlist.yaml | mavros plugin list filename |
| apm_config_file | apm_config.yaml | mavros apm config filename |
| mavros_param_file | mavros.yaml | mavros param filename |
| slam_mavros_file | slam_to_mavros.yaml | slam to mavros param filename |
| sim_url | udp://:14550@ | fcu url used in sim |
| real_fc_url | serial:///dev/ttyACM0:921600 | fcu url used in real deployment |

</div>

The launch file also calls:

### slam_to_mavros.launch.xml

Runs `slam_to_mavros`, which turns the ORB-SLAM3 pose into `base_link` odometry and sends it to `/mavros/odometry/out` (MAVLink ODOMETRY, used by ArduSub with `VISO_TYPE 1` and `EK3_SRC1_* 6`).

- `input.frame` is the frame whose pose ORB-SLAM3 publishes; `base_link -> input.frame` comes from tf, so it follows `camera_pose`.
- On the first pose, `odom` is anchored at zero with the FC attitude from `/mavros/imu/data`, so roll, pitch and yaw start equal to the FC and the SLAM world convention does not matter.
- If SLAM jumps more than `jump.distance` or `jump.angle` between two poses (map reset, IMU initialisation), `odom` is anchored again at the last position with the current FC attitude.
- The EKF origin is sent to `/mavros/global_position/set_gp_origin` after the first pose.

<div align="center">

| argument | default | description |
|:---:|:---:|:---:|
| use_sim | false | set to true if using sim |
| param_dir | rov_mavros/config | directory path to config |
| param_file | slam_to_mavros.yaml | slam to mavros param filename |

</div>

## rov_sim

Gazebo Harmonic and ArduSub SITL simulation of the ROV. Worlds hold no vehicle; vehicles are rendered from a xacro template and spawned at launch, so several ROVs can run in one world. The ArduPilot Gazebo plugin is built inside this package (`plugins/ardupilot_plugin`, LGPL-3.0, from ardupilot_gazebo `082a0fe`, plus the 32-bit frame counter fix from upstream `da2523f`), so `ardupilot_gazebo` is not needed.

```
rov_sim/
├── config/       default spawn pose, bridge and ArduSub params (rov_bringup/config/sim overrides them)
├── launch/
│   ├── rov_sim.launch.xml        world + one ROV
│   ├── world.launch.xml          gz sim + /clock bridge
│   ├── vehicle.launch.xml        spawn + bridge + tf + sitl for one ROV
│   ├── spawn_vehicle.launch.xml  xacro -> ros_gz_sim create
│   ├── sitl.launch.xml           sim_vehicle.py from Ardusupri
│   └── d455_tf.launch.xml        static tf of the D455
├── models/       meshes (udin_rov, sand_heightmap, axes)
├── plugins/      vendored ArduPilotPlugin
├── templates/    udin_rov.sdf.xacro, thruster.xacro, d455.xacro
└── worlds/       shipwreck.sdf, sand_seabed.sdf
```

### rov_sim.launch.xml

Runs the world and one ROV.

<div align="center">

| argument | default | description |
|:---:|:---:|:---:|
| param_dir | rov_sim/config | directory path to config |
| spawn_file | spawn_vehicle.yaml | spawn pose filename |
| bridge_file | bridge.yaml | ros_gz_bridge config filename |
| sitl_param_file | ardusupri.params | extra ArduSub param filename |
| imu_file | imu_converter.yaml | imu_converter config filename |
| depth_file | depth_converter.yaml | depth_converter config filename |
| world | shipwreck | world name, loads worlds/{world}.sdf |
| name | udin_rov | gazebo model name |
| namespace | "" | ROS namespace, gz topic and frame prefix |
| instance | 0 | ArduSub instance id |
| sysid | instance + 1 | MAVLink system id |
| camera_pose | 0.30,0.0475,0,0,0,0 | camera_link (infra1) x,y,z,roll,pitch,yaw in base_link; y 0.0475 centres the camera body |
| camera_depth | false | simulate the D455 depth stream (off on the real ROV) |
| camera_color | true | simulate the D455 color stream |
| sensor_noise | true | D455 IMU noise |
| use_sitl | true | run ArduSub SITL |
| use_bridge | true | run ros_gz_bridge |
| use_tf | true | publish D455 static tf |
| use_mavproxy | false | run MAVProxy between SITL and MAVROS |
| use_map | false | open MAVProxy map |
| use_console | false | open MAVProxy console |

</div>

### D455

`templates/d455.xacro` follows the realsense-ros layout of a real D455: `camera_link` on infra1, infra2 at -95 mm, color at -59 mm, IMU at its datasheet offset, all published by `d455_tf.launch.xml`. `camera_pose` places `camera_link`, so it is the same transform as a real `base_link -> camera_link` calibration. Streams match `rov_vision/rs_cam.launch.py`: infra1/infra2 848x480 at 30 Hz, color on, depth off, IMU 200 Hz on `/camera/imu`.

- `imu_converter` turns the raw gazebo IMU (`camera/imu_raw`) into `camera/imu` with covariance.
- `depth_converter` (only with `camera_depth:=true`) turns gazebo float depth into 16UC1 millimetres with stereo noise and texture holes, like the real depth stream.
- The camera has no collision and no gravity: it sits inside the housing, whose mass and buoyancy are part of `base_link`.

### AprilTag

`use_apriltag:=true` spawns a tag36h11 tag (`tag_id`, `tag_size` = black border edge like the `size` of `apriltag_ros`, default 0.2065 m as in `rov_vision/config/apriltag.yaml`). `scripts/apriltag_sdf.py` builds it from black boxes on a white board, so there is no texture to flip or blur. The pose is in `spawn_apriltag.yaml`; by default it is 2 m in front of the ROV at 1 m depth, facing it.

The tag floats with gravity off and follows a twist in its own frame (x along its normal):

```bash
ros2 launch rov_bringup rov.launch.xml use_sim:=true use_apriltag:=true tag_id:=0
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/apriltag/cmd_vel
```

The ground truth pose and velocity of the tag are on `/apriltag/odom` (world frame), to compare with `/apriltag/corners` and the velocity estimate.

### vehicle.launch.xml

Everything for one ROV: spawns it, starts its bridge and tf inside `namespace`, and starts its SITL. Takes the same vehicle arguments as `rov_sim.launch.xml`.

Ports follow the instance, the same scheme as `sim_vehicle.py --count`: Gazebo JSON `9002 + 10 * instance`, SITL MAVLink `5760 + 10 * instance` (UDP), MAVProxy out `14550 + 10 * instance`. The system id defaults to `instance + 1`, like `--auto-sysid`. Each SITL instance keeps its eeprom and logs in `~/.ros/rov_sim/sitl_<instance>`.

By default SITL runs with `--no-mavproxy --udp`: it sends MAVLink straight to `udp://:5760 + 10 * instance@`, where MAVROS listens, so it does not matter which one starts first. Reach QGC through the MAVROS `gcs_url`. Set `use_mavproxy:=true` for the MAVProxy map or console; MAVROS then listens on `udp://:14550 + 10 * instance@`.

Do not use `--location`/`--auto-offset-line` to spread the ROVs: SITL takes its position from Gazebo relative to home, so place them with the spawn file instead.

With an empty `namespace` the topics and frames are the same as on the real ROV (`/camera/...`, `base_link`, `camera_link`). With `namespace:=rov_1` they become `/rov_1/camera/...`, `rov_1/base_link`, and the gz topics `/rov_1/camera/...`.

### Several ROVs

Include `world.launch.xml` once and `vehicle.launch.xml` once per ROV, each with its own `name`, `namespace` and `instance`, and add a `/**/spawn_<name>` section per ROV to the spawn file:

```xml
<include file="$(find-pkg-share rov_sim)/launch/world.launch.xml"/>
<group>
  <include file="$(find-pkg-share rov_sim)/launch/vehicle.launch.xml">
    <arg name="name" value="udin_1"/>
    <arg name="namespace" value="rov_1"/>
    <arg name="instance" value="0"/>
  </include>
</group>
<group>
  <include file="$(find-pkg-share rov_sim)/launch/vehicle.launch.xml">
    <arg name="name" value="udin_2"/>
    <arg name="namespace" value="rov_2"/>
    <arg name="instance" value="1"/>
  </include>
</group>
```

Keep each include in its own `<group>`: an `<include>` does not scope launch arguments, so without the group the second ROV inherits the first one's `sysid` and `sitl_dir` defaults.

`rov_mavros` is not namespaced yet, so only one ROV can be connected to MAVROS at a time.

### Other launches

- `world.launch.xml`: `world`. Starts gz sim and the `/clock` bridge.
- `spawn_vehicle.launch.xml`: `world`, `name`, `namespace`, `instance`, `camera_pose`, `param_dir`, `spawn_file`, `template_file`.
- `sitl.launch.xml`: `param_dir`, `sitl_param_file`, `instance`, `sysid`, `sitl_dir`, `use_mavproxy`, `use_map`, `use_console`.
- `d455_tf.launch.xml`: `frame_prefix`, `camera_pose`.
