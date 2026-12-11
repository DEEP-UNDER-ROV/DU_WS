# 4-Level Underwater ROV Pilot Training Environment Design

**Date:** 2026-12-11
**Workspace:** `/home/rusdy/DU_WS` (`rov_sim`, `rov_bringup`)
**Status:** Draft for approval

---

## 1. Intent & Why

Build a progressive, 4-level underwater pilot-training simulation in Gazebo Harmonic + ArduSub SITL inside `DU_WS`, complete with lightweight FPV video streaming + scoring HUD forwarded to QGroundControl (QGC), automated pilot grading, hybrid seabed sediment plumes, optional Beer-Lambert depth fog, and live water current — engineered to be self-contained and commit-safe so any teammate on their own Ubuntu 24.04 + ROS 2 Jazzy machine can build and run it without manual downloads or hardware-specific tuning.

Existing `shipwreck.world` and `bluerov2_underwater.world` only provide a flat seafloor (or an unscaled remote Fuel wreck 420 m from spawn), full daylight, zero water current, no ROV headlights, and an expensive 4-stream D455 camera setup (`848×480 @ 30 Hz` RGB + Depth + PointCloud2 + dual IR) that saturates integrated GPUs. Pilots training manually need realistic subsea constraints and immediate objective feedback without tanking Gazebo's real-time factor (RTF).

---

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
* **4 progressive training levels (L1–L4) + 2 world scales (`scale:=mini|big`)** with sensible per-level defaults and launch-argument overrides (`level`, `scale`, `visibility`, `current_speed`, `current_dir`, `current_gust`, `use_tether`, `tether_links`, `tether_mode`, `tether_length`, `tether_seg_len`, `sediment_plume`, `sediment_mode`, `depth_fog`, `hud_overlay`, `grading`, `qgc_video_port`, `gui_mode`).
* **Lightweight FPV ROV (`udin_rov_pilot`)**: Identical ArduSub dynamics, thrusters, IMU, downward rangefinder, and hydrodynamics as `udin_rov`, replacing the 4-stream D455 with a single `640×360 @ 20 Hz` nose camera + dual front LED spotlights + contact & odometry sensors.
* **QGC Video Forwarding + Live Scoring HUD (`fpv_video_bridge.py`)**: Streams H.264 RTP over UDP (`127.0.0.1:5600` by default) via `gz.transport13` + GStreamer (`x264enc`), burning a toggleable live HUD (`hud_overlay:=true` default) onto the video feed alongside terminal scorecard + QGC `STATUSTEXT` alerts.
* **Automated Pilot Grading & Pass/Fail Telemetry (`pilot_grader.py`)**: Tracks mission timer, debounced collisions (rock/hull/seabed), sequential gates & subsea cable cross-track error (L1/L4), 360° shipwreck orbit coverage & aim (L2–L4), and tether winding/snags (L3–L4); computes a 0–100 score + letter grade (`A`/`B`/`C`/`FAIL`), publishes ROS 2 `/training/status` + QGC `STATUSTEXT`, and saves JSON/CSV run reports.
* **Dual Fiber-Optic Cable Mechanics**:
  1. Static high-visibility **subsea fiber-optic cable** routed along the seabed for tracking/navigation drills.
  2. **Live physical tether** attached to the rear of `udin_rov_pilot` for snag avoidance and unwind/backtrack tether management.
* **Hybrid Sediment Plume & Opt-In Beer-Lambert Depth Fog**:
  * **Hybrid sediment plume** (`sediment_plume`, default `false` in L1, `true` in L2–L4; `sediment_mode:=hybrid|3d|2d`): strictly capped 3D `gz-sim-particle-emitter-system` beneath the ROV plus a lightweight 2D muddy camera brownout blend triggered when low over the seabed or on bottom impact.
  * **Opt-in Beer-Lambert depth fog** (`depth_fog:=false` default): when enabled, switches the nose sensor to RGB+Depth (`rgbd_camera`, no PointCloud2) and applies vectorized exponential underwater attenuation; when disabled (default), uses zero-cost dark-water ambient + spotlight falloff + camera far-clip.
* **Team & Git Portability**: Zero hardcoded user paths, zero 295 MB Fuel downloads/binaries committed to git, universal software `x264enc` default (no AMD/NVIDIA/Intel GPU encoder lock-in), declared dependencies in `setup.sh` and `package.xml`, and standard `ros2 launch` entrypoints.

### Non-Goals
* Modifying existing `udin_rov`, `d455`, `shipwreck.world`, or `bluerov2_underwater.world`.
* Simulating a 100+ m surface-to-seabed umbilical (DART multi-link stability requires a localized ~30–35 m seabed-anchored tether).
* External leaderboard web dashboards or cloud telemetry sync.

### Anti-Goals
* Committing large binary meshes/textures (e.g. Fuel's 295 MB `OceanFloorShipwreck`) to git or requiring internet access at launch.
* Hardware-specific video encoders (`vaapih264enc`, `nvh264enc`) or machine-specific paths that break when teammates run on different GPUs/CPUs.
* Gazebo RTF dropping below `0.7` under default settings (`depth_fog:=false`, `sediment_mode:=hybrid`).
* Unstable/jittering tether links or tether forces pulling `udin_rov_pilot` out of trim while slack.
* Port conflicts between ArduSub SITL, MAVROS, `pilot_grader.py`, and QGC.

---

## 3. Verified Environment & Technical Constraints

* **OS / Middleware / Sim**: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`gz-sim8` 8.16.0, `ogre2` render engine, DART physics).
* **Available Plugins & Bindings**:
  * `install/ardupilot_gazebo/lib/ardupilot_gazebo/` has `libArduPilotPlugin.so` and `libGstCameraPlugin.so`.
  * `gz-sim8` provides `gz-sim-hydrodynamics-system` (`/ocean_current`), `gz-sim-contact-system`, `gz-sim-odometry-publisher-system`, and `gz-sim-particle-emitter-system`.
  * Python `gz.transport13`, `gz.msgs10`, `cv2`, `numpy`, PyGObject `Gst`, and `pymavlink` are available in system Python 3.12 (`x264enc`, `rtph264pay`, `udpsink`, `videoconvert`, `appsrc` all verified installed).
* **Gazebo `ogre2` Fog Constraint**: `gz-rendering8` (`ogre2`) does **not** implement SDF `<scene><fog>`. Default underwater visibility uses `<scene><ambient>` + `<background>`, directional `<sun>` intensity, ROV spotlight falloff, and camera `<clip><far>`, with Beer-Lambert depth-shader fog available as an opt-in (`depth_fog:=true`).
* **Portability Constraint on `OceanFloorShipwreck`**: Fuel's `OceanFloorShipwreck` is 295 MB (`153 MB` DAE + `142 MB` textures) and ~600 m unscaled. Committing 295 MB to git would bloat the repo for teammates, while relying on Fuel fails offline. Therefore, training worlds use a lightweight, self-contained procedural/local sunken trawler hull model (`models/training/sunken_ship/`, `< 1 MB` total) scaled dynamically to `~10 × 3.2 m` (`scale:=mini`, default) or `~18 × 5.5 m` (`scale:=big`) and committed cleanly in `rov_sim`.
* **Baseline Hardware Reference**: Tested target includes laptops on AMD Ryzen 7 PRO 6850U + Radeon 680M iGPU (shared memory bandwidth), so defaults keep GPU passes minimal (`640×360 @ 20 Hz`, single RGB stream, capped ≤100 3D silt sprites, `depth_fog:=false`).

---

## 4. Approaches Considered

| Approach | Summary | Tradeoffs | Decision |
|---|---|---|---|
| **1. `udin_rov_pilot` + Python `fpv_video_bridge`/`pilot_grader` + World Generator** | Dedicated `udin_rov_pilot` (`640×360 @ 20 Hz`), `gz.transport13` bridge for QGC H.264 stream + burned-in HUD + optional depth fog + 2D brownout, `pilot_grader` for scoring/JSON/STATUSTEXT, runtime `/tmp` world generator for L1–L4, local lightweight `sunken_ship`. | Slightly more Python plumbing in `rov_sim` (`fpv_video_bridge`, `pilot_grader`, `ocean_current_pub`, `generate_training_world`), but keeps GPU/CPU lean, works with `use_mavros:=false` or `true`, and is 100% git-portable. | **Picked** |
| **2. Pure Gazebo Chase-Cam (`CameraTracking`)** | Zero onboard camera sensors; use Gazebo's 3D viewport locked behind ROV. | Lowest GPU load, but cannot track nose pitch/roll/yaw, cannot stream to QGC, and cannot render a burned-in FPV HUD or 2D brownout. | Rejected |
| **3. Always-On RGBD + Depth Shader Fog** | Always run `rgbd_camera` + Beer-Lambert attenuation on every frame. | Smooth realistic haze, but adds an extra depth render pass (~15–25% GPU time on iGPUs) even for beginners. Kept as opt-in `depth_fog:=true`. | Rejected as default; **included as opt-in** |

---

## 5. Detailed Design

### 5.1 Four-Level Training Curriculum, Scales & Per-Level Defaults

All levels share a localized `100×100 m` textured seabed (reusing `sand_heightmap` or local seabed mesh at `z = -17 m`) with water surface at `z = 0 m`, ROV spawning submerged at `(0, 0, -15.5)` facing `+X`.

Two world-scale presets (`scale:=mini|big`, default `mini`) keep the DART physics budget (`tether_links:=30` default) identical across laptops and desktops:
* **`scale:=mini` (default):** `sunken_ship` scaled to `~10 × 3.2 m`; L1/L4 rock corridor gaps `1.8–4.0 m`; L3/L4 rock-ring channels `2.5–3.5 m`; L3 tether `30 m`, L4 arena span `~30 m` (tether `32 m`, `clump_weight` at `x=-2`), `tether_mode` defaults to `uniform`.
* **`scale:=big`:** `sunken_ship` scaled to `~18 × 5.5 m`; wider L1/L4 rock corridor gaps `3.0–5.0 m` and L3/L4 rock-ring channels `3.5–5.0 m` so longer capsule segments cannot wedge; L3 tether `45 m`, L4 arena span `~50 m` (tether `55 m`, `clump_weight` at `x=-2`), `tether_mode` defaults to `graded` (shorter `~0.8–1.0 m` links near the ROV tail, longer `~2.0–2.5 m` links near `clump_weight`).

| Level | Name | Course Layout & Skill Focus | `visibility` | `current_speed` | `current_dir` | `use_tether` | `sediment_plume` | `par_time_s` / `max_time_s` (`mini` / `big`) |
|---|---|---|---|---|---|---|---|---|
| **1** | `rocks` | **Rock Corridor + Subsea Cable**: 4 ordered gates through narrowing rock walls/arches (`4.0→2.0 m` on `mini`, `5.0→3.0 m` on `big`) + bright yellow/orange static subsea fiber-optic cable along the centerline. | `clear` (far `25 m`) | `0.0` m/s | `90°` (+Y) | `false` | `false` | `120/240 s` (`150/300 s`) |
| **2** | `wreck` | **Open Shipwreck Orbit**: Local `sunken_ship` (`~10 m` `mini` / `~18 m` `big`) + 4 hull inspection markers (bow, starboard, stern, port). Teaches yaw-strafe orbiting & cross-current station-keeping. | `murky` (far `12 m`) | `0.20` m/s | `90°` (+Y) | `false` | `true` | `150/300 s` (`180/360 s`) |
| **3** | `wreck_rocks` | **Rock-Ringed Shipwreck + Live Tether**: `sunken_ship` ringed by 8–10 rock clusters + live physical tether from a seabed `clump_weight` (`~8 m` `mini` / `~12 m` `big` off the hull). Finishes at the wreck once all 8 orbit sectors are visited and `|net_turns| <= 0.6`. | `murky` (far `12 m`) | `0.25` m/s | `90°` (+Y) | `true` | `true` | `180/360 s` (`220/420 s`) |
| **4** | `mission` | **End-to-End Mission**: Launch `clump_weight` (`x=-2, y=0`) → transit tight rock gates along subsea cable → orbit rock-ringed `sunken_ship` → unwind & return to start zone (`x <= 1.5 m`). | `heavy` (far `7 m` `mini` / `10 m` `big`) | `0.35` m/s (`gust=true`) | `90°` (+Y) | `true` | `true` | `240/450 s` (`300/540 s`) |

Any non-empty launch argument overrides its level/scale default (`""` selects the preset default).

### 5.2 ROV Model (`udin_rov_pilot`)

* **Location**: `src/rov_supri/rov_sim/models/udin_rov_pilot/` (`model.config`, `model.sdf`).
* **Dynamics Parity**: Exact copy of `udin_rov/model.sdf` mass (`18.485 kg`), inertia, `udin.glb` mesh, collision box (`0.5 × 0.4 × 0.09017 m`), 6 thrusters, `imu_sensor`, downward `rangefinder` (`gpu_lidar` on `/rangefinder`), `gz-sim-hydrodynamics-system`, and `ArduPilotPlugin` (`9002`/`9003`). `udin_rov` and `d455` stay untouched.
* **Nose FPV Sensor**: Mounted at `(0.30, 0, 0)` on `base_link`, `640×360 @ 20 Hz`, `horizontal_fov=1.5184`, `R8G8B8`, topic `/fpv/image`, `<clip><near>0.15</near><far>...</far></clip>`.
  * When `depth_fog:=false` (default): `type="camera"` (RGB only, zero depth render cost).
  * When `depth_fog:=true`: world generator emits `type="rgbd_camera"` publishing `/fpv/image` + `/fpv/depth_image` (`depth_camera` far-clip matched to preset; no PointCloud2, no IR).
* **Dual Forward LED Spotlights**: Two `<light type="spot">` on `base_link` at `(0.26, ±0.14, -0.02)` pointing forward (`1 0 -0.08`), warm-white (`1.0 0.96 0.9`), `<range>18</range>`, inner/outer cone `0.55 / 1.05 rad`, quadratic attenuation.
* **Grading & Plume Plugins on `udin_rov_pilot`**:
  * `contact` sensor (`<sensor name="hull_contact" type="contact">` on `base_link` collision) + `<plugin filename="gz-sim-contact-system">` publishing collision events on `/pilot_rov/contacts`.
  * `gz-sim-odometry-publisher-system` publishing ROV 6-DOF pose/velocity on `/pilot_rov/odom` (topic-remapped cleanly).
  * Downward-angled `gz-sim-particle-emitter-system` (`silt_emitter`) mounted under `base_link` at `(0, 0, -0.10)` controllable via Gazebo transport topic `/pilot_rov/silt_emitter/cmd` (only instantiated when `sediment_plume=true` and `sediment_mode` is `hybrid` or `3d`).

### 5.3 Unified FPV Video, HUD, Depth Fog & 2D Brownout Pipeline (`fpv_video_bridge.py`)

* **Script**: `src/rov_supri/rov_sim/scripts/fpv_video_bridge.py`.
* **Transport**: Subscribes directly to Gazebo `/fpv/image` (and `/fpv/depth_image` if `depth_fog:=true`) plus `/training/status_json` (latest grader + silt state) via `gz.transport13` — avoiding ROS image-bridge serialization overhead.
* **Per-Frame Processing Pipeline**:
  1. **Beer-Lambert Depth Fog (`depth_fog:=true`)**: Using latest synchronized depth frame `d` (clamped/inpainted for invalid far returns), applies vectorized NumPy attenuation:
     $$I_{\text{out}, c} = I_{\text{rgb}, c} \cdot e^{-\beta_c d} + B_c \cdot (1 - e^{-\beta_c d})$$
     with realistic underwater spectral coefficients ($\beta_R > \beta_G > \beta_B$ so reds fade faster than blue-green) scaled per `visibility` preset (`clear`/`murky`/`heavy`).
  2. **2D Sediment Brownout (`sediment_plume=true` and `sediment_mode` in `hybrid|2d`)**: Reads `silt_level` (`0.0–1.0`) from `/training/status_json`; when `silt_level > 0.02`, blends a warm sandy-brown haze `(110, 95, 65)` + light box-blur proportional to `silt_level` so bottom impacts realistically obscure the camera for `6–10 s` before settling.
  3. **Scoring HUD Overlay (`hud_overlay:=true`)**: Crisp OpenCV HUD in margins so center FPV stays unobstructed:
     * Top-left: `LVL <N> (<name>)` | `TIME mm:ss / par` | `SCORE <0-100>` | `HITS <n>/5`.
     * Top-right: Current vector (`spd @ dir`) + visibility mode + active warnings (`TETHER WRAP`, `SNAG!`, `SILT`, `FOG`).
     * Bottom bar: Level objective progress (e.g. `GATE 2/4 | CABLE ERR 0.4m` or `ORBIT 225° | DIST 3.1m | TURNS +0.2`).
     * Center-top banner on completion/fail: `PASS — GRADE A (94)` or `FAIL — COLLISION LIMIT`.
  4. **Bypass Path**: If `hud_overlay=false`, `depth_fog=false`, and 2D brownout is inactive, frames pass directly to GStreamer without OpenCV copy/draw.
* **QGC Output**: Encodes via `appsrc ! videoconvert ! x264enc tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=20 ! video/x-h264,profile=baseline ! rtph264pay pt=96 config-interval=1 ! udpsink host=127.0.0.1 port=<qgc_video_port> sync=false`. Uses universal software `x264enc` (not `vaapih264enc`) so every teammate's laptop/VM works identically.

### 5.4 Hybrid Sediment Plume

* Driven by `pilot_grader.py` (or a dedicated helper inside it) using `/rangefinder` altitude `h` above seabed (cross-checked with `z - (-17.0)`) and seabed contact events:
  * **Triggering**:
    * Proximity stirring: when `h < 1.3 m` and ROV horizontal/vertical speed `> 0.15 m/s`, `silt_level` ramps up proportional to `(1.3 - h) * speed`.
    * Seabed impact: contact with `seafloor`/`sand_heightmap` spikes `silt_level` to `1.0`.
    * Decay: exponentially decays (`tau ≈ 3.5 s`, full clear in `~7–10 s`) when hovering higher than `1.3 m`.
  * **3D Emitter (`sediment_mode` = `hybrid` or `3d`)**: Publishes `gz.msgs.ParticleEmitter` `emitting=true` when `silt_level > 0.1` and `emitting=false` otherwise. Strictly capped at `rate=20/s`, `lifetime=5.0 s` (`≤ 100` active sprites total) with muddy-tan material so iGPU fill-rate impact is `0%` above `1.3 m` and light when triggered.
  * **2D Brownout (`sediment_mode` = `hybrid` or `2d`)**: Controlled by `silt_level` scaled specifically for close-bottom disturbance (`h < 0.8 m` or bottom impact) inside `fpv_video_bridge.py`.

### 5.5 Automated Pilot Grading & Pass/Fail Telemetry (`pilot_grader.py`)

* **Script**: `src/rov_supri/rov_sim/scripts/pilot_grader.py`.
* **Inputs (`gz.transport13`)**: `/pilot_rov/odom`, `/pilot_rov/contacts`, `/rangefinder`, plus the generated level metadata JSON (`/tmp/rov_train_l<N>_meta.json` containing gate boxes, cable polyline, wreck center, tether anchor & length, par/max times).
* **Tracked Metrics**:
  * **State Machine**: `READY` (at spawn) → `ACTIVE` (when distance from spawn `> 0.5 m` or time `> 5 s` with thruster movement) → `PASSED` or `FAILED`.
  * **Collisions**: Debounced (`1.5 s` cooldown per collider category) count of impacts against rocks, `sunken_ship`, and `seafloor`. Auto-fail if total hits `> 5` (configurable `max_hits:=5` in meta).
  * **Gates & Subsea Cable (L1, L4)**: Sequential crossing of ordered 3D gate planes (`3.0–4.5 m` wide) + running RMS lateral error from ROV XY to the subsea cable polyline while transiting the corridor.
  * **Shipwreck Orbit (L2, L3, L4)**: Tracks 8 × 45° azimuth sectors around `sunken_ship` center while stand-off distance from the **2D hull bounding box / surface** (`sunken_ship_obb` in `_meta.json`) is within **`1.5–6.0 m`** (works cleanly on both `mini` and `big` hulls at all azimuths without falling inside the bow/stern). Completion requires all 8 sectors visited (`360°`). Records mean yaw alignment toward wreck center (camera-on-target %) and time out of distance band.
  * **Tether Management & Completion Rules (L3, L4)**: Integrates signed angular displacement around **`sunken_ship` center** to track `net_turns`:
    * Warns when `|net_turns| > 1.0` (`TETHER WRAP`).
    * **L3 (`wreck_rocks`) completion**: finishes **at the wreck** once all 8 orbit sectors are visited **and** `|net_turns| <= 0.6`. If the 8th sector is reached while `|net_turns| > 0.6`, the run stays `ACTIVE` and the HUD displays `UNWIND TETHER` until `|net_turns| <= 0.6`.
    * **L4 (`mission`) completion**: requires clearing all approach gates → visiting all 8 orbit sectors → returning to the start/`clump_weight` zone. While `|net_turns| > 0.6` after completing the 8th sector, the HUD displays `UNWIND TETHER`; if the pilot returns to the start zone without unwinding (`|net_turns| > 0.6`), the run finishes with the `-10` tether-wrap penalty rather than soft-locking.
    * Detects hard snag/max-stretch stall (`distance(clump_weight, rov) > 0.94 * tether_length` and ROV speed `< 0.10 m/s` continuously for `> 8 s` warning, `> 20 s` auto-fail).
* **Scoring Formula (0–100)**:
  * Starts at `100`.
  * `-10` per collision (`> 5` collisions → instant `FAIL`).
  * `-5` per `1.0 m` excess mean cable cross-track error above `0.8 m` (L1/L4, capped `-15`).
  * `-10` if final `|net_turns| > 0.6` (L3/L4).
  * `-0.25` per second over `par_time_s` (capped `-20`; exceeding `max_time_s` → instant `FAIL`).
  * Grades: `A` (`>= 90`), `B` (`>= 75`), `C` (`>= 60`), `FAIL` (`< 60` or instant-fail trigger).
* **Telemetry Outputs**:
  1. **Gazebo topic `/training/status_json`** (`gz.msgs.StringMsg` at `10 Hz`) consumed by `fpv_video_bridge.py` for the HUD and 2D brownout (works whether `use_mavros` is `true` or `false`).
  2. **MAVLink `STATUSTEXT` to QGC** via `pymavlink` UDP output (targeted to QGC port `14550` / GCS channel with `source_system=1, source_component=191` companion ID so it never collides with SITL `5760` or MAVROS): announces `READY`, gate clears, collisions, tether wrap warnings, and final `PASS/FAIL` grade.
  3. **Live terminal scorecard**: throttled (`1 Hz`) clean status line / summary table in stdout (and final summary on exit).
  4. **ROS 2 topic `/training/status`** (`std_msgs/msg/String` JSON, published optionally via `rclpy` when `ros2` environment is sourced).
  5. **Persistent Run Reports**: Saved at run end (or `Ctrl+C` after becoming `ACTIVE`) to `<log_dir>/run_<YYYYMMDD_HHMMSS>_l<N>.json` and appended to `<log_dir>/summary.csv` (`log_dir` defaults to `~/.ros/pilot_training_runs`, auto-created).

### 5.6 Assets, World Generator & Tether (`generate_training_world.py`)

* **Committed Static Assets (`src/rov_supri/rov_sim/models/training/`)** — all lightweight (`< 1–2 MB` total across entire folder), offline-safe, zero Fuel URLs:
  * `rock_small`, `rock_medium`, `rock_large`, `rock_arch`: Procedural closed low-poly `.obj` meshes + matching collision geometry + embedded/local PBR/diffuse rock material.
  * `sunken_ship`: Lightweight trawler hull `.obj`/`.sdf` (base `10 × 3.2 m` geometry: keel, raked bow, cargo deck, wheelhouse cabin, mast, weathered steel/algae material) with primitive multi-box/hull collision for accurate hull bounce/snag physics, scaled uniformly by the generator (`1.0×` for `mini` ~10 m, `1.8×` for `big` ~18 m).
  * `clump_weight`: `1.0 × 1.0 × 0.5 m` concrete/steel anchor block with yellow mooring ring.
  * `inspection_marker`: High-contrast orange/white floating marker post (`z` anchored to seabed) marking hull quadrants in L2–L4.
* **Subsea Fiber-Optic Cable**: Generated into `/tmp/rov_train_l<N>.world` (or temp model) as a static bright yellow-orange (`0.95 0.65 0.05`) multi-segment cylinder+sphere chain along level-specific seabed waypoints (`z ≈ -16.95 m`).
* **Live Physical Tether (Hardware-Budget Parameterized)**: Generated when `use_tether=true` from `clump_weight` top eye to `udin_rov_pilot::base_link` rear attachment (`(-0.28, 0, 0)`):
  * **Tuning knobs**:
    * `tether_links` (default `30`): Primary DART physics budget knob — weaker laptops can set `20`, stronger machines `45` (clamped/warned above `60`).
    * `tether_length` (default `""` → `30/32 m` on `mini`, `45/55 m` on `big`).
    * `tether_mode` (default `""` → `uniform` on `mini`, `graded` on `big`; overrides: `uniform`|`graded`). In `uniform`, all `tether_links` segments have length `tether_length / tether_links`. In `graded`, `tether_links` segments sum to `tether_length` with shorter segments nearest the ROV tail (`~0.8–1.0 m`) for smooth wrapping and low tail swing inertia, tapering smoothly to longer segments (`~2.0–2.5 m`) near `clump_weight`.
    * `tether_seg_len` (default `""` → auto from `tether_links`). If explicitly set (in meters), overrides `tether_mode` to `uniform` with `N = clamp(round(tether_length / tether_seg_len), 8, 60)` links.
  * **Link properties**: Capsule links (`radius=0.012 m`, per-link length `L_i`, mass `0.04 * L_i kg`, `<gravity>false</gravity>`, linear/angular velocity damping `0.8` / `0.5`).
  * `universal` joints with light damping (`0.05`) between consecutive links; `<self_collide>false</self_collide>`, and link 0 / link N positioned outside ROV/clump collision boxes so initial spawn has zero interpenetration impulse.
* **Generator (`generate_training_world.py`)**: Deterministic per-level layout builder outputting `/tmp/rov_train_l<N>.world`, `/tmp/rov_train_l<N>_meta.json`, and parameterized `/tmp/udin_rov_pilot/model.sdf` (injecting visibility far-clip, `depth_fog` sensor type, and `sediment_plume` emitter toggle) in `< 0.1 s` before `gz sim` starts.

### 5.7 Water Current Publisher, GUI Config, Launch & Port Allocation

* **Current Publisher (`ocean_current_pub.py`)**: Publishes `gz.msgs.Vector3d` to `/ocean_current` at `1 Hz` (`vx = speed * cos(rad(dir))`, `vy = speed * sin(rad(dir))`, optional `±15%` slow sinusoidal gust when `current_gust=true`). Also bakes `<default_current>` into `udin_rov_pilot`'s hydrodynamics plugin so current applies from frame 0.
* **Gazebo GUI (`src/rov_supri/rov_sim/config/pilot_gui.config`)**: 3D scene with `CameraTracking` on `udin_rov_pilot` + docked `ImageDisplay` on `/fpv/image`.
  * `gui_mode:=fpv_chase` (default): `gz sim` with `pilot_gui.config`.
  * `gui_mode:=chase`: `gz sim` default 3D viewport (no docked `ImageDisplay`).
  * `gui_mode:=headless`: `gz sim -s -r` (zero Gazebo GUI overhead; fly purely via QGC).
* **MAVLink Port Routing (Zero Conflict)**:
  * `use_mavros:=false` (default): `sim_vehicle.py` runs with `--out=udp:127.0.0.1:14550` → QGC connects directly on UDP `14550`. `pilot_grader.py` sends `STATUSTEXT` to `udpout:127.0.0.1:14550` with `source_system=1, source_component=191`.
  * `use_mavros:=true`: `sim_vehicle.py` outputs `--out=udp:127.0.0.1:14550` (for MAVROS `sim_url`) and `--out=udp:127.0.0.1:14551` (or MAVROS `gcs_url` forwards to `127.0.0.1:19555`, with `pilot_grader.py` targeting QGC's GCS port `14550` or `19555` via `qgc_mavlink_port` arg). Specifically: let `pilot_training.launch.xml` accept `qgc_mavlink_port` (default `14550` when `use_mavros:=false`, `19555` when `use_mavros:=true` — matching `mavros.yaml` `gcs_url: udp://@127.0.0.1:19555`) so `STATUSTEXT` always reaches QGC cleanly without colliding with MAVROS!
* **Launch Files & Dependencies**:
  * `src/rov_supri/rov_sim/launch/pilot_training.launch.xml` + thin wrapper `src/rov_bringup/launch/pilot_training.launch.xml`, exposing `level`, `scale` (`mini`|`big`, default `mini`), `visibility`, `current_speed`, `current_dir`, `current_gust`, `use_tether`, `tether_links` (`30`), `tether_mode`, `tether_length`, `tether_seg_len`, `sediment_plume`, `sediment_mode` (`hybrid`), `depth_fog` (`false`), `hud_overlay` (`true`), `grading` (`true`), `qgc_video_port` (`5600`), `qgc_mavlink_port`, `gui_mode` (`fpv_chase`), `use_gz`, `use_sitl`, `use_mavros`, `log_dir`.
  * Add missing runtime dependencies (`gstreamer1.0-plugins-good`, `gstreamer1.0-plugins-ugly`, `python3-gi`, `gir1.2-gstreamer-1.0`, `python3-opencv`, `python3-numpy`, `python3-pymavlink`) to `setup.sh` / `rov_sim/package.xml` so any teammate running `./setup.sh` + `colcon build` gets everything cleanly.
  * Optional split shell helpers (`du_train_gz`, `du_train_sitl`) documented for dotfiles (`aliases.sh`), while `ros2 launch rov_bringup pilot_training.launch.xml ...` works standalone for everyone.

---

## 6. Calls Made & What's Left to the Builder

### Calls Made (for user confirmation)
1. **Replaced 295 MB Fuel `OceanFloorShipwreck` with a lightweight local `sunken_ship` model (`< 1 MB`)** in `models/training/sunken_ship/` (`~10 m` in `scale:=mini` default, `~18 m` in `scale:=big`) so the repo stays fast to clone and works 100% offline for every teammate. (`shipwreck.world` remains untouched.)
2. **Hardware-budget tether parameterization (`tether_links:=30` default)**: keeps DART physics load predictable across machines, defaulting to `uniform` on `mini` and `graded` (shorter links near ROV tail, longer near clump weight) on `big`, with `tether_seg_len` and `tether_length` overrides.
3. **Hull-surface stand-off (`1.5–6.0 m` from 2D hull OBB) & `net_turns` around `sunken_ship` center**: keeps orbit grading valid at bow/stern on both scales; L3 passes at the wreck once unwound (`|net_turns| <= 0.6`), while L4 returns to start (`-10` penalty if not unwound).
4. **Universal software `x264enc` (`tune=zerolatency speed-preset=ultrafast`) in `fpv_video_bridge.py`** instead of `vaapih264enc`, ensuring identical zero-config QGC video streaming across AMD, Intel, NVIDIA, and VM teammate setups.
5. **Defaults tuned for smooth baseline performance on integrated GPUs**: `scale:=mini`, `hud_overlay:=true`, `depth_fog:=false`, `sediment_mode:=hybrid`, `sediment_plume` = `false` in L1 / `true` in L2–L4, `use_mavros:=false` (direct SITL→QGC on UDP `14550`, `qgc_video_port:=5600`).
6. **Scoring & fail thresholds**: starts at `100`, `-10` per debounced collision (`> 5` hits = instant fail), `A >= 90`, `B >= 75`, `C >= 60`, `< 60` = `FAIL`, saved to `~/.ros/pilot_training_runs/`.
7. **`pilot_grader.py` sends MAVLink `STATUSTEXT` directly via `pymavlink`** (component ID `191`) to QGC's GCS port (`14550` when `use_mavros:=false`, `19555` when `use_mavros:=true`) and shares HUD JSON over Gazebo `/training/status_json` so grading + HUD work identically with or without MAVROS.

### Left to the Builder
* Procedural `.obj` mesh generator / assets for `rock_small`, `rock_medium`, `rock_large`, `rock_arch`, `sunken_ship`, `clump_weight`, and `inspection_marker`.
* Exact gate coordinates, cable spline waypoints, and rock ring coordinates per level within the specified gap/clearance widths.
* Live Gazebo Harmonic tuning of tether capsule mass/inertia/joint-damping (`RTF >= 0.7`, zero spawn impulse), spotlight attenuation, and Beer-Lambert $\beta_c$ / 2D brownout alpha curves.
* Verification of `gz-sim-contact-system` & `gz-sim-particle-emitter-system` message schemas against installed `gz.msgs10` Python bindings.
