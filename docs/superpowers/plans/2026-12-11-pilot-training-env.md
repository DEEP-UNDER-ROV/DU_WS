# 4-Level Underwater ROV Pilot Training Environment Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a git-portable, 4-level (`mini`/`big` scale) Gazebo Harmonic + ArduSub SITL underwater pilot-training environment in `DU_WS` with QGC H.264 FPV streaming, burned-in scoring HUD, automated pilot grading, hybrid sediment plumes, opt-in Beer-Lambert depth fog, hardware-budgeted live tether, and live water current.

**Architecture:** A pure-Python config/geometry package (`rov_sim_training`) drives a runtime world generator (`generate_training_world.py`) that composes lightweight local SDF/OBJ assets (`< 2 MB` committed) + parameterized `udin_rov_pilot` + hardware-budgeted `rov_tether` into `/tmp` before Gazebo starts. Alongside Gazebo Harmonic and ArduSub SITL, `pilot_grader.py`, `fpv_video_bridge.py`, and `ocean_current_pub.py` communicate over `gz.transport13` to compute mission grades/sediment/telemetry, apply optional Beer-Lambert fog + 2D brownout + OpenCV scoring HUD to `640×360 @ 20 Hz` frames, and stream RTP H.264 to QGC via software `x264enc`.

**Tech Stack:** ROS 2 Jazzy (`ament_cmake`, `ament_cmake_python`, `colcon`), Gazebo Harmonic (`gz-sim8` 8.16.0, `ogre2`, DART, `gz.transport13`, `gz.msgs10`), ArduSub SITL (`Ardusupri`), Python 3.12 (`pytest`, `numpy`, `cv2`, `gi`/GStreamer `x264enc`, `pymavlink`), XML launch files.

**Spec:** [docs/superpowers/specs/2026-12-11-pilot-training-env-design.md](file:///home/rusdy/DU_WS/docs/superpowers/specs/2026-12-11-pilot-training-env-design.md)

---

## Global Constraints

- **Platform & sim versions:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`gz-sim8`, `ogre2` renderer, DART physics); `GZ_CONFIG_PATH` must include `/usr/share/gz` (configured in `.envrc`).
- **Existing assets untouched:** Do NOT modify `udin_rov`, `d455`, `shipwreck.world`, or `bluerov2_underwater.world`.
- **Git & teammate portability:** Zero hardcoded `/home/<user>/...` paths in committed `DU_WS` files; zero `https://fuel.gazebosim.org` URLs in training assets; committed `models/training/` files must total `< 2 MB`.
- **Universal QGC video encoder:** Always default to software `x264enc` (`tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=20`, `profile=baseline`) → `rtph264pay pt=96 config-interval=1` → `udpsink host=127.0.0.1 port=<qgc_video_port>` (default `5600`); never default to GPU-vendor-specific encoders (`vaapih264enc`/`nvh264enc`).
- **Default launch values:** `level:=1`, `scale:=mini`, `tether_links:=30`, `hud_overlay:=true`, `depth_fog:=false`, `sediment_mode:=hybrid`, `sediment_plume` (`false` in L1 / `true` in L2–L4), `grading:=true`, `use_mavros:=false`, `gui_mode:=fpv_chase`, `qgc_video_port:=5600`, `qgc_mavlink_port` (`14550` when `use_mavros:=false`, `19555` when `use_mavros:=true`).
- **Performance budget:** Target `RTF >= 0.7` under default settings; 3D particle emitter strictly capped (`rate=20/s`, `lifetime=5.0 s`, ≤100 active sprites, OFF when altitude `> 1.3 m`).
- **Verified `gz.msgs10` schemas:** `contacts_pb2.Contacts` (`contact` → `contact_pb2.Contact`: `collision1`, `collision2`, `position`, `normal`, `depth`), `odometry_pb2.Odometry` (`pose`, `twist`), `image_pb2.Image` (`width`, `height`, `step`, `data`, `pixel_format_type`: `RGB_INT8`, `R_FLOAT32`), `particle_emitter_pb2.ParticleEmitter`, `laserscan_pb2.LaserScan` (`ranges`), `vector3d_pb2.Vector3d`, `stringmsg_pb2.StringMsg`.

## Review Focus

1. **Invalid or out-of-range launch overrides** (`level=5`, `scale=huge`, `tether_links=200`, negative `current_speed`, `tether_seg_len=0`) must raise a clear `ValueError` or clamp `tether_links` into `[8, 60]` with a warning rather than emitting broken SDF. *(Pinned in Task 1)*
2. **Hull-surface stand-off accuracy at bow and stern on both scales** — `1.5–6.0 m` measured from the 2D `sunken_ship` OBB must remain valid at all 8 azimuths (`±5 m` half-length on `mini`, `±9 m` on `big`) without ever placing the target band inside the hull. *(Pinned in Task 1)*
3. **Zero tether spawn interpenetration** — generated link `0` and link `N-1` capsules must start clear of `clump_weight` and `udin_rov_pilot::base_link` collision boxes at `t=0` so DART does not explode at spawn. *(Pinned in Task 3)*
4. **Angle wrap-around across `±π` & clean `Ctrl+C` report persistence** — `net_turns` integration across `-π/+π` must stay continuous without `±1.0` jumps, and interrupting an `ACTIVE` run must atomically write valid JSON and append `summary.csv`. *(Pinned in Task 4)*
5. **Non-finite depth pixels (`NaN`/`inf`) & missing status JSON in `fpv_video_bridge`** — `R_FLOAT32` far/sky returns must clamp cleanly to `far_clip` in Beer-Lambert fog without black/NaN corruption, and HUD rendering must succeed cleanly before `/training/status_json` arrives. *(Pinned in Task 5)*

---

## File Structure

| File | Responsibility | Status |
|---|---|---|
| `src/rov_supri/rov_sim/rov_sim_training/__init__.py` | Python package marker for shared training helpers | Create |
| `src/rov_supri/rov_sim/rov_sim_training/training_config.py` | Level/scale/visibility presets, override resolution, tether segment solver, 2D OBB & polyline geometry | Create |
| `src/rov_supri/rov_sim/rov_sim_training/grader_core.py` | Pure-Python grading state machine, collision debouncing, gates/cable/orbit/tether math, sediment trigger/decay, JSON/CSV report writer | Create |
| `src/rov_supri/rov_sim/rov_sim_training/video_effects.py` | Pure-Python Beer-Lambert depth fog, 2D brownout blend, OpenCV scoring HUD renderer | Create |
| `src/rov_supri/rov_sim/scripts/build_training_assets.py` | Offline procedural OBJ/SDF generator for `models/training/*` assets | Create |
| `src/rov_supri/rov_sim/models/training/{rock_small,rock_medium,rock_large,rock_arch,sunken_ship,clump_weight,inspection_marker}/` | Lightweight committed offline meshes, materials, and `model.sdf`/`model.config` (`< 2 MB` total) | Create |
| `src/rov_supri/rov_sim/models/udin_rov_pilot/{model.config,model.sdf.in}` | Pilot ROV SDF template (copied `udin_rov` dynamics + single FPV cam + dual spotlights + contact/odom/silt emitter) | Create |
| `src/rov_supri/rov_sim/scripts/generate_training_world.py` | Runtime world, subsea cable, live tether, parameterized `udin_rov_pilot`, and `_meta.json` generator into `/tmp` | Create |
| `src/rov_supri/rov_sim/scripts/pilot_gz_runner.py` | Synchronous wrapper: generates `/tmp/rov_train_l<N>_dir` atomically, sets `GZ_SIM_*`, then execs `gz sim` | Create |
| `src/rov_supri/rov_sim/scripts/pilot_grader.py` | `gz.transport13` runtime node driving `grader_core`, `/training/status_json`, `/pilot_rov/silt_emitter/cmd`, ROS `/training/status`, and QGC `STATUSTEXT` | Create |
| `src/rov_supri/rov_sim/scripts/fpv_video_bridge.py` | `gz.transport13` → `video_effects` → PyGObject GStreamer `x264enc` RTP UDP bridge | Create |
| `src/rov_supri/rov_sim/scripts/ocean_current_pub.py` | `gz.transport13` `/ocean_current` `Vector3d` publisher with optional slow gusting | Create |
| `src/rov_supri/rov_sim/config/pilot_gui.config` | Gazebo Harmonic GUI layout (`MinimalScene` + `CameraTracking` + docked `ImageDisplay` on `/fpv/image`) | Create |
| `src/rov_supri/rov_sim/launch/{pilot_training.launch.xml,pilot_sitl.launch.xml.in}` | Training launcher + SITL launcher with QGC MAVLink routing | Create |
| `src/rov_bringup/launch/pilot_training.launch.xml` | Top-level bringup wrapper mirroring `rov.launch.xml` conventions | Create |
| `src/rov_supri/rov_sim/{CMakeLists.txt,package.xml}` | Install `rov_sim_training`, executable scripts, `pilot_sitl.launch.xml`, and declare dependencies | Modify |
| `src/rov_supri/rov_sim/test/test_*.py` | `pytest` unit/integration test suite (5 test files) | Create |
| `setup.sh`, `README.md` | Add GStreamer/PyGObject/pymavlink/numpy/opencv deps and document `pilot_training.launch.xml` | Modify |
| `/home/rusdy/dotfiles/shell/aliases.sh` | Optional personal split helpers `du_train_gz` and `du_train_sitl` | Modify (Task 8) |

---

### Task 1: Core Config, Scales, Tether Solver & 2D Geometry

**Files:**
- Create: `src/rov_supri/rov_sim/rov_sim_training/__init__.py`
- Create: `src/rov_supri/rov_sim/rov_sim_training/training_config.py`
- Test: `src/rov_supri/rov_sim/test/test_training_config.py`

**Interfaces:**
- Consumes: none.
- Produces:
  - `TrainingConfig` dataclass (`level`, `level_name`, `scale`, `visibility`, `far_clip`, `ambient`, `background`, `sun_intensity`, `current_speed`, `current_dir`, `current_gust`, `use_tether`, `tether_links`, `tether_mode`, `tether_length`, `tether_segments: list[float]`, `sediment_plume`, `sediment_mode`, `depth_fog`, `hud_overlay`, `grading`, `qgc_video_port`, `qgc_mavlink_port`, `gui_mode`, `par_time_s`, `max_time_s`, `ship_scale`, `ship_pose`, `ship_obb`, `clump_pose`, `gates`, `cable_waypoints`, `rock_placements`, `markers`).
  - `resolve_training_config(level=1, scale="mini", visibility="", current_speed="", current_dir="", current_gust="", use_tether="", tether_links=30, tether_mode="", tether_length="", tether_seg_len="", sediment_plume="", sediment_mode="hybrid", depth_fog=False, hud_overlay=True, grading=True, qgc_video_port=5600, qgc_mavlink_port=14550, gui_mode="fpv_chase") -> TrainingConfig`
  - `compute_tether_segments(total_length: float, links: int, mode: str, seg_len: float | None = None) -> list[float]`
  - `point_to_obb_distance_2d(px: float, py: float, cx: float, cy: float, half_len: float, half_wid: float, yaw: float) -> float`
  - `point_to_polyline_distance_2d(px: float, py: float, points: list[tuple[float, float]]) -> float`

- [ ] **Step 1: Write the failing tests**

Create `src/rov_supri/rov_sim/test/test_training_config.py` testing:
1. `test_level_and_scale_defaults`: L1–L4 defaults match spec table (`mini`: L1 `clear`/`0.0`/`use_tether=False`/`sediment_plume=False`, L2 `murky`/`0.20`/`sediment_plume=True`, L3 `murky`/`0.25`/`use_tether=True`/`30 m`/`uniform`, L4 `heavy`/`0.35`/`gust=True`/`32 m`/`uniform`; `big`: L3 `45 m`/`graded`, L4 `55 m`/`graded`, wider `par_time_s`/`max_time_s`).
2. `test_tether_segments_uniform_graded_and_clamp`: `compute_tether_segments(55.0, 30, "graded")` sums to `55.0 ± 1e-6`, has length `30`, and is strictly monotonically decreasing from anchor index `0` (`~2.4 m`) to ROV-tail index `-1` (`~0.8–1.0 m`); `seg_len=2.0` on `55.0` yields `28` uniform links (`round(55/2)`); `links=200` clamps to `60` and `links=2` clamps to `8`.
3. `test_invalid_overrides_raise_value_error`: `level=5`, `scale="huge"`, `visibility="foggy"`, `sediment_mode="4d"`, `current_speed=-0.5`, and `tether_seg_len=0` all raise `ValueError`.
4. `test_hull_obb_standoff_bow_and_stern_both_scales`: for `mini` (`10×3.2 m`, `half_len=5.0, half_wid=1.6`) and `big` (`18×5.5 m`, `half_len=9.0, half_wid=2.75`), points `2.0 m` outside bow, stern, port, and starboard all report `point_to_obb_distance_2d(...) ≈ 2.0` (within `1.5–6.0 m`), and a point at `(cx + 4.0, cy)` on `mini` reports `0.0` (inside hull, never falsely inside stand-off).
5. `test_polyline_distance_2d`: perpendicular distance to a 3-point bent subsea cable equals expected cross-track error.

- [ ] **Step 2: Run tests to verify they fail**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_training_config.py -v`
Expected: FAIL (`ModuleNotFoundError: No module named 'rov_sim_training'`).

- [ ] **Step 3: Implement `rov_sim_training/__init__.py` and `rov_sim_training/training_config.py`**

Implement `TrainingConfig`, `VISIBILITY_PRESETS` (`clear`/`murky`/`heavy` with ambient, background, sun intensity, far clip, and Beer-Lambert $\beta_c$ RGB coefficients), `SCALE_PRESETS` (`mini` `ship_scale=1.0`, `big` `ship_scale=1.8`), deterministic level layouts (L1: 4 ordered gates + winding cable; L2: `sunken_ship` + 4 hull quadrant markers; L3: `sunken_ship` + 9 rock ring clusters with `2.5–3.5 m` channels on `mini` / `3.5–5.0 m` on `big` + `clump_weight`; L4: `clump_weight` at `(-2, 0)` + 3 corridor gates + cable + rock-ringed `sunken_ship` within ~30 m `mini` / ~50 m `big`), `compute_tether_segments`, `point_to_obb_distance_2d`, and `point_to_polyline_distance_2d`. Validate every input and clamp `tether_links` into `[8, 60]` with `warnings.warn`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_training_config.py -v`
Expected: `5 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/rov_sim_training/__init__.py src/rov_supri/rov_sim/rov_sim_training/training_config.py src/rov_supri/rov_sim/test/test_training_config.py
git commit -m "feat(rov_sim): add pilot training config, scale presets, and geometry helpers"
```

---

### Task 2: Lightweight Offline Training Models & `udin_rov_pilot` Template

**Files:**
- Create: `src/rov_supri/rov_sim/scripts/build_training_assets.py`
- Create: `src/rov_supri/rov_sim/models/training/{rock_small,rock_medium,rock_large,rock_arch,sunken_ship,clump_weight,inspection_marker}/{model.config,model.sdf,...}`
- Create: `src/rov_supri/rov_sim/models/udin_rov_pilot/model.config`
- Create: `src/rov_supri/rov_sim/models/udin_rov_pilot/model.sdf.in`
- Test: `src/rov_supri/rov_sim/test/test_training_assets.py`

**Interfaces:**
- Consumes: `src/rov_supri/rov_sim/models/udin_rov/model.sdf` (copied dynamics/thrusters/hydrodynamics/ArduPilotPlugin; `udin_rov` untouched).
- Produces:
  - 7 committed offline SDF models under `models/training/` (`rock_small`, `rock_medium`, `rock_large`, `rock_arch`, `sunken_ship` at `10 × 3.2 m` base dimensions, `clump_weight` at `1.0 × 1.0 × 0.5 m`, `inspection_marker`).
  - `models/udin_rov_pilot/model.sdf.in` containing placeholders `__FPV_SENSOR_TYPE__`, `__FPV_FAR_CLIP__`, `__FPV_DEPTH_TAG__`, `__DEFAULT_CURRENT__`, `__SILT_EMITTER_BLOCK__`, with `hull_contact` (`<sensor name="hull_contact" type="contact">` on `base_link_collision`), `gz-sim-odometry-publisher-system` (`/pilot_rov/odom`), and two forward LED spotlights (`(0.26, ±0.14, -0.02)`).

- [ ] **Step 1: Write the failing asset tests**

Create `src/rov_supri/rov_sim/test/test_training_assets.py` verifying:
1. All 7 model directories under `models/training/` exist with valid XML `model.config` and `model.sdf`, zero `fuel.gazebosim.org` URIs, zero `/home/` paths, and total size of `models/training/` `< 2 * 1024 * 1024` bytes.
2. `sunken_ship` mesh/collision bounds span `~10.0 m` X × `~3.2 m` Y (±10%) resting cleanly at `z >= 0` in local frame.
3. `udin_rov_pilot/model.sdf.in` keeps `18.485` mass, 6 thrusters, `rangefinder`, `ArduPilotPlugin`, has `hull_contact`, `OdometryPublisher`, 2 `<light type="spot">`, and zero `d455` references.
4. `git diff src/rov_supri/rov_sim/models/udin_rov src/rov_supri/rov_sim/models/d455` is empty.

- [ ] **Step 2: Run tests to verify they fail**

Run: `pytest src/rov_supri/rov_sim/test/test_training_assets.py -v`
Expected: FAIL (missing `models/training/` and `models/udin_rov_pilot/`).

- [ ] **Step 3: Create `build_training_assets.py`, generate committed `models/training/`, and author `udin_rov_pilot`**

Write `build_training_assets.py` (deterministic seeded low-poly closed `.obj` meshes for `rock_small` ~`1.2 m`, `rock_medium` ~`2.4 m`, `rock_large` ~`3.8 m`, `rock_arch` ~`4.2 m` opening, and `sunken_ship` `10 × 3.2 m` trawler hull + wheelhouse/mast with matching multi-box/mesh collisions; simple primitives for `clump_weight` and `inspection_marker`) and run it once to populate `models/training/`. Create `models/udin_rov_pilot/model.config` and `model.sdf.in` derived from `udin_rov/model.sdf` with the single `640×360 @ 20 Hz` nose camera, dual spotlights, `hull_contact` + `gz-sim-contact-system` (`/pilot_rov/contacts`), `gz-sim-odometry-publisher-system` (`/pilot_rov/odom`), and `__SILT_EMITTER_BLOCK__` slot.

- [ ] **Step 4: Run tests to verify they pass**

Run: `pytest src/rov_supri/rov_sim/test/test_training_assets.py -v`
Expected: `4 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/scripts/build_training_assets.py src/rov_supri/rov_sim/models/training src/rov_supri/rov_sim/models/udin_rov_pilot src/rov_supri/rov_sim/test/test_training_assets.py
git commit -m "feat(rov_sim): add offline training models and udin_rov_pilot template"
```

---

### Task 3: Runtime World, Subsea Cable & Live Tether Generator

**Files:**
- Create: `src/rov_supri/rov_sim/scripts/generate_training_world.py`
- Test: `src/rov_supri/rov_sim/test/test_generate_training_world.py`

**Interfaces:**
- Consumes: `rov_sim_training.training_config` (`resolve_training_config`, `TrainingConfig`), `models/udin_rov_pilot/model.sdf.in`, `models/training/*`.
- Produces:
  - `generate_world_bundle(cfg: TrainingConfig, out_dir: Path, models_root: Path) -> dict[str, Path]` returning `{"world": Path, "meta": Path, "rov_model_dir": Path}` where `world` includes `<plugin filename="gz-sim-contact-system"/>`, `<plugin filename="gz-sim-particle-emitter-system"/>` (when enabled), `sand_heightmap` seafloor, static `subsea_cable`, rocks/ship/markers/clump, parameterized `udin_rov_pilot`, and optional `rov_tether`.
  - CLI entrypoint `generate_training_world.py` accepting `--level`, `--scale`, `--visibility`, `--current-speed`, `--current-dir`, `--current-gust`, `--use-tether`, `--tether-links`, `--tether-mode`, `--tether-length`, `--tether-seg-len`, `--sediment-plume`, `--sediment-mode`, `--depth-fog`, `--out-dir`, `--models-root` and writing `rov_train_l<N>.world`, `rov_train_l<N>_meta.json`, and `udin_rov_pilot/model.sdf`.

- [ ] **Step 1: Write the failing generator tests**

Create `src/rov_supri/rov_sim/test/test_generate_training_world.py` asserting:
1. Valid XML (`xml.etree.ElementTree.parse`) for L1–L4 across `mini` and `big`, zero `fuel.gazebosim.org` URLs, and `<sensor name="fpv_camera" type="camera">` when `depth_fog=False` vs `type="rgbd_camera"` when `depth_fog=True`.
2. `subsea_cable` model is present in L1 and L4; `rov_tether` is absent in L1 (`use_tether=False`) and present with exact `tether_links` capsule links + `universal` joints in L3/L4 (`use_tether=True`), including graded link lengths on `big`.
3. **No tether spawn interpenetration (Review Focus #3):** link `0` center and capsule endpoints do not overlap `clump_weight` (`1.0×1.0×0.5 m` box), and link `N-1` does not overlap `udin_rov_pilot::base_link` (`0.5×0.4×0.09 m` box at spawn `(0, 0, -15.5)`).
4. `rov_train_l<N>_meta.json` includes `level`, `scale`, `gates`, `cable_waypoints`, `ship_center`, `ship_obb`, `clump_pos`, `tether_length`, `par_time_s`, `max_time_s`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_generate_training_world.py -v`
Expected: FAIL (`No module named 'generate_training_world'`).

- [ ] **Step 3: Implement `generate_training_world.py`**

Implement `generate_world_bundle` and CLI `main()`: generate static `subsea_cable` cylinders/spheres along `cfg.cable_waypoints`, dynamic `rov_tether` chain routed smoothly with slight slack sag between `clump_weight` mooring ring and `udin_rov_pilot` rear attachment (`(-0.30, 0, 0)` outside ROV collision box) attached via `universal` joints, render `udin_rov_pilot/model.sdf` from `model.sdf.in` (using `silt_emitter` `rate=20`, `lifetime=5.0`, `<emitting>false</emitting>` when 3D plume enabled), and serialize `_meta.json`.

- [ ] **Step 4: Run unit tests + headless Gazebo 1-step smoke check**

Run:
1. `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_generate_training_world.py -v` → Expected: `4 passed`.
2. Generate L1 `mini` and L3 `mini` (`tether_links=30`) into `/tmp/test_gen_l3` and run `timeout -k 5 20 gz sim -s -v4 -r --iterations 1 /tmp/test_gen_l3/rov_train_l3.world` with `GZ_SIM_RESOURCE_PATH=/tmp/test_gen_l3:/home/rusdy/DU_WS/src/rov_supri/rov_sim/models` and `GZ_SIM_SYSTEM_PLUGIN_PATH=/home/rusdy/DU_WS/install/ardupilot_gazebo/lib/ardupilot_gazebo` → Expected: exit `0`, `ArduPilotPlugin` loaded, zero `Unable to find uri` or SDF parse errors.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/scripts/generate_training_world.py src/rov_supri/rov_sim/test/test_generate_training_world.py
git commit -m "feat(rov_sim): add runtime pilot training world, cable, and tether generator"
```

---

### Task 4: Automated Pilot Grader, Sediment Plume Controller & Telemetry

**Files:**
- Create: `src/rov_supri/rov_sim/rov_sim_training/grader_core.py`
- Create: `src/rov_supri/rov_sim/scripts/pilot_grader.py`
- Test: `src/rov_supri/rov_sim/test/test_grader_core.py`

**Interfaces:**
- Consumes: `_meta.json` schema from Task 3; `point_to_obb_distance_2d` and `point_to_polyline_distance_2d` from Task 1.
- Produces:
  - `PilotGrader` class in `grader_core.py` with:
    - `__init__(meta: dict, sediment_plume: bool, sediment_mode: str, grading_enabled: bool = True, log_dir: Path | None = None)`
    - `step(t_sec: float, x: float, y: float, z: float, yaw: float, vx: float, vy: float, vz: float, altitude: float | None) -> tuple[dict, list[tuple[int, str]]]` (returns status dict including `silt_level`, `emit_3d`, `state`, `score`, `grade`, `hits`, `gates_cleared`, `gates_total`, `cable_err_m`, `orbit_pct`, `standoff_m`, `net_turns`, `warnings`, `banner` + MAVLink `(severity, text)` alert list).
    - `record_contact(t_sec: float, collider_name: str) -> list[tuple[int, str]]` (1.5 s debounced per category `rock`/`ship`/`seabed`; seabed spikes `silt_level = 1.0`).
    - `finalize_and_save(reason: str = "") -> Path | None` (writes `run_<YYYYMMDD_HHMMSS>_l<N>.json` and appends `summary.csv` atomically if run reached `ACTIVE`).
  - `pilot_grader.py` CLI wrapping `PilotGrader` with `gz.transport13` subscriptions (`/pilot_rov/odom`, `/pilot_rov/contacts`, `/rangefinder`), publishers (`/training/status_json` at 10 Hz, `/pilot_rov/silt_emitter/cmd`), optional `rclpy` `/training/status`, `pymavlink` `STATUSTEXT` (`source_system=1, source_component=191`) to `udpout:127.0.0.1:<qgc_mavlink_port>`, and `SIGINT`/`SIGTERM` clean save hook.

- [ ] **Step 1: Write the failing grader tests**

Create `src/rov_supri/rov_sim/test/test_grader_core.py` covering:
1. `test_l1_gate_sequence_and_cable_error`: starting at `(0,0)`, passing gates 1..4 in order reaches `PASSED` with `score=100, grade="A"`; out-of-order gate 3 before 2 does not advance; persistent `2.8 m` lateral cable offset deducts `-10` (`(2.8-0.8)*5`).
2. `test_collision_debounce_and_instant_fail`: two rock contacts `0.3 s` apart count as `1` hit (`-10`); `6` debounced hits trigger `FAILED` (`COLLISION LIMIT`).
3. `test_l3_orbit_unwind_gate_and_wrap_branch_cut`: **(Review Focus #4)** integrating azimuth across `-π / +π` continuously tracks `+1.0` turn without jumping; reaching 8th orbit sector with `net_turns=1.05` keeps `state="ACTIVE"` with warning `UNWIND TETHER`; unwinding back to `0.4` transitions to `PASSED`; L4 returning to start while `net_turns=1.0` finishes with `-10` penalty.
4. `test_snag_stall_warning_and_fail`: `distance(clump, rov) > 0.94 * tether_length` with speed `< 0.10 m/s` emits `SNAG!` warning after `8 s` and `FAILED` after `20 s`.
5. `test_sediment_trigger_decay_and_atomic_save`: `altitude=0.6 m` at `speed=0.5 m/s` ramps `silt_level > 0.1` and sets `emit_3d=True`; hovering at `2.0 m` decays `silt_level` smoothly (`tau ~3.5 s`); seabed contact spikes `silt_level=1.0`; `finalize_and_save()` writes valid JSON and header+row `summary.csv`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_grader_core.py -v`
Expected: FAIL (`No module named 'rov_sim_training.grader_core'`).

- [ ] **Step 3: Implement `rov_sim_training/grader_core.py` and `scripts/pilot_grader.py`**

Implement `PilotGrader` cleanly using `point_to_obb_distance_2d`, `point_to_polyline_distance_2d`, continuous unwrapped angle (`atan2(sin(d), cos(d))`), exponential sediment decay, exact scoring formula from Spec §5.5, and atomic `tempfile` + `os.replace` JSON write + CSV append. Implement `pilot_grader.py` waiting up to `15 s` for `--meta-file` (`/tmp/rov_train_l<N>_dir/rov_train_l<N>_meta.json`, written atomically by `pilot_gz_runner.py`), then connecting `gz.transport13` callbacks (`Odometry`, `Contacts`, `LaserScan`) to `PilotGrader`, publishing `StringMsg` JSON on `/training/status_json` (10 Hz), `ParticleEmitter` on `/pilot_rov/silt_emitter/cmd`, `pymavlink` `STATUSTEXT` (`compid=191`), optional `rclpy` `/training/status`, and clean signal handler saving report on `SIGINT`/`SIGTERM`.

- [ ] **Step 4: Run tests to verify they pass**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_grader_core.py -v`
Expected: `5 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/rov_sim_training/grader_core.py src/rov_supri/rov_sim/scripts/pilot_grader.py src/rov_supri/rov_sim/test/test_grader_core.py
git commit -m "feat(rov_sim): add automated pilot grader, sediment trigger, and telemetry node"
```

---

### Task 5: Unified QGC FPV Video Bridge, HUD Overlay, Beer-Lambert Fog & 2D Brownout

**Files:**
- Create: `src/rov_supri/rov_sim/rov_sim_training/video_effects.py`
- Create: `src/rov_supri/rov_sim/scripts/fpv_video_bridge.py`
- Test: `src/rov_supri/rov_sim/test/test_video_effects.py`

**Interfaces:**
- Consumes: `VISIBILITY_PRESETS` from Task 1; `/fpv/image`, `/fpv/depth_image`, and `/training/status_json` schema from Task 4.
- Produces:
  - `apply_beer_lambert_fog(rgb: np.ndarray, depth_m: np.ndarray, beta_rgb: tuple[float, float, float], bg_rgb: tuple[int, int, int], far_clip: float) -> np.ndarray`
  - `apply_sediment_brownout(rgb: np.ndarray, silt_level: float) -> np.ndarray`
  - `draw_scoring_hud(rgb: np.ndarray, status: dict | None, flags: dict) -> np.ndarray`
  - `process_fpv_frame(rgb: np.ndarray, depth_m: np.ndarray | None, status: dict | None, cfg_dict: dict) -> np.ndarray` (bypasses copying/drawing when `hud_overlay=False`, `depth_fog=False`, and `silt_level <= 0.02`).
  - `fpv_video_bridge.py` CLI (`--qgc-video-port`, `--visibility`, `--depth-fog`, `--hud-overlay`, `--sediment-mode`) reading `gz.transport13` `/fpv/image`, `/fpv/depth_image`, `/training/status_json` and pushing `640×360` RGB buffers to `appsrc ! videoconvert ! x264enc tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=20 ! video/x-h264,profile=baseline ! rtph264pay pt=96 config-interval=1 ! udpsink host=127.0.0.1 port=<port> sync=false`.

- [ ] **Step 1: Write the failing video effects & GStreamer tests**

Create `src/rov_supri/rov_sim/test/test_video_effects.py` covering:
1. `test_beer_lambert_nonfinite_depth_and_spectral_attenuation`: **(Review Focus #5)** given synthetic `64×64` red/white image with depth `1.0 m`, `5.0 m`, `np.nan`, `np.inf`, and `0.0`: output is `uint8` shape `(64, 64, 3)`, finite everywhere, `nan`/`inf` pixels clamp to `far_clip` attenuation (not `0` or `NaN`), and red channel attenuates more strongly than blue channel at `5.0 m`.
2. `test_sediment_brownout_scales_with_silt`: `silt_level=0.0` returns unchanged image; `silt_level=0.9` shifts mean color toward warm muddy brown `(110, 95, 65)` and reduces high-frequency variance.
3. `test_hud_renders_with_missing_and_active_status`: **(Review Focus #5)** `draw_scoring_hud(img, None, flags)` renders cleanly without exceptions; `draw_scoring_hud(img, active_status, flags)` draws visible HUD pixels in top/bottom margins while leaving center ROI untouched; `process_fpv_frame(..., depth_fog=False, hud_overlay=False, status={"silt_level": 0.0})` returns the exact bypass array.
4. `test_gstreamer_x264_udp_pipeline_emits_packets`: builds the exact `x264enc` → `rtph264pay` → `udpsink` GStreamer pipeline on an ephemeral localhost UDP port, pushes 10 synthetic `640×360` frames, and asserts ≥ 1 RTP UDP packet is received on `127.0.0.1:<port>`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_video_effects.py -v`
Expected: FAIL (`No module named 'rov_sim_training.video_effects'`).

- [ ] **Step 3: Implement `rov_sim_training/video_effects.py` and `scripts/fpv_video_bridge.py`**

Implement vectorized Beer-Lambert attenuation (sanitizing `~np.isfinite(depth_m)` and `depth_m <= 0` to `far_clip` before `np.exp`), 2D brownout (`cv2.blur` + blend toward `(110, 95, 65)`), crisp margin HUD (`cv2.putText` + progress bar + banner on `PASSED`/`FAILED`), bypass path, and `fpv_video_bridge.py` (`PyGObject` `Gst.parse_launch`, handling `RGB_INT8` `/fpv/image` and `R_FLOAT32` `/fpv/depth_image` with lock-protected latest frames).

- [ ] **Step 4: Run tests to verify they pass**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_video_effects.py -v`
Expected: `4 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/rov_sim_training/video_effects.py src/rov_supri/rov_sim/scripts/fpv_video_bridge.py src/rov_supri/rov_sim/test/test_video_effects.py
git commit -m "feat(rov_sim): add QGC H.264 FPV bridge with HUD, Beer-Lambert fog, and 2D brownout"
```

---

### Task 6: Live Water Current Publisher & Gazebo GUI Config

**Files:**
- Create: `src/rov_supri/rov_sim/scripts/ocean_current_pub.py`
- Create: `src/rov_supri/rov_sim/config/pilot_gui.config`
- Test: `src/rov_supri/rov_sim/test/test_ocean_current.py`

**Interfaces:**
- Consumes: `gz.transport13` + `gz.msgs10.vector3d_pb2`; `pilot_gui.config` plugins (`MinimalScene`, `CameraTracking`, `ImageDisplay`).
- Produces:
  - `compute_current_vector(speed: float, direction_deg: float, elapsed_s: float, gust: bool) -> tuple[float, float, float]`
  - `ocean_current_pub.py` CLI (`--speed`, `--direction`, `--gust`, `--rate-hz`) publishing `gz.msgs.Vector3d` on `/ocean_current`.
  - `config/pilot_gui.config` with `MinimalScene` (`ogre2`), `CameraTracking` targeting `udin_rov_pilot`, and docked `ImageDisplay` on `/fpv/image`.

- [ ] **Step 1: Write the failing current & GUI tests**

Create `src/rov_supri/rov_sim/test/test_ocean_current.py` verifying:
1. `compute_current_vector(0.3, 90.0, 0.0, False)` returns `(0.0, 0.3, 0.0)` within `1e-6`, and `gust=True` stays within `±15%` of `speed` over `0..60 s`.
2. `config/pilot_gui.config` is valid XML referencing `MinimalScene`, `CameraTracking` (`udin_rov_pilot`), and `ImageDisplay` (`/fpv/image`).

- [ ] **Step 2: Run tests to verify they fail**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_ocean_current.py -v`
Expected: FAIL.

- [ ] **Step 3: Implement `ocean_current_pub.py` and `config/pilot_gui.config`**

Implement `compute_current_vector` + `gz.transport13` 1 Hz loop in `ocean_current_pub.py`, and author `config/pilot_gui.config` based on Gazebo Harmonic's `gui.config` structure (`MinimalScene` + `GzSceneManager` + `CameraTracking` following `udin_rov_pilot` + docked `ImageDisplay` on `/fpv/image`).

- [ ] **Step 4: Run tests to verify they pass**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test/test_ocean_current.py -v`
Expected: `2 passed`.

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/scripts/ocean_current_pub.py src/rov_supri/rov_sim/config/pilot_gui.config src/rov_supri/rov_sim/test/test_ocean_current.py
git commit -m "feat(rov_sim): add ocean_current publisher and pilot FPV/chase Gazebo GUI config"
```

---

### Task 7: CMake/Package Wiring, Launch Files & Team Dependencies

**Files:**
- Modify: `src/rov_supri/rov_sim/CMakeLists.txt`
- Modify: `src/rov_supri/rov_sim/package.xml`
- Create: `src/rov_supri/rov_sim/scripts/pilot_gz_runner.py`
- Create: `src/rov_supri/rov_sim/launch/pilot_sitl.launch.xml.in`
- Create: `src/rov_supri/rov_sim/launch/pilot_training.launch.xml`
- Create: `src/rov_bringup/launch/pilot_training.launch.xml`
- Modify: `setup.sh`
- Modify: `README.md`

**Interfaces:**
- Consumes: `rov_sim_training`, `scripts/{generate_training_world.py,pilot_grader.py,fpv_video_bridge.py,ocean_current_pub.py}`, `config/pilot_gui.config`, `models/udin_rov_pilot`, `models/training/*`, `rov_mavros/launch/rov_mavros.launch.xml`.
- Produces:
  - `ros2 launch rov_bringup pilot_training.launch.xml` (and `rov_sim pilot_training.launch.xml`) with all spec launch args (`level`, `scale`, `visibility`, `current_speed`, `current_dir`, `current_gust`, `use_tether`, `tether_links`, `tether_mode`, `tether_length`, `tether_seg_len`, `sediment_plume`, `sediment_mode`, `depth_fog`, `hud_overlay`, `grading`, `qgc_video_port`, `qgc_mavlink_port`, `gui_mode`, `use_gz`, `use_sitl`, `use_mavros`, `use_map`, `use_console`, `instance`, `sysid`, `log_dir`).
  - Zero-conflict MAVLink routing: `pilot_sitl.launch.xml` outputs `--out=udp:127.0.0.1:14550` (and adds `--out=udp:127.0.0.1:14551` if desired); `qgc_mavlink_port` resolves to `14550` when `use_mavros:=false` and `19555` when `use_mavros:=true` unless explicitly overridden.

- [ ] **Step 1: Update `rov_sim/CMakeLists.txt` & `rov_sim/package.xml`**

In `CMakeLists.txt`, find `ament_cmake_python`, call `ament_python_install_package(rov_sim_training)`, `configure_file(launch/pilot_sitl.launch.xml.in ...)`, and install `scripts/*.py` via `install(PROGRAMS ... DESTINATION lib/${PROJECT_NAME})` plus `launch/pilot_sitl.launch.xml`. In `package.xml`, add exec/python deps (`python3-opencv`, `python3-numpy`, `python3-gi`, `gstreamer1.0-plugins-good`, `gstreamer1.0-plugins-ugly`).

- [ ] **Step 2: Author `pilot_gz_runner.py`, `pilot_sitl.launch.xml.in`, `rov_sim/launch/pilot_training.launch.xml`, and `rov_bringup/launch/pilot_training.launch.xml`**

Create `scripts/pilot_gz_runner.py`: resolves config via `resolve_training_config(...)`, calls `generate_world_bundle(...)` into `/tmp/rov_train_l<N>_dir` (writing `_meta.json` atomically via temp+rename last so `pilot_grader.py` never reads a partial file), exports `GZ_SIM_RESOURCE_PATH=/tmp/rov_train_l<N>_dir:<rov_sim_share>/models` and `GZ_SIM_SYSTEM_PLUGIN_PATH=<rov_sim_prefix>/lib:<ardu_gazebo_prefix>/lib/ardupilot_gazebo`, and `os.execvp`s `gz sim` according to `gui_mode` (`fpv_chase` → `gz sim -v4 -r --gui-config <pilot_gui.config>`, `chase` → `gz sim -v4 -r`, `headless` → `gz sim -s -v4 -r`). Author `pilot_sitl.launch.xml.in`, `rov_sim/launch/pilot_training.launch.xml`, and `rov_bringup/launch/pilot_training.launch.xml` launching `pilot_gz_runner.py`, `fpv_video_bridge.py`, `pilot_grader.py`, `ocean_current_pub.py`, `pilot_sitl.launch.xml`, and `rov_mavros.launch.xml` with proper `if=` gates.

- [ ] **Step 3: Update `setup.sh` and `README.md`**

Add apt packages `gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly python3-gi gir1.2-gstreamer-1.0 python3-opencv python3-numpy` (and `pymavlink` pip verify) to `setup.sh`, and add a concise **Pilot Training** section to `README.md` with QGC UDP `5600` setup and launch argument examples.

- [ ] **Step 4: Build & verify launch arguments**

Run:
```bash
cd /home/rusdy/DU_WS && direnv exec . bash -c '
  colcon build --packages-select rov_sim rov_bringup &&
  source install/setup.bash &&
  ros2 launch rov_bringup pilot_training.launch.xml --show-args
'
```
Expected: `colcon build` exits `0`, and `--show-args` lists every launch argument with matching defaults (`level='1'`, `scale='mini'`, `tether_links='30'`, `hud_overlay='true'`, `depth_fog='false'`, `sediment_mode='hybrid'`, `use_mavros='false'`, `qgc_video_port='5600'`, `gui_mode='fpv_chase'`).

- [ ] **Step 5: Commit**

```bash
git add src/rov_supri/rov_sim/CMakeLists.txt src/rov_supri/rov_sim/package.xml src/rov_supri/rov_sim/scripts/pilot_gz_runner.py src/rov_supri/rov_sim/launch/pilot_sitl.launch.xml.in src/rov_supri/rov_sim/launch/pilot_training.launch.xml src/rov_bringup/launch/pilot_training.launch.xml setup.sh README.md
git commit -m "feat(bringup): add pilot_training launch stack and team dependencies"
```

---

### Task 8: End-to-End Integration Verification & Optional Split Shell Helpers

**Files:**
- Modify (personal dotfiles, outside `DU_WS`): `/home/rusdy/dotfiles/shell/aliases.sh`

**Interfaces:**
- Consumes: installed `rov_sim` & `rov_bringup` packages from Task 7.
- Produces: verified end-to-end headless runs across `L1 mini`, `L3 mini`, and `L4 big` + `du_train_gz` / `du_train_sitl` shell functions.

- [ ] **Step 1: Run full `pytest` suite across `rov_sim`**

Run: `PYTHONPATH=/home/rusdy/DU_WS/src/rov_supri/rov_sim pytest src/rov_supri/rov_sim/test -v`
Expected: ALL tests pass (`0` failures, `0` skipped).

- [ ] **Step 2: End-to-end headless launch verification (`L1 mini`, `L3 mini` 30-link tether, `L4 big` graded tether + `depth_fog:=true`)**

Run 15 s headless `ros2 launch rov_bringup pilot_training.launch.xml use_sitl:=false gui_mode:=headless` checks under `direnv exec /home/rusdy/DU_WS` for:
1. `level:=1 scale:=mini` (with a local UDP listener bound on `127.0.0.1:5600` to confirm RTP H.264 packets arrive from `fpv_video_bridge.py`).
2. `level:=3 scale:=mini tether_links:=30` (confirm Gazebo stays alive without DART explosion, RTF/step progresses, `pilot_grader.py` publishes `/training/status_json`).
3. `level:=4 scale:=big depth_fog:=true tether_links:=30` (confirm `rgbd_camera` + Beer-Lambert fog + graded tether + `ocean_current_pub` all run cleanly and exit on `SIGINT` without orphaned processes).

- [ ] **Step 3: Add `du_train_gz` and `du_train_sitl` to `/home/rusdy/dotfiles/shell/aliases.sh`**

Append right after `du_mavros` (POSIX-compatible for bash & zsh):
- `du_train_gz()`: `QT_QPA_PLATFORM=xcb direnv exec "$HOME/DU_WS" ros2 launch rov_bringup pilot_training.launch.xml use_sitl:=false "$@"`
- `du_train_sitl()`: runs interactive `sim_vehicle.py -v ArduSub -f vectored --model JSON -N --sysid 1 --out=udp:127.0.0.1:14550 --add-param-file "$HOME/DU_WS/install/rov_bringup/share/rov_bringup/config/sim/ardusupri.params" "$@"` inside `src/rov_supri/thirdparty/Ardusupri`.

Verify `zsh -i -c 'type du_train_gz du_train_sitl'` and `bash -i -c 'type du_train_gz du_train_sitl'`.

- [ ] **Step 4: Final repo & cleanliness check**

Run:
```bash
git -C /home/rusdy/DU_WS status -sb
du -sh /home/rusdy/DU_WS/src/rov_supri/rov_sim/models/training
grep -rnE '/home/rusdy|fuel\.gazebosim\.org' /home/rusdy/DU_WS/src/rov_supri/rov_sim/models/training /home/rusdy/DU_WS/src/rov_supri/rov_sim/models/udin_rov_pilot /home/rusdy/DU_WS/src/rov_supri/rov_sim/scripts /home/rusdy/DU_WS/src/rov_supri/rov_sim/rov_sim_training /home/rusdy/DU_WS/src/rov_supri/rov_sim/launch/pilot_* /home/rusdy/DU_WS/src/rov_bringup/launch/pilot_* || echo "CLEAN"
```
Expected: `models/training` `< 2 MB`, `CLEAN` (zero hardcoded user paths or Fuel URLs), all tests passing, and `udin_rov`/`d455`/`shipwreck.world`/`bluerov2_underwater.world` untouched.
