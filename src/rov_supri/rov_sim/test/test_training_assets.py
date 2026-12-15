"""Tests for offline training models and udin_rov_pilot SDF template (Task 2)."""
from __future__ import annotations

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parents[2]
MODELS_DIR = PKG_ROOT / "models"
TRAINING_DIR = MODELS_DIR / "training"
PILOT_ROV_DIR = MODELS_DIR / "udin_rov_pilot"
BUILD_SCRIPT = PKG_ROOT / "scripts" / "build_training_assets.py"

EXPECTED_TRAINING_MODELS = (
    "rock_small",
    "rock_medium",
    "rock_large",
    "rock_arch",
    "sunken_ship",
    "clump_weight",
    "inspection_marker",
    "coral_staghorn",
    "coral_table",
    "coral_brain",
)

EXPECTED_ROCK_DIAMETERS = {
    "rock_small": 1.2,
    "rock_medium": 2.4,
    "rock_large": 3.8,
}


def _parse_obj_bounds(obj_paths: list[Path]) -> tuple[list[float], list[float]]:
    """Return ([min_x, min_y, min_z], [max_x, max_y, max_z]) across OBJ files."""
    mins = [float("inf")] * 3
    maxs = [float("-inf")] * 3
    count = 0
    for path in obj_paths:
        for line in path.read_text(encoding="utf-8").splitlines():
            if line.startswith("v "):
                parts = line.split()
                coords = [float(parts[1]), float(parts[2]), float(parts[3])]
                for i in range(3):
                    mins[i] = min(mins[i], coords[i])
                    maxs[i] = max(maxs[i], coords[i])
                count += 1
    assert count > 0, f"No vertices parsed from {obj_paths}"
    return mins, maxs


def _parse_pose(elem: ET.Element | None) -> tuple[float, float, float]:
    if elem is None or not elem.text:
        return (0.0, 0.0, 0.0)
    vals = [float(x) for x in elem.text.split()]
    return (vals[0], vals[1], vals[2])


def _collision_boxes(sdf_root: ET.Element) -> list[tuple[str, tuple[float, float, float], tuple[float, float, float]]]:
    """Return list of (name, (cx, cy, cz), (sx, sy, sz)) for box collisions."""
    out = []
    for col in sdf_root.findall(".//collision"):
        box = col.find("./geometry/box/size")
        if box is not None and box.text:
            cx, cy, cz = _parse_pose(col.find("pose"))
            sx, sy, sz = (float(x) for x in box.text.split())
            out.append((col.attrib.get("name", ""), (cx, cy, cz), (sx, sy, sz)))
    return out


def test_training_models_valid_offline_and_under_size_budget():
    assert TRAINING_DIR.is_dir(), f"Missing {TRAINING_DIR}"
    assert BUILD_SCRIPT.is_file(), f"Missing {BUILD_SCRIPT}"

    home_needle = "/" + "home" + "/"
    fuel_needle = "fuel.gazebosim.org"

    total_bytes = 0
    for path in TRAINING_DIR.rglob("*"):
        if path.is_file():
            total_bytes += path.stat().st_size
            text = path.read_text(encoding="utf-8", errors="ignore")
            assert fuel_needle not in text, f"Fuel URI found in {path}"
            assert home_needle not in text, f"Hardcoded home path in {path}"

    assert total_bytes < 2 * 1024 * 1024, (
        f"models/training/ size {total_bytes} bytes exceeds 2 MB limit"
    )

    for extra in (BUILD_SCRIPT, Path(__file__)):
        text = extra.read_text(encoding="utf-8")
        assert fuel_needle not in text or extra == Path(__file__)
        assert home_needle not in text, f"Hardcoded home path in {extra}"

    for name in EXPECTED_TRAINING_MODELS:
        mdir = TRAINING_DIR / name
        assert mdir.is_dir(), f"Missing model dir {mdir}"
        cfg = mdir / "model.config"
        sdf = mdir / "model.sdf"
        assert cfg.is_file(), f"Missing {cfg}"
        assert sdf.is_file(), f"Missing {sdf}"

        cfg_root = ET.parse(cfg).getroot()
        assert cfg_root.findtext("name"), f"Empty <name> in {cfg}"
        sdf_root = ET.parse(sdf).getroot()
        assert sdf_root.tag == "sdf"

        # Verify every local mesh & texture URI resolves on disk.
        for uri_el in (*sdf_root.findall(".//mesh/uri"), *sdf_root.findall(".//pbr//albedo_map")):
            uri = (uri_el.text or "").strip()
            assert uri, f"Empty asset URI in {sdf}"
            if uri.startswith("model://"):
                rel = uri[len("model://"):]
                assert (MODELS_DIR / rel).is_file(), f"Unresolved {uri} in {sdf}"
            else:
                assert (mdir / uri).is_file(), f"Unresolved relative {uri} in {sdf}"

    # Verify rock native diameters & seabed grounding (z >= 0, centered XY).
    for rock_name, target_d in EXPECTED_ROCK_DIAMETERS.items():
        obj_path = TRAINING_DIR / rock_name / "meshes" / f"{rock_name}.obj"
        assert obj_path.is_file(), f"Missing {obj_path}"
        mins, maxs = _parse_obj_bounds([obj_path])
        span_x = maxs[0] - mins[0]
        span_y = maxs[1] - mins[1]
        assert span_x == pytest.approx(target_d, rel=0.12), (rock_name, span_x)
        assert span_y == pytest.approx(target_d, rel=0.12), (rock_name, span_y)
        assert abs(0.5 * (mins[0] + maxs[0])) < 0.15
        assert abs(0.5 * (mins[1] + maxs[1])) < 0.15
        assert -1e-4 <= mins[2] <= 0.05

    # Verify rock_arch has separated collision boxes & open swim-through (~4.2m x 2.5m).
    arch_sdf = ET.parse(TRAINING_DIR / "rock_arch" / "model.sdf").getroot()
    arch_boxes = _collision_boxes(arch_sdf)
    assert len(arch_boxes) >= 3, "rock_arch needs separated pillar + lintel collisions"
    for col_name, (cx, cy, cz), (sx, sy, sz) in arch_boxes:
        y_lo, y_hi = cy - sy / 2.0, cy + sy / 2.0
        z_lo, z_hi = cz - sz / 2.0, cz + sz / 2.0
        # Inner corridor |y| < 2.05 and 0.0 < z < 2.45 must remain collision-free.
        overlaps_y = y_lo < 2.05 and y_hi > -2.05
        overlaps_z = z_lo < 2.45 and z_hi > 0.05
        assert not (overlaps_y and overlaps_z), (
            f"rock_arch collision {col_name} blocks swim-through opening: "
            f"y=[{y_lo:.2f},{y_hi:.2f}], z=[{z_lo:.2f},{z_hi:.2f}]"
        )

    # Verify coral meshes are grounded (z >= 0) and centered in XY.
    for coral_name in ("coral_staghorn", "coral_table", "coral_brain"):
        obj_path = TRAINING_DIR / coral_name / "meshes" / f"{coral_name}.obj"
        mins, maxs = _parse_obj_bounds([obj_path])
        assert maxs[0] - mins[0] > 0.6 and maxs[1] - mins[1] > 0.6
        assert abs(0.5 * (mins[0] + maxs[0])) < 0.25
        assert abs(0.5 * (mins[1] + maxs[1])) < 0.25
        assert -1e-4 <= mins[2] <= 0.05

    # Verify clump_weight is a 1.0 x 1.0 x 0.5 m box centered at origin.
    clump_sdf = ET.parse(TRAINING_DIR / "clump_weight" / "model.sdf").getroot()
    clump_boxes = _collision_boxes(clump_sdf)
    assert any(
        center == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
        and size == pytest.approx((1.0, 1.0, 0.5), abs=1e-6)
        for _, center, size in clump_boxes
    ), f"Expected 1.0x1.0x0.5 box at origin in clump_weight, got {clump_boxes}"


def test_sunken_ship_dimensions_and_grounding():
    ship_dir = TRAINING_DIR / "sunken_ship"
    sdf_path = ship_dir / "model.sdf"
    assert sdf_path.is_file(), f"Missing {sdf_path}"

    obj_paths = sorted((ship_dir / "meshes").glob("*.obj"))
    assert obj_paths, f"No OBJ meshes found under {ship_dir / 'meshes'}"

    mins, maxs = _parse_obj_bounds(obj_paths)
    span_x = maxs[0] - mins[0]
    span_y = maxs[1] - mins[1]
    assert span_x == pytest.approx(10.0, rel=0.10), f"Ship mesh X span={span_x}"
    assert span_y == pytest.approx(3.2, rel=0.10), f"Ship mesh Y span={span_y}"
    assert abs(0.5 * (mins[0] + maxs[0])) < 0.25, "Ship mesh not centered in X"
    assert abs(0.5 * (mins[1] + maxs[1])) < 0.15, "Ship mesh not centered in Y"
    assert -1e-4 <= mins[2] <= 0.05, f"Ship mesh not resting at z>=0 (z_min={mins[2]})"

    # Also verify collision primitive bounds match ~10.0 x 3.2 m and z >= 0.
    sdf_root = ET.parse(sdf_path).getroot()
    boxes = _collision_boxes(sdf_root)
    assert len(boxes) >= 2, "Expected multi-box collision for sunken_ship"
    col_xmin = min(c[0] - s[0] / 2.0 for _, c, s in boxes)
    col_xmax = max(c[0] + s[0] / 2.0 for _, c, s in boxes)
    col_ymin = min(c[1] - s[1] / 2.0 for _, c, s in boxes)
    col_ymax = max(c[1] + s[1] / 2.0 for _, c, s in boxes)
    col_zmin = min(c[2] - s[2] / 2.0 for _, c, s in boxes)
    assert (col_xmax - col_xmin) == pytest.approx(10.0, rel=0.10)
    assert (col_ymax - col_ymin) == pytest.approx(3.2, rel=0.10)
    assert -1e-4 <= col_zmin <= 0.05


def test_udin_rov_pilot_template_parity_and_placeholders():
    cfg_path = PILOT_ROV_DIR / "model.config"
    sdf_in_path = PILOT_ROV_DIR / "model.sdf.in"
    assert cfg_path.is_file(), f"Missing {cfg_path}"
    assert sdf_in_path.is_file(), f"Missing {sdf_in_path}"

    home_needle = "/" + "home" + "/"
    cfg_text = cfg_path.read_text(encoding="utf-8")
    sdf_text = sdf_in_path.read_text(encoding="utf-8")

    for text, path in ((cfg_text, cfg_path), (sdf_text, sdf_in_path)):
        assert "d455" not in text.lower(), f"d455 reference found in {path}"
        assert "fuel.gazebosim.org" not in text, f"Fuel URI in {path}"
        assert home_needle not in text, f"Hardcoded home path in {path}"

    for placeholder in (
        "__FPV_SENSOR_TYPE__",
        "__FPV_TOPIC__",
        "__FPV_FAR_CLIP__",
        "__FPV_DEPTH_TAG__",
        "__DEFAULT_CURRENT__",
        "__SILT_EMITTER_BLOCK__",
    ):
        assert placeholder in sdf_text, f"Missing placeholder {placeholder}"

    ET.parse(cfg_path)
    root = ET.parse(sdf_in_path).getroot()
    model = root.find("model")
    assert model is not None and model.attrib.get("name") == "udin_rov_pilot"

    # Base link parity: mass 18.485, base_link_collision, imu_sensor, rangefinder.
    base_link = model.find("./link[@name='base_link']")
    assert base_link is not None
    mass = float(base_link.findtext("./inertial/mass"))
    assert mass == pytest.approx(18.485, abs=1e-6)
    col = base_link.find("./collision[@name='base_link_collision']")
    assert col is not None
    assert col.findtext("./geometry/box/size").strip() == "0.5 0.4 0.09017"
    assert base_link.find("./sensor[@name='imu_sensor']") is not None
    assert base_link.find("./sensor[@name='rangefinder']") is not None

    # 6 thrusters + joints + thruster plugins + ArduPilotPlugin.
    thruster_links = [
        lk for lk in model.findall("./link")
        if lk.attrib.get("name", "").startswith("thruster")
    ]
    thruster_plugins = [
        pl for pl in model.findall("./plugin")
        if pl.attrib.get("filename") == "gz-sim-thruster-system"
    ]
    assert len(thruster_links) == 6
    assert len(thruster_plugins) == 6
    assert model.find("./plugin[@name='ArduPilotPlugin']") is not None
    assert model.find("./plugin[@filename='gz-sim-hydrodynamics-system']") is not None

    # FPV nose camera: 640x360 @ 20 Hz at (0.30, 0, 0).
    fpv = base_link.find("./sensor[@name='fpv_camera']")
    assert fpv is not None
    assert fpv.attrib.get("type") == "__FPV_SENSOR_TYPE__"
    assert _parse_pose(fpv.find("pose")) == pytest.approx((0.30, 0.0, 0.0))
    assert float(fpv.findtext("update_rate")) == pytest.approx(20.0)
    assert int(fpv.findtext("./camera/image/width")) == 640
    assert int(fpv.findtext("./camera/image/height")) == 360

    # hull_contact sensor on base_link_collision -> /pilot_rov/contacts.
    contact = base_link.find("./sensor[@name='hull_contact']")
    assert contact is not None and contact.attrib.get("type") == "contact"
    assert contact.findtext("./contact/collision").strip() == "base_link_collision"
    assert contact.findtext("./contact/topic").strip() == "/pilot_rov/contacts"

    # OdometryPublisher -> /pilot_rov/odom.
    odom = model.find("./plugin[@filename='gz-sim-odometry-publisher-system']")
    assert odom is not None
    assert "OdometryPublisher" in odom.attrib.get("name", "")
    assert odom.findtext("odom_topic").strip() == "/pilot_rov/odom"

    # Two forward LED spotlights at (0.26, +-0.14, -0.02).
    spots = base_link.findall("./light[@type='spot']")
    assert len(spots) == 2
    poses = sorted(_parse_pose(lt.find("pose")) for lt in spots)
    assert poses[0] == pytest.approx((0.26, -0.14, -0.02), abs=1e-6)
    assert poses[1] == pytest.approx((0.26, 0.14, -0.02), abs=1e-6)


def test_existing_rov_and_d455_models_untouched():
    res = subprocess.run(
        [
            "git",
            "-C",
            str(REPO_ROOT),
            "diff",
            "--",
            "src/rov_supri/rov_sim/models/udin_rov",
            "src/rov_supri/rov_sim/models/d455",
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    assert res.stdout == "", f"Unexpected modifications to udin_rov/d455:\n{res.stdout}"
