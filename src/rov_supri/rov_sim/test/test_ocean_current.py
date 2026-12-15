"""Unit & config tests for Task 6 (ocean_current_pub.py & pilot_gui.config)."""
from __future__ import annotations

import importlib.util
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = PKG_ROOT / "scripts" / "ocean_current_pub.py"
GUI_CONFIG_PATH = PKG_ROOT / "config" / "pilot_gui.config"


def _load_current_module():
    assert SCRIPT_PATH.is_file(), f"Missing script: {SCRIPT_PATH}"
    spec = importlib.util.spec_from_file_location("ocean_current_pub", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_compute_current_vector_steady_and_gust():
    """Verify steady heading vector, ±15% gust envelope over 0..60 s, and CLI parsing."""
    mod = _load_current_module()
    compute = mod.compute_current_vector

    # Steady 0.3 m/s at 90 deg (+Y cross-current)
    vx, vy, vz = compute(0.3, 90.0, 0.0, False)
    assert math.isclose(vx, 0.0, abs_tol=1e-6)
    assert math.isclose(vy, 0.3, abs_tol=1e-6)
    assert math.isclose(vz, 0.0, abs_tol=1e-6)

    # Steady 0.3 m/s at 0 deg (+X) and 180 deg (-X)
    vx0, vy0, vz0 = compute(0.3, 0.0, 12.5, False)
    assert math.isclose(vx0, 0.3, abs_tol=1e-6)
    assert math.isclose(vy0, 0.0, abs_tol=1e-6)
    assert math.isclose(vz0, 0.0, abs_tol=1e-6)

    vx180, vy180, vz180 = compute(0.3, 180.0, 25.0, False)
    assert math.isclose(vx180, -0.3, abs_tol=1e-6)
    assert math.isclose(vy180, 0.0, abs_tol=1e-6)
    assert math.isclose(vz180, 0.0, abs_tol=1e-6)

    # Zero speed stays zero even with gust=True
    assert compute(0.0, 90.0, 15.0, True) == (0.0, 0.0, 0.0)

    # Gust=True over 0..60 s stays smoothly within ±15% of base speed and varies
    base_speed = 0.35
    direction_deg = 45.0
    cos_d = math.cos(math.radians(direction_deg))
    sin_d = math.sin(math.radians(direction_deg))
    lo = base_speed * 0.85 - 1e-9
    hi = base_speed * 1.15 + 1e-9

    mags = []
    for step in range(241):  # 0.00 s .. 60.00 s in 0.25 s increments
        t = step * 0.25
        gx, gy, gz = compute(base_speed, direction_deg, t, True)
        assert math.isclose(gz, 0.0, abs_tol=1e-9)
        mag = math.hypot(gx, gy)
        assert lo <= mag <= hi, f"Gust magnitude {mag} outside ±15% at t={t}s"
        # Direction stays aligned with direction_deg
        assert math.isclose(gx, mag * cos_d, abs_tol=1e-6)
        assert math.isclose(gy, mag * sin_d, abs_tol=1e-6)
        mags.append(mag)

    # Verify gust actually modulates smoothly both above and below base_speed
    assert max(mags) > base_speed * 1.05
    assert min(mags) < base_speed * 0.95
    max_step_delta = max(abs(b - a) for a, b in zip(mags, mags[1:]))
    assert max_step_delta < base_speed * 0.05

    # CLI parser tolerates ROS 2 --ros-args via parse_known_args
    parser = mod.build_arg_parser()
    args, unknown = parser.parse_known_args(
        [
            "--speed",
            "0.25",
            "--direction",
            "90.0",
            "--gust",
            "--rate-hz",
            "2.0",
            "--ros-args",
            "-r",
            "__node:=ocean_current_pub",
        ]
    )
    cfg = mod.resolve_current_config(args)
    assert math.isclose(cfg["speed"], 0.25, abs_tol=1e-9)
    assert math.isclose(cfg["direction_deg"], 90.0, abs_tol=1e-9)
    assert cfg["gust"] is True
    assert math.isclose(cfg["rate_hz"], 2.0, abs_tol=1e-9)
    assert "--ros-args" in unknown

    # Explicit boolean strings from ROS 2 launch XML work too
    args_false, _ = parser.parse_known_args(
        ["--speed", "0.2", "--direction", "0", "--gust", "false"]
    )
    cfg_false = mod.resolve_current_config(args_false)
    assert cfg_false["gust"] is False


def test_pilot_gui_config_xml_and_plugins():
    """Verify pilot_gui.config is valid Gazebo Harmonic XML with required plugins."""
    assert GUI_CONFIG_PATH.is_file(), f"Missing GUI config: {GUI_CONFIG_PATH}"
    raw = GUI_CONFIG_PATH.read_text(encoding="utf-8")

    # Strip leading XML declaration so Gazebo's multi-root config fragment
    # (<window> + sibling <plugin> elements, matching gz-sim8 gui.config) can be
    # strictly validated by ElementTree.
    body = re.sub(r"^\s*<\?xml[^?]*\?>\s*", "", raw, count=1)
    root = ET.fromstring(f"<gz_gui_config>{body}</gz_gui_config>")

    # gz::gui::Application::LoadConfig reads top-level <window> and <plugin>
    # siblings directly (wrapping in <gui> would cause zero plugins to load).
    assert root.find("gui") is None
    assert root.find("window") is not None

    plugins = {
        elem.attrib.get("filename", ""): elem for elem in root.findall("plugin")
    }
    assert "MinimalScene" in plugins
    assert "GzSceneManager" in plugins
    assert "CameraTracking" in plugins
    assert "ImageDisplay" in plugins

    # MinimalScene uses ogre2
    engine = plugins["MinimalScene"].findtext("engine")
    assert engine is not None and engine.strip() == "ogre2"

    # CameraTracking targets udin_rov_pilot
    follow_target = plugins["CameraTracking"].findtext("follow_target")
    assert follow_target is not None and follow_target.strip() == "udin_rov_pilot"

    # ImageDisplay is docked and subscribes to /fpv/image
    img_plugin = plugins["ImageDisplay"]
    img_topic = img_plugin.findtext("topic")
    assert img_topic is not None and img_topic.strip() == "/fpv/image"

    state_props = [
        (prop.text or "").strip()
        for prop in img_plugin.findall("./gz-gui/property")
        if prop.attrib.get("key") == "state"
    ]
    assert "docked" in state_props
