"""Tests for runtime training world, subsea cable & live tether generator (Task 3)."""
from __future__ import annotations

import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = PKG_ROOT / "scripts"
MODELS_ROOT = PKG_ROOT / "models"

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from rov_sim_training.training_config import (  # noqa: E402
    SEABED_Z,
    resolve_training_config,
)
import generate_training_world as gtw  # noqa: E402


def _parse_pose6(elem: ET.Element | None) -> tuple[float, float, float, float, float, float]:
    if elem is None or not elem.text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(x) for x in elem.text.split()]
    while len(vals) < 6:
        vals.append(0.0)
    return tuple(vals[:6])  # type: ignore[return-value]


def _point_aabb_distance(
    pt: tuple[float, float, float],
    bmin: tuple[float, float, float],
    bmax: tuple[float, float, float],
) -> float:
    d2 = 0.0
    for i in range(3):
        if pt[i] < bmin[i]:
            d2 += (bmin[i] - pt[i]) ** 2
        elif pt[i] > bmax[i]:
            d2 += (pt[i] - bmax[i]) ** 2
    return math.sqrt(d2)


def _segment_aabb_distance(
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    bmin: tuple[float, float, float],
    bmax: tuple[float, float, float],
    samples: int = 40,
) -> float:
    best = float("inf")
    for k in range(samples + 1):
        t = k / samples
        pt = (
            p0[0] + t * (p1[0] - p0[0]),
            p0[1] + t * (p1[1] - p0[1]),
            p0[2] + t * (p1[2] - p0[2]),
        )
        best = min(best, _point_aabb_distance(pt, bmin, bmax))
    return best


def _capsule_world_endpoints(link_elem: ET.Element) -> tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
    float,
    float,
]:
    """Return (center, end_neg, end_pos, radius, total_length) from link XML."""
    x, y, z, lroll, lpitch, lyaw = _parse_pose6(link_elem.find("pose"))
    # Tether links stay axis-aligned so DART avoids serial transform drift.
    assert (lroll, lpitch, lyaw) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    col = link_elem.find("collision")
    assert col is not None
    _, _, _, roll, pitch, yaw = _parse_pose6(col.find("pose"))
    cap = col.find("./geometry/capsule")
    assert cap is not None, f"Missing capsule collision in {link_elem.attrib.get('name')}"
    radius = float(cap.findtext("radius", "0"))
    cyl_len = float(cap.findtext("length", "0"))
    half_cyl = cyl_len / 2.0
    axis = gtw.rotate_rpy((roll, pitch, yaw), (0.0, 0.0, 1.0))
    # Hemisphere centers (capsule = swept segment [c0, c1] of radius r)
    c0 = (x - axis[0] * half_cyl, y - axis[1] * half_cyl, z - axis[2] * half_cyl)
    c1 = (x + axis[0] * half_cyl, y + axis[1] * half_cyl, z + axis[2] * half_cyl)
    return (x, y, z), c0, c1, radius, cyl_len + 2.0 * radius


def test_valid_xml_no_fuel_and_depth_fog_sensor_switch(tmp_path: Path):
    """Test 1: Valid XML for L1-L4 x mini/big, zero Fuel/home URLs, FPV sensor switch."""
    fuel_needle = "fuel.gazebosim.org"
    home_needle = "/" + "home" + "/"
    for src_file in (SCRIPTS_DIR / "generate_training_world.py", Path(__file__)):
        assert home_needle not in src_file.read_text(encoding="utf-8"), (
            f"Hardcoded home path in {src_file.name}"
        )

    for scale in ("mini", "big"):
        for level in (1, 2, 3, 4):
            cfg = resolve_training_config(level=level, scale=scale)
            out_dir = tmp_path / f"l{level}_{scale}"
            bundle = gtw.generate_world_bundle(cfg, out_dir, MODELS_ROOT)

            assert set(bundle.keys()) == {"world", "meta", "rov_model_dir"}
            world_path = bundle["world"]
            rov_sdf_path = bundle["rov_model_dir"] / "model.sdf"
            rov_cfg_path = bundle["rov_model_dir"] / "model.config"
            assert world_path.is_file()
            assert rov_sdf_path.is_file()
            assert rov_cfg_path.is_file()

            world_text = world_path.read_text(encoding="utf-8")
            rov_text = rov_sdf_path.read_text(encoding="utf-8")
            assert fuel_needle not in world_text
            assert fuel_needle not in rov_text
            assert "__" not in rov_text  # zero unresolved template placeholders

            world_root = ET.parse(world_path).getroot()
            rov_root = ET.parse(rov_sdf_path).getroot()

            # Required world plugins & seafloor
            plugin_files = {p.attrib.get("filename") for p in world_root.findall("./world/plugin")}
            assert "gz-sim-contact-system" in plugin_files
            if cfg.sediment_plume and cfg.sediment_mode in ("hybrid", "3d"):
                assert "gz-sim-particle-emitter-system" in plugin_files
            else:
                assert "gz-sim-particle-emitter-system" not in plugin_files

            model_names = {m.attrib.get("name") for m in world_root.findall("./world/model")}
            include_names = {
                inc.findtext("name", "").strip()
                for inc in world_root.findall("./world/include")
            }
            assert "sand_heightmap" in model_names
            # udin_rov_pilot is ALWAYS top-level across L1-L4 (for CameraTracking)
            assert "udin_rov_pilot" in (model_names | include_names)

            # Buoyancy plugin targets udin_rov_pilot::base_link unconditionally
            buoy = world_root.find("./world/plugin[@filename='gz-sim-buoyancy-system']")
            assert buoy is not None
            enables = [e.text.strip() for e in buoy.findall("enable") if e.text]
            assert enables == ["udin_rov_pilot::base_link"]

            # Default depth_fog=False -> camera on /fpv/image
            fpv = rov_root.find(".//sensor[@name='fpv_camera']")
            assert fpv is not None
            assert fpv.attrib.get("type") == "camera"
            assert fpv.findtext("topic") == "/fpv/image"
            assert fpv.find(".//depth_camera") is None

            # Silt emitter present iff 3D plume active (Ogre2 material + downward pitch)
            emitter = rov_root.find(".//particle_emitter[@name='silt_emitter']")
            if cfg.sediment_plume and cfg.sediment_mode in ("hybrid", "3d"):
                assert emitter is not None
                assert emitter.findtext("emitting") == "false"
                assert float(emitter.findtext("rate", "0")) == pytest.approx(20.0)
                assert float(emitter.findtext("lifetime", "0")) == pytest.approx(5.0)
                assert emitter.find("material/diffuse") is not None
                assert emitter.find("color_start") is None
                assert emitter.find("color_end") is None
                epose = _parse_pose6(emitter.find("pose"))
                assert epose[4] == pytest.approx(1.5708, abs=1e-3)
            else:
                assert emitter is None

    # depth_fog=True switches fpv_camera to rgbd_camera on /fpv with <depth_camera>
    cfg_fog = resolve_training_config(level=2, scale="mini", depth_fog=True, sediment_mode="2d")
    bundle_fog = gtw.generate_world_bundle(cfg_fog, tmp_path / "l2_fog", MODELS_ROOT)
    rov_fog = ET.parse(bundle_fog["rov_model_dir"] / "model.sdf").getroot()
    world_fog = ET.parse(bundle_fog["world"]).getroot()
    fpv_fog = rov_fog.find(".//sensor[@name='fpv_camera']")
    assert fpv_fog is not None
    assert fpv_fog.attrib.get("type") == "rgbd_camera"
    assert fpv_fog.findtext("topic") == "/fpv"
    assert fpv_fog.find(".//depth_camera/clip/far") is not None
    assert float(fpv_fog.findtext(".//depth_camera/clip/far", "0")) == pytest.approx(cfg_fog.far_clip)
    # 2d sediment_mode disables 3D particle emitter & plugin
    assert rov_fog.find(".//particle_emitter[@name='silt_emitter']") is None
    fog_plugins = {p.attrib.get("filename") for p in world_fog.findall("./world/plugin")}
    assert "gz-sim-particle-emitter-system" not in fog_plugins


def test_subsea_cable_and_tether_links_uniform_and_graded(tmp_path: Path):
    """Test 2: subsea_cable in L1/L4; rov_tether absent in L1, exact links/joints in L3/L4."""
    # L1 mini: subsea_cable present, rov_tether absent
    cfg_l1 = resolve_training_config(level=1, scale="mini")
    b_l1 = gtw.generate_world_bundle(cfg_l1, tmp_path / "l1", MODELS_ROOT)
    w_l1 = ET.parse(b_l1["world"]).getroot()
    assert w_l1.find("./world/model[@name='subsea_cable']") is not None
    assert w_l1.find(".//model[@name='rov_tether']") is None

    # L3 mini (uniform) and L4 big (graded + subsea_cable)
    for tag, kw in (
        ("l3_mini", dict(level=3, scale="mini", tether_links=30)),
        ("l4_big", dict(level=4, scale="big", tether_links=24)),
    ):
        cfg = resolve_training_config(**kw)
        b = gtw.generate_world_bundle(cfg, tmp_path / tag, MODELS_ROOT)
        w = ET.parse(b["world"]).getroot()

        if cfg.level == 4:
            cable = w.find("./world/model[@name='subsea_cable']")
            assert cable is not None
            assert len(cable.findall("./link/visual")) >= len(cfg.cable_waypoints)

        # udin_rov_pilot is top-level; rov_tether is nested inside it at -spawn_pos
        rov = w.find("./world/model[@name='udin_rov_pilot']")
        assert rov is not None
        assert rov.findtext("self_collide") == "false"
        tether = rov.find("./model[@name='rov_tether']")
        assert tether is not None
        assert tether.findtext("self_collide") == "false"

        # Nested rov_tether pose cancels udin_rov_pilot pose so link poses are world-frame
        rov_p = _parse_pose6(rov.find("pose"))
        tet_p = _parse_pose6(tether.find("pose"))
        for i in range(3):
            assert rov_p[i] + tet_p[i] == pytest.approx(0.0, abs=1e-6)

        links = tether.findall("link")
        assert len(links) == cfg.tether_links

        measured_lens: list[float] = []
        for idx, lk in enumerate(links):
            assert lk.attrib.get("name") == f"link_{idx}"
            assert lk.findtext("gravity") == "false"
            _, _, _, r, total_len = _capsule_world_endpoints(lk)
            assert r == pytest.approx(gtw.TETHER_RADIUS)
            assert total_len == pytest.approx(cfg.tether_segments[idx], abs=1e-4)
            measured_lens.append(total_len)

        # Universal joints: anchor + (N-1) inter-link on rov_tether, plus rov_joint on udin_rov_pilot
        tether_joints = tether.findall("joint")
        assert len(tether_joints) == cfg.tether_links
        assert all(j.attrib.get("type") == "universal" for j in tether_joints)
        assert tether_joints[0].findtext("parent") == "world"
        assert tether_joints[0].findtext("child") == "link_0"

        rov_joint = rov.find("./joint[@name='rov_joint']")
        assert rov_joint is not None
        assert rov_joint.attrib.get("type") == "universal"
        assert rov_joint.findtext("parent") == f"rov_tether::link_{cfg.tether_links - 1}"
        assert rov_joint.findtext("child") == "base_link"

        if cfg.tether_mode == "graded":
            # Graded on big: strictly decreasing from clump anchor to ROV tail
            assert measured_lens[0] > measured_lens[-1] + 0.5
            assert all(a > b for a, b in zip(measured_lens, measured_lens[1:]))
        else:
            assert max(measured_lens) - min(measured_lens) < 1e-4


def test_tether_zero_spawn_interpenetration(tmp_path: Path):
    """Test 3 (Review Focus #3): link 0 clear of clump_weight; link N-1 clear of ROV base_link."""
    cases = [
        ("l3_mini", dict(level=3, scale="mini", tether_links=30)),
        ("l4_mini", dict(level=4, scale="mini", tether_links=20)),
        ("l3_big", dict(level=3, scale="big", tether_links=30)),
        ("l3_big_60", dict(level=3, scale="big", tether_links=60)),
        ("l4_big", dict(level=4, scale="big", tether_links=45)),
        ("l4_big_60", dict(level=4, scale="big", tether_links=60)),
        ("l3_mid", dict(level=3, scale="mini", tether_length=15.0, tether_links=16)),
        ("l3_short", dict(level=3, scale="mini", tether_length=5.0, tether_links=8)),
    ]
    for tag, kw in cases:
        cfg = resolve_training_config(**kw)
        assert cfg.clump_pose is not None
        bundle = gtw.generate_world_bundle(cfg, tmp_path / tag, MODELS_ROOT)
        w = ET.parse(bundle["world"]).getroot()
        tether = w.find(".//model[@name='rov_tether']")
        assert tether is not None
        links = tether.findall("link")
        assert len(links) == cfg.tether_links

        # clump_weight 1.0 x 1.0 x 0.5 m box centered at clump_pose[:3]
        cx, cy, cz, _ = cfg.clump_pose
        clump_min = (cx - 0.5, cy - 0.5, cz - 0.25)
        clump_max = (cx + 0.5, cy + 0.5, cz + 0.25)

        # udin_rov_pilot::base_link_collision: 0.5 x 0.4 x 0.09017 m at spawn + offset
        sx, sy, sz = cfg.spawn_pos
        rcx, rcy, rcz = sx + 0.006874, sy + 0.005330, sz - 0.006926
        rov_min = (rcx - 0.25, rcy - 0.20, rcz - 0.045085)
        rov_max = (rcx + 0.25, rcy + 0.20, rcz + 0.045085)

        # Link 0 strictly outside clump_weight
        ctr0, c0_a, c0_b, r0, _ = _capsule_world_endpoints(links[0])
        assert _point_aabb_distance(ctr0, clump_min, clump_max) > r0
        assert _point_aabb_distance(c0_a, clump_min, clump_max) > r0
        assert _point_aabb_distance(c0_b, clump_min, clump_max) > r0
        assert _segment_aabb_distance(c0_a, c0_b, clump_min, clump_max) > r0

        # Link N-1 strictly outside udin_rov_pilot::base_link
        ctr_n, cn_a, cn_b, rn, _ = _capsule_world_endpoints(links[-1])
        assert _point_aabb_distance(ctr_n, rov_min, rov_max) > rn
        assert _point_aabb_distance(cn_a, rov_min, rov_max) > rn
        assert _point_aabb_distance(cn_b, rov_min, rov_max) > rn
        assert _segment_aabb_distance(cn_a, cn_b, rov_min, rov_max) > rn

        # Every link stays strictly clear of clump, ROV, and seabed
        for lk in links:
            _, ca, cb, rad, _ = _capsule_world_endpoints(lk)
            assert _segment_aabb_distance(ca, cb, clump_min, clump_max) > rad
            assert _segment_aabb_distance(ca, cb, rov_min, rov_max) > rad
            assert min(ca[2], cb[2]) - rad > SEABED_Z


def test_meta_json_contract_and_cli_entrypoint(tmp_path: Path):
    """Test 4: _meta.json contract fields for pilot_grader + CLI invocation."""
    required_keys = {
        "level",
        "level_name",
        "scale",
        "visibility",
        "current_speed",
        "current_dir",
        "use_tether",
        "spawn_pos",
        "gates",
        "cable_waypoints",
        "ship_center",
        "ship_obb",
        "clump_pos",
        "tether_length",
        "par_time_s",
        "max_time_s",
    }

    out_dir = tmp_path / "cli_l4"
    res = subprocess.run(
        [
            sys.executable,
            str(SCRIPTS_DIR / "generate_training_world.py"),
            "--level", "4",
            "--scale", "big",
            "--tether-links", "24",
            "--out-dir", str(out_dir),
            "--models-root", str(MODELS_ROOT),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"CLI failed: {res.stderr}"
    meta_path = out_dir / "rov_train_l4_meta.json"
    world_path = out_dir / "rov_train_l4.world"
    assert meta_path.is_file()
    assert world_path.is_file()
    assert (out_dir / "udin_rov_pilot" / "model.sdf").is_file()

    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    missing = required_keys - set(meta.keys())
    assert not missing, f"Missing _meta.json keys: {missing}"
    assert meta["level"] == 4
    assert meta["level_name"] == "mission"
    assert meta["scale"] == "big"
    assert meta["use_tether"] is True
    assert len(meta["gates"]) == 3
    assert len(meta["cable_waypoints"]) > 5
    assert len(meta["ship_center"]) == 2
    assert len(meta["ship_obb"]) == 5
    assert len(meta["clump_pos"]) == 3
    assert meta["tether_length"] == pytest.approx(55.0)
    assert meta["par_time_s"] > 0 and meta["max_time_s"] > meta["par_time_s"]
    assert meta["ship_model"] == "local"


def test_tether_zero_rpy_links_and_orthogonal_joint_axes(tmp_path: Path):
    """Axis-aligned tether links preserve orthonormal joint axes across 60 links."""
    for tag, kw in (
        ("l3_big_30", dict(level=3, scale="big", tether_links=30)),
        ("l3_big_60", dict(level=3, scale="big", tether_links=60)),
        ("l4_big_60", dict(level=4, scale="big", tether_links=60)),
    ):
        cfg = resolve_training_config(**kw)
        b = gtw.generate_world_bundle(cfg, tmp_path / tag, MODELS_ROOT)
        w = ET.parse(b["world"]).getroot()
        tether = w.find(".//model[@name='rov_tether']")
        assert tether is not None
        links = tether.findall("link")
        joints = tether.findall("joint")
        assert len(links) == cfg.tether_links and len(joints) == cfg.tether_links

        for lk in links:
            _, _, _, lr, lp, ly = _parse_pose6(lk.find("pose"))
            assert (lr, lp, ly) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
            for tag_name in ("inertial", "collision", "visual"):
                sub = lk.find(tag_name)
                assert sub is not None and sub.find("pose") is not None

        for j in joints:
            _, _, _, jr, jp, jy = _parse_pose6(j.find("pose"))
            assert (jr, jp, jy) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
            a1 = [float(v) for v in j.findtext("axis/xyz", "").split()]
            a2 = [float(v) for v in j.findtext("axis2/xyz", "").split()]
            assert len(a1) == 3 and len(a2) == 3
            assert math.sqrt(sum(v * v for v in a1)) == pytest.approx(1.0, abs=1e-5)
            assert math.sqrt(sum(v * v for v in a2)) == pytest.approx(1.0, abs=1e-5)
            dot = sum(x * y for x, y in zip(a1, a2))
            assert dot == pytest.approx(0.0, abs=1e-5)


def test_fuel_ship_model_opt_in_and_missing_cache(tmp_path: Path, monkeypatch):
    """Opt-in ship_model='fuel' extracts local Collada cache and errors clearly when absent."""
    cfg_fuel = resolve_training_config(level=3, scale="big", ship_model="fuel")
    assert cfg_fuel.terrain_intensity == "aggressive"
    cfg_fuel_gentle = resolve_training_config(
        level=3, scale="big", ship_model="fuel", terrain_intensity="gentle")
    monkeypatch.setattr(gtw, "_find_local_fuel_ship_dir", lambda: None)
    with pytest.raises(FileNotFoundError, match="OceanFloorShipwreck"):
        gtw.generate_world_bundle(cfg_fuel, tmp_path / "missing_fuel", MODELS_ROOT)

    # Build a synthetic OceanFloorShipwreck Collada + texture cache fixture
    fake_ver = tmp_path / "fuel_cache" / "fakehost" / "openrobotics" / "models" / "oceanfloorshipwreck" / "2"
    (fake_ver / "meshes").mkdir(parents=True)
    tex_dir = fake_ver / "materials" / "textures"
    tex_dir.mkdir(parents=True)
    for fn in (
        "SunkenShip_Albedo.png",
        "SunkenShip_Normal.png",
        "SunkenShip_Metalness.png",
        "SunkenShip_Roughness.png",
        "GroundSand_Albedo.png",
        "GroundSant_Normal.png",
        "GroundSand_Roughness.jpg",
        "Rock_Albedo.png",
        "Rock_Normal.png",
        "Rock_Roughness.png",
    ):
        (tex_dir / fn).write_bytes(b"PNG")

    # Subdivided Ground grid across [-40, 40] so vertices fall inside the ship orbit band
    g_xs = [-40.0 + 16.0 * i for i in range(6)]
    g_ys = [-40.0 + 16.0 * j for j in range(6)]
    g_pos = []
    for gx in g_xs:
        for gy in g_ys:
            g_pos.extend([f"{gx:.1f}", f"{gy:.1f}", f"{max(0.0, 0.04 * (gx + gy)):.2f}"])
    g_tris = []
    for i in range(5):
        for j in range(5):
            a = i * 6 + j
            b = (i + 1) * 6 + j
            c = (i + 1) * 6 + (j + 1)
            d = i * 6 + (j + 1)
            g_tris.extend([a, 0, 0, b, 0, 1, c, 0, 2, a, 0, 0, c, 0, 2, d, 0, 1])

    dae = fake_ver / "meshes" / "underwaterworld.dae"
    dae.write_text(
        f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit meter="1.0" name="meter"/></asset>
  <library_geometries>
    <geometry id="SunkenShip-lib" name="SunkenShipMesh">
      <mesh>
        <source id="SunkenShip-POSITION">
          <float_array id="SunkenShip-POSITION-array" count="12">-4 -1 0 4 -0.5 0 4 0.5 0 -4 1 2</float_array>
        </source>
        <source id="SunkenShip-Normal0">
          <float_array id="SunkenShip-Normal0-array" count="3">0 0 1</float_array>
        </source>
        <source id="SunkenShip-UV0">
          <float_array id="SunkenShip-UV0-array" count="6">0 0 1 0 0 1</float_array>
        </source>
        <vertices id="SunkenShip-VERTEX">
          <input semantic="POSITION" source="#SunkenShip-POSITION"/>
        </vertices>
        <triangles count="2">
          <input semantic="VERTEX" offset="0" source="#SunkenShip-VERTEX"/>
          <input semantic="NORMAL" offset="1" source="#SunkenShip-Normal0"/>
          <input semantic="TEXCOORD" offset="2" source="#SunkenShip-UV0"/>
          <p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 1</p>
        </triangles>
      </mesh>
    </geometry>
    <geometry id="Ground-lib" name="GroundMesh">
      <mesh>
        <source id="Ground-POSITION">
          <float_array id="Ground-POSITION-array" count="{len(g_pos)}">{" ".join(g_pos)}</float_array>
        </source>
        <source id="Ground-Normal0">
          <float_array id="Ground-Normal0-array" count="3">0 0 1</float_array>
        </source>
        <source id="Ground-UV0">
          <float_array id="Ground-UV0-array" count="6">0 0 1 0 0 1</float_array>
        </source>
        <vertices id="Ground-VERTEX">
          <input semantic="POSITION" source="#Ground-POSITION"/>
        </vertices>
        <triangles count="{len(g_tris) // 9}">
          <input semantic="VERTEX" offset="0" source="#Ground-VERTEX"/>
          <input semantic="NORMAL" offset="1" source="#Ground-Normal0"/>
          <input semantic="TEXCOORD" offset="2" source="#Ground-UV0"/>
          <p>{" ".join(str(v) for v in g_tris)}</p>
        </triangles>
      </mesh>
    </geometry>
    <geometry id="Rock-lib" name="RockMesh">
      <mesh>
        <source id="Rock-POSITION">
          <float_array id="Rock-POSITION-array" count="9">45 45 0 55 45 0 50 55 12</float_array>
        </source>
        <source id="Rock-Normal0">
          <float_array id="Rock-Normal0-array" count="3">0 0 1</float_array>
        </source>
        <source id="Rock-UV0">
          <float_array id="Rock-UV0-array" count="6">0 0 1 0 0 1</float_array>
        </source>
        <vertices id="Rock-VERTEX">
          <input semantic="POSITION" source="#Rock-POSITION"/>
        </vertices>
        <triangles count="1">
          <input semantic="VERTEX" offset="0" source="#Rock-VERTEX"/>
          <input semantic="NORMAL" offset="1" source="#Rock-Normal0"/>
          <input semantic="TEXCOORD" offset="2" source="#Rock-UV0"/>
          <p>0 0 0 1 0 1 2 0 2</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene">
      <node id="SunkenShip" name="SunkenShip">
        <matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>
        <instance_geometry url="#SunkenShip-lib"/>
      </node>
      <node id="Ground" name="Ground">
        <matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>
        <instance_geometry url="#Ground-lib"/>
      </node>
      <node id="Rock" name="Rock">
        <matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>
        <instance_geometry url="#Rock-lib"/>
      </node>
    </visual_scene>
  </library_visual_scenes>
</COLLADA>
""",
        encoding="utf-8",
    )

    cache_root = tmp_path / "xdg_cache"
    monkeypatch.setenv("XDG_CACHE_HOME", str(cache_root))
    monkeypatch.setattr(gtw, "_find_local_fuel_ship_dir", lambda: fake_ver)

    bundle = gtw.generate_world_bundle(cfg_fuel_gentle, tmp_path / "with_fuel", MODELS_ROOT)
    w = ET.parse(bundle["world"]).getroot()
    ship = w.find("./world/model[@name='sunken_ship']")
    assert ship is not None
    vis = ship.find("./link/visual[@name='fuel_sunken_ship_visual']")
    assert vis is not None
    uri_text = vis.findtext("./geometry/mesh/uri", "")
    assert uri_text.startswith("file://")
    obj_file = Path(uri_text[len("file://"):])
    assert obj_file.is_file()
    assert obj_file.read_text(encoding="utf-8").startswith("# native_length_m=8.000000")
    assert ship.find("./link/collision") is not None
    assert vis.findtext("./material/pbr/metal/albedo_map", "").startswith("file://")
    assert w.find("./world/model[@name='sand_heightmap']/link/visual[@name='fuel_ground_visual']") is not None
    assert w.find("./world/model[@name='sand_heightmap']/link/visual[@name='fuel_rock_visual']") is not None
    assert "https://" not in bundle["world"].read_text(encoding="utf-8")
    meta = json.loads(bundle["meta"].read_text(encoding="utf-8"))
    assert meta["ship_model"] == "fuel" and meta["terrain"] == "fuel"

    # Aggressive terrain_intensity applies strong relief on fuel_ground.obj too (including around ship)
    b_aggr = gtw.generate_world_bundle(cfg_fuel, tmp_path / "with_fuel_aggr", MODELS_ROOT)
    gentle_zs = [
        float(ln.split()[3])
        for ln in (tmp_path / "with_fuel" / "fuel_ground.obj").read_text(encoding="utf-8").splitlines()
        if ln.startswith("v ")
    ]
    aggr_zs = [
        float(ln.split()[3])
        for ln in (tmp_path / "with_fuel_aggr" / "fuel_ground.obj").read_text(encoding="utf-8").splitlines()
        if ln.startswith("v ")
    ]
    assert max(aggr_zs) > max(gentle_zs) + 1.0
    assert json.loads(b_aggr["meta"].read_text(encoding="utf-8"))["terrain_intensity"] == "aggressive"


def test_contour_terrain_pads_mountains_and_draping(tmp_path: Path):
    """Procedural contour terrain keeps spawn/ship/tether flat, adds mountains, and drapes assets."""
    cfg_gentle = resolve_training_config(
        level=1, scale="mini", terrain="contour", terrain_intensity="gentle")
    cfg_aggr = resolve_training_config(
        level=1, scale="mini", terrain="contour", terrain_intensity="aggressive")
    cfg_flat = resolve_training_config(level=1, scale="mini", terrain="flat")

    # Flat pads at spawn remain 0.0; outer rim reaches mountain relief (>= 10 m)
    assert gtw.evaluate_terrain_height(0.0, 0.0, cfg_gentle) == pytest.approx(0.0, abs=1e-6)
    assert gtw.evaluate_terrain_height(0.0, 0.0, cfg_aggr) == pytest.approx(0.0, abs=1e-6)
    assert gtw.evaluate_terrain_height(50.0, 50.0, cfg_flat) == 0.0
    outer_heights = [
        gtw.evaluate_terrain_height(x, y, cfg_gentle)
        for x in (-45.0, 65.0)
        for y in (-45.0, 45.0)
    ]
    assert max(outer_heights) >= 10.0

    # Aggressive produces stronger interior corridor relief than gentle
    corr_aggr = [gtw.evaluate_terrain_height(x, 0.0, cfg_aggr) for x in range(8, 25)]
    corr_gentle = [gtw.evaluate_terrain_height(x, 0.0, cfg_gentle) for x in range(8, 25)]
    assert max(corr_aggr) > max(corr_gentle) + 0.5

    # L3 big contour keeps clump/tether/ship-interior flat, while aggressive adds orbit-band ridges
    cfg_l3 = resolve_training_config(
        level=3, scale="big", terrain="contour", terrain_intensity="gentle")
    cfg_l3_aggr = resolve_training_config(level=3, scale="big", terrain="contour")
    assert cfg_l3_aggr.terrain_intensity == "aggressive"
    pts_l3 = gtw.compute_tether_points(cfg_l3)
    for q in pts_l3:
        assert gtw.evaluate_terrain_height(q[0], q[1], cfg_l3, pts_l3) == pytest.approx(0.0, abs=1e-6)
        assert gtw.evaluate_terrain_height(q[0], q[1], cfg_l3_aggr, pts_l3) == pytest.approx(0.0, abs=1e-6)
    assert gtw.evaluate_terrain_height(19.0, 0.0, cfg_l3_aggr, pts_l3) == pytest.approx(0.0, abs=1e-6)
    orbit_pts = [(19.0 + 12.0 * math.cos(a), 6.0 * math.sin(a)) for a in (0.0, 0.8, 1.6, 2.4, 3.1, 4.0, 5.2)]
    aggr_orbit = [gtw.evaluate_terrain_height(ox, oy, cfg_l3_aggr, pts_l3) for ox, oy in orbit_pts]
    gentle_orbit = [gtw.evaluate_terrain_height(ox, oy, cfg_l3, pts_l3) for ox, oy in orbit_pts]
    assert max(aggr_orbit) >= 1.8 and max(aggr_orbit) > max(gentle_orbit) + 0.8

    # Generated bundle uses sand_heightmap mesh visuals & collision, drapes cable, flat mode uses plane
    b_c = gtw.generate_world_bundle(cfg_aggr, tmp_path / "l1_aggr", MODELS_ROOT)
    w_c = ET.parse(b_c["world"]).getroot()
    sf = w_c.find("./world/model[@name='sand_heightmap']/link")
    assert sf is not None
    assert sf.find("./collision[@name='seafloor_collision']/geometry/mesh/uri") is not None
    assert sf.find("./visual[@name='seabed_sand_visual']") is not None
    assert sf.find("./visual[@name='seabed_mountains_visual']") is not None
    assert (tmp_path / "l1_aggr" / "seabed_collision.obj").is_file()
    assert (tmp_path / "l1_aggr" / "seabed_mountains.obj").is_file()
    cable_zs = [
        _parse_pose6(v.find("pose"))[2]
        for v in w_c.findall("./world/model[@name='subsea_cable']/link/visual")
    ]
    assert max(cable_zs) - min(cable_zs) > 0.5  # cable drapes up over ridges

    b_f = gtw.generate_world_bundle(cfg_flat, tmp_path / "l1_flat", MODELS_ROOT)
    w_f = ET.parse(b_f["world"]).getroot()
    assert w_f.find("./world/model[@name='sand_heightmap']/link/collision[@name='seafloor_collision']/geometry/plane") is not None

    # Procedural coral reef flora is batched visual-only (>= 40 visuals, 0 collisions)
    coral_m = w_c.find("./world/model[@name='coral_reef_flora']")
    assert coral_m is not None
    assert len(coral_m.findall("./link/visual")) >= 40
    assert len(coral_m.findall(".//collision")) == 0
