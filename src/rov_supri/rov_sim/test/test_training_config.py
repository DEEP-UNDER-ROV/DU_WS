"""Tests for rov_sim_training.training_config (Task 1)."""
import math
import sys
import warnings
from pathlib import Path

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from rov_sim_training.training_config import (  # noqa: E402
    SCALE_PRESETS,
    VISIBILITY_PRESETS,
    TrainingConfig,
    compute_tether_segments,
    point_to_obb_distance_2d,
    point_to_polyline_distance_2d,
    resolve_training_config,
)


def test_level_and_scale_defaults():
    c1 = resolve_training_config(level=1, scale="mini")
    assert isinstance(c1, TrainingConfig)
    assert (c1.visibility, c1.current_speed) == ("clear", 0.0)
    assert c1.use_tether is False and c1.sediment_plume is False
    assert c1.far_clip == 25.0
    assert c1.par_time_s == 120.0 and c1.max_time_s == 240.0
    assert c1.tether_segments == []
    assert c1.terrain == "contour" and c1.terrain_intensity == "aggressive"

    c2 = resolve_training_config(level=2, scale="mini")
    assert (c2.visibility, c2.current_speed) == ("murky", 0.20)
    assert c2.sediment_plume is True and c2.use_tether is False
    assert c2.current_dir == 90.0

    c3 = resolve_training_config(level=3, scale="mini")
    assert (c3.visibility, c3.current_speed) == ("murky", 0.25)
    assert c3.use_tether is True and c3.tether_length == 30.0
    assert c3.tether_mode == "uniform" and c3.tether_links == 30
    assert len(c3.tether_segments) == 30
    assert sum(c3.tether_segments) == pytest.approx(30.0, abs=1e-6)

    c4 = resolve_training_config(level=4, scale="mini")
    assert (c4.visibility, c4.current_speed) == ("heavy", 0.35)
    assert c4.current_gust is True and c4.tether_length == 32.0
    assert c4.tether_mode == "uniform" and c4.far_clip == 7.0
    assert c4.clump_pose[:2] == (-2.0, 0.0)
    assert len(c4.gates) == 3 and c4.cable_waypoints

    b3 = resolve_training_config(level=3, scale="big")
    assert b3.tether_length == 45.0 and b3.tether_mode == "graded"
    assert b3.par_time_s == 220.0 and b3.max_time_s == 420.0
    b4 = resolve_training_config(level=4, scale="big")
    assert b4.tether_length == 55.0 and b4.tether_mode == "graded"
    assert b4.far_clip == 10.0
    assert b4.par_time_s == 300.0 and b4.max_time_s == 540.0
    assert b4.ship_scale == 1.8 and c4.ship_scale == 1.0
    assert SCALE_PRESETS["big"]["ship_scale"] == 1.8

    # spawn pose, level names, per-level contents
    assert c1.spawn_pos == (0.0, 0.0, -15.5)
    assert [c.level_name for c in (c1, c2, c3, c4)] == [
        "rocks", "wreck", "wreck_rocks", "mission"]
    assert len(c1.gates) == 4 and c1.ship_pose is None and c1.ship_obb is None
    assert c2.ship_obb is not None and len(c2.markers) == 4
    assert len(c2.rock_placements) >= 20 and c2.clump_pose is None
    assert len(c3.rock_placements) >= 30 and c3.clump_pose is not None


def test_visibility_presets_expose_fog_coefficients():
    assert set(VISIBILITY_PRESETS) == {"clear", "murky", "heavy"}
    for p in VISIBILITY_PRESETS.values():
        r, g, b = p["beta_rgb"]
        assert r > g > b > 0.0
        assert all(isinstance(v, float) for v in p["beta_rgb"])
        assert len(p["bg_rgb"]) == 3
        assert all(isinstance(v, int) and 0 <= v <= 255 for v in p["bg_rgb"])
        for bg255, bg01 in zip(p["bg_rgb"], p["background"]):
            assert abs(bg255 - bg01 * 255.0) <= 1.0
    assert (VISIBILITY_PRESETS["clear"]["beta_rgb"][0]
            < VISIBILITY_PRESETS["murky"]["beta_rgb"][0]
            < VISIBILITY_PRESETS["heavy"]["beta_rgb"][0])


def test_launch_string_overrides_and_precedence():
    # ros2 launch passes everything as strings; "" selects preset default.
    cfg_fuel_auto = resolve_training_config(level=3, scale="big", ship_model="fuel")
    assert cfg_fuel_auto.ship_model == "fuel" and cfg_fuel_auto.terrain == "fuel"
    cfg_flat = resolve_training_config(
        level=1, ship_model="fuel", terrain="flat", terrain_intensity="aggressive")
    assert cfg_flat.terrain == "flat" and cfg_flat.terrain_intensity == "aggressive"

    cfg = resolve_training_config(
        level="2", scale="big", visibility="heavy", current_speed="0.5",
        current_dir="180", current_gust="true", use_tether="true",
        tether_links="20", tether_mode="graded", tether_length="40",
        sediment_plume="false", depth_fog="true", hud_overlay="false",
        ship_model="fuel", terrain="contour", terrain_intensity="aggressive")
    assert cfg.ship_model == "fuel"
    assert cfg.terrain == "contour" and cfg.terrain_intensity == "aggressive"
    assert cfg.level == 2 and cfg.visibility == "heavy"
    assert cfg.far_clip == 10.0 and cfg.current_speed == 0.5
    assert cfg.current_dir == 180.0 and cfg.current_gust is True
    assert cfg.use_tether is True and cfg.tether_links == 20
    assert cfg.tether_length == 40.0 and cfg.sediment_plume is False
    assert cfg.depth_fog is True and cfg.hud_overlay is False
    assert len(cfg.tether_segments) == 20
    assert sum(cfg.tether_segments) == pytest.approx(40.0, abs=1e-6)
    assert cfg.clump_pose is not None  # tether enabled on a no-tether level

    # tether_seg_len forces uniform and derives the link count
    cfg = resolve_training_config(
        level=4, scale="big", tether_seg_len="2.0")
    assert cfg.tether_mode == "uniform" and cfg.tether_links == 28
    assert len(cfg.tether_segments) == 28
    assert cfg.tether_segments[0] == pytest.approx(55.0 / 28)

    with pytest.warns(UserWarning):
        cfg = resolve_training_config(level=3, tether_links=200)
    assert cfg.tether_links == 60 and len(cfg.tether_segments) == 60

    # out-of-range links warn even when the tether is off (L1 default)
    for links, expect in ((200, 60), (2, 8)):
        with pytest.warns(UserWarning):
            cfg = resolve_training_config(level=1, tether_links=links)
        assert cfg.use_tether is False and cfg.tether_links == expect
        assert cfg.tether_segments == []
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert resolve_training_config(level=1).tether_links == 30


def test_tether_segments_uniform_graded_and_clamp():
    segs = compute_tether_segments(55.0, 30, "graded")
    assert len(segs) == 30
    assert sum(segs) == pytest.approx(55.0, abs=1e-6)
    assert all(a > b for a, b in zip(segs, segs[1:]))  # strictly decreasing
    assert segs[0] == pytest.approx(2.4, abs=0.15)
    assert 0.8 <= segs[-1] <= 1.0

    uni = compute_tether_segments(30.0, 30, "uniform")
    assert uni == pytest.approx([1.0] * 30)

    seg2 = compute_tether_segments(55.0, 30, "graded", seg_len=2.0)
    assert len(seg2) == 28  # round(55 / 2)
    assert seg2 == pytest.approx([55.0 / 28] * 28)

    with pytest.warns(UserWarning):
        assert len(compute_tether_segments(55.0, 200, "graded")) == 60
    with pytest.warns(UserWarning):
        assert len(compute_tether_segments(30.0, 2, "uniform")) == 8

    # every (length, links) combination: exact sum, strictly decreasing, > 0
    combos = [(20.0, 30), (30.0, 30), (32.0, 30), (45.0, 30), (100.0, 30),
              (55.0, 60), (30.0, 60), (30.0, 8), (55.0, 8), (45.0, 20)]
    combos += [(float(L), n) for L in range(8, 121, 7) for n in range(8, 61, 4)]
    for length, n in combos:
        s = compute_tether_segments(length, n, "graded")
        assert len(s) == n
        assert sum(s) == pytest.approx(length, abs=1e-6), (length, n)
        assert all(a > b for a, b in zip(s, s[1:])), (length, n)
        assert all(v > 0 for v in s), (length, n)


def test_invalid_overrides_raise_value_error():
    bad = [
        {"level": 5}, {"level": 0}, {"scale": "huge"},
        {"visibility": "foggy"}, {"sediment_mode": "4d"},
        {"current_speed": -0.5}, {"current_speed": "abc"},
        {"tether_seg_len": 0}, {"tether_seg_len": "-1"},
        {"tether_mode": "spiral"}, {"tether_length": 0},
        {"tether_links": "many"}, {"use_tether": "maybe"},
        {"gui_mode": "vr"}, {"ship_model": "cloud"},
        {"terrain": "mars"}, {"terrain_intensity": "extreme"},
        {"qgc_video_port": 70000},
        {"current_dir": float("nan")},
    ]
    for kwargs in bad:
        with pytest.raises(ValueError):
            resolve_training_config(**kwargs)
    with pytest.raises(ValueError):
        compute_tether_segments(30.0, 30, "spiral")
    with pytest.raises(ValueError):
        compute_tether_segments(-1.0, 30, "uniform")
    with pytest.raises(ValueError):
        compute_tether_segments(30.0, 30, "uniform", seg_len=0)
    for args, kw in (((True, 30, "uniform"), {}), ((30.0, True, "uniform"), {}),
                     ((30.0, None, "uniform"), {}), ((30.0, "x", "uniform"), {}),
                     ((30.0, 30, "uniform"), {"seg_len": True}),
                     ((30.0, 30, "uniform"), {"seg_len": "2"}),
                     ((float("nan"), 30, "uniform"), {})):
        with pytest.raises(ValueError):
            compute_tether_segments(*args, **kw)


def test_hull_obb_standoff_bow_and_stern_both_scales():
    for scale, half_len, half_wid in (("mini", 5.0, 1.6), ("big", 9.0, 2.75)):
        cfg = resolve_training_config(level=2, scale=scale)
        cx, cy, hl, hw, yaw = cfg.ship_obb
        assert (hl, hw) == (half_len, half_wid)
        for yaw_t in (yaw, yaw + 0.7):
            c, s = math.cos(yaw_t), math.sin(yaw_t)
            for lx, ly in ((hl + 2.0, 0.0), (-hl - 2.0, 0.0),
                           (0.0, hw + 2.0), (0.0, -hw - 2.0)):
                px = cx + lx * c - ly * s
                py = cy + lx * s + ly * c
                d = point_to_obb_distance_2d(px, py, cx, cy, hl, hw, yaw_t)
                assert d == pytest.approx(2.0, abs=1e-9)
                assert 1.5 <= d <= 6.0
        # inside the hull is 0.0 (never a false in-band stand-off)
        assert point_to_obb_distance_2d(
            cx + 4.0 * math.cos(yaw), cy + 4.0 * math.sin(yaw),
            cx, cy, half_len, half_wid, yaw) == 0.0

    # explicit axis-aligned mini hull from the spec
    assert point_to_obb_distance_2d(14.0, 1.0, 10.0, 1.0, 5.0, 1.6, 0.0) == 0.0
    # corner distance is euclidean
    assert point_to_obb_distance_2d(
        3.0 + 5.0, 4.0 + 1.6, 0.0, 0.0, 5.0, 1.6, 0.0) == pytest.approx(
        math.hypot(3.0, 4.0))


def test_polyline_distance_2d():
    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    assert point_to_polyline_distance_2d(5.0, 2.0, pts) == pytest.approx(2.0)
    assert point_to_polyline_distance_2d(12.5, 5.0, pts) == pytest.approx(2.5)
    assert point_to_polyline_distance_2d(13.0, -4.0, pts) == pytest.approx(5.0)
    assert point_to_polyline_distance_2d(5.0, 0.0, pts) == pytest.approx(0.0)
    assert point_to_polyline_distance_2d(1.0, 1.0, [(0.0, 0.0)]) == pytest.approx(
        math.sqrt(2.0))
    assert point_to_polyline_distance_2d(
        1.0, 1.0, [(0.0, 0.0), (0.0, 0.0)]) == pytest.approx(math.sqrt(2.0))
    with pytest.raises(ValueError):
        point_to_polyline_distance_2d(0.0, 0.0, [])


@pytest.mark.parametrize("scale", ["mini", "big"])
@pytest.mark.parametrize("level", [1, 2, 3, 4])
def test_layouts_are_deterministic_and_collision_free(scale, level):
    a = resolve_training_config(level=level, scale=scale)
    b = resolve_training_config(level=level, scale=scale)
    assert a == b

    sx, sy, _ = a.spawn_pos
    for rock in a.rock_placements:
        # nothing inside the spawn / clump footprint
        assert math.hypot(rock["x"] - sx, rock["y"] - sy) > rock["radius"] + 1.5
        if a.clump_pose is not None:
            assert math.hypot(rock["x"] - a.clump_pose[0],
                              rock["y"] - a.clump_pose[1]) > rock["radius"] + 1.5
        if a.ship_obb is not None:
            d = point_to_obb_distance_2d(rock["x"], rock["y"], *a.ship_obb)
            assert d > rock["radius"] + 1.0  # rocks never touch the hull

    # L2 keeps the 1.5-6.0 m inspection orbit clear while scattering dense seabed reef clusters
    if level == 2 and a.ship_obb is not None:
        for rock in a.rock_placements:
            assert point_to_obb_distance_2d(rock["x"], rock["y"], *a.ship_obb) > rock["radius"] + 5.8

    # pairwise rock channels stay navigable while ring placement stays organic (not an exact ellipse)
    if level in (3, 4):
        ring = [r for r in a.rock_placements if r.get("cluster") is not None]
        assert len(ring) == 9
        lo = 2.5 if scale == "mini" else 3.5
        n = len(ring)
        for i in range(n):
            r1, r2 = ring[i], ring[(i + 1) % n]
            gap = math.hypot(r1["x"] - r2["x"], r1["y"] - r2["y"]) \
                - r1["radius"] - r2["radius"]
            assert gap >= lo - 1e-6, (gap, lo)
        hull_dists = [point_to_obb_distance_2d(r["x"], r["y"], *a.ship_obb) for r in ring]
        assert max(hull_dists) - min(hull_dists) > 0.4  # non-uniform organic reef
        assert len(a.rock_placements) > 9  # includes satellite & valley outcrops

    if a.ship_obb is not None:
        hl = SCALE_PRESETS[scale]["ship_length"] / 2.0
        hw = SCALE_PRESETS[scale]["ship_width"] / 2.0
        assert a.ship_obb[2:4] == (hl, hw)
        assert len(a.markers) == 4

    if level in (1, 4):
        assert len(a.cable_waypoints) >= 3
        for g in a.gates:
            assert point_to_polyline_distance_2d(
                g["x"], g["y"], a.cable_waypoints) < 0.05
        widths = [g["width"] for g in a.gates]
        assert widths == sorted(widths, reverse=True)
        lo, hi = (1.8, 4.0) if scale == "mini" else (3.0, 5.0)
        assert all(lo <= w <= hi for w in widths)

    if level == 3 and scale == "mini":
        hull_gap = point_to_obb_distance_2d(-2.0, 0.0, *a.ship_obb)
        assert 7.0 <= hull_gap <= 9.0  # clump ~8 m off the hull


def test_no_hardcoded_home_paths():
    src = (PKG_ROOT / "rov_sim_training" / "training_config.py").read_text()
    needle = "/" + "home" + "/"
    assert needle not in src
    assert needle not in Path(__file__).read_text()
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        resolve_training_config(level=4, scale="big")  # no spurious warnings
