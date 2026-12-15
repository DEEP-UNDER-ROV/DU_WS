"""Unit tests for rov_sim_training.grader_core and pilot_grader helpers (Task 4)."""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from rov_sim_training.grader_core import PilotGrader  # noqa: E402
from rov_sim_training.training_config import (  # noqa: E402
    SEABED_Z,
    resolve_training_config,
)


def _meta_from_level(level: int, scale: str = "mini", **overrides) -> dict:
    """Build a _meta.json-compatible dict from resolve_training_config."""
    cfg = resolve_training_config(level=level, scale=scale)
    ship_center = list(cfg.ship_obb[:2]) if cfg.ship_obb else None
    meta = {
        "level": cfg.level,
        "level_name": cfg.level_name,
        "scale": cfg.scale,
        "visibility": cfg.visibility,
        "current_speed": cfg.current_speed,
        "current_dir": cfg.current_dir,
        "use_tether": cfg.use_tether,
        "spawn_pos": list(cfg.spawn_pos),
        "gates": [dict(g) for g in cfg.gates],
        "cable_waypoints": [list(w) for w in cfg.cable_waypoints],
        "ship_center": ship_center,
        "ship_obb": list(cfg.ship_obb) if cfg.ship_obb else None,
        "clump_pos": list(cfg.clump_pose[:3]) if cfg.clump_pose else None,
        "tether_length": float(cfg.tether_length) if cfg.use_tether else 0.0,
        "sediment_plume": cfg.sediment_plume,
        "sediment_mode": cfg.sediment_mode,
        "par_time_s": cfg.par_time_s,
        "max_time_s": cfg.max_time_s,
        "max_hits": 5,
    }
    meta.update(overrides)
    return meta


REQUIRED_STATUS_KEYS = {
    "state",
    "score",
    "grade",
    "hits",
    "max_hits",
    "gates_cleared",
    "gates_total",
    "cable_err_m",
    "orbit_pct",
    "standoff_m",
    "net_turns",
    "silt_level",
    "emit_3d",
    "warnings",
    "banner",
    "level",
    "level_name",
    "elapsed_s",
    "par_time_s",
    "current_speed",
    "current_dir",
    "visibility",
}


def test_l1_gate_sequence_and_cable_error():
    meta = _meta_from_level(1, "mini")
    grader = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")

    # Spawn at (0, 0, -15.5) -> READY
    st, alerts = grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    assert REQUIRED_STATUS_KEYS.issubset(st.keys())
    assert st["state"] == "READY"
    assert st["gates_cleared"] == 0
    assert st["gates_total"] == 4
    assert any("READY" in msg for _, msg in alerts)

    # Follow cable waypoints through gates 1..4 in order
    t = 1.0
    for wx, wy in meta["cable_waypoints"]:
        st, _ = grader.step(t, wx, wy, -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
        t += 1.0
        if st["state"] == "PASSED":
            break

    assert st["state"] == "PASSED"
    assert st["gates_cleared"] == 4
    assert st["score"] == 100
    assert st["grade"] == "A"
    assert "PASS" in st["banner"] and "A" in st["banner"]

    # Out-of-order: pass gate 1, detour around gate 2, cross gate 3 -> must NOT advance
    g2 = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")
    g2.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    gates = meta["gates"]
    st, _ = g2.step(2.0, gates[0]["x"], gates[0]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["gates_cleared"] == 1

    # Detour wide past gate 2 (index 1) and cross gate 3 (index 2)
    g2.step(4.0, gates[1]["x"], gates[1]["y"] + 8.0, -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    g2.step(5.0, gates[2]["x"] - 1.0, gates[2]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    st, _ = g2.step(6.0, gates[2]["x"] + 0.5, gates[2]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["gates_cleared"] == 1
    assert st["state"] == "ACTIVE"

    # Now return and pass gate 2, then gate 3, then gate 4 -> PASSED
    g2.step(8.0, gates[1]["x"] - 1.0, gates[1]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    st, _ = g2.step(9.0, gates[1]["x"] + 0.5, gates[1]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["gates_cleared"] == 2
    g2.step(10.0, gates[2]["x"] - 1.0, gates[2]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    st, _ = g2.step(11.0, gates[2]["x"] + 0.5, gates[2]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["gates_cleared"] == 3
    g2.step(12.0, gates[3]["x"] - 1.0, gates[3]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    st, _ = g2.step(13.0, gates[3]["x"] + 0.5, gates[3]["y"], -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["gates_cleared"] == 4
    assert st["state"] == "PASSED"

    # Persistent 2.8 m lateral cable offset -> deducts -10 ((2.8 - 0.8) * 5 = 10)
    straight_meta = _meta_from_level(
        1,
        "mini",
        cable_waypoints=[[0.0, 0.0], [30.0, 0.0]],
        gates=[
            {"index": i, "x": 6.0 * (i + 1), "y": 0.0, "yaw": 0.0, "width": 7.0}
            for i in range(4)
        ],
    )
    g3 = PilotGrader(straight_meta, sediment_plume=False, sediment_mode="hybrid")
    g3.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    for k in range(1, 26):
        st, _ = g3.step(float(k), float(k), 2.8, -15.5, 0.0, 1.0, 0.0, 0.0, 1.5)
        if st["state"] == "PASSED":
            break
    assert st["state"] == "PASSED"
    assert st["cable_err_m"] == pytest.approx(2.8, abs=1e-3)
    assert st["score"] == 90
    assert st["grade"] == "A"


def test_collision_debounce_and_instant_fail():
    meta = _meta_from_level(1, "mini")
    grader = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    grader.step(1.0, 1.0, 0.0, -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)

    # Self / tether contacts must be ignored
    assert grader.record_contact(1.5, "rov_tether::link_2::collision") == []
    assert grader.record_contact(1.6, "udin_rov_pilot::base_link::base_link_collision") == []

    # Two rock contacts 0.3 s apart -> debounced to 1 hit (-10)
    a1 = grader.record_contact(2.0, "rock_medium_0::link::collision")
    a2 = grader.record_contact(2.3, "rock_medium_1::link::collision")
    assert len(a1) == 1
    assert a2 == []
    st, _ = grader.step(2.5, 1.2, 0.0, -15.5, 0.0, 0.2, 0.0, 0.0, 1.5)
    assert st["hits"] == 1
    assert st["score"] == 90
    assert st["state"] == "ACTIVE"

    # 5 more debounced hits (total 6 > max_hits=5) -> instant FAILED (COLLISION LIMIT)
    t = 4.0
    for i in range(5):
        alerts = grader.record_contact(t, f"rock_large_{i}::link::collision")
        t += 2.0
    st, _ = grader.step(t, 1.5, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    assert st["hits"] == 6
    assert st["state"] == "FAILED"
    assert st["grade"] == "FAIL"
    assert "COLLISION LIMIT" in st["banner"]
    assert any("COLLISION LIMIT" in msg for _, msg in alerts)


def test_l3_orbit_unwind_gate_and_wrap_branch_cut():
    # --- L3: continuous branch-cut tracking + unwind gate ---
    meta_l3 = _meta_from_level(3, "mini")
    cx, cy, hl, hw, _ = meta_l3["ship_obb"]
    grader = PilotGrader(meta_l3, sediment_plume=False, sediment_mode="hybrid")
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)

    # Approach to west side (azimuth = pi) at valid OBB standoff (1.5-6.0 m at all azimuths)
    rx = hl + 3.0
    ry = hw + 3.0
    t = 1.0

    def orbit_pt(polar_az: float) -> tuple[float, float, float]:
        # Place point on the bounding ellipse at exact polar azimuth around ship_center
        c, s = math.cos(polar_az), math.sin(polar_az)
        r = (rx * ry) / math.hypot(ry * c, rx * s)
        x = cx + r * c
        y = cy + r * s
        yaw = math.atan2(cy - y, cx - x)
        return x, y, yaw

    # Orbit CCW from pi across the -pi/+pi branch cut for +1.05 full turns
    n_steps = 42  # 40 steps = 1.0 turn, 42 steps = 1.05 turns
    for i in range(n_steps + 1):
        theta = math.pi + 2.0 * math.pi * (i / 40.0)
        x, y, yaw = orbit_pt(theta)
        st, _ = grader.step(t, x, y, -15.5, yaw, 0.4, 0.0, 0.0, 1.5)
        t += 0.5
        if i == 40:
            # Exactly +1.0 turn after crossing -pi/+pi continuously without jump
            assert st["net_turns"] == pytest.approx(1.0, abs=0.02)

    assert st["orbit_pct"] == 100.0
    assert st["net_turns"] == pytest.approx(1.05, abs=0.02)
    assert st["state"] == "ACTIVE"
    assert "UNWIND TETHER" in st["warnings"]
    assert "TETHER WRAP" in st["warnings"]

    # Unwind CW back down to 0.40 turns -> transitions to PASSED with score 100
    cur_theta = math.pi + 2.0 * math.pi * 1.05
    target_theta = math.pi + 2.0 * math.pi * 0.40
    for k in range(1, 30):
        frac = k / 29.0
        theta = cur_theta + frac * (target_theta - cur_theta)
        x, y, yaw = orbit_pt(theta)
        st, _ = grader.step(t, x, y, -15.5, yaw, 0.4, 0.0, 0.0, 1.5)
        t += 0.5
        if st["state"] == "PASSED":
            break

    assert st["state"] == "PASSED"
    assert abs(st["net_turns"]) <= 0.6
    assert st["score"] == 100
    assert st["grade"] == "A"

    # --- L4: returning to start zone with net_turns=1.0 finishes with -10 penalty ---
    meta_l4 = _meta_from_level(4, "mini")
    cx4, cy4, hl4, hw4, _ = meta_l4["ship_obb"]
    g4 = PilotGrader(meta_l4, sediment_plume=False, sediment_mode="hybrid")
    g4.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)

    t = 1.0
    # Clear all approach gates along cable
    for wx, wy in meta_l4["cable_waypoints"]:
        st, _ = g4.step(t, wx, wy, -15.5, 0.0, 0.6, 0.0, 0.0, 1.5)
        t += 0.5
    assert st["gates_cleared"] == len(meta_l4["gates"])

    # Orbit ship CCW by +1.0 full turn (starting at azimuth = pi)
    rx4, ry4 = hl4 + 3.0, hw4 + 3.0
    for i in range(41):
        theta = math.pi + 2.0 * math.pi * (i / 40.0)
        c, s = math.cos(theta), math.sin(theta)
        r = (rx4 * ry4) / math.hypot(ry4 * c, rx4 * s)
        x = cx4 + r * c
        y = cy4 + r * s
        yaw = math.atan2(cy4 - y, cx4 - x)
        st, _ = g4.step(t, x, y, -15.5, yaw, 0.5, 0.0, 0.0, 1.5)
        t += 0.5

    assert st["orbit_pct"] == 100.0
    assert st["net_turns"] == pytest.approx(1.0, abs=0.05)
    assert st["state"] == "ACTIVE"
    assert "UNWIND TETHER" in st["warnings"]

    # Return straight west to start zone (x <= 1.5) without unwinding (azimuth stays ~pi)
    for x in [10.0, 6.0, 3.0, 1.0]:
        st, _ = g4.step(t, x, 0.0, -15.5, math.pi, -0.5, 0.0, 0.0, 1.5)
        t += 1.0

    assert st["state"] == "PASSED"
    assert st["net_turns"] == pytest.approx(1.0, abs=0.05)
    assert st["score"] == 90
    assert st["grade"] == "A"


def test_snag_stall_warning_and_fail():
    meta = _meta_from_level(3, "mini")
    # clump_pos is (-2.0, 0.0, -16.75), tether_length is 30.0 -> 0.94 * 30 = 28.2 m
    grader = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    # Become ACTIVE near stretched position (distance from clump = 29.0 m > 28.2 m)
    st, _ = grader.step(1.0, 27.0, 0.0, -15.5, 0.0, 0.02, 0.0, 0.0, 1.5)
    assert st["state"] == "ACTIVE"
    assert "SNAG!" not in st["warnings"]

    # Stall for 7 s -> no warning yet
    st, _ = grader.step(8.0, 27.0, 0.0, -15.5, 0.0, 0.02, 0.0, 0.0, 1.5)
    assert "SNAG!" not in st["warnings"]
    assert st["state"] == "ACTIVE"

    # Past 8 s continuous stall (t=9.5 -> 8.5 s stalled) -> SNAG! warning
    st, alerts = grader.step(9.5, 27.0, 0.0, -15.5, 0.0, 0.02, 0.0, 0.0, 1.5)
    assert "SNAG!" in st["warnings"]
    assert any("SNAG" in msg for _, msg in alerts)
    assert st["state"] == "ACTIVE"

    # Past 20 s continuous stall (t=21.5 -> 20.5 s stalled) -> FAILED
    st, alerts = grader.step(21.5, 27.0, 0.0, -15.5, 0.0, 0.02, 0.0, 0.0, 1.5)
    assert st["state"] == "FAILED"
    assert st["grade"] == "FAIL"
    assert "SNAG" in st["banner"]
    assert any("SNAG" in msg for _, msg in alerts)


def test_sediment_trigger_decay_and_atomic_save(tmp_path: Path):
    meta = _meta_from_level(2, "mini")
    grader = PilotGrader(
        meta,
        sediment_plume=True,
        sediment_mode="hybrid",
        log_dir=tmp_path,
    )

    # Never reached ACTIVE -> finalize_and_save returns None
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    assert grader.finalize_and_save() is None
    assert list(tmp_path.iterdir()) == []

    # Fly low (altitude=0.6 m) at speed=0.5 m/s -> ramps silt_level > 0.1 & emit_3d=True
    t = 0.0
    for k in range(1, 11):
        t = k * 0.2
        st, _ = grader.step(t, 0.1 * k, 0.0, SEABED_Z + 0.6, 0.0, 0.5, 0.0, 0.0, 0.6)
    assert st["state"] == "ACTIVE"
    assert st["silt_level"] > 0.1
    assert st["emit_3d"] is True
    assert "SILT" in st["warnings"]
    peak_before_decay = st["silt_level"]

    # Hover at 2.0 m -> decays smoothly with tau ~3.5 s
    t_decay_start = t
    for k in range(1, 36):  # 3.5 s in 0.1 s steps
        t = t_decay_start + k * 0.1
        st, _ = grader.step(t, 1.0, 0.0, SEABED_Z + 2.0, 0.0, 0.0, 0.0, 0.0, 2.0)
    expected = peak_before_decay * math.exp(-3.5 / 3.5)
    assert st["silt_level"] == pytest.approx(expected, rel=0.05)

    # Continue hovering until settled below 0.1 -> emit_3d becomes False
    for k in range(1, 80):
        t += 0.2
        st, _ = grader.step(t, 1.0, 0.0, SEABED_Z + 2.0, 0.0, 0.0, 0.0, 0.0, 2.0)
    assert st["silt_level"] < 0.1
    assert st["emit_3d"] is False

    # Seabed contact spikes silt_level = 1.0
    grader.record_contact(t + 0.1, "sand_heightmap::link::seafloor_collision")
    st, _ = grader.step(t + 0.1, 1.0, 0.0, SEABED_Z + 0.1, 0.0, 0.0, 0.0, 0.0, 0.1)
    assert st["silt_level"] == pytest.approx(1.0, abs=1e-6)
    assert st["emit_3d"] is True

    # Atomic save writes valid JSON and header+row summary.csv
    report_path = grader.finalize_and_save(reason="test_end")
    assert report_path is not None
    assert report_path.exists()
    assert report_path.name.startswith("run_") and report_path.name.endswith("_l2.json")

    data = json.loads(report_path.read_text(encoding="utf-8"))
    assert data["level"] == 2
    assert data["hits"] == 1
    assert data["peak_silt_level"] == pytest.approx(1.0, abs=1e-6)

    csv_path = tmp_path / "summary.csv"
    assert csv_path.exists()
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.reader(f))
    assert len(rows) == 2  # header + 1 row
    assert "level" in rows[0] and "score" in rows[0]
    assert rows[1][rows[0].index("level")] == "2"

    # Idempotent: second finalize_and_save does not duplicate rows
    assert grader.finalize_and_save(reason="duplicate") == report_path
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        assert len(list(csv.reader(f))) == 2
    # No leftover temporary files
    assert not any(p.name.startswith(".tmp_") for p in tmp_path.iterdir())


def test_overtime_timeout_l2_and_2d_sediment_mode():
    # L2 with sediment_mode="2d": silt ramps, emit_3d stays False, overtime capped at -20
    meta = _meta_from_level(2, "mini", par_time_s=10.0, max_time_s=200.0)
    cx, cy, hl, hw, _ = meta["ship_obb"]
    grader = PilotGrader(meta, sediment_plume=True, sediment_mode="2d")
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    grader.step(1.0, 1.0, 0.0, SEABED_Z + 0.5, 0.0, 0.5, 0.0, 0.0, 0.5)
    st, _ = grader.step(2.0, 1.5, 0.0, SEABED_Z + 0.5, 0.0, 0.5, 0.0, 0.0, 0.5)
    assert st["silt_level"] > 0.1
    assert st["emit_3d"] is False

    # Orbit all 8 sectors at t=111.0 (elapsed=110s -> 100s over par -> capped at -20 -> score=80, grade=B)
    rx, ry = hl + 3.0, hw + 3.0
    t = 100.0
    for i in range(16):
        az = math.pi + 2.0 * math.pi * (i / 16.0)
        c, s = math.cos(az), math.sin(az)
        r = (rx * ry) / math.hypot(ry * c, rx * s)
        st, _ = grader.step(t, cx + r * c, cy + r * s, -15.5, 0.0, 0.3, 0.0, 0.0, 1.5)
        t += 1.0
        if st["state"] == "PASSED":
            break
    assert st["state"] == "PASSED"
    assert st["score"] == 80
    assert st["grade"] == "B"

    # Exceeding max_time_s triggers instant FAILED (TIME LIMIT)
    g_timeout = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")
    g_timeout.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    g_timeout.step(1.0, 1.0, 0.0, -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    st, alerts = g_timeout.step(205.0, 1.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    assert st["state"] == "FAILED"
    assert st["grade"] == "FAIL"
    assert "TIME LIMIT" in st["banner"]
    assert any("TIME LIMIT" in msg for _, msg in alerts)


def test_pilot_grader_cli_helpers(tmp_path: Path):
    scripts_dir = PKG_ROOT / "scripts"
    if str(scripts_dir) not in sys.path:
        sys.path.insert(0, str(scripts_dir))
    import pilot_grader as pg

    # Quaternion -> yaw
    assert pg.quat_to_yaw(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0, abs=1e-6)
    s45 = math.sin(math.pi / 4.0)
    assert pg.quat_to_yaw(0.0, 0.0, s45, s45) == pytest.approx(math.pi / 2.0, abs=1e-6)

    # Rangefinder filtering
    assert pg.extract_rangefinder_altitude([math.inf, math.nan, 0.01, 1.4, 2.1]) == pytest.approx(1.4)
    assert pg.extract_rangefinder_altitude([math.inf, math.nan, -1.0]) is None

    # Contact collider selection
    assert (
        pg.pick_contact_collider(
            "udin_rov_pilot::base_link::base_link_collision",
            "sand_heightmap::link::seafloor_collision",
        )
        == "sand_heightmap::link::seafloor_collision"
    )
    assert (
        pg.pick_contact_collider(
            "udin_rov_pilot::base_link::base_link_collision",
            "rov_tether::link_29::collision",
        )
        is None
    )

    # wait_for_meta reads valid JSON and times out on missing file
    meta_file = tmp_path / "rov_train_l1_meta.json"
    meta_file.write_text(json.dumps({"level": 1, "level_name": "rocks"}), encoding="utf-8")
    loaded = pg.wait_for_meta(meta_file, timeout_s=1.0)
    assert loaded["level"] == 1
    with pytest.raises(TimeoutError):
        pg.wait_for_meta(tmp_path / "missing_meta.json", timeout_s=0.15)

    # Scorecard line formats cleanly
    meta = _meta_from_level(1, "mini")
    st = PilotGrader(meta, False, "hybrid").status_dict()
    line = pg.format_scorecard_line(st)
    assert "[READY]" in line and "LVL 1 (rocks)" in line


def test_ready_contacts_do_not_count_or_fail_and_preserve_silt_spike():
    meta = _meta_from_level(2, "mini", max_hits=2)
    grader = PilotGrader(meta, sediment_plume=True, sediment_mode="hybrid")
    st, _ = grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    assert st["state"] == "READY"
    assert st["silt_level"] == pytest.approx(0.0)

    # Repeated debounced contacts while still READY must NOT increment hits or fail
    for i in range(4):
        alerts = grader.record_contact(2.0 * (i + 1), f"rock_medium_{i}::link::collision")
        assert alerts == []
    st = grader.status_dict()
    assert st["state"] == "READY"
    assert st["hits"] == 0
    assert grader.hit_events == []

    # Seabed contact while READY still spikes silt_level & emit_3d without counting as a hit
    alerts = grader.record_contact(10.0, "sand_heightmap::link::seafloor_collision")
    assert alerts == []
    st = grader.status_dict()
    assert st["state"] == "READY"
    assert st["hits"] == 0
    assert st["silt_level"] == pytest.approx(1.0, abs=1e-6)
    assert st["emit_3d"] is True


def test_collision_limit_refreshes_elapsed_s_without_extra_step():
    meta = _meta_from_level(1, "mini", max_hits=2, par_time_s=10.0)
    grader = PilotGrader(meta, sediment_plume=False, sediment_mode="hybrid")
    grader.step(0.0, 0.0, 0.0, -15.5, 0.0, 0.0, 0.0, 0.0, 1.5)
    # Transition READY -> ACTIVE at t=1.0
    st, _ = grader.step(1.0, 1.0, 0.0, -15.5, 0.0, 0.5, 0.0, 0.0, 1.5)
    assert st["state"] == "ACTIVE"
    assert st["elapsed_s"] == pytest.approx(0.0)

    # Last step() was at t=2.0 (elapsed_s == 1.0)
    st, _ = grader.step(2.0, 1.2, 0.0, -15.5, 0.0, 0.2, 0.0, 0.0, 1.5)
    assert st["elapsed_s"] == pytest.approx(1.0)

    # Hit max_hits + 1 in ACTIVE at later timestamps without calling step() again
    grader.record_contact(5.0, "rock_large_0::link::collision")
    grader.record_contact(10.0, "rock_large_1::link::collision")
    alerts = grader.record_contact(27.0, "rock_large_2::link::collision")

    assert any("COLLISION LIMIT" in msg for _, msg in alerts)
    st = grader.status_dict()
    assert st["state"] == "FAILED"
    assert st["fail_reason"] == "COLLISION LIMIT"
    assert st["hits"] == 3
    assert st["elapsed_s"] == pytest.approx(26.0, abs=1e-2)
    # Score reflects 3 hits (-30) and 16.0 s overtime * 0.25/s (-4.0 -> 66)
    assert st["score"] == 66
    assert st["grade"] == "FAIL"


