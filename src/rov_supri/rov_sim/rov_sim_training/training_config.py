"""Pilot training configuration: levels, scales, visibility, tether solver, 2D geometry.

Pure-Python (stdlib only) so the world generator, grader, video bridge and
launch helpers can all import it without ROS or Gazebo.

Conventions
-----------
* World frame: +X forward from spawn, +Y left, +Z up; water surface ``z = 0``,
  seabed ``z = SEABED_Z``.
* ``ship_obb`` is ``(cx, cy, half_len, half_wid, yaw)`` -- the argument order of
  :func:`point_to_obb_distance_2d` after ``(px, py)``, so callers can write
  ``point_to_obb_distance_2d(x, y, *cfg.ship_obb)``.
* ``ship_pose`` / ``clump_pose`` are ``(x, y, z, yaw)``; ``z`` is the seabed
  contact level (model origin at its base) for ship/rocks/markers, and the box
  centre for the clump weight.
* ``gates`` is a list of dicts ``{index, x, y, yaw, width}`` (yaw = travel
  heading), ``cable_waypoints`` a list of 2D ``(x, y)`` tuples laid at
  ``CABLE_Z``, ``rock_placements`` a list of dicts
  ``{model, x, y, z, yaw, scale, radius, cluster}`` (``cluster`` is the ring
  index for ring rocks, ``None`` for gate-flank rocks) and ``markers`` a list of
  dicts ``{name, x, y, z}``.
"""
from __future__ import annotations

import math
import warnings
from dataclasses import dataclass, field
from typing import Any, Optional

SEABED_Z = -17.0
CABLE_Z = -16.95
SPAWN_POS = (0.0, 0.0, -15.5)
CLUMP_XY = (-2.0, 0.0)
CLUMP_Z = SEABED_Z + 0.25  # 1.0 x 1.0 x 0.5 m block resting on the seabed

TETHER_LINKS_MIN = 8
TETHER_LINKS_MAX = 60
GRADED_HEAD_LEN = 2.4  # anchor (clump) end of a graded tether
GRADED_TAIL_LEN = 0.9  # ROV tail end of a graded tether
GRADED_MIN_MEAN = 1.15  # below this mean link length use the linear taper
GRADED_P_MIN, GRADED_P_MAX = 0.05, 4.0  # well-conditioned power-law exponents

LEVEL_NAMES = {1: "rocks", 2: "wreck", 3: "wreck_rocks", 4: "mission"}
SEDIMENT_MODES = ("hybrid", "3d", "2d")
TETHER_MODES = ("uniform", "graded")
GUI_MODES = ("fpv_chase", "chase", "headless")
SHIP_MODELS = ("local", "fuel")
TERRAIN_MODES = ("auto", "contour", "fuel", "flat")
TERRAIN_INTENSITIES = ("auto", "gentle", "aggressive")

# Beer-Lambert coefficients (1/m) satisfy beta_r > beta_g > beta_b (red fades
# first); bg_rgb is the 0..255 form of `background`. far_clip_big applies when
# scale == "big".
VISIBILITY_PRESETS: dict[str, dict[str, Any]] = {
    "clear": {
        "far_clip": 25.0, "far_clip_big": 25.0,
        "ambient": (0.30, 0.42, 0.50), "background": (0.05, 0.25, 0.38),
        "bg_rgb": (13, 64, 97), "sun_intensity": 0.8,
        "beta_rgb": (0.21, 0.084, 0.048),
    },
    "murky": {
        "far_clip": 12.0, "far_clip_big": 12.0,
        "ambient": (0.18, 0.26, 0.30), "background": (0.04, 0.17, 0.22),
        "bg_rgb": (10, 43, 56), "sun_intensity": 0.4,
        "beta_rgb": (0.35, 0.14, 0.08),
    },
    "heavy": {
        "far_clip": 7.0, "far_clip_big": 10.0,
        "ambient": (0.10, 0.14, 0.16), "background": (0.03, 0.11, 0.12),
        "bg_rgb": (8, 28, 31), "sun_intensity": 0.2,
        "beta_rgb": (0.63, 0.252, 0.144),
    },
}

# par/max time are (par, max) seconds per level.
SCALE_PRESETS: dict[str, dict[str, Any]] = {
    "mini": {
        "ship_scale": 1.0, "ship_length": 10.0, "ship_width": 3.2,
        "tether_mode": "uniform",
        "tether_length": {1: 30.0, 2: 30.0, 3: 30.0, 4: 32.0},
        "times": {1: (120.0, 240.0), 2: (150.0, 300.0),
                  3: (180.0, 360.0), 4: (240.0, 450.0)},
        "ring_offset": 3.5, "ring_gap": 3.0,  # channel window 2.5-3.5 m
        "flank_scale": 1.0,
        "l1_gates": ([6.0, 12.0, 18.0, 24.0], [4.0, 3.33, 2.67, 2.0]),
        "l1_cable": (1.5, 16.0),  # (amplitude, wavelength)
        "l4_gates": ([2.5, 5.0, 7.5], [3.0, 2.5, 2.0]),
        "l4_cable": (0.8, 10.0),
        "ship_cx": {2: 11.0, 3: 11.0, 4: 19.0},
    },
    "big": {
        "ship_scale": 1.8, "ship_length": 18.0, "ship_width": 5.5,
        "tether_mode": "graded",
        "tether_length": {1: 45.0, 2: 45.0, 3: 45.0, 4: 55.0},
        "times": {1: (150.0, 300.0), 2: (180.0, 360.0),
                  3: (220.0, 420.0), 4: (300.0, 540.0)},
        "ring_offset": 5.5, "ring_gap": 4.2,  # channel window 3.5-5.0 m
        "flank_scale": 1.5,
        "l1_gates": ([9.0, 18.0, 27.0, 36.0], [5.0, 4.33, 3.67, 3.0]),
        "l1_cable": (2.5, 28.0),
        "l4_gates": ([4.5, 9.0, 13.5], [4.0, 3.5, 3.0]),
        "l4_cable": (1.2, 18.0),
        "ship_cx": {2: 19.0, 3: 19.0, 4: 34.0},
    },
}

# level -> (visibility, speed, use_tether, sediment_plume, gust)
LEVEL_PRESETS: dict[int, dict[str, Any]] = {
    1: {"visibility": "clear", "current_speed": 0.0, "use_tether": False,
        "sediment_plume": False, "current_gust": False},
    2: {"visibility": "murky", "current_speed": 0.20, "use_tether": False,
        "sediment_plume": True, "current_gust": False},
    3: {"visibility": "murky", "current_speed": 0.25, "use_tether": True,
        "sediment_plume": True, "current_gust": False},
    4: {"visibility": "heavy", "current_speed": 0.35, "use_tether": True,
        "sediment_plume": True, "current_gust": True},
}

_ROCK_NATIVE_DIAMETER = {"rock_small": 1.2, "rock_medium": 2.4, "rock_large": 3.8}
_RING_CLUSTERS = 9


@dataclass
class TrainingConfig:
    level: int
    level_name: str
    scale: str
    visibility: str
    far_clip: float
    ambient: tuple[float, float, float]
    background: tuple[float, float, float]
    sun_intensity: float
    current_speed: float
    current_dir: float
    current_gust: bool
    use_tether: bool
    tether_links: int
    tether_mode: str
    tether_length: float
    tether_segments: list[float]
    sediment_plume: bool
    sediment_mode: str
    depth_fog: bool
    hud_overlay: bool
    grading: bool
    qgc_video_port: int
    qgc_mavlink_port: int
    gui_mode: str
    par_time_s: float
    max_time_s: float
    ship_scale: float
    ship_model: str = "local"
    terrain: str = "contour"
    terrain_intensity: str = "gentle"
    spawn_pos: tuple[float, float, float] = SPAWN_POS
    ship_pose: Optional[tuple[float, float, float, float]] = None
    ship_obb: Optional[tuple[float, float, float, float, float]] = None
    clump_pose: Optional[tuple[float, float, float, float]] = None
    gates: list[dict[str, Any]] = field(default_factory=list)
    cable_waypoints: list[tuple[float, float]] = field(default_factory=list)
    rock_placements: list[dict[str, Any]] = field(default_factory=list)
    markers: list[dict[str, Any]] = field(default_factory=list)


# --------------------------------------------------------------------------
# 2D geometry
# --------------------------------------------------------------------------
def point_to_obb_distance_2d(px: float, py: float, cx: float, cy: float,
                             half_len: float, half_wid: float,
                             yaw: float) -> float:
    """Distance from a point to an oriented box (0.0 inside or on the edge).

    ``yaw`` rotates the box's long (half_len) axis from +X, counter-clockwise.
    """
    dx, dy = px - cx, py - cy
    c, s = math.cos(yaw), math.sin(yaw)
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    ox = max(abs(lx) - half_len, 0.0)
    oy = max(abs(ly) - half_wid, 0.0)
    return math.hypot(ox, oy)


def point_to_polyline_distance_2d(px: float, py: float,
                                  points: list) -> float:
    """Minimum distance from a point to a polyline (>= 1 vertex)."""
    pts = list(points)
    if not pts:
        raise ValueError("polyline needs at least one point")
    if len(pts) == 1:
        return math.hypot(px - pts[0][0], py - pts[0][1])
    best = math.inf
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        vx, vy = x2 - x1, y2 - y1
        seg2 = vx * vx + vy * vy
        if seg2 <= 1e-18:
            d = math.hypot(px - x1, py - y1)
        else:
            t = max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / seg2))
            d = math.hypot(px - (x1 + t * vx), py - (y1 + t * vy))
        best = min(best, d)
    return best


# --------------------------------------------------------------------------
# Tether segment solver
# --------------------------------------------------------------------------
def _is_real(v: Any) -> bool:
    """True for finite int/float (bool and non-numeric types are rejected)."""
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and math.isfinite(v))


def _clamp_links(links: int) -> int:
    clamped = max(TETHER_LINKS_MIN, min(TETHER_LINKS_MAX, links))
    if clamped != links:
        warnings.warn(
            f"tether_links={links} out of range; clamped to {clamped} "
            f"(allowed {TETHER_LINKS_MIN}-{TETHER_LINKS_MAX})", stacklevel=3)
    return clamped


def _graded_profile(total: float, n: int) -> list:
    """Strictly decreasing lengths (index 0 = anchor end) summing to ``total``."""
    mean = total / n
    head, tail = GRADED_HEAD_LEN, GRADED_TAIL_LEN
    segs = None
    if GRADED_MIN_MEAN < mean < head:
        # s_i = tail + (head - tail) * (1 - i/(n-1))**p ; mean(u**p) is
        # monotonically decreasing in p, so bisect p to hit the target mean.
        target = (mean - tail) / (head - tail)
        us = [1.0 - i / (n - 1) for i in range(n)]

        def avg(p: float) -> float:
            return sum(u ** p for u in us) / n

        lo, hi = 1e-6, 1e3
        for _ in range(200):
            mid = 0.5 * (lo + hi)
            if avg(mid) > target:
                lo = mid
            else:
                hi = mid
        p = 0.5 * (lo + hi)
        # Extreme exponents flatten one end of the profile to equal floats, so
        # only accept a well-conditioned solution.
        if GRADED_P_MIN <= p <= GRADED_P_MAX:
            segs = [tail + (head - tail) * u ** p for u in us]
    if segs is None:  # outside the nominal range: linear taper about the mean
        segs = [mean * (1.45 - 0.9 * i / (n - 1)) for i in range(n)]
    scale = total / sum(segs)
    return [s * scale for s in segs]


def compute_tether_segments(total_length: float, links: int, mode: str,
                            seg_len: Optional[float] = None) -> list:
    """Per-link lengths (metres), index 0 at the anchor, -1 at the ROV tail.

    * ``uniform``: ``links`` equal segments.
    * ``graded``: strictly decreasing from ~2.4 m (anchor) to ~0.8-1.0 m (tail).
    * ``seg_len`` given: forces uniform with ``round(total/seg_len)`` links.
    The link count is clamped to [8, 60] with a warning.
    """
    if mode not in TETHER_MODES:
        raise ValueError(f"tether_mode must be one of {TETHER_MODES}, got {mode!r}")
    if not _is_real(total_length) or total_length <= 0:
        raise ValueError(f"tether length must be a number > 0, got {total_length!r}")
    if seg_len is not None:
        if not _is_real(seg_len) or seg_len <= 0:
            raise ValueError(f"tether_seg_len must be a number > 0, got {seg_len!r}")
        links = _clamp_links(int(round(total_length / seg_len)))
        mode = "uniform"
    else:
        if not _is_real(links) or int(links) != links:
            raise ValueError(f"tether_links must be an integer, got {links!r}")
        links = _clamp_links(int(links))
    total = float(total_length)
    if mode == "uniform":
        return [total / links] * links
    return _graded_profile(total, links)


# --------------------------------------------------------------------------
# Argument parsing helpers (ros2 launch hands everything over as strings)
# --------------------------------------------------------------------------
def _blank(v: Any) -> bool:
    return v is None or (isinstance(v, str) and v.strip() == "")


def _parse_bool(name: str, v: Any, default: Any) -> Any:
    if _blank(v):
        return default
    if isinstance(v, bool):
        return v
    if isinstance(v, str):
        t = v.strip().lower()
        if t in ("true", "1", "yes", "on"):
            return True
        if t in ("false", "0", "no", "off"):
            return False
    raise ValueError(f"{name} must be a boolean (true/false), got {v!r}")


def _parse_float(name: str, v: Any, default: Any = None) -> Any:
    if _blank(v):
        return default
    if isinstance(v, bool):
        raise ValueError(f"{name} must be a number, got {v!r}")
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number, got {v!r}") from None
    if not math.isfinite(f):
        raise ValueError(f"{name} must be finite, got {v!r}")
    return f


def _parse_int(name: str, v: Any, default: Any = None) -> Any:
    if _blank(v):
        return default
    if isinstance(v, bool):
        raise ValueError(f"{name} must be an integer, got {v!r}")
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be an integer, got {v!r}") from None
    if not math.isfinite(f) or f != int(f):
        raise ValueError(f"{name} must be an integer, got {v!r}")
    return int(f)


def _parse_choice(name: str, v: Any, choices: Any, default: Any = None) -> Any:
    if _blank(v):
        return default
    t = str(v).strip().lower()
    if t not in choices:
        raise ValueError(f"{name} must be one of {tuple(choices)}, got {v!r}")
    return t


def _parse_port(name: str, v: Any) -> int:
    p = _parse_int(name, v)
    if p is None or not 1 <= p <= 65535:
        raise ValueError(f"{name} must be a port in 1..65535, got {v!r}")
    return p


# --------------------------------------------------------------------------
# Deterministic level layouts
# --------------------------------------------------------------------------
def _rock(model: str, x: float, y: float, yaw: float, diameter: float,
          cluster: Optional[int]) -> dict:
    return {"model": model, "x": x, "y": y, "z": SEABED_Z, "yaw": yaw,
            "scale": diameter / _ROCK_NATIVE_DIAMETER[model],
            "radius": diameter / 2.0, "cluster": cluster}


def _cable_layout(gate_xs: list, widths: list, amp: float, wavelength: float,
                  scale_p: dict, end_pad_steps: int) -> tuple:
    """Sinusoidal cable through the gates; gate centres are cable vertices."""
    step = (gate_xs[1] - gate_xs[0]) / 4.0
    k_end = int(round(gate_xs[-1] / step)) + end_pad_steps
    k = 2 * math.pi / wavelength
    xs = [step * i for i in range(1, k_end + 1)]
    cable = [(x, amp * math.sin(k * x)) for x in xs]
    gates, rocks = [], []
    r_flank = 1.2 * scale_p["flank_scale"]
    for idx, (gx, w) in enumerate(zip(gate_xs, widths)):
        gy = amp * math.sin(k * gx)
        yaw = math.atan2(amp * k * math.cos(k * gx), 1.0)
        gates.append({"index": idx, "x": gx, "y": gy, "yaw": yaw, "width": w})
        nx, ny = -math.sin(yaw), math.cos(yaw)  # left-hand normal
        off = w / 2.0 + r_flank
        for sgn, tag in ((1.0, 0.3), (-1.0, 1.9)):
            rocks.append(_rock("rock_medium", gx + sgn * off * nx,
                               gy + sgn * off * ny, tag + idx, 2 * r_flank, None))
    return gates, cable, rocks


def _ring_rocks(cx: float, cy: float, half_len: float, half_wid: float,
                offset: float, gap: float) -> list:
    """9 equal-arc rock clusters on an ellipse around the hull (yaw 0)."""
    a, b = half_len + offset, half_wid + offset
    samples = 7200
    pts = [(a * math.cos(2 * math.pi * i / samples),
            b * math.sin(2 * math.pi * i / samples)) for i in range(samples + 1)]
    cum = [0.0]
    for p, q in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
    perimeter = cum[-1]
    centres, j = [], 0
    for i in range(_RING_CLUSTERS):
        target = perimeter * i / _RING_CLUSTERS
        while cum[j + 1] < target:
            j += 1
        seg = cum[j + 1] - cum[j]
        t = 0.0 if seg == 0 else (target - cum[j]) / seg
        centres.append((pts[j][0] + t * (pts[j + 1][0] - pts[j][0]),
                        pts[j][1] + t * (pts[j + 1][1] - pts[j][1])))
    min_chord = min(
        math.hypot(centres[i][0] - centres[(i + 1) % _RING_CLUSTERS][0],
                   centres[i][1] - centres[(i + 1) % _RING_CLUSTERS][1])
        for i in range(_RING_CLUSTERS))
    diameter = min_chord - gap
    models = ("rock_large", "rock_medium")
    return [_rock(models[i % 2], cx + x, cy + y, 0.6 * i, diameter, i)
            for i, (x, y) in enumerate(centres)]


def _ship_layout(scale_p: dict, cx: float, with_ring: bool) -> dict:
    hl, hw = scale_p["ship_length"] / 2.0, scale_p["ship_width"] / 2.0
    out = {
        "ship_pose": (cx, 0.0, SEABED_Z, 0.0),
        "ship_obb": (cx, 0.0, hl, hw, 0.0),
        "markers": [
            {"name": "bow", "x": cx + hl + 0.5, "y": 0.0, "z": SEABED_Z},
            {"name": "starboard", "x": cx, "y": -(hw + 0.5), "z": SEABED_Z},
            {"name": "stern", "x": cx - hl - 0.5, "y": 0.0, "z": SEABED_Z},
            {"name": "port", "x": cx, "y": hw + 0.5, "z": SEABED_Z},
        ],
        "rock_placements": [],
    }
    if with_ring:
        out["rock_placements"] = _ring_rocks(
            cx, 0.0, hl, hw, scale_p["ring_offset"], scale_p["ring_gap"])
    return out


def _build_layout(level: int, scale: str) -> dict:
    sp = SCALE_PRESETS[scale]
    layout: dict[str, Any] = {
        "ship_pose": None, "ship_obb": None, "gates": [],
        "cable_waypoints": [], "rock_placements": [], "markers": []}
    if level == 1:
        xs, widths = sp["l1_gates"]
        gates, cable, rocks = _cable_layout(
            xs, widths, *sp["l1_cable"], sp, end_pad_steps=4)
        layout.update(gates=gates, cable_waypoints=cable, rock_placements=rocks)
    elif level == 2:
        layout.update(_ship_layout(sp, sp["ship_cx"][2], with_ring=False))
    elif level == 3:
        layout.update(_ship_layout(sp, sp["ship_cx"][3], with_ring=True))
    else:
        xs, widths = sp["l4_gates"]
        gates, cable, rocks = _cable_layout(
            xs, widths, *sp["l4_cable"], sp, end_pad_steps=1)
        ship = _ship_layout(sp, sp["ship_cx"][4], with_ring=True)
        ship["rock_placements"] = rocks + ship["rock_placements"]
        layout.update(ship)
        layout.update(gates=gates, cable_waypoints=cable)
    return layout


# --------------------------------------------------------------------------
# Resolution
# --------------------------------------------------------------------------
def resolve_training_config(level=1, scale="mini", visibility="",
                            current_speed="", current_dir="", current_gust="",
                            use_tether="", tether_links=30, tether_mode="",
                            tether_length="", tether_seg_len="",
                            sediment_plume="", sediment_mode="hybrid",
                            depth_fog=False, hud_overlay=True, grading=True,
                            qgc_video_port=5600, qgc_mavlink_port=14550,
                            gui_mode="fpv_chase", ship_model="local",
                            terrain="auto", terrain_intensity="auto") -> TrainingConfig:
    """Resolve level/scale presets plus overrides into a :class:`TrainingConfig`.

    Any blank (``""``/``None``) override selects the preset default. Values may
    be native Python types or launch-argument strings. Invalid values raise
    ``ValueError``; ``tether_links`` outside [8, 60] is clamped with a warning.
    """
    lvl = _parse_int("level", level)
    if lvl not in LEVEL_PRESETS:
        raise ValueError(f"level must be 1-4, got {level!r}")
    scale_key = _parse_choice("scale", scale, SCALE_PRESETS, "mini")
    lp, sp = LEVEL_PRESETS[lvl], SCALE_PRESETS[scale_key]

    vis = _parse_choice("visibility", visibility, VISIBILITY_PRESETS,
                        lp["visibility"])
    vp = VISIBILITY_PRESETS[vis]
    far_clip = vp["far_clip_big"] if scale_key == "big" else vp["far_clip"]

    speed = _parse_float("current_speed", current_speed, lp["current_speed"])
    if speed < 0:
        raise ValueError(f"current_speed must be >= 0, got {current_speed!r}")
    cdir = _parse_float("current_dir", current_dir, 90.0)
    gust = _parse_bool("current_gust", current_gust, lp["current_gust"])
    tether_on = _parse_bool("use_tether", use_tether, lp["use_tether"])
    plume = _parse_bool("sediment_plume", sediment_plume, lp["sediment_plume"])
    smode = _parse_choice("sediment_mode", sediment_mode, SEDIMENT_MODES, "hybrid")
    fog = _parse_bool("depth_fog", depth_fog, False)
    hud = _parse_bool("hud_overlay", hud_overlay, True)
    grade = _parse_bool("grading", grading, True)
    vport = _parse_port("qgc_video_port", qgc_video_port)
    mport = _parse_port("qgc_mavlink_port", qgc_mavlink_port)
    gui = _parse_choice("gui_mode", gui_mode, GUI_MODES, "fpv_chase")
    ship_mdl = _parse_choice("ship_model", ship_model, SHIP_MODELS, "local")
    t_mode_raw = _parse_choice("terrain", terrain, TERRAIN_MODES, "auto")
    resolved_terrain = ("fuel" if ship_mdl == "fuel" else "contour") if t_mode_raw == "auto" else t_mode_raw
    t_int_raw = _parse_choice("terrain_intensity", terrain_intensity, TERRAIN_INTENSITIES, "auto")
    resolved_t_int = "gentle" if t_int_raw == "auto" else t_int_raw

    mode = _parse_choice("tether_mode", tether_mode, TETHER_MODES, sp["tether_mode"])
    length = _parse_float("tether_length", tether_length, sp["tether_length"][lvl])
    if length <= 0:
        raise ValueError(f"tether_length must be > 0, got {tether_length!r}")
    seg_len = _parse_float("tether_seg_len", tether_seg_len, None)
    if seg_len is not None and seg_len <= 0:
        raise ValueError(f"tether_seg_len must be > 0, got {tether_seg_len!r}")
    links = _parse_int("tether_links", tether_links, 30)
    if seg_len is not None:
        mode = "uniform"
    if tether_on:
        segments = compute_tether_segments(length, links, mode, seg_len)
        links = len(segments)
    else:
        segments = []
        # Still validate/clamp (and warn) so bad overrides never pass silently.
        links = _clamp_links(links if seg_len is None
                             else int(round(length / seg_len)))

    layout = _build_layout(lvl, scale_key)
    par, max_t = sp["times"][lvl]
    clump = (CLUMP_XY[0], CLUMP_XY[1], CLUMP_Z, 0.0) if tether_on else None

    return TrainingConfig(
        level=lvl, level_name=LEVEL_NAMES[lvl], scale=scale_key,
        visibility=vis, far_clip=float(far_clip), ambient=vp["ambient"],
        background=vp["background"], sun_intensity=vp["sun_intensity"],
        current_speed=speed, current_dir=cdir, current_gust=gust,
        use_tether=tether_on, tether_links=links, tether_mode=mode,
        tether_length=length, tether_segments=segments,
        sediment_plume=plume, sediment_mode=smode, depth_fog=fog,
        hud_overlay=hud, grading=grade, qgc_video_port=vport,
        qgc_mavlink_port=mport, gui_mode=gui, par_time_s=par, max_time_s=max_t,
        ship_scale=sp["ship_scale"], ship_model=ship_mdl,
        terrain=resolved_terrain, terrain_intensity=resolved_t_int,
        spawn_pos=SPAWN_POS,
        ship_pose=layout["ship_pose"], ship_obb=layout["ship_obb"],
        clump_pose=clump, gates=layout["gates"],
        cable_waypoints=layout["cable_waypoints"],
        rock_placements=layout["rock_placements"], markers=layout["markers"])
