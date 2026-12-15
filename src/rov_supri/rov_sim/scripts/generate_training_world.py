#!/usr/bin/env python3
"""Runtime world generator for the ROV pilot-training environment.

Turns a resolved :class:`rov_sim_training.training_config.TrainingConfig` into
a self-contained Gazebo bundle (nothing is fetched from Fuel):

* ``rov_train_l<N>.world``      -- seabed, rocks, sunken ship, markers, clump
  weight, static ``subsea_cable``, ``udin_rov_pilot`` and (optionally) the live
  ``rov_tether`` chain;
* ``rov_train_l<N>_meta.json``  -- layout contract consumed by ``pilot_grader``;
* ``udin_rov_pilot/model.sdf``  -- rendered from ``model.sdf.in`` (FPV sensor
  type/topic/far-clip, default current, optional silt emitter).

Put the output directory on ``GZ_SIM_RESOURCE_PATH`` so ``model://udin_rov_pilot``
resolves.  Training meshes are referenced by absolute ``file://`` URIs built from
``models_root`` so they never depend on resource-path ordering.

Tether topology
---------------
Gazebo worlds cannot hold joints, and a joint cannot span two sibling top-level
models.  To keep ``udin_rov_pilot`` as a top-level model across all levels
(preserving ``CameraTracking`` target ``udin_rov_pilot`` and identical
``hull_contact`` collider prefixes on L1-L4), when ``use_tether`` is on we
inline top-level ``<model name="udin_rov_pilot">`` at ``spawn_pos``, nest
``<model name="rov_tether">`` inside it at ``-spawn_pos`` (so ``link_0..N-1``
remain in exact world coordinates), and join ``rov_tether::link_{N-1}`` to
``base_link`` with a ``universal`` ``rov_joint``.  Buoyancy is enabled on
``udin_rov_pilot::base_link`` unconditionally so tether capsules stay neutral.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import sys
import tempfile
import textwrap
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rov_sim_training.training_config import (  # noqa: E402
    CABLE_Z, SEABED_Z, TrainingConfig, resolve_training_config)

Vec3 = tuple[float, float, float]

DEFAULT_MODELS_ROOT = _PKG_ROOT / "models"

# ROV geometry (mirrors models/udin_rov_pilot/model.sdf.in)
ROV_TAIL_ATTACH = (-0.30, 0.0, 0.0)  # in base_link frame, outside the hull box
CLUMP_BOX = (1.0, 1.0, 0.5)
CLUMP_EYE_RISE = 0.39  # mooring eye bar height above the clump box centre

# Tether physical properties (spec 5.6)
TETHER_RADIUS = 0.012
TETHER_MASS_PER_M = 0.04
TETHER_LIN_DECAY = 0.8
TETHER_ANG_DECAY = 0.5
TETHER_JOINT_DAMPING = 0.05
TETHER_MIN_AXIAL_INERTIA = 2e-5

CABLE_RADIUS = 0.04
CABLE_RGBA = "0.95 0.65 0.05 1"

SAND_TEXTURE = "sand_heightmap/materials/soil_sand_0045_01.jpg"
SILT_TOPIC = "/pilot_rov/silt_emitter/cmd"


# --------------------------------------------------------------------------
# small helpers
# --------------------------------------------------------------------------
def _f(v: float) -> str:
    """Compact, stable float formatting for SDF."""
    s = f"{v:.6f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def _vec(*vals: float) -> str:
    return " ".join(_f(v) for v in vals)


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _mul(a: Vec3, k: float) -> Vec3:
    return (a[0] * k, a[1] * k, a[2] * k)


def _norm(a: Vec3) -> float:
    return math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)


def _unit(a: Vec3) -> Vec3:
    n = _norm(a)
    if n < 1e-12:
        raise ValueError("zero-length vector")
    return (a[0] / n, a[1] / n, a[2] / n)


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def rpy_with_z_along(direction: Vec3) -> tuple[float, float, float]:
    """SDF ``(roll, pitch, yaw)`` whose local +Z axis points along ``direction``.

    The local X axis is kept horizontal (perpendicular to world up) so the frame
    is deterministic and free of roll flips for near-horizontal segments.
    """
    z = _unit(direction)
    x = _cross((0.0, 0.0, 1.0), z)
    if _norm(x) < 1e-6:  # vertical segment
        x = (1.0, 0.0, 0.0)
    x = _unit(x)
    y = _cross(z, x)
    # rotation matrix columns = x, y, z ; R = Rz(yaw) Ry(pitch) Rx(roll)
    r20 = x[2]
    pitch = -math.asin(max(-1.0, min(1.0, r20)))
    roll = math.atan2(y[2], z[2])
    yaw = math.atan2(x[1], x[0])
    return roll, pitch, yaw


def _rpy_basis(roll: float, pitch: float, yaw: float) -> tuple[Vec3, Vec3, Vec3]:
    """Orthonormal basis columns ``(e1, e2, e3)`` of ``Rz(yaw) Ry(pitch) Rx(roll)``."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, sy * cp, -sp),
        (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr),
        (cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr),
    )


def rotate_rpy(rpy: tuple[float, float, float], v: Vec3) -> Vec3:
    """Rotate ``v`` by SDF rpy (R = Rz Ry Rx)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    m = ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
         (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
         (-sp, cp * sr, cp * cr))
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))  # type: ignore[return-value]


# --------------------------------------------------------------------------
# tether routing
# --------------------------------------------------------------------------
def _slack_loop_path(a: Vec3, p: Vec3, total: float):
    """Smooth planar slack loop from ``a`` (clump eye) to ``p`` (ROV tail).

    The tether leaves the anchor heading -X, makes a U-turn (radius ``r``) to
    the -Y side, comes back +X and then eases through an S-bend to arrive at the
    ROV tail heading +X.  Everything lies behind the spawn point (x <= p.x), well
    clear of the gates, rocks and ship, and height ramps smoothly from the
    anchor to the tail so the loop never crosses itself in 3-D.

    Returns ``(pos(s), path_length)``; ``pos`` extrapolates +X beyond the end.
    """
    dx = p[0] - a[0]
    r_max = min(
        (total - dx - 1.0) / (2.0 * math.pi - 2.0),
        (total + dx) / (2.0 * math.pi + 2.0),
    )
    if r_max < 1.0:
        return None
    r = min(max(3.0, 0.1 * total), r_max)
    lead = (total - dx - (2.0 * math.pi - 2.0) * r) / 2.0  # leg length, >= 0.5
    xa, xp = a[0], p[0]
    x0 = xa - lead
    x1 = xp - 2.0 * r
    bottom = x1 - x0  # return leg length
    lens = [lead, math.pi * r, bottom, math.pi * r / 2.0, math.pi * r / 2.0]
    path_len = sum(lens)

    def planar(s: float) -> tuple[float, float]:
        if s <= lens[0]:
            return (xa - s, 0.0)
        s -= lens[0]
        if s <= lens[1]:
            phi = math.pi / 2.0 + s / r
            return (x0 + r * math.cos(phi), -r + r * math.sin(phi))
        s -= lens[1]
        if s <= lens[2]:
            return (x0 + s, -2.0 * r)
        s -= lens[2]
        if s <= lens[3]:
            phi = 1.5 * math.pi + s / r
            return (x1 + r * math.cos(phi), -r + r * math.sin(phi))
        s -= lens[3]
        phi = math.pi - min(s, lens[4]) / r
        return (x1 + 2.0 * r + r * math.cos(phi), -r + r * math.sin(phi))

    def pos(s: float) -> Vec3:
        if s >= path_len:
            return (p[0] + (s - path_len), p[1], p[2])
        s = max(s, 0.0)
        u = s / path_len
        k = u * u * (3.0 - 2.0 * u)
        x, y = planar(s)
        return (x, y, a[2] + (p[2] - a[2]) * k)

    return pos, path_len


def _arch_path(a: Vec3, p: Vec3, total: float):
    """Fallback for very short tethers: a gentle arch bulging toward -Y.

    Bisects the arch amplitude ``h`` so the polyline arc length slightly
    exceeds ``total`` while keeping ``x(t) <= p[0]`` for all ``t in [0, 1]``
    (never crossing into the ROV hull at ``x > p[0]``).
    """
    samples = 200

    def sample(h: float, t: float) -> Vec3:
        q = _add(a, _mul(_sub(p, a), t))
        return (q[0], q[1] - 4.0 * t * (1.0 - t) * h, q[2])

    def arc_len(h: float) -> float:
        pts = [sample(h, k / samples) for k in range(samples + 1)]
        return sum(_norm(_sub(pts[k + 1], pts[k])) for k in range(samples))

    lo, hi = 0.0, max(total, 1.0)
    while arc_len(hi) < total * 1.02:
        hi *= 2.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if arc_len(mid) < total * 1.02:
            lo = mid
        else:
            hi = mid
    h = hi
    path_len = arc_len(h)

    def pos(s: float) -> Vec3:
        if s >= path_len:
            return (p[0], p[1] - (s - path_len), p[2])
        t = max(0.0, min(1.0, s / path_len))
        return sample(h, t)

    return pos, path_len


def _walk_chain(pos, start: Vec3, seg_lens: list[float]) -> list[Vec3]:
    """Walk ``pos(s)`` placing points at exact chord distances ``seg_lens``."""
    pts = [start]
    s = 0.0
    for length in seg_lens:
        q = pts[-1]
        lo, hi = s, s + length * 1.5 + 0.5
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            if _norm(_sub(pos(mid), q)) < length:
                lo = mid
            else:
                hi = mid
        s = 0.5 * (lo + hi)
        pts.append(pos(s))
    return pts


def _close_chain(pts: list[Vec3], seg_lens: list[float], a: Vec3, p: Vec3,
                 iters: int = 400, tol: float = 1e-10) -> list[Vec3]:
    """FABRIK: pin both ends (``a`` and ``p``) while keeping exact link lengths."""
    n = len(seg_lens)
    pts = list(pts)
    for _ in range(iters):
        pts[n] = p
        for i in range(n, 0, -1):
            d = _unit(_sub(pts[i - 1], pts[i]))
            pts[i - 1] = _add(pts[i], _mul(d, seg_lens[i - 1]))
        pts[0] = a
        for i in range(n):
            d = _unit(_sub(pts[i + 1], pts[i]))
            pts[i + 1] = _add(pts[i], _mul(d, seg_lens[i]))
        if _norm(_sub(pts[n], p)) < tol:
            break
    pts[0], pts[n] = a, p
    return pts


def compute_tether_points(cfg: TrainingConfig) -> list[Vec3]:
    """World-frame joint points ``q_0 .. q_N`` of the tether (``N`` links).

    ``q_0`` is just above the clump weight's mooring eye and ``q_N`` is the
    ROV's rear attachment ``(-0.30, 0, 0)`` in the spawn frame; link ``i`` spans
    ``q_i -> q_{i+1}`` with exactly ``cfg.tether_segments[i]`` length.
    """
    if not cfg.use_tether or cfg.clump_pose is None:
        raise ValueError("tether requested but cfg.use_tether is off")
    seg = [float(s) for s in cfg.tether_segments]
    cx, cy, cz, _ = cfg.clump_pose
    sx, sy, sz = cfg.spawn_pos
    a = (cx, cy, cz + CLUMP_BOX[2] / 2.0 + (CLUMP_EYE_RISE - 0.25))
    p = (sx + ROV_TAIL_ATTACH[0], sy + ROV_TAIL_ATTACH[1],
         sz + ROV_TAIL_ATTACH[2])
    total = sum(seg)
    chord = _norm(_sub(p, a))
    if total <= chord + 0.05:
        raise ValueError(
            f"tether_length {total:.2f} m too short for clump-to-ROV span "
            f"{chord:.2f} m")
    built = _slack_loop_path(a, p, total) or _arch_path(a, p, total)
    pos, _ = built
    pts = _walk_chain(pos, a, seg)
    return _close_chain(pts, seg, a, p)


# --------------------------------------------------------------------------
# SDF fragments
# --------------------------------------------------------------------------
def _indent(text: str, n: int) -> str:
    return textwrap.indent(text, " " * n)


def _tether_model_sdf(cfg: TrainingConfig, pts: list[Vec3],
                      rov_sdf_text: str) -> str:
    """Top-level ``udin_rov_pilot`` with nested ``rov_tether`` and ``rov_joint``."""
    seg = cfg.tether_segments
    n = len(seg)
    r = TETHER_RADIUS
    links: list[str] = []
    joints: list[str] = []
    for i in range(n):
        q0, q1 = pts[i], pts[i + 1]
        d = _sub(q1, q0)
        length = _norm(d)
        mid = _mul(_add(q0, q1), 0.5)
        roll, pitch, yaw = rpy_with_z_along(d)
        e1, e2, _ = _rpy_basis(roll, pitch, yaw)
        cyl = max(length - 2.0 * r, 1e-3)  # capsule total extent == link length
        m = TETHER_MASS_PER_M * length
        ixy = max(m * (3.0 * r * r + length * length) / 12.0, TETHER_MIN_AXIAL_INERTIA)
        iz = max(m * r * r / 2.0, TETHER_MIN_AXIAL_INERTIA)
        # Keep link poses axis-aligned (zero RPY) so DART does not accumulate
        # rotation-matrix orthogonality drift across long serial chains (N <= 60).
        child_rpy = _vec(0.0, 0.0, 0.0, roll, pitch, yaw)
        links.append(f"""\
<link name="link_{i}">
  <pose>{_vec(*mid, 0.0, 0.0, 0.0)}</pose>
  <gravity>false</gravity>
  <velocity_decay>
    <linear>{_f(TETHER_LIN_DECAY)}</linear>
    <angular>{_f(TETHER_ANG_DECAY)}</angular>
  </velocity_decay>
  <inertial>
    <pose>{child_rpy}</pose>
    <mass>{_f(m)}</mass>
    <inertia>
      <ixx>{_f(ixy)}</ixx><iyy>{_f(ixy)}</iyy><izz>{_f(iz)}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
    </inertia>
  </inertial>
  <collision name="collision">
    <pose>{child_rpy}</pose>
    <geometry><capsule><radius>{_f(r)}</radius><length>{_f(cyl)}</length></capsule></geometry>
  </collision>
  <visual name="visual">
    <pose>{child_rpy}</pose>
    <geometry><capsule><radius>{_f(r)}</radius><length>{_f(cyl)}</length></capsule></geometry>
    <material>
      <ambient>0.80 0.25 0.05 1</ambient>
      <diffuse>0.95 0.30 0.05 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
    </material>
  </visual>
</link>""")

    def joint(name: str, parent: str, child: str, pose: str,
              ax1: Vec3, ax2: Vec3) -> str:
        return f"""\
<joint name="{name}" type="universal">
  <parent>{parent}</parent>
  <child>{child}</child>
  <pose>{pose}</pose>
  <axis>
    <xyz>{_vec(*ax1)}</xyz>
    <dynamics><damping>{_f(TETHER_JOINT_DAMPING)}</damping></dynamics>
  </axis>
  <axis2>
    <xyz>{_vec(*ax2)}</xyz>
    <dynamics><damping>{_f(TETHER_JOINT_DAMPING)}</damping></dynamics>
  </axis2>
</joint>"""

    # anchor: world -> link_0 at its start point (-d/2 in axis-aligned link_0 frame)
    for i in range(n):
        d = _sub(pts[i + 1], pts[i])
        roll, pitch, yaw = rpy_with_z_along(d)
        e1, e2, _ = _rpy_basis(roll, pitch, yaw)
        jname = "anchor_joint" if i == 0 else f"joint_{i}"
        jparent = "world" if i == 0 else f"link_{i - 1}"
        joints.append(joint(jname, jparent, f"link_{i}",
                            _vec(-0.5 * d[0], -0.5 * d[1], -0.5 * d[2], 0, 0, 0),
                            e1, e2))

    sx, sy, sz = cfg.spawn_pos
    body = "\n".join(links)
    jbody = "\n".join(joints)
    tether_xml = f"""\
<model name="rov_tether">
  <pose>{_vec(-sx, -sy, -sz, 0, 0, 0)}</pose>
  <self_collide>false</self_collide>
{_indent(body, 2)}
{_indent(jbody, 2)}
</model>"""

    # ROV end: rov_tether::link_{N-1} -> base_link at the rear attachment point.
    # Axes lie in base_link frame (Y, Z) so only roll about the cable is locked.
    rov_joint_xml = f"""\
<joint name="rov_joint" type="universal">
  <parent>rov_tether::link_{n - 1}</parent>
  <child>base_link</child>
  <pose>{_vec(*ROV_TAIL_ATTACH, 0, 0, 0)}</pose>
  <axis>
    <xyz>0 1 0</xyz>
    <dynamics><damping>{_f(TETHER_JOINT_DAMPING)}</damping></dynamics>
  </axis>
  <axis2>
    <xyz>0 0 1</xyz>
    <dynamics><damping>{_f(TETHER_JOINT_DAMPING)}</damping></dynamics>
  </axis2>
</joint>"""

    root = ET.fromstring(rov_sdf_text)
    rov_model = root.find("model") if root.tag == "sdf" else root
    if rov_model is None:
        raise ValueError("rendered udin_rov_pilot SDF has no <model>")
    rov_model.set("name", "udin_rov_pilot")
    for old in rov_model.findall("pose"):
        rov_model.remove(old)
    pose_el = ET.Element("pose")
    pose_el.text = _vec(sx, sy, sz, 0, 0, 0)
    rov_model.insert(0, pose_el)
    if rov_model.find("self_collide") is None:
        sc_el = ET.Element("self_collide")
        sc_el.text = "false"
        rov_model.insert(1, sc_el)
    rov_model.append(ET.fromstring(tether_xml))
    rov_model.append(ET.fromstring(rov_joint_xml))
    ET.indent(rov_model, space="  ")
    return ET.tostring(rov_model, encoding="unicode")


def _cable_model_sdf(waypoints: list[tuple[float, float]]) -> str:
    """Static visual-only chain of cylinders (segments) and spheres (joints)."""
    pts = [(x, y, CABLE_Z) for x, y in waypoints]
    mat = (f"<material><ambient>{CABLE_RGBA}</ambient>"
           f"<diffuse>{CABLE_RGBA}</diffuse>"
           "<specular>0.3 0.3 0.1 1</specular></material>")
    vis: list[str] = []
    for i, q in enumerate(pts):
        vis.append(
            f'<visual name="node_{i}"><pose>{_vec(*q, 0, 0, 0)}</pose>'
            f"<geometry><sphere><radius>{_f(CABLE_RADIUS)}</radius></sphere>"
            f"</geometry>{mat}</visual>")
    for i, (q0, q1) in enumerate(zip(pts, pts[1:])):
        d = _sub(q1, q0)
        length = _norm(d)
        if length < 1e-6:
            continue
        roll, pitch, yaw = rpy_with_z_along(d)
        mid = _mul(_add(q0, q1), 0.5)
        vis.append(
            f'<visual name="seg_{i}"><pose>{_vec(*mid, roll, pitch, yaw)}</pose>'
            f"<geometry><cylinder><radius>{_f(CABLE_RADIUS)}</radius>"
            f"<length>{_f(length)}</length></cylinder></geometry>{mat}</visual>")
    body = "\n".join(vis)
    return f"""\
<model name="subsea_cable">
  <static>true</static>
  <link name="link">
{_indent(body, 4)}
  </link>
</model>"""


def _scale_model_element(model: ET.Element, scale: float,
                         mesh_base: Path) -> None:
    """Uniformly scale a model's geometry in place and absolutise mesh URIs."""
    for pose in model.iter("pose"):
        if pose.text and pose.text.strip():
            v = [float(t) for t in pose.text.split()]
            for i in range(min(3, len(v))):
                v[i] *= scale
            pose.text = _vec(*v)
    for geom in model.iter("geometry"):
        for shape in list(geom):
            if shape.tag == "box":
                size = shape.find("size")
                v = [float(t) * scale for t in size.text.split()]
                size.text = _vec(*v)
            elif shape.tag in ("sphere", "cylinder", "capsule"):
                for tag in ("radius", "length"):
                    e = shape.find(tag)
                    if e is not None:
                        e.text = _f(float(e.text) * scale)
            elif shape.tag == "ellipsoid":
                e = shape.find("radii")
                e.text = _vec(*[float(t) * scale for t in e.text.split()])
            elif shape.tag == "mesh":
                uri = shape.find("uri")
                if uri is not None and "://" not in uri.text:
                    uri.text = "file://" + str((mesh_base / uri.text.strip()).resolve())
                sc = shape.find("scale")
                if sc is None:
                    sc = ET.Element("scale")
                    sc.text = "1 1 1"
                    idx = list(shape).index(uri) + 1 if uri is not None else 0
                    shape.insert(idx, sc)
                sc.text = _vec(*[float(t) * scale for t in sc.text.split()])


def _inline_training_model(models_root: Path, source: str, name: str,
                           pose: tuple[float, float, float, float],
                           scale: float = 1.0) -> str:
    """Return ``<model name=name>`` SDF cloned from ``models/training/<source>``."""
    base = models_root / "training" / source
    root = ET.parse(base / "model.sdf").getroot()
    model = root.find("model") if root.tag == "sdf" else root
    if model is None:
        raise ValueError(f"{base}/model.sdf has no <model>")
    model.set("name", name)
    for old in model.findall("pose"):
        model.remove(old)
    _scale_model_element(model, scale, base)
    pe = ET.Element("pose")
    pe.text = _vec(*pose[:3], 0, 0, pose[3])
    model.insert(0, pe)
    ET.indent(model, space="  ")
    return ET.tostring(model, encoding="unicode")


def _find_local_fuel_ship_dir() -> Optional[Path]:
    """Locate locally cached OceanFloorShipwreck model directory without network calls."""
    fuel_root = Path(os.environ.get("GZ_FUEL_CACHE_PATH",
                                    str(Path.home() / ".gz" / "fuel")))
    if not fuel_root.is_dir():
        return None
    best_ver = -1
    best_dir: Optional[Path] = None
    for dae in fuel_root.glob("*/openrobotics/models/oceanfloorshipwreck/*/meshes/underwaterworld.dae"):
        ver_dir = dae.parent.parent
        try:
            ver = int(ver_dir.name)
        except ValueError:
            ver = 0
        if ver >= best_ver:
            best_ver = ver
            best_dir = ver_dir
    return best_dir


def _extract_fuel_ship_obj(fuel_model_dir: Path, cache_obj: Path) -> tuple[Path, float]:
    """Extract and PCA-align the OceanFloorShipwreck ship hull mesh into a cached OBJ."""
    dae_path = fuel_model_dir / "meshes" / "underwaterworld.dae"
    if not dae_path.is_file():
        raise FileNotFoundError(f"Missing Collada mesh: {dae_path}")

    if cache_obj.is_file() and cache_obj.stat().st_size > 0 and cache_obj.stat().st_mtime >= dae_path.stat().st_mtime:
        with cache_obj.open("r", encoding="utf-8", errors="ignore") as fh:
            first_line = fh.readline().strip()
        if first_line.startswith("# native_length_m="):
            try:
                return cache_obj, float(first_line.split("=", 1)[1])
            except ValueError:
                pass

    unit_m = 1.0
    mat = [1.0, 0.0, 0.0, 0.0,
           0.0, 1.0, 0.0, 0.0,
           0.0, 0.0, 1.0, 0.0,
           0.0, 0.0, 0.0, 1.0]
    pos_raw: list[float] = []
    norm_raw: list[float] = []
    uv_raw: list[float] = []
    tri_idx: list[int] = []
    stride = 1
    off_v, off_n, off_uv = 0, -1, -1

    for _, elem in ET.iterparse(str(dae_path), events=("end",)):
        tag = elem.tag.split("}")[-1]
        if tag == "asset":
            u = elem.find("{*}unit")
            if u is not None and u.attrib.get("meter"):
                unit_m = float(u.attrib["meter"])
            elem.clear()
        elif tag == "node" and elem.attrib.get("name") == "SunkenShip":
            m_el = elem.find("{*}matrix")
            if m_el is not None and m_el.text:
                vals = [float(t) for t in m_el.text.split()]
                if len(vals) == 16:
                    mat = vals
            elem.clear()
        elif tag == "geometry" and elem.attrib.get("id") == "SunkenShip-lib":
            sources: dict[str, list[float]] = {}
            for src in elem.findall("{*}mesh/{*}source"):
                sid = src.attrib.get("id", "")
                fa = src.find("{*}float_array")
                if fa is not None and fa.text:
                    sources[sid] = [float(t) for t in fa.text.split()]
            verts_el = elem.find("{*}mesh/{*}vertices")
            pos_id = "SunkenShip-POSITION"
            if verts_el is not None:
                vin = verts_el.find("{*}input[@semantic='POSITION']")
                if vin is not None:
                    pos_id = vin.attrib.get("source", "").lstrip("#") or pos_id
            pos_raw = sources.get(pos_id, [])
            tris = elem.find("{*}mesh/{*}triangles")
            if tris is not None:
                inps = tris.findall("{*}input")
                max_off = 0
                for inp in inps:
                    sem = inp.attrib.get("semantic", "")
                    off = int(inp.attrib.get("offset", "0"))
                    src_id = inp.attrib.get("source", "").lstrip("#")
                    max_off = max(max_off, off)
                    if sem == "VERTEX":
                        off_v = off
                    elif sem == "NORMAL":
                        off_n = off
                        norm_raw = sources.get(src_id, [])
                    elif sem == "TEXCOORD":
                        off_uv = off
                        uv_raw = sources.get(src_id, [])
                stride = max_off + 1
                p_el = tris.find("{*}p")
                if p_el is not None and p_el.text:
                    tri_idx = [int(t) for t in p_el.text.split()]
            elem.clear()
        elif tag in ("geometry", "node"):
            elem.clear()

    if not pos_raw or not tri_idx:
        raise RuntimeError(f"Failed to parse SunkenShip geometry from {dae_path}")

    n_verts = len(pos_raw) // 3
    wpts: list[Vec3] = []
    for i in range(n_verts):
        lx, ly, lz = pos_raw[3 * i], pos_raw[3 * i + 1], pos_raw[3 * i + 2]
        wx = (mat[0] * lx + mat[1] * ly + mat[2] * lz + mat[3]) * unit_m
        wy = (mat[4] * lx + mat[5] * ly + mat[6] * lz + mat[7]) * unit_m
        wz = (mat[8] * lx + mat[9] * ly + mat[10] * lz + mat[11]) * unit_m
        wpts.append((wx, wy, wz))

    # OceanFloorShipwreck places 3 copies; select the primary cluster near origin (-370, 200)
    # when multiple far-flung clusters are present.
    cluster = {i for i, (wx, _, _) in enumerate(wpts) if wx < -200.0}
    if not cluster:
        cluster = set(range(n_verts))

    mx = sum(wpts[i][0] for i in cluster) / len(cluster)
    my = sum(wpts[i][1] for i in cluster) / len(cluster)
    sxx = sum((wpts[i][0] - mx) ** 2 for i in cluster)
    syy = sum((wpts[i][1] - my) ** 2 for i in cluster)
    sxy = sum((wpts[i][0] - mx) * (wpts[i][1] - my) for i in cluster)
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    # Ensure eigenvector along +theta actually maximizes variance
    var_a = sxx * math.cos(theta) ** 2 + 2 * sxy * math.cos(theta) * math.sin(theta) + syy * math.sin(theta) ** 2
    var_b = sxx * math.sin(theta) ** 2 - 2 * sxy * math.cos(theta) * math.sin(theta) + syy * math.cos(theta) ** 2
    if var_b > var_a:
        theta += math.pi / 2.0
    maj = (math.cos(theta), math.sin(theta))
    mnr = (-math.sin(theta), math.cos(theta))
    projs_l = sorted((wpts[i][0] - mx) * maj[0] + (wpts[i][1] - my) * maj[1] for i in cluster)
    l_hi = projs_l[int(0.85 * (len(projs_l) - 1))]
    l_lo = projs_l[int(0.15 * (len(projs_l) - 1))]
    end_pos_w = [(wpts[i][0] - mx) * mnr[0] + (wpts[i][1] - my) * mnr[1]
                 for i in cluster if (wpts[i][0] - mx) * maj[0] + (wpts[i][1] - my) * maj[1] >= l_hi]
    end_neg_w = [(wpts[i][0] - mx) * mnr[0] + (wpts[i][1] - my) * mnr[1]
                 for i in cluster if (wpts[i][0] - mx) * maj[0] + (wpts[i][1] - my) * maj[1] <= l_lo]
    if end_pos_w and end_neg_w and (max(end_pos_w) - min(end_pos_w)) > (max(end_neg_w) - min(end_neg_w)):
        theta += math.pi  # orient narrower bow end toward +X

    c_th, s_th = math.cos(-theta), math.sin(-theta)
    aligned: dict[int, Vec3] = {}
    for i in cluster:
        dx, dy, dz = wpts[i][0] - mx, wpts[i][1] - my, wpts[i][2]
        aligned[i] = (c_th * dx - s_th * dy, s_th * dx + c_th * dy, dz)

    xs = [p[0] for p in aligned.values()]
    ys = [p[1] for p in aligned.values()]
    zs = [p[2] for p in aligned.values()]
    cx0, cy0, z0 = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), min(zs)
    native_length = max(xs) - min(xs)
    if native_length <= 1e-3:
        raise RuntimeError(f"Degenerate SunkenShip length {native_length}")

    # Pure rotation for normals: R_pca(-theta) * Rn(node matrix)
    sc0 = math.sqrt(mat[0] ** 2 + mat[4] ** 2 + mat[8] ** 2) or 1.0
    sc1 = math.sqrt(mat[1] ** 2 + mat[5] ** 2 + mat[9] ** 2) or 1.0
    sc2 = math.sqrt(mat[2] ** 2 + mat[6] ** 2 + mat[10] ** 2) or 1.0
    rn = [
        [mat[0] / sc0, mat[1] / sc1, mat[2] / sc2],
        [mat[4] / sc0, mat[5] / sc1, mat[6] / sc2],
        [mat[8] / sc0, mat[9] / sc1, mat[10] / sc2],
    ]

    v_map: dict[int, int] = {}
    n_map: dict[int, int] = {}
    uv_map: dict[int, int] = {}
    out_v: list[str] = []
    out_n: list[str] = []
    out_uv: list[str] = []
    out_f: list[str] = []

    has_n = off_n >= 0 and bool(norm_raw)
    has_uv = off_uv >= 0 and bool(uv_raw)

    n_tris = len(tri_idx) // (3 * stride)
    for t_i in range(n_tris):
        base = t_i * 3 * stride
        v0 = tri_idx[base + off_v]
        v1 = tri_idx[base + stride + off_v]
        v2 = tri_idx[base + 2 * stride + off_v]
        if v0 not in cluster or v1 not in cluster or v2 not in cluster:
            continue
        face_toks: list[str] = []
        for c_off in range(3):
            vi = tri_idx[base + c_off * stride + off_v]
            if vi not in v_map:
                ax, ay, az = aligned[vi]
                out_v.append(f"v {ax - cx0:.5f} {ay - cy0:.5f} {az - z0:.5f}")
                v_map[vi] = len(out_v)
            tok = str(v_map[vi])
            uv_str = ""
            if has_uv:
                ui = tri_idx[base + c_off * stride + off_uv]
                if ui not in uv_map:
                    out_uv.append(f"vt {uv_raw[2 * ui]:.5f} {uv_raw[2 * ui + 1]:.5f}")
                    uv_map[ui] = len(out_uv)
                uv_str = str(uv_map[ui])
            n_str = ""
            if has_n:
                ni = tri_idx[base + c_off * stride + off_n]
                if ni not in n_map:
                    nx0, ny0, nz0 = norm_raw[3 * ni], norm_raw[3 * ni + 1], norm_raw[3 * ni + 2]
                    nwx = rn[0][0] * nx0 + rn[0][1] * ny0 + rn[0][2] * nz0
                    nwy = rn[1][0] * nx0 + rn[1][1] * ny0 + rn[1][2] * nz0
                    nwz = rn[2][0] * nx0 + rn[2][1] * ny0 + rn[2][2] * nz0
                    nax = c_th * nwx - s_th * nwy
                    nay = s_th * nwx + c_th * nwy
                    nlen = math.sqrt(nax * nax + nay * nay + nwz * nwz) or 1.0
                    out_n.append(f"vn {nax / nlen:.5f} {nay / nlen:.5f} {nwz / nlen:.5f}")
                    n_map[ni] = len(out_n)
                n_str = str(n_map[ni])
            if has_uv and has_n:
                tok = f"{tok}/{uv_str}/{n_str}"
            elif has_uv:
                tok = f"{tok}/{uv_str}"
            elif has_n:
                tok = f"{tok}//{n_str}"
            face_toks.append(tok)
        out_f.append("f " + " ".join(face_toks))

    cache_obj.parent.mkdir(parents=True, exist_ok=True)
    tmp_obj = cache_obj.with_suffix(".obj.tmp")
    lines = [f"# native_length_m={native_length:.6f}", "o SunkenShip"]
    lines.extend(out_v)
    lines.extend(out_uv)
    lines.extend(out_n)
    lines.extend(out_f)
    tmp_obj.write_text("\n".join(lines) + "\n", encoding="utf-8")
    tmp_obj.replace(cache_obj)
    return cache_obj, native_length


def _fuel_ship_model_sdf(models_root: Path, cfg: TrainingConfig,
                         fuel_model_dir: Optional[Path] = None) -> str:
    """Build ``sunken_ship`` using box colliders from local model + cached Fuel PBR mesh."""
    fdir = fuel_model_dir or _find_local_fuel_ship_dir()
    if fdir is None:
        raise FileNotFoundError(
            "Local OceanFloorShipwreck cache not found under ~/.gz/fuel; "
            "use ship_model:=local (default) or cache OceanFloorShipwreck first."
        )
    cache_dir = Path(os.environ.get("XDG_CACHE_HOME",
                                    str(Path.home() / ".cache"))) / "rov_sim"
    obj_path, native_len = _extract_fuel_ship_obj(fdir, cache_dir / "fuel_sunken_ship_v1.obj")
    target_len = 2.0 * cfg.ship_obb[2] if cfg.ship_obb else 10.0 * cfg.ship_scale
    mesh_scale = target_len / native_len

    base = models_root / "training" / "sunken_ship"
    root = ET.parse(base / "model.sdf").getroot()
    model = root.find("model") if root.tag == "sdf" else root
    if model is None:
        raise ValueError(f"{base}/model.sdf has no <model>")
    model.set("name", "sunken_ship")
    for old in model.findall("pose"):
        model.remove(old)
    _scale_model_element(model, cfg.ship_scale, base)

    link = model.find("link")
    if link is None:
        raise ValueError(f"{base}/model.sdf has no <link>")
    for vis in list(link.findall("visual")):
        link.remove(vis)

    tex_dir = (fdir / "materials" / "textures").resolve()
    pbr_el = ET.Element("metal")
    for tag_name, fname in (
        ("albedo_map", "SunkenShip_Albedo.png"),
        ("normal_map", "SunkenShip_Normal.png"),
        ("metalness_map", "SunkenShip_Metalness.png"),
        ("roughness_map", "SunkenShip_Roughness.png"),
    ):
        fpath = tex_dir / fname
        if fpath.is_file():
            t_el = ET.SubElement(pbr_el, tag_name)
            t_el.text = "file://" + str(fpath)

    vis_el = ET.Element("visual", {"name": "fuel_sunken_ship_visual"})
    geom_el = ET.SubElement(vis_el, "geometry")
    mesh_el = ET.SubElement(geom_el, "mesh")
    uri_el = ET.SubElement(mesh_el, "uri")
    uri_el.text = "file://" + str(obj_path.resolve())
    sc_el = ET.SubElement(mesh_el, "scale")
    sc_el.text = _vec(mesh_scale, mesh_scale, mesh_scale)

    mat_el = ET.SubElement(vis_el, "material")
    ET.SubElement(mat_el, "diffuse").text = "1 1 1 1"
    ET.SubElement(mat_el, "specular").text = "0.25 0.25 0.25 1"
    if len(pbr_el) > 0:
        wrap_pbr = ET.SubElement(mat_el, "pbr")
        wrap_pbr.append(pbr_el)
    link.append(vis_el)

    pe = ET.Element("pose")
    pe.text = _vec(*cfg.ship_pose[:3], 0, 0, cfg.ship_pose[3])  # type: ignore[index]
    model.insert(0, pe)
    ET.indent(model, space="  ")
    return ET.tostring(model, encoding="unicode")


def _render_rov_model(cfg: TrainingConfig, template: str) -> str:
    """Substitute the ``model.sdf.in`` placeholders for this configuration."""
    # Drop the documentation header comment(s) that mention the placeholders.
    text = re.sub(r"<!--(?:(?!-->).)*__[A-Z_]+__(?:(?!-->).)*-->", "", template,
                  flags=re.S)
    far = _f(cfg.far_clip)
    if cfg.depth_fog:
        sensor_type, topic = "rgbd_camera", "/fpv"
        depth_tag = (f"<depth_camera><clip><near>0.15</near><far>{far}</far>"
                     "</clip></depth_camera>")
    else:
        sensor_type, topic, depth_tag = "camera", "/fpv/image", ""
    rad = math.radians(cfg.current_dir)
    current = _vec(cfg.current_speed * math.cos(rad),
                   cfg.current_speed * math.sin(rad), 0.0)
    if cfg.sediment_plume and cfg.sediment_mode in ("hybrid", "3d"):
        silt = f"""\
<particle_emitter name="silt_emitter" type="box">
        <pose>0 0 -0.12 0 1.5708 0</pose>
        <emitting>false</emitting>
        <size>0.5 0.4 0.05</size>
        <particle_size>0.08 0.08 0.08</particle_size>
        <lifetime>5.0</lifetime>
        <rate>20</rate>
        <min_velocity>0.02</min_velocity>
        <max_velocity>0.12</max_velocity>
        <scale_rate>0.4</scale_rate>
        <material>
          <ambient>0.35 0.29 0.21 0.4</ambient>
          <diffuse>0.45 0.38 0.28 0.4</diffuse>
          <specular>0.05 0.05 0.05 0.4</specular>
        </material>
        <topic>{SILT_TOPIC}</topic>
      </particle_emitter>"""
    else:
        silt = ""
    subs = {"__FPV_SENSOR_TYPE__": sensor_type, "__FPV_TOPIC__": topic,
            "__FPV_FAR_CLIP__": far, "__FPV_DEPTH_TAG__": depth_tag,
            "__DEFAULT_CURRENT__": current, "__SILT_EMITTER_BLOCK__": silt}
    for k, v in subs.items():
        text = text.replace(k, v)
    left = re.findall(r"__[A-Z0-9_]+__", text)
    if left:
        raise ValueError(f"unresolved placeholders in model.sdf.in: {sorted(set(left))}")
    return text


def _seafloor_model_sdf(models_root: Path, extent: tuple[float, float, float, float],
                        tile: float = 25.0) -> str:
    """Flat collision plane at SEABED_Z with a tiled sand-textured visual."""
    xmin, xmax, ymin, ymax = extent
    nx = max(1, math.ceil((xmax - xmin) / tile))
    ny = max(1, math.ceil((ymax - ymin) / tile))
    x_start = (xmin + xmax) / 2.0 - nx * tile / 2.0 + tile / 2.0
    y_start = (ymin + ymax) / 2.0 - ny * tile / 2.0 + tile / 2.0
    tex = "file://" + str((models_root / SAND_TEXTURE).resolve())
    normal = "file://" + str((models_root / "sand_heightmap/materials/flat_normal.png").resolve())
    vis = []
    for ix in range(nx):
        for iy in range(ny):
            vis.append(f"""\
<visual name="sand_{ix}_{iy}">
  <pose>{_vec(x_start + ix * tile, y_start + iy * tile, 0, 0, 0, 0)}</pose>
  <geometry><plane><normal>0 0 1</normal><size>{_f(tile)} {_f(tile)}</size></plane></geometry>
  <material>
    <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
    <specular>0.1 0.1 0.1 1</specular>
    <pbr><metal>
      <albedo_map>{tex}</albedo_map>
      <normal_map>{normal}</normal_map>
      <roughness>0.9</roughness><metalness>0.01</metalness>
    </metal></pbr>
  </material>
</visual>""")
    body = "\n".join(vis)
    return f"""\
<model name="sand_heightmap">
  <static>true</static>
  <pose>0 0 {_f(SEABED_Z)} 0 0 0</pose>
  <link name="link">
    <collision name="seafloor_collision">
      <geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
    </collision>
{_indent(body, 4)}
  </link>
</model>"""


# --------------------------------------------------------------------------
# world / meta assembly
# --------------------------------------------------------------------------
def _layout_extent(cfg: TrainingConfig, tether_pts: list[Vec3] | None,
                   margin: float = 40.0) -> tuple[float, float, float, float]:
    xs = [cfg.spawn_pos[0]]
    ys = [cfg.spawn_pos[1]]

    def take(x: float, y: float, r: float = 0.0) -> None:
        xs.extend((x - r, x + r))
        ys.extend((y - r, y + r))

    for g in cfg.gates:
        take(g["x"], g["y"], g.get("width", 0.0))
    for x, y in cfg.cable_waypoints:
        take(x, y)
    for rk in cfg.rock_placements:
        take(rk["x"], rk["y"], rk.get("radius", 0.0))
    for mk in cfg.markers:
        take(mk["x"], mk["y"])
    if cfg.ship_obb:
        cx, cy, hl, hw, _ = cfg.ship_obb
        take(cx, cy, math.hypot(hl, hw))
    if cfg.clump_pose:
        take(cfg.clump_pose[0], cfg.clump_pose[1], 1.0)
    for q in tether_pts or []:
        take(q[0], q[1])
    return (min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin)


def _world_sdf(cfg: TrainingConfig, models_root: Path, world_name: str,
               tether_pts: list[Vec3] | None, rov_sdf_text: str) -> str:
    bg = _vec(*cfg.background)
    amb = _vec(*cfg.ambient)
    emitter_on = cfg.sediment_plume and cfg.sediment_mode in ("hybrid", "3d")

    plugins = [
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
        '  <render_engine>ogre2</render_engine>\n</plugin>',
        '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>',
        '<plugin filename="gz-sim-buoyancy-system" name="gz::sim::systems::Buoyancy">\n'
        "  <graded_buoyancy>\n"
        "    <default_density>1025</default_density>\n"
        "    <density_change>\n"
        "      <above_depth>0</above_depth>\n"
        "      <density>1</density>\n"
        "    </density_change>\n"
        "  </graded_buoyancy>\n"
        "  <enable>udin_rov_pilot::base_link</enable>\n"
        "</plugin>",
    ]
    if emitter_on:
        plugins.append('<plugin filename="gz-sim-particle-emitter-system" '
                       'name="gz::sim::systems::ParticleEmitter"/>')

    parts: list[str] = []
    parts.append(_seafloor_model_sdf(models_root, _layout_extent(cfg, tether_pts)))

    if cfg.ship_pose is not None:
        if cfg.ship_model == "fuel":
            parts.append(_fuel_ship_model_sdf(models_root, cfg))
        else:
            parts.append(_inline_training_model(
                models_root, "sunken_ship", "sunken_ship", cfg.ship_pose,
                cfg.ship_scale))
    for i, rk in enumerate(cfg.rock_placements):
        parts.append(_inline_training_model(
            models_root, rk["model"], f"{rk['model']}_{i}",
            (rk["x"], rk["y"], rk["z"], rk["yaw"]), float(rk["scale"])))
    for mk in cfg.markers:
        parts.append(_inline_training_model(
            models_root, "inspection_marker", f"inspection_marker_{mk['name']}",
            (mk["x"], mk["y"], mk["z"], 0.0)))
    if cfg.clump_pose is not None:
        parts.append(_inline_training_model(
            models_root, "clump_weight", "clump_weight", cfg.clump_pose))
    if cfg.cable_waypoints:
        parts.append(_cable_model_sdf(list(cfg.cable_waypoints)))

    sx, sy, sz = cfg.spawn_pos
    if tether_pts is not None:
        parts.append(_tether_model_sdf(cfg, tether_pts, rov_sdf_text))
    else:
        parts.append(f"""\
<include>
  <uri>model://udin_rov_pilot</uri>
  <name>udin_rov_pilot</name>
  <pose>{_vec(sx, sy, sz, 0, 0, 0)}</pose>
</include>""")

    sun = f"""\
<light type="directional" name="sun">
  <cast_shadows>false</cast_shadows>
  <pose>0 0 10 0 0 0</pose>
  <diffuse>0.9 0.95 1.0 1</diffuse>
  <specular>0.2 0.2 0.2 1</specular>
  <intensity>{_f(cfg.sun_intensity)}</intensity>
  <direction>-0.4 0.2 -0.9</direction>
</light>"""

    header = f"""\
<?xml version="1.0" ?>
<!-- Generated by generate_training_world.py (level {cfg.level} {cfg.level_name}, scale {cfg.scale}). Do not edit. -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="training_physics" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <scene>
      <ambient>{amb} 1</ambient>
      <background>{bg} 1</background>
      <grid>false</grid>
      <shadows>false</shadows>
    </scene>
"""
    body = "\n".join(_indent(p, 4) for p in plugins + [sun] + parts)
    return header + body + "\n  </world>\n</sdf>\n"


def _meta_dict(cfg: TrainingConfig, world_name: str, tether_pts) -> dict:
    ship_center = list(cfg.ship_obb[:2]) if cfg.ship_obb else None
    return {
        "level": cfg.level,
        "level_name": cfg.level_name,
        "scale": cfg.scale,
        "ship_model": cfg.ship_model,
        "world_name": world_name,
        "visibility": cfg.visibility,
        "far_clip": cfg.far_clip,
        "current_speed": cfg.current_speed,
        "current_dir": cfg.current_dir,
        "current_gust": cfg.current_gust,
        "use_tether": cfg.use_tether,
        "spawn_pos": list(cfg.spawn_pos),
        "gates": [dict(g) for g in cfg.gates],
        "cable_waypoints": [list(w) for w in cfg.cable_waypoints],
        "ship_center": ship_center,
        "ship_obb": list(cfg.ship_obb) if cfg.ship_obb else None,
        "ship_pose": list(cfg.ship_pose) if cfg.ship_pose else None,
        "clump_pos": list(cfg.clump_pose[:3]) if cfg.clump_pose else None,
        "tether_length": float(cfg.tether_length) if cfg.use_tether else 0.0,
        "tether_links": cfg.tether_links if cfg.use_tether else 0,
        "tether_segments": [float(s) for s in cfg.tether_segments],
        "tether_points": [list(q) for q in tether_pts] if tether_pts else [],
        "rocks": [dict(r) for r in cfg.rock_placements],
        "markers": [dict(m) for m in cfg.markers],
        "sediment_plume": cfg.sediment_plume,
        "sediment_mode": cfg.sediment_mode,
        "depth_fog": cfg.depth_fog,
        "par_time_s": cfg.par_time_s,
        "max_time_s": cfg.max_time_s,
    }


def generate_world_bundle(cfg: TrainingConfig, out_dir: Path,
                          models_root: Path) -> dict[str, Path]:
    """Write world, meta JSON and rendered ``udin_rov_pilot`` model into ``out_dir``."""
    out_dir = Path(out_dir)
    models_root = Path(models_root).resolve()
    template = models_root / "udin_rov_pilot" / "model.sdf.in"
    config = models_root / "udin_rov_pilot" / "model.config"
    for need in (template, config, models_root / "training",
                 models_root / SAND_TEXTURE):
        if not need.exists():
            raise FileNotFoundError(f"models_root {models_root} is missing {need}")

    out_dir.mkdir(parents=True, exist_ok=True)
    rov_dir = out_dir / "udin_rov_pilot"
    rov_dir.mkdir(parents=True, exist_ok=True)
    rov_sdf_text = _render_rov_model(cfg, template.read_text(encoding="utf-8"))
    (rov_dir / "model.sdf").write_text(rov_sdf_text, encoding="utf-8")
    shutil.copyfile(config, rov_dir / "model.config")

    world_name = f"rov_train_l{cfg.level}"
    tether_pts = compute_tether_points(cfg) if cfg.use_tether else None
    world_path = out_dir / f"{world_name}.world"
    world_path.write_text(
        _world_sdf(cfg, models_root, world_name, tether_pts, rov_sdf_text),
        encoding="utf-8")
    meta_path = out_dir / f"{world_name}_meta.json"
    tmp = meta_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(_meta_dict(cfg, world_name, tether_pts), indent=2),
                   encoding="utf-8")
    tmp.replace(meta_path)
    return {"world": world_path, "meta": meta_path, "rov_model_dir": rov_dir}


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Generate a pilot-training Gazebo world bundle.")
    ap.add_argument("--level", default="1")
    ap.add_argument("--scale", default="mini")
    ap.add_argument("--visibility", default="")
    ap.add_argument("--current-speed", default="")
    ap.add_argument("--current-dir", default="")
    ap.add_argument("--current-gust", default="")
    ap.add_argument("--use-tether", default="")
    ap.add_argument("--tether-links", default="30")
    ap.add_argument("--tether-mode", default="")
    ap.add_argument("--tether-length", default="")
    ap.add_argument("--tether-seg-len", default="")
    ap.add_argument("--sediment-plume", default="")
    ap.add_argument("--sediment-mode", default="hybrid")
    ap.add_argument("--depth-fog", default="false")
    ap.add_argument("--ship-model", default="local")
    ap.add_argument("--out-dir", default=str(Path(tempfile.gettempdir())))
    ap.add_argument("--models-root", default=str(DEFAULT_MODELS_ROOT))
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        cfg = resolve_training_config(
            level=args.level, scale=args.scale, visibility=args.visibility,
            current_speed=args.current_speed, current_dir=args.current_dir,
            current_gust=args.current_gust, use_tether=args.use_tether,
            tether_links=args.tether_links, tether_mode=args.tether_mode,
            tether_length=args.tether_length, tether_seg_len=args.tether_seg_len,
            sediment_plume=args.sediment_plume, sediment_mode=args.sediment_mode,
            depth_fog=args.depth_fog, ship_model=args.ship_model)
        paths = generate_world_bundle(cfg, Path(args.out_dir),
                                      Path(args.models_root))
    except (ValueError, FileNotFoundError) as exc:
        print(f"generate_training_world: error: {exc}", file=sys.stderr)
        return 2
    for key, path in paths.items():
        print(f"{key}={path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
