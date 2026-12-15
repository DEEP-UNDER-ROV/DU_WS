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
import random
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
    CABLE_Z, SEABED_Z, TrainingConfig,
    point_to_obb_distance_2d, point_to_polyline_distance_2d,
    resolve_training_config)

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


def _cable_model_sdf(waypoints: list[tuple[float, float]],
                     height_fn=None) -> str:
    """Static visual-only chain of cylinders (segments) and spheres (joints)."""
    if height_fn is not None and len(waypoints) >= 2:
        pts3: list[Vec3] = []
        for idx, (x0, y0) in enumerate(waypoints):
            if idx == len(waypoints) - 1:
                pts3.append((x0, y0, CABLE_Z + height_fn(x0, y0)))
                continue
            x1, y1 = waypoints[idx + 1]
            seg_d = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, int(math.ceil(seg_d / 1.0)))
            for k in range(steps):
                t = k / steps
                px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
                pts3.append((px, py, CABLE_Z + height_fn(px, py)))
        pts = pts3
    else:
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


def _scale_model_element(model: ET.Element,
                         scale: float | tuple[float, float, float],
                         mesh_base: Path) -> None:
    """Scale a model's geometry (uniform or XYZ) in place and absolutise URIs."""
    if isinstance(scale, (tuple, list)):
        sx, sy, sz = float(scale[0]), float(scale[1]), float(scale[2])
    else:
        sx = sy = sz = float(scale)
    s_xy = max(sx, sy)
    for pose in model.iter("pose"):
        if pose.text and pose.text.strip():
            v = [float(t) for t in pose.text.split()]
            factors = (sx, sy, sz)
            for i in range(min(3, len(v))):
                v[i] *= factors[i]
            pose.text = _vec(*v)
    for geom in model.iter("geometry"):
        for shape in list(geom):
            if shape.tag == "box":
                size = shape.find("size")
                v = [float(t) * f for t, f in zip(size.text.split(), (sx, sy, sz))]
                size.text = _vec(*v)
            elif shape.tag in ("sphere", "cylinder", "capsule"):
                rad = shape.find("radius")
                if rad is not None:
                    rad.text = _f(float(rad.text) * s_xy)
                ln = shape.find("length")
                if ln is not None:
                    ln.text = _f(float(ln.text) * sz)
            elif shape.tag == "ellipsoid":
                e = shape.find("radii")
                e.text = _vec(*[float(t) * f for t, f in zip(e.text.split(), (sx, sy, sz))])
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
                sc.text = _vec(*[float(t) * f for t, f in zip(sc.text.split(), (sx, sy, sz))])
    for map_tag in ("albedo_map", "normal_map", "metalness_map", "roughness_map", "emissive_map"):
        for m_el in model.iter(map_tag):
            if m_el.text and "://" not in m_el.text:
                m_el.text = "file://" + str((mesh_base / m_el.text.strip()).resolve())


def _inline_training_model(models_root: Path, source: str, name: str,
                           pose: tuple[float, ...],
                           scale: float | tuple[float, float, float] = 1.0) -> str:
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
    if len(pose) == 6:
        pe.text = _vec(*pose)
    else:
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


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def _rect_distance(x: float, y: float, xmin: float, xmax: float,
                   ymin: float, ymax: float) -> float:
    dx = max(xmin - x, 0.0, x - xmax)
    dy = max(ymin - y, 0.0, y - ymax)
    return math.hypot(dx, dy)


def _terrain_context(cfg: TrainingConfig,
                     tether_pts: list[Vec3] | None) -> dict:
    """Precompute flat-pad geometries and arena bounding box for terrain queries."""
    xs = [cfg.spawn_pos[0]]
    ys = [cfg.spawn_pos[1]]

    def take(x: float, y: float, r: float = 0.0) -> None:
        xs.extend((x - r, x + r))
        ys.extend((y - r, y + r))

    for g in cfg.gates:
        take(g["x"], g["y"], g.get("width", 0.0) + 1.0)
    for x, y in cfg.cable_waypoints:
        take(x, y, 1.0)
    for rk in cfg.rock_placements:
        if rk.get("role", "course") != "ambient":
            take(rk["x"], rk["y"], rk.get("radius", 0.0) + 1.0)
    for mk in cfg.markers:
        take(mk["x"], mk["y"], 1.0)
    if cfg.ship_obb:
        cx, cy, hl, hw, _ = cfg.ship_obb
        take(cx, cy, math.hypot(hl, hw) + 2.0)
    if cfg.clump_pose:
        take(cfg.clump_pose[0], cfg.clump_pose[1], 2.0)
    for q in tether_pts or []:
        take(q[0], q[1], 1.5)

    tether_xy = [(q[0], q[1]) for q in tether_pts] if tether_pts else []
    arena_box = (min(xs) - 4.0, max(xs) + 4.0, min(ys) - 4.0, max(ys) + 4.0)
    return {
        "spawn_xy": (cfg.spawn_pos[0], cfg.spawn_pos[1]),
        "clump_xy": (cfg.clump_pose[0], cfg.clump_pose[1]) if cfg.clump_pose else None,
        "tether_xy": tether_xy,
        "ship_obb": cfg.ship_obb,
        "arena_box": arena_box,
        "intensity": cfg.terrain_intensity,
    }


def _pad_clearance(x: float, y: float, ctx: dict) -> float:
    """Return normalized [0..1] blend factor: 0 inside protected flat pads, 1 outside.

    Keeps spawn, clump weight, tether corridor, and the ship hull footprint
    at ``z = 0``, while tightening the wreck's outer apron so seabed contours
    rise inside the ``1.5-6.0 m`` orbit inspection band.
    """
    sx, sy = ctx["spawn_xy"]
    clear = _smoothstep(3.2, 6.2, math.hypot(x - sx, y - sy))
    if ctx["clump_xy"] is not None:
        cx, cy = ctx["clump_xy"]
        clear = min(clear, _smoothstep(2.5, 5.0, math.hypot(x - cx, y - cy)))
    if ctx["tether_xy"]:
        d_tet = point_to_polyline_distance_2d(x, y, ctx["tether_xy"])
        clear = min(clear, _smoothstep(2.5, 5.0, d_tet))
    if ctx["ship_obb"] is not None:
        d_ship = point_to_obb_distance_2d(x, y, *ctx["ship_obb"])
        if ctx["intensity"] == "aggressive":
            clear = min(clear, _smoothstep(0.6, 2.0, d_ship))
        else:
            clear = min(clear, _smoothstep(1.0, 3.0, d_ship))
    return clear


def _interior_relief_at(x: float, y: float, ctx: dict,
                        rim_mask: float | None = None) -> float:
    """Interior contoured dunes/ridges (and around-ship orbital relief)."""
    pad_mask = _pad_clearance(x, y, ctx)
    if rim_mask is None:
        xmin, xmax, ymin, ymax = ctx["arena_box"]
        d_arena = _rect_distance(x, y, xmin, xmax, ymin, ymax)
        rim_mask = _smoothstep(2.0, 26.0, d_arena)

    if ctx["intensity"] == "aggressive":
        ridge = 1.0 - abs(math.sin(0.28 * x + 0.14 * math.sin(0.22 * y)))
        cross = 0.5 + 0.5 * math.cos(0.19 * y - 0.11 * x)
        mound = 0.5 + 0.5 * math.sin(0.36 * x - 0.31 * y)
        interior_raw = 2.6 * (0.55 * ridge + 0.45 * cross) + 1.0 * mound
        if ctx["ship_obb"] is not None:
            scx, scy = ctx["ship_obb"][0], ctx["ship_obb"][1]
            d_ship = point_to_obb_distance_2d(x, y, *ctx["ship_obb"])
            orbit_band = _smoothstep(0.8, 2.2, d_ship) * (1.0 - _smoothstep(6.5, 11.5, d_ship))
            ang = math.atan2(y - scy, x - scx)
            lobe = 0.5 + 0.5 * math.sin(4.0 * ang + 0.35 * d_ship)
            wave = 0.5 + 0.5 * math.cos(0.75 * d_ship - 2.0 * ang)
            interior_raw += orbit_band * (1.4 * lobe + 1.0 * wave)
    else:
        w1 = 0.5 + 0.5 * math.sin(0.16 * x + 0.12 * y)
        w2 = 0.5 + 0.5 * math.cos(0.27 * x - 0.21 * y)
        interior_raw = 0.80 * w1 + 0.45 * w2  # 0..1.25 m gentle dunes

    return max(0.0, pad_mask * (1.0 - 0.6 * rim_mask) * interior_raw)


def _contour_height_at(x: float, y: float, ctx: dict) -> float:
    """Analytical seabed height offset >= 0 m above SEABED_Z."""
    xmin, xmax, ymin, ymax = ctx["arena_box"]
    d_arena = _rect_distance(x, y, xmin, xmax, ymin, ymax)
    rim_mask = _smoothstep(2.0, 26.0, d_arena)
    interior = _interior_relief_at(x, y, ctx, rim_mask=rim_mask)

    # Surrounding 10-18 m volcanic/canyon underwater mountains
    r1 = 1.0 - abs(math.sin(0.065 * x + 0.048 * y + 0.7 * math.cos(0.04 * x - 0.05 * y)))
    r2 = 1.0 - abs(math.cos(0.095 * y - 0.055 * x + 0.4 * math.sin(0.07 * y)))
    mtn_raw = 6.5 + 11.5 * (0.60 * r1 + 0.40 * r2)
    mountains = rim_mask * mtn_raw
    return max(0.0, interior + mountains)


def evaluate_terrain_height(x: float, y: float, cfg: TrainingConfig,
                            tether_pts: list[Vec3] | None = None) -> float:
    """Return seabed height above ``SEABED_Z`` at ``(x, y)`` for ``cfg``."""
    if cfg.terrain != "contour":
        return 0.0
    ctx = _terrain_context(cfg, tether_pts)
    return _contour_height_at(x, y, ctx)


def _write_heightfield_grid_obj(path: Path, xs: list[float], ys: list[float],
                                zs: list[list[float]], uv_scale: float = 12.0,
                                split_h: float | None = None,
                                sand_path: Path | None = None,
                                mtn_path: Path | None = None,
                                write_combined: bool = True) -> None:
    """Write a heightfield grid OBJ with smooth normals and optional sand/mountain split."""
    nx, ny = len(xs), len(ys)

    def idx(ix: int, iy: int) -> int:
        return ix * ny + iy + 1

    verts: list[str] = []
    uvs: list[str] = []
    norms: list[str] = []
    for ix, xv in enumerate(xs):
        for iy, yv in enumerate(ys):
            hv = zs[ix][iy]
            verts.append(f"v {xv:.4f} {yv:.4f} {hv:.4f}")
            uvs.append(f"vt {xv / uv_scale:.4f} {yv / uv_scale:.4f}")
            ix0, ix1 = max(0, ix - 1), min(nx - 1, ix + 1)
            iy0, iy1 = max(0, iy - 1), min(ny - 1, iy + 1)
            dx = max(xs[ix1] - xs[ix0], 1e-6)
            dy = max(ys[iy1] - ys[iy0], 1e-6)
            dhx = (zs[ix1][iy] - zs[ix0][iy]) / dx
            dhy = (zs[ix][iy1] - zs[ix][iy0]) / dy
            nlen = math.sqrt(dhx * dhx + dhy * dhy + 1.0)
            norms.append(f"vn {-dhx / nlen:.5f} {-dhy / nlen:.5f} {1.0 / nlen:.5f}")

    all_f: list[str] = []
    sand_f: list[str] = []
    mtn_f: list[str] = []
    for ix in range(nx - 1):
        for iy in range(ny - 1):
            a = idx(ix, iy)
            b = idx(ix + 1, iy)
            c = idx(ix + 1, iy + 1)
            d = idx(ix, iy + 1)
            t1 = f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}"
            t2 = f"f {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}"
            all_f.extend((t1, t2))
            if split_h is not None:
                h1 = (zs[ix][iy] + zs[ix + 1][iy] + zs[ix + 1][iy + 1]) / 3.0
                h2 = (zs[ix][iy] + zs[ix + 1][iy + 1] + zs[ix][iy + 1]) / 3.0
                (sand_f if h1 <= split_h else mtn_f).append(t1)
                (sand_f if h2 <= split_h else mtn_f).append(t2)

    header = ["o TerrainMesh", *verts, *uvs, *norms]
    if write_combined:
        path.write_text("\n".join([*header, *all_f]) + "\n", encoding="utf-8")
    if split_h is not None and sand_path is not None and mtn_path is not None:
        if not mtn_f:
            mtn_f.append(all_f[0])  # keep valid non-empty mesh if flat
        if not sand_f:
            sand_f.append(all_f[0])
        sand_path.write_text("\n".join([*header, *sand_f]) + "\n", encoding="utf-8")
        mtn_path.write_text("\n".join([*header, *mtn_f]) + "\n", encoding="utf-8")


def _generate_contour_terrain_objs(cfg: TrainingConfig,
                                   tether_pts: list[Vec3] | None,
                                   out_dir: Path,
                                   extent: tuple[float, float, float, float]) -> dict[str, Path]:
    """Generate procedural contoured valley + mountain visual and collision OBJs."""
    xmin, xmax, ymin, ymax = extent
    xmin -= 40.0
    xmax += 40.0
    ymin -= 40.0
    ymax += 40.0
    ctx = _terrain_context(cfg, tether_pts)

    def build_grid(n_pts: int):
        xs = [xmin + (xmax - xmin) * i / (n_pts - 1) for i in range(n_pts)]
        ys = [ymin + (ymax - ymin) * j / (n_pts - 1) for j in range(n_pts)]
        zs = [[_contour_height_at(xv, yv, ctx) for yv in ys] for xv in xs]
        return xs, ys, zs

    col_obj = out_dir / "seabed_collision.obj"
    sand_obj = out_dir / "seabed_sand.obj"
    mtn_obj = out_dir / "seabed_mountains.obj"

    cxs, cys, czs = build_grid(45)
    _write_heightfield_grid_obj(col_obj, cxs, cys, czs)

    vxs, vys, vzs = build_grid(69)
    _write_heightfield_grid_obj(
        sand_obj, vxs, vys, vzs, split_h=4.2,
        sand_path=sand_obj, mtn_path=mtn_obj, write_combined=False)
    return {"collision": col_obj, "sand": sand_obj, "mountains": mtn_obj}


def _extract_fuel_terrain_cache(fuel_model_dir: Path,
                                cache_dir: Path) -> tuple[Path, Path]:
    """Extract cropped OceanFloorShipwreck Ground and Rock terrain OBJs into cache."""
    import numpy as np  # lazy so stdlib callers avoid numpy unless terrain==fuel

    g_obj = cache_dir / "fuel_terrain_v1_ground.obj"
    r_obj = cache_dir / "fuel_terrain_v1_rock.obj"
    dae_path = fuel_model_dir / "meshes" / "underwaterworld.dae"
    if not dae_path.is_file():
        raise FileNotFoundError(f"Missing Collada mesh: {dae_path}")

    dae_mtime = dae_path.stat().st_mtime
    if (
        g_obj.is_file() and g_obj.stat().st_size > 0 and g_obj.stat().st_mtime >= dae_mtime
        and r_obj.is_file() and r_obj.stat().st_size > 0 and r_obj.stat().st_mtime >= dae_mtime
    ):
        return g_obj, r_obj

    unit_m = 1.0
    mats: dict[str, np.ndarray] = {}
    geoms: dict[str, dict] = {}
    want_geoms = {"SunkenShip-lib", "Ground-lib", "Rock-lib"}
    want_nodes = {"SunkenShip", "Ground", "Rock"}

    for _, elem in ET.iterparse(str(dae_path), events=("end",)):
        tag = elem.tag.split("}")[-1]
        if tag == "asset":
            u = elem.find("{*}unit")
            if u is not None and u.attrib.get("meter"):
                unit_m = float(u.attrib["meter"])
            elem.clear()
        elif tag == "node" and elem.attrib.get("name") in want_nodes:
            m_el = elem.find("{*}matrix")
            if m_el is not None and m_el.text:
                vals = np.fromstring(m_el.text, sep=" ")
                if vals.size == 16:
                    mats[elem.attrib["name"]] = vals.reshape(4, 4)
            elem.clear()
        elif tag == "geometry" and elem.attrib.get("id") in want_geoms:
            gid = elem.attrib["id"]
            sources: dict[str, np.ndarray] = {}
            for src in elem.findall("{*}mesh/{*}source"):
                sid = src.attrib.get("id", "")
                fa = src.find("{*}float_array")
                if fa is not None and fa.text:
                    sources[sid] = np.fromstring(fa.text, sep=" ")
            verts_el = elem.find("{*}mesh/{*}vertices")
            pos_id = ""
            if verts_el is not None:
                vin = verts_el.find("{*}input[@semantic='POSITION']")
                if vin is not None:
                    pos_id = vin.attrib.get("source", "").lstrip("#")
            pos_arr = sources.get(pos_id, np.empty(0)).reshape(-1, 3)

            tris = elem.find("{*}mesh/{*}triangles")
            norm_arr = np.empty((0, 3))
            uv_arr = np.empty((0, 2))
            p_arr = np.empty(0, dtype=np.int64)
            off_v, off_n, off_uv, stride = 0, -1, -1, 1
            if tris is not None:
                max_off = 0
                for inp in tris.findall("{*}input"):
                    sem = inp.attrib.get("semantic", "")
                    off = int(inp.attrib.get("offset", "0"))
                    sid = inp.attrib.get("source", "").lstrip("#")
                    tset = inp.attrib.get("set", "0")
                    max_off = max(max_off, off)
                    if sem == "VERTEX":
                        off_v = off
                    elif sem == "NORMAL":
                        off_n = off
                        norm_arr = sources.get(sid, np.empty(0)).reshape(-1, 3)
                    elif sem == "TEXCOORD" and (off_uv < 0 or tset == "0"):
                        off_uv = off
                        uv_arr = sources.get(sid, np.empty(0)).reshape(-1, 2)
                stride = max_off + 1
                p_el = tris.find("{*}p")
                if p_el is not None and p_el.text:
                    p_arr = np.fromstring(p_el.text, sep=" ", dtype=np.int64)
            geoms[gid] = {
                "pos": pos_arr, "norm": norm_arr, "uv": uv_arr, "p": p_arr,
                "off_v": off_v, "off_n": off_n, "off_uv": off_uv, "stride": stride,
            }
            elem.clear()
        elif tag in ("geometry", "node"):
            elem.clear()

    if "Ground-lib" not in geoms:
        raise RuntimeError(f"Failed to parse Ground-lib geometry from {dae_path}")

    # Align frame to Cluster 1 SunkenShip (same center & PCA yaw as _extract_fuel_ship_obj)
    ship_m = mats.get("SunkenShip", np.eye(4))
    if "SunkenShip-lib" in geoms and len(geoms["SunkenShip-lib"]["pos"]) > 0:
        sp = geoms["SunkenShip-lib"]["pos"]
        sw = ((sp @ ship_m[:3, :3].T) + ship_m[:3, 3]) * unit_m
        c1 = sw[sw[:, 0] < -200.0]
        if len(c1) == 0:
            c1 = sw
        mx, my = float(c1[:, 0].mean()), float(c1[:, 1].mean())
        xy = c1[:, :2] - np.array([mx, my])
        cov = np.cov(xy.T) if len(xy) > 2 else np.eye(2)
        evals, evecs = np.linalg.eigh(cov)
        maj = evecs[:, int(np.argmax(evals))]
        mnr = np.array([-maj[1], maj[0]])
        theta = float(math.atan2(maj[1], maj[0]))
        proj_l = xy @ maj
        proj_w = xy @ mnr
        l_hi, l_lo = np.percentile(proj_l, 85), np.percentile(proj_l, 15)
        w_hi = proj_w[proj_l >= l_hi]
        w_lo = proj_w[proj_l <= l_lo]
        if len(w_hi) and len(w_lo) and (w_hi.max() - w_hi.min()) > (w_lo.max() - w_lo.min()):
            theta += math.pi
        c_th, s_th = math.cos(-theta), math.sin(-theta)
        R_xy = np.array([[c_th, -s_th, 0.0], [s_th, c_th, 0.0], [0.0, 0.0, 1.0]])
    else:
        mx, my, R_xy = 0.0, 0.0, np.eye(3)

    def xform_pts(geom_key: str, node_key: str):
        g = geoms[geom_key]
        M = mats.get(node_key, np.eye(4))
        p = g["pos"]
        w = ((p @ M[:3, :3].T) + M[:3, 3]) * unit_m
        w[:, 0] -= mx
        w[:, 1] -= my
        w = w @ R_xy.T
        nrm = g["norm"]
        if len(nrm):
            Rn = M[:3, :3] / np.maximum(np.linalg.norm(M[:3, :3], axis=0), 1e-9)
            nrm = nrm @ Rn.T @ R_xy.T
            nlen = np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
            nrm = nrm / nlen
        return w, nrm, g

    gw, gn, gg = xform_pts("Ground-lib", "Ground")
    near_ship = gw[np.hypot(gw[:, 0], gw[:, 1]) <= 12.0]
    z0 = float(np.median(near_ship[:, 2])) if len(near_ship) else float(np.min(gw[:, 2]))
    gw[:, 2] -= z0

    def crop_and_write(w_pts: np.ndarray, nrm: np.ndarray, g: dict,
                       out_obj: Path, radius_m: float, name: str) -> None:
        keep_v = np.hypot(w_pts[:, 0], w_pts[:, 1]) <= radius_m
        p_raw = g["p"]
        stride = g["stride"]
        ntris = len(p_raw) // (3 * stride)
        tris = p_raw[:ntris * 3 * stride].reshape(ntris, 3, stride)
        vi = tris[:, :, g["off_v"]]
        mask = keep_v[vi[:, 0]] & keep_v[vi[:, 1]] & keep_v[vi[:, 2]]
        sel = tris[mask]
        u_v, inv_v = np.unique(sel[:, :, g["off_v"]].ravel(), return_inverse=True)
        inv_v = inv_v.reshape(-1, 3) + 1

        has_n = g["off_n"] >= 0 and len(nrm) > 0
        has_uv = g["off_uv"] >= 0 and len(g["uv"]) > 0
        lines = [f"o {name}"]
        v_sel = w_pts[u_v]
        lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}" for x, y, z in v_sel)

        if has_uv:
            u_uv, inv_uv = np.unique(sel[:, :, g["off_uv"]].ravel(), return_inverse=True)
            inv_uv = inv_uv.reshape(-1, 3) + 1
            uv_sel = g["uv"][u_uv]
            lines.extend(f"vt {u:.5f} {v:.5f}" for u, v in uv_sel)
        if has_n:
            u_n, inv_n = np.unique(sel[:, :, g["off_n"]].ravel(), return_inverse=True)
            inv_n = inv_n.reshape(-1, 3) + 1
            n_sel = nrm[u_n]
            lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}" for nx, ny, nz in n_sel)

        for k in range(len(inv_v)):
            v0, v1, v2 = inv_v[k]
            if has_uv and has_n:
                lines.append(
                    f"f {v0}/{inv_uv[k,0]}/{inv_n[k,0]} "
                    f"{v1}/{inv_uv[k,1]}/{inv_n[k,1]} "
                    f"{v2}/{inv_uv[k,2]}/{inv_n[k,2]}")
            elif has_uv:
                lines.append(f"f {v0}/{inv_uv[k,0]} {v1}/{inv_uv[k,1]} {v2}/{inv_uv[k,2]}")
            elif has_n:
                lines.append(f"f {v0}//{inv_n[k,0]} {v1}//{inv_n[k,1]} {v2}//{inv_n[k,2]}")
            else:
                lines.append(f"f {v0} {v1} {v2}")

        out_obj.parent.mkdir(parents=True, exist_ok=True)
        tmp = out_obj.with_suffix(".obj.tmp")
        tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
        tmp.replace(out_obj)

    cache_dir.mkdir(parents=True, exist_ok=True)
    crop_and_write(gw, gn, gg, g_obj, radius_m=95.0, name="FuelGround")
    if "Rock-lib" in geoms and len(geoms["Rock-lib"]["pos"]) > 0:
        rw, rn, rg = xform_pts("Rock-lib", "Rock")
        rw[:, 2] -= z0
        crop_and_write(rw, rn, rg, r_obj, radius_m=95.0, name="FuelRock")
    else:
        r_tmp = r_obj.with_suffix(".obj.tmp")
        r_tmp.write_text("o FuelRock\n", encoding="utf-8")
        r_tmp.replace(r_obj)
    return g_obj, r_obj


def _build_tri_height_fn(verts: list[Vec3], tris_idx: list[tuple[int, int, int]]):
    """Build a fast spatial-hashed barycentric ground height query ``(x, y) -> z``."""
    cell = 4.0
    buckets: dict[tuple[int, int], list[int]] = {}
    for ti, (i0, i1, i2) in enumerate(tris_idx):
        p0, p1, p2 = verts[i0], verts[i1], verts[i2]
        x0 = math.floor(min(p0[0], p1[0], p2[0]) / cell)
        x1 = math.floor(max(p0[0], p1[0], p2[0]) / cell)
        y0 = math.floor(min(p0[1], p1[1], p2[1]) / cell)
        y1 = math.floor(max(p0[1], p1[1], p2[1]) / cell)
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                buckets.setdefault((cx, cy), []).append(ti)

    def query(x: float, y: float) -> float:
        key = (math.floor(x / cell), math.floor(y / cell))
        for ti in buckets.get(key, ()):
            i0, i1, i2 = tris_idx[ti]
            ax, ay, az = verts[i0]
            bx, by, bz = verts[i1]
            cx, cy, cz = verts[i2]
            denom = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
            if abs(denom) < 1e-10:
                continue
            w0 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / denom
            w1 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / denom
            w2 = 1.0 - w0 - w1
            if w0 >= -1e-4 and w1 >= -1e-4 and w2 >= -1e-4:
                return max(0.0, w0 * az + w1 * bz + w2 * cz)
        return 0.0

    return query


def _prepare_fuel_terrain_objs(cfg: TrainingConfig, tether_pts: list[Vec3] | None,
                               fuel_model_dir: Path,
                               out_dir: Path) -> tuple[Path, Path | None, object]:
    """Translate Fuel terrain to course center, apply terrain_intensity, and clear pads."""
    cache_dir = Path(os.environ.get("XDG_CACHE_HOME",
                                    str(Path.home() / ".cache"))) / "rov_sim"
    g_cache, r_cache = _extract_fuel_terrain_cache(fuel_model_dir, cache_dir)
    ctx = _terrain_context(cfg, tether_pts)
    if cfg.ship_pose is not None:
        ox, oy = cfg.ship_pose[0], cfg.ship_pose[1]
    else:
        ax0, ax1, ay0, ay1 = ctx["arena_box"]
        ox, oy = 0.5 * (ax0 + ax1), 0.5 * (ay0 + ay1)

    cable_xy = list(cfg.cable_waypoints)
    gate_xy = [(g["x"], g["y"]) for g in cfg.gates]
    rock_xy = [(rk["x"], rk["y"], float(rk.get("radius", 1.5))) for rk in cfg.rock_placements]
    ship_rock_min = 3.5 if cfg.terrain_intensity == "aggressive" else 4.5

    def rock_inside_course(x: float, y: float) -> bool:
        if math.hypot(x - ctx["spawn_xy"][0], y - ctx["spawn_xy"][1]) < 5.5:
            return True
        if ctx["clump_xy"] and math.hypot(x - ctx["clump_xy"][0], y - ctx["clump_xy"][1]) < 4.5:
            return True
        if ctx["tether_xy"] and point_to_polyline_distance_2d(x, y, ctx["tether_xy"]) < 4.5:
            return True
        if cable_xy and point_to_polyline_distance_2d(x, y, cable_xy) < 4.5:
            return True
        if any(math.hypot(x - gx, y - gy) < 4.5 for gx, gy in gate_xy):
            return True
        if ctx["ship_obb"] and point_to_obb_distance_2d(x, y, *ctx["ship_obb"]) < ship_rock_min:
            return True
        if any(math.hypot(x - rx, y - ry) < rr + 1.5 for rx, ry, rr in rock_xy):
            return True
        return False

    g_verts: list[Vec3] = []
    g_uvs: list[str] = []
    g_faces: list[tuple[tuple[int, int, int], tuple[str, str, str]]] = []
    for ln in g_cache.read_text(encoding="utf-8").splitlines():
        if ln.startswith("v "):
            _, sx, sy, sz = ln.split()
            wx = float(sx) + ox
            wy = float(sy) + oy
            pad_mask = _pad_clearance(wx, wy, ctx)
            base_z = max(0.0, float(sz)) * pad_mask
            if cfg.terrain_intensity == "aggressive":
                wz = max(0.0, 1.35 * base_z + _interior_relief_at(wx, wy, ctx))
            else:
                wz = base_z
            g_verts.append((wx, wy, wz))
        elif ln.startswith("vt "):
            g_uvs.append(ln)
        elif ln.startswith("f "):
            toks = ln.split()[1:4]
            vi = (
                int(toks[0].split("/")[0]) - 1,
                int(toks[1].split("/")[0]) - 1,
                int(toks[2].split("/")[0]) - 1,
            )
            uvt = (
                toks[0].split("/")[1] if "/" in toks[0] else "",
                toks[1].split("/")[1] if "/" in toks[1] else "",
                toks[2].split("/")[1] if "/" in toks[2] else "",
            )
            g_faces.append((vi, uvt))

    # Recompute smooth vertex normals matching deformed heights
    nx_acc = [0.0] * len(g_verts)
    ny_acc = [0.0] * len(g_verts)
    nz_acc = [0.0] * len(g_verts)
    for (i0, i1, i2), _ in g_faces:
        ax, ay, az = g_verts[i0]
        bx, by, bz = g_verts[i1]
        cx, cy, cz = g_verts[i2]
        ux, uy, uz = bx - ax, by - ay, bz - az
        vx, vy, vz = cx - ax, cy - ay, cz - az
        fx = uy * vz - uz * vy
        fy = uz * vx - ux * vz
        fz = ux * vy - uy * vx
        for idx_v in (i0, i1, i2):
            nx_acc[idx_v] += fx
            ny_acc[idx_v] += fy
            nz_acc[idx_v] += fz

    g_out = out_dir / "fuel_ground.obj"
    g_lines = ["o FuelGround"]
    g_lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}" for x, y, z in g_verts)
    g_lines.extend(g_uvs)
    for idx_v in range(len(g_verts)):
        nx, ny, nz = nx_acc[idx_v], ny_acc[idx_v], nz_acc[idx_v]
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen < 1e-9:
            g_lines.append("vn 0.00000 0.00000 1.00000")
        else:
            g_lines.append(f"vn {nx / nlen:.5f} {ny / nlen:.5f} {nz / nlen:.5f}")
    has_uv = len(g_uvs) > 0
    for (i0, i1, i2), (u0, u1, u2) in g_faces:
        v0, v1, v2 = i0 + 1, i1 + 1, i2 + 1
        if has_uv and u0 and u1 and u2:
            g_lines.append(f"f {v0}/{u0}/{v0} {v1}/{u1}/{v1} {v2}/{u2}/{v2}")
        else:
            g_lines.append(f"f {v0}//{v0} {v1}//{v1} {v2}//{v2}")
    g_out.write_text("\n".join(g_lines) + "\n", encoding="utf-8")

    ground_height_fn = _build_tri_height_fn(g_verts, [vi for vi, _ in g_faces])

    r_out = out_dir / "fuel_rock.obj"
    r_lines: list[str] = []
    v_keep: list[bool] = [False]
    has_faces = False
    for ln in r_cache.read_text(encoding="utf-8").splitlines():
        if ln.startswith("v "):
            _, sx, sy, sz = ln.split()
            wx = float(sx) + ox
            wy = float(sy) + oy
            wz = float(sz)
            v_keep.append(not rock_inside_course(wx, wy))
            r_lines.append(f"v {wx:.4f} {wy:.4f} {wz:.4f}")
        elif ln.startswith("f "):
            idxs = [int(tok.split("/")[0]) for tok in ln.split()[1:4]]
            if all(0 < vi < len(v_keep) and v_keep[vi] for vi in idxs):
                has_faces = True
                r_lines.append(ln)
        else:
            r_lines.append(ln)
    if has_faces:
        r_out.write_text("\n".join(r_lines) + "\n", encoding="utf-8")
        return g_out, r_out, ground_height_fn
    return g_out, None, ground_height_fn


def _seafloor_model_sdf(cfg: TrainingConfig, models_root: Path,
                        tether_pts: list[Vec3] | None, out_dir: Path,
                        extent: tuple[float, float, float, float],
                        tile: float = 25.0) -> tuple[str, object | None]:
    """Seabed + mountain terrain SDF under canonical model ``sand_heightmap``."""
    tex = "file://" + str((models_root / SAND_TEXTURE).resolve())
    normal = "file://" + str((models_root / "sand_heightmap/materials/flat_normal.png").resolve())

    if cfg.terrain == "contour":
        t_ctx = _terrain_context(cfg, tether_pts)
        objs = _generate_contour_terrain_objs(cfg, tether_pts, out_dir, extent)
        sdf = f"""\
<model name="sand_heightmap">
  <static>true</static>
  <pose>0 0 {_f(SEABED_Z)} 0 0 0</pose>
  <link name="link">
    <collision name="seafloor_collision">
      <geometry><mesh><uri>file://{objs['collision'].resolve()}</uri></mesh></geometry>
    </collision>
    <visual name="seabed_sand_visual">
      <geometry><mesh><uri>file://{objs['sand'].resolve()}</uri></mesh></geometry>
      <material>
        <ambient>0.9 0.9 0.9 1</ambient><diffuse>1 1 1 1</diffuse>
        <specular>0.08 0.08 0.08 1</specular>
        <pbr><metal>
          <albedo_map>{tex}</albedo_map>
          <normal_map>{normal}</normal_map>
          <roughness>0.92</roughness><metalness>0.01</metalness>
        </metal></pbr>
      </material>
    </visual>
    <visual name="seabed_mountains_visual">
      <geometry><mesh><uri>file://{objs['mountains'].resolve()}</uri></mesh></geometry>
      <material>
        <ambient>0.24 0.25 0.23 1</ambient>
        <diffuse>0.38 0.39 0.35 1</diffuse>
        <specular>0.06 0.06 0.06 1</specular>
        <pbr><metal><roughness>0.95</roughness><metalness>0.02</metalness></metal></pbr>
      </material>
    </visual>
  </link>
</model>"""
        return sdf, (lambda x, y: _contour_height_at(x, y, t_ctx))

    if cfg.terrain == "fuel":
        fdir = _find_local_fuel_ship_dir()
        if fdir is None:
            raise FileNotFoundError(
                "Local OceanFloorShipwreck cache not found under ~/.gz/fuel; "
                "use terrain:=contour (default) or cache OceanFloorShipwreck first."
            )
        g_obj, r_obj, ground_height_fn = _prepare_fuel_terrain_objs(
            cfg, tether_pts, fdir, out_dir)
        tex_dir = (fdir / "materials" / "textures").resolve()

        def pbr_tags(maps: tuple[tuple[str, str], ...]) -> str:
            tags = []
            for el_name, fname in maps:
                p = tex_dir / fname
                if p.is_file():
                    tags.append(f"<{el_name}>file://{p}</{el_name}>")
            if not tags:
                return ""
            return "<pbr><metal>" + "".join(tags) + "</metal></pbr>"

        g_pbr = pbr_tags((
            ("albedo_map", "GroundSand_Albedo.png"),
            ("normal_map", "GroundSant_Normal.png"),
            ("roughness_map", "GroundSand_Roughness.jpg"),
        ))
        r_pbr = pbr_tags((
            ("albedo_map", "Rock_Albedo.png"),
            ("normal_map", "Rock_Normal.png"),
            ("roughness_map", "Rock_Roughness.png"),
        ))
        rock_blocks = ""
        if r_obj is not None:
            rock_blocks = f"""
    <collision name="fuel_rock_collision">
      <geometry><mesh><uri>file://{r_obj.resolve()}</uri></mesh></geometry>
    </collision>
    <visual name="fuel_rock_visual">
      <geometry><mesh><uri>file://{r_obj.resolve()}</uri></mesh></geometry>
      <material>
        <ambient>0.65 0.65 0.65 1</ambient><diffuse>1 1 1 1</diffuse>
        <specular>0.15 0.15 0.15 1</specular>
        {r_pbr}
      </material>
    </visual>"""
        sdf = f"""\
<model name="sand_heightmap">
  <static>true</static>
  <pose>0 0 {_f(SEABED_Z)} 0 0 0</pose>
  <link name="link">
    <collision name="seafloor_collision">
      <geometry><mesh><uri>file://{g_obj.resolve()}</uri></mesh></geometry>
    </collision>
    <collision name="seafloor_safety_plane">
      <pose>0 0 -0.5 0 0 0</pose>
      <geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
    </collision>
    <visual name="fuel_ground_visual">
      <geometry><mesh><uri>file://{g_obj.resolve()}</uri></mesh></geometry>
      <material>
        <ambient>0.85 0.85 0.85 1</ambient><diffuse>1 1 1 1</diffuse>
        <specular>0.1 0.1 0.1 1</specular>
        {g_pbr}
      </material>
    </visual>{rock_blocks}
  </link>
</model>"""
        return sdf, ground_height_fn

    # flat plane (terrain == "flat")
    xmin, xmax, ymin, ymax = extent
    nx = max(1, math.ceil((xmax - xmin) / tile))
    ny = max(1, math.ceil((ymax - ymin) / tile))
    x_start = (xmin + xmax) / 2.0 - nx * tile / 2.0 + tile / 2.0
    y_start = (ymin + ymax) / 2.0 - ny * tile / 2.0 + tile / 2.0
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
    sdf = f"""\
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
    return sdf, None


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
               tether_pts: list[Vec3] | None, rov_sdf_text: str,
               out_dir: Path) -> str:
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
    seafloor_sdf, height_fn = _seafloor_model_sdf(
        cfg, models_root, tether_pts, out_dir, _layout_extent(cfg, tether_pts))
    parts.append(seafloor_sdf)

    if cfg.ship_pose is not None:
        if cfg.ship_model == "fuel":
            parts.append(_fuel_ship_model_sdf(models_root, cfg))
        else:
            parts.append(_inline_training_model(
                models_root, "sunken_ship", "sunken_ship", cfg.ship_pose,
                cfg.ship_scale))
    for i, rk in enumerate(cfg.rock_placements):
        embed = min(0.55, 0.22 + 0.12 * float(rk.get("radius", 1.0)))
        rz = rk["z"] + (height_fn(rk["x"], rk["y"]) - embed if height_fn else 0.0)
        scale_val: float | tuple[float, float, float] = (
            tuple(float(v) for v in rk["scale_xyz"])
            if "scale_xyz" in rk
            else float(rk["scale"])
        )
        parts.append(_inline_training_model(
            models_root, rk["model"], f"{rk['model']}_{i}",
            (rk["x"], rk["y"], rz, float(rk.get("roll", 0.0)),
             float(rk.get("pitch", 0.0)), rk["yaw"]),
            scale_val))
    coral_sdf = _coral_reef_model_sdf(cfg, models_root, height_fn)
    if coral_sdf:
        parts.append(coral_sdf)
    for mk in cfg.markers:
        mz = mk["z"] + (height_fn(mk["x"], mk["y"]) if height_fn else 0.0)
        parts.append(_inline_training_model(
            models_root, "inspection_marker", f"inspection_marker_{mk['name']}",
            (mk["x"], mk["y"], mz, 0.0)))
    if cfg.clump_pose is not None:
        parts.append(_inline_training_model(
            models_root, "clump_weight", "clump_weight", cfg.clump_pose))
    if cfg.cable_waypoints:
        parts.append(_cable_model_sdf(list(cfg.cable_waypoints), height_fn=height_fn))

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
        "terrain": cfg.terrain,
        "terrain_intensity": cfg.terrain_intensity,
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


def _coral_reef_model_sdf(cfg: TrainingConfig, models_root: Path,
                          height_fn: Any) -> str:
    """Batch visual-only procedural coral colonies onto rocks and seabed ridges."""
    species = ("coral_staghorn", "coral_table", "coral_brain")
    assets: dict[str, tuple[str, str]] = {}
    for sp_name in species:
        mdir = models_root / "training" / sp_name
        mesh_p = mdir / "meshes" / f"{sp_name}.obj"
        tex_p = mdir / "materials" / f"{sp_name}_albedo.png"
        if not mesh_p.is_file() or not tex_p.is_file():
            return ""
        assets[sp_name] = (
            "file://" + str(mesh_p.resolve()),
            "file://" + str(tex_p.resolve()),
        )

    rng = random.Random(
        7300 + cfg.level * 131 + (17 if cfg.scale == "big" else 0)
    )
    is_big = cfg.scale == "big"
    sx_spawn, sy_spawn, _ = cfg.spawn_pos
    ship_obb = cfg.ship_obb
    cable = cfg.cable_waypoints
    markers = cfg.markers
    clump_xy = cfg.clump_pose[:2] if cfg.clump_pose is not None else None

    def _ok_coral_xy(x: float, y: float, min_spawn: float = 2.4,
                     min_ship: float = 1.0) -> bool:
        if math.hypot(x - sx_spawn, y - sy_spawn) <= min_spawn:
            return False
        if clump_xy is not None and math.hypot(x - clump_xy[0], y - clump_xy[1]) <= 2.0:
            return False
        if cable and point_to_polyline_distance_2d(x, y, cable) <= 1.4:
            return False
        if ship_obb is not None and point_to_obb_distance_2d(x, y, *ship_obb) <= min_ship:
            return False
        if any(math.hypot(x - m["x"], y - m["y"]) <= 1.2 for m in markers):
            return False
        return True

    placements: list[tuple[str, float, float, float, float, float, float, float, float]] = []

    # 1. Rock-attached reef colonies nestled around boulders
    for rk in cfg.rock_placements:
        if rng.random() > 0.75:
            continue
        n_col = 2 if rng.random() < 0.45 else 1
        r_rk = max(0.5, float(rk.get("radius", 1.2)))
        for _ in range(n_col):
            ang = rng.uniform(0.0, 2.0 * math.pi)
            off = r_rk * rng.uniform(0.55, 1.15)
            cx = rk["x"] + off * math.cos(ang)
            cy = rk["y"] + off * math.sin(ang)
            if not _ok_coral_xy(cx, cy, min_spawn=2.2, min_ship=0.9):
                continue
            sp = rng.choice(species)
            s_base = rng.uniform(0.60, 1.30) * (1.20 if is_big else 1.0)
            placements.append((
                sp, cx, cy,
                SEABED_Z + (height_fn(cx, cy) if height_fn else 0.0) - 0.06,
                rng.uniform(-0.16, 0.16), rng.uniform(-0.16, 0.16),
                rng.uniform(0.0, 2.0 * math.pi),
                s_base * rng.uniform(0.85, 1.18),
                s_base * rng.uniform(0.82, 1.20),
            ))

    # 2. Seabed & wreck-apron coral gardens
    target_garden = 75 if is_big else 45
    if ship_obb is not None:
        max_x = ship_obb[0] + ship_obb[2] + (16.0 if is_big else 11.0)
    elif cfg.gates:
        max_x = max(g["x"] for g in cfg.gates) + (15.0 if is_big else 10.0)
    else:
        max_x = 46.0 if is_big else 30.0
    xmin = -14.0 if is_big else -9.5
    ymax = 30.0 if is_big else 19.0

    added = 0
    attempts = 0
    while added < target_garden and attempts < target_garden * 12:
        attempts += 1
        if ship_obb is not None and rng.random() < 0.30:
            # Scatter near the wreck apron for reef-overgrown ship visuals
            ang = rng.uniform(0.0, 2.0 * math.pi)
            cx = ship_obb[0] + (ship_obb[2] + rng.uniform(1.4, 5.5)) * math.cos(ang)
            cy = ship_obb[1] + (ship_obb[3] + rng.uniform(1.4, 5.0)) * math.sin(ang)
        else:
            cx = rng.uniform(xmin, max_x)
            cy = rng.uniform(-ymax, ymax)
        if not _ok_coral_xy(cx, cy, min_spawn=2.6, min_ship=1.1):
            continue
        sp = rng.choice(species)
        s_base = rng.uniform(0.60, 1.35) * (1.22 if is_big else 1.0)
        placements.append((
            sp, cx, cy,
            SEABED_Z + (height_fn(cx, cy) if height_fn else 0.0) - 0.06,
            rng.uniform(-0.18, 0.18), rng.uniform(-0.18, 0.18),
            rng.uniform(0.0, 2.0 * math.pi),
            s_base * rng.uniform(0.85, 1.18),
            s_base * rng.uniform(0.80, 1.25),
        ))
        added += 1

    vis_blocks: list[str] = []
    for idx, (sp, cx, cy, cz, roll, pitch, yaw, sxy, sz) in enumerate(placements):
        mesh_uri, albedo_uri = assets[sp]
        vis_blocks.append(f"""\
    <visual name="{sp}_{idx}">
      <pose>{_vec(cx, cy, cz, roll, pitch, yaw)}</pose>
      <geometry>
        <mesh>
          <uri>{mesh_uri}</uri>
          <scale>{_vec(sxy, sxy, sz)}</scale>
        </mesh>
      </geometry>
      <material>
        <ambient>0.85 0.85 0.85 1</ambient>
        <diffuse>1 1 1 1</diffuse>
        <specular>0.04 0.04 0.04 1</specular>
        <pbr>
          <metal>
            <albedo_map>{albedo_uri}</albedo_map>
            <roughness>0.88</roughness>
            <metalness>0.02</metalness>
          </metal>
        </pbr>
      </material>
    </visual>""")
    if not vis_blocks:
        return ""
    body = "\n".join(vis_blocks)
    return f"""\
<model name="coral_reef_flora">
  <static>true</static>
  <link name="link">
{body}
  </link>
</model>"""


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
        _world_sdf(cfg, models_root, world_name, tether_pts, rov_sdf_text, out_dir),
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
    ap.add_argument("--terrain", default="auto")
    ap.add_argument("--terrain-intensity", default="auto")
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
            depth_fog=args.depth_fog, ship_model=args.ship_model,
            terrain=args.terrain, terrain_intensity=args.terrain_intensity)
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
