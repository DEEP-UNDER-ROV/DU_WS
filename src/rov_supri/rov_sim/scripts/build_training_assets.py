#!/usr/bin/env python3
"""Deterministic procedural generator for offline ROV pilot training models.

Populates ``src/rov_supri/rov_sim/models/training/`` with 7 lightweight,
100% offline SDF models (zero Fuel URIs, total size well under 2 MB):

* ``rock_small`` (~1.2 m diameter, z >= 0)
* ``rock_medium`` (~2.4 m diameter, z >= 0)
* ``rock_large`` (~3.8 m diameter, z >= 0)
* ``rock_arch`` (~4.2 m wide x ~2.5 m high swim-through opening, separated collisions)
* ``sunken_ship`` (10.0 m X x 3.2 m Y trawler hull + wheelhouse/masts, z >= 0)
* ``clump_weight`` (1.0 x 1.0 x 0.5 m anchor block centered at origin + yellow ring)
* ``inspection_marker`` (high-contrast orange/white hull-quadrant marker, z >= 0)
"""
from __future__ import annotations

import argparse
import math
import random
import struct
import zlib
from pathlib import Path

Vec3 = tuple[float, float, float]
Tri = tuple[int, int, int]


# ---------------------------------------------------------------------------
# Vector & OBJ helpers
# ---------------------------------------------------------------------------
def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(v: Vec3) -> Vec3:
    length = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if length < 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)


def _write_rock_albedo_png(
    path: Path, seed: int, base_rgb: tuple[float, float, float]
) -> None:
    """Write a deterministic seamless 256x256 basalt/moss rock albedo PNG (stdlib only)."""
    size = 256
    rng = random.Random(seed + 700)
    waves = []
    for freq, amp in ((1, 0.18), (2, 0.14), (4, 0.10), (7, 0.07), (13, 0.05)):
        kx = rng.choice([-freq, freq])
        ky = rng.randint(-freq, freq)
        waves.append((2.0 * math.pi * kx, 2.0 * math.pi * ky, rng.uniform(0.0, 2.0 * math.pi), amp))
        waves.append((2.0 * math.pi * ky, 2.0 * math.pi * (-kx), rng.uniform(0.0, 2.0 * math.pi), amp * 0.85))
    moss_waves = [
        (2.0 * math.pi * 2, 2.0 * math.pi * 1, rng.uniform(0.0, 2.0 * math.pi)),
        (2.0 * math.pi * -1, 2.0 * math.pi * 3, rng.uniform(0.0, 2.0 * math.pi)),
    ]
    br, bg, bb = base_rgb
    rows = bytearray()
    for py in range(size):
        rows.append(0)  # filter type 0
        v = py / size
        for px in range(size):
            u = px / size
            n = 0.0
            for wx, wy, ph, amp in waves:
                n += amp * math.sin(wx * u + wy * v + ph)
            # Ridged stone veins + fine mineral grain
            vein = 1.0 - abs(math.sin(2.0 * math.pi * (3 * u - 2 * v) + n * 2.2))
            grain = (((px * 73856093 ^ py * 19349663 ^ seed * 83492791) & 0xFF) / 255.0 - 0.5) * 0.10
            shade = max(0.45, min(1.55, 0.92 + n * 0.65 + (vein - 0.5) * 0.22 + grain))
            # Subtle olive-moss silt patches on stone
            m = 0.5 + 0.5 * math.sin(moss_waves[0][0] * u + moss_waves[0][1] * v + moss_waves[0][2] + n)
            m *= 0.5 + 0.5 * math.cos(moss_waves[1][0] * u + moss_waves[1][1] * v + moss_waves[1][2])
            moss = max(0.0, (m - 0.38) * 1.4)
            r = max(0, min(255, int(255.0 * (br * shade * (1.0 - 0.25 * moss) + 0.14 * moss))))
            g = max(0, min(255, int(255.0 * (bg * shade * (1.0 - 0.10 * moss) + 0.20 * moss))))
            b = max(0, min(255, int(255.0 * (bb * shade * (1.0 - 0.35 * moss) + 0.11 * moss))))
            rows.extend((r, g, b))

    path.parent.mkdir(parents=True, exist_ok=True)
    ihdr = struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(rows), level=9)
    png_bytes = b"".join([
        b"\x89PNG\r\n\x1a\n",
        _png_chunk(b"IHDR", ihdr),
        _png_chunk(b"IDAT", idat),
        _png_chunk(b"IEND", b""),
    ])
    path.write_bytes(png_bytes)


def write_obj(
    path: Path,
    vertices: list[Vec3],
    faces: list[Tri],
    obj_name: str,
    smooth: bool = True,
    write_uvs: bool = False,
) -> None:
    """Write a closed triangle mesh to Wavefront OBJ with normals (and optional UVs)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# Procedural training asset: {obj_name}", f"o {obj_name}"]
    for x, y, z in vertices:
        lines.append(f"v {x:.5f} {y:.5f} {z:.5f}")

    if write_uvs:
        uv_scale = 0.65
        for i0, i1, i2 in faces:
            nx, ny, nz = _norm(
                _cross(_sub(vertices[i1], vertices[i0]), _sub(vertices[i2], vertices[i0]))
            )
            ax, ay, az = abs(nx), abs(ny), abs(nz)
            for idx in (i0, i1, i2):
                vx, vy, vz = vertices[idx]
                if az >= ax and az >= ay:
                    u, v = vx * uv_scale, vy * uv_scale
                elif ax >= ay:
                    u, v = vy * uv_scale, vz * uv_scale
                else:
                    u, v = vx * uv_scale, vz * uv_scale
                lines.append(f"vt {u:.5f} {v:.5f}")

    if smooth:
        accum = [[0.0, 0.0, 0.0] for _ in vertices]
        for i0, i1, i2 in faces:
            n = _cross(_sub(vertices[i1], vertices[i0]), _sub(vertices[i2], vertices[i0]))
            for idx in (i0, i1, i2):
                accum[idx][0] += n[0]
                accum[idx][1] += n[1]
                accum[idx][2] += n[2]
        for nx, ny, nz in accum:
            ux, uy, uz = _norm((nx, ny, nz))
            lines.append(f"vn {ux:.5f} {uy:.5f} {uz:.5f}")
        for fi, (i0, i1, i2) in enumerate(faces):
            a, b, c = i0 + 1, i1 + 1, i2 + 1
            if write_uvs:
                t0, t1, t2 = fi * 3 + 1, fi * 3 + 2, fi * 3 + 3
                lines.append(f"f {a}/{t0}/{a} {b}/{t1}/{b} {c}/{t2}/{c}")
            else:
                lines.append(f"f {a}//{a} {b}//{b} {c}//{c}")
    else:
        for i0, i1, i2 in faces:
            ux, uy, uz = _norm(
                _cross(_sub(vertices[i1], vertices[i0]), _sub(vertices[i2], vertices[i0]))
            )
            lines.append(f"vn {ux:.5f} {uy:.5f} {uz:.5f}")
        for fi, (i0, i1, i2) in enumerate(faces, start=1):
            a, b, c = i0 + 1, i1 + 1, i2 + 1
            if write_uvs:
                base_t = (fi - 1) * 3
                lines.append(f"f {a}/{base_t + 1}/{fi} {b}/{base_t + 2}/{fi} {c}/{base_t + 3}/{fi}")
            else:
                lines.append(f"f {a}//{fi} {b}//{fi} {c}//{fi}")

    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_model_config(model_dir: Path, name: str, description: str) -> None:
    """Write a clean SDF 1.9 model.config."""
    content = f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author>
    <name>DU_WS Training Asset Builder</name>
    <email>rov@du-ws.local</email>
  </author>
  <description>{description}</description>
</model>
"""
    (model_dir / "model.config").write_text(content, encoding="utf-8")


# ---------------------------------------------------------------------------
# Procedural rock boulders (subdivided icosahedron + deterministic harmonic noise)
# ---------------------------------------------------------------------------
def _icosphere(subdivisions: int) -> tuple[list[Vec3], list[Tri]]:
    phi = (1.0 + math.sqrt(5.0)) / 2.0
    raw = [
        (-1, phi, 0), (1, phi, 0), (-1, -phi, 0), (1, -phi, 0),
        (0, -1, phi), (0, 1, phi), (0, -1, -phi), (0, 1, -phi),
        (phi, 0, -1), (phi, 0, 1), (-phi, 0, -1), (-phi, 0, 1),
    ]
    verts = [_norm((float(x), float(y), float(z))) for x, y, z in raw]
    faces: list[Tri] = [
        (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
        (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
        (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
        (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
    ]

    for _ in range(subdivisions):
        mid_cache: dict[tuple[int, int], int] = {}

        def midpoint(a: int, b: int) -> int:
            key = (a, b) if a < b else (b, a)
            if key not in mid_cache:
                va, vb = verts[a], verts[b]
                verts.append(_norm((va[0] + vb[0], va[1] + vb[1], va[2] + vb[2])))
                mid_cache[key] = len(verts) - 1
            return mid_cache[key]

        new_faces: list[Tri] = []
        for i0, i1, i2 in faces:
            a = midpoint(i0, i1)
            b = midpoint(i1, i2)
            c = midpoint(i2, i0)
            new_faces.extend([(i0, a, c), (i1, b, a), (i2, c, b), (a, b, c)])
        faces = new_faces

    return verts, faces


def _build_rock_mesh(
    target_diameter: float, height_ratio: float, seed: int
) -> tuple[list[Vec3], list[Tri]]:
    """Build an angular, fractured seabed rock outcrop rather than a smooth sphere."""
    rng = random.Random(seed)
    verts, faces = _icosphere(subdivisions=2)

    # Multi-frequency ridged crags for sharp outcrops and ledges.
    waves = []
    for freq, amp in ((1.9, 0.20), (3.1, 0.12), (4.7, 0.07), (6.4, 0.04)):
        dx, dy, dz = _norm((rng.gauss(0, 1), rng.gauss(0, 1), rng.gauss(0, 1)))
        phase = rng.uniform(0.0, 2.0 * math.pi)
        waves.append((freq * dx, freq * dy, freq * dz, phase, amp))

    # Deterministic rock fracture / cleave planes.
    cleave_planes = []
    for _ in range(7):
        nx, ny, nz = _norm((rng.gauss(0, 1), rng.gauss(0, 1), rng.uniform(-0.35, 0.85)))
        thresh = rng.uniform(0.54, 0.78)
        cleave_planes.append((nx, ny, nz, thresh))

    # Slight planar anisotropy so different rock sizes don't share circular footprints.
    ax = rng.uniform(0.92, 1.12)
    ay = rng.uniform(0.86, 1.06)

    displaced: list[Vec3] = []
    for vx, vy, vz in verts:
        r = 1.0
        for kx, ky, kz, phase, amp in waves:
            ridge = 1.0 - abs(math.sin(kx * vx + ky * vy + kz * vz + phase))
            r += amp * (ridge - 0.5)
        r += 0.05 * math.sin(4.5 * vz + seed * 0.2)

        px, py, pz = vx * r * ax, vy * r * ay, vz * r
        for nx, ny, nz, thresh in cleave_planes:
            proj = px * nx + py * ny + pz * nz
            if proj > thresh:
                shift = 0.82 * (proj - thresh)
                px -= nx * shift
                py -= ny * shift
                pz -= nz * shift

        # Flare lower skirt slightly and flatten the seabed base for solid grounding.
        if pz < -0.10:
            flare = 1.0 + 0.18 * (-0.10 - pz)
            px *= flare
            py *= flare
        if pz < -0.42:
            pz = -0.42 + 0.20 * (pz + 0.42)
        displaced.append((px, py, pz))

    xs = [v[0] for v in displaced]
    ys = [v[1] for v in displaced]
    zs = [v[2] for v in displaced]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    z_min = min(zs)
    span_x = max(xs) - min(xs)
    span_y = max(ys) - min(ys)
    span_z = max(zs) - z_min

    # Preserve approximate target_diameter in X and Y while allowing slight rocky elongation.
    sx = (target_diameter * 1.03) / span_x
    sy = (target_diameter * 0.94) / span_y
    sz = (target_diameter * height_ratio) / span_z

    final = [((x - cx) * sx, (y - cy) * sy, (z - z_min) * sz) for x, y, z in displaced]
    return final, faces


def build_rock_model(
    training_dir: Path,
    name: str,
    diameter: float,
    height_ratio: float,
    seed: int,
    diffuse_rgb: tuple[float, float, float],
) -> None:
    mdir = training_dir / name
    verts, faces = _build_rock_mesh(diameter, height_ratio, seed)
    write_obj(mdir / "meshes" / f"{name}.obj", verts, faces, name, smooth=False, write_uvs=True)
    _write_rock_albedo_png(mdir / "materials" / "rock_albedo.png", seed, diffuse_rgb)
    write_model_config(
        mdir,
        name,
        f"Lightweight offline procedural seabed boulder ({diameter:.1f} m native diameter).",
    )
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="{name}_collision">
        <geometry>
          <mesh>
            <uri>meshes/{name}.obj</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="{name}_visual">
        <geometry>
          <mesh>
            <uri>meshes/{name}.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.85 0.85 0.85 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.04 0.04 0.04 1</specular>
          <pbr>
            <metal>
              <albedo_map>materials/rock_albedo.png</albedo_map>
              <roughness>0.94</roughness>
              <metalness>0.02</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Swim-through rock arch (~4.2 m wide x ~2.5 m high opening, separated collisions)
# ---------------------------------------------------------------------------
def _build_rock_arch_mesh(seed: int) -> tuple[list[Vec3], list[Tri]]:
    """Build a watertight stone arch spanning Y, open along X for ROV transit.

    Inner opening stays strictly outside ``|y| < 2.12`` and ``z < 2.55`` so the
    visual silhouette matches the 3 separated collision boxes cleanly.
    """
    rng = random.Random(seed)

    # Arch centerline stations (y, z, half_x, radial_thickness) from left base
    # up over the crown and down to the right base.
    spine = [
        (-2.85, 0.00, 0.85, 0.68),
        (-2.85, 0.85, 0.84, 0.66),
        (-2.82, 1.75, 0.82, 0.65),
        (-2.65, 2.55, 0.80, 0.64),
        (-1.95, 3.05, 0.78, 0.58),
        (-0.98, 3.22, 0.76, 0.56),
        (0.00, 3.28, 0.75, 0.56),
        (0.98, 3.22, 0.76, 0.56),
        (1.95, 3.05, 0.78, 0.58),
        (2.65, 2.55, 0.80, 0.64),
        (2.82, 1.75, 0.82, 0.65),
        (2.85, 0.85, 0.84, 0.66),
        (2.85, 0.00, 0.85, 0.68),
    ]
    n_spine = len(spine)
    ring_segs = 10

    verts: list[Vec3] = []
    for si, (sy, sz, hx, rad) in enumerate(spine):
        # Tangent in Y-Z plane.
        if si == 0:
            ty, tz = spine[1][0] - sy, spine[1][1] - sz
        elif si == n_spine - 1:
            ty, tz = sy - spine[-2][0], sz - spine[-2][1]
        else:
            ty = spine[si + 1][0] - spine[si - 1][0]
            tz = spine[si + 1][1] - spine[si - 1][1]
        tlen = math.hypot(ty, tz)
        ty, tz = ty / tlen, tz / tlen
        # Outward normal in Y-Z plane (points away from the arch interior).
        ny, nz = -tz, ty

        for ri in range(ring_segs):
            theta = 2.0 * math.pi * ri / ring_segs
            cx_l = math.cos(theta)
            cr_l = math.sin(theta)
            # Small deterministic rock roughness, zeroed at ground caps.
            jitter = 1.0 if si in (0, n_spine - 1) else (1.0 + rng.uniform(-0.08, 0.09))
            vx = cx_l * hx * jitter
            vy = sy + cr_l * rad * ny * jitter
            vz = sz + cr_l * rad * nz * jitter

            # Enforce flat seabed base and keep inner swim-through opening clear.
            if si in (0, n_spine - 1):
                vz = 0.0
            else:
                vz = max(0.0, vz)
                if vz < 2.55 and abs(vy) < 2.14:
                    vy = math.copysign(2.14, sy if sy != 0.0 else vy)
                if abs(vy) < 2.10 and vz < 2.56:
                    vz = 2.56
            verts.append((vx, vy, vz))

    faces: list[Tri] = []
    for si in range(n_spine - 1):
        base0 = si * ring_segs
        base1 = (si + 1) * ring_segs
        for ri in range(ring_segs):
            rn = (ri + 1) % ring_segs
            v00 = base0 + ri
            v01 = base0 + rn
            v10 = base1 + ri
            v11 = base1 + rn
            # Outward CCW winding when traversing from left base to right base.
            faces.append((v00, v10, v11))
            faces.append((v00, v11, v01))

    # Cap left base (si == 0, normal -Z) and right base (si == n_spine - 1, normal -Z).
    left_center = len(verts)
    verts.append((0.0, spine[0][0], 0.0))
    for ri in range(ring_segs):
        rn = (ri + 1) % ring_segs
        faces.append((left_center, ri, rn))

    right_center = len(verts)
    verts.append((0.0, spine[-1][0], 0.0))
    rb = (n_spine - 1) * ring_segs
    for ri in range(ring_segs):
        rn = (ri + 1) % ring_segs
        faces.append((right_center, rb + rn, rb + ri))

    return verts, faces


def build_rock_arch_model(training_dir: Path) -> None:
    name = "rock_arch"
    mdir = training_dir / name
    verts, faces = _build_rock_arch_mesh(seed=404)
    write_obj(mdir / "meshes" / f"{name}.obj", verts, faces, name, smooth=True)
    write_model_config(
        mdir,
        name,
        "Swim-through rock arch (~4.2 m wide x ~2.5 m high opening) with separated pillar and lintel collisions.",
    )
    sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="rock_arch">
    <static>true</static>
    <link name="link">
      <!-- Separated box collisions keep the 4.3 m x 2.55 m swim-through corridor open -->
      <collision name="left_pillar_collision">
        <pose>0 -2.85 1.35 0 0 0</pose>
        <geometry>
          <box>
            <size>1.70 1.40 2.70</size>
          </box>
        </geometry>
      </collision>
      <collision name="right_pillar_collision">
        <pose>0 2.85 1.35 0 0 0</pose>
        <geometry>
          <box>
            <size>1.70 1.40 2.70</size>
          </box>
        </geometry>
      </collision>
      <collision name="top_lintel_collision">
        <pose>0 0 3.15 0 0 0</pose>
        <geometry>
          <box>
            <size>1.70 6.80 1.20</size>
          </box>
        </geometry>
      </collision>
      <visual name="rock_arch_visual">
        <geometry>
          <mesh>
            <uri>meshes/rock_arch.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.18 0.20 0.19 1</ambient>
          <diffuse>0.33 0.36 0.34 1</diffuse>
          <specular>0.08 0.08 0.08 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Sunken trawler (10.0 m X x 3.2 m Y, bow at +X, stern at -X, z >= 0)
# ---------------------------------------------------------------------------
def _build_trawler_hull_mesh() -> tuple[list[Vec3], list[Tri]]:
    """Lofted watertight trawler hull spanning x in [-5.0, +5.0], y in [-1.6, +1.6], z >= 0."""
    # Stations from stern (-5.0) to bow (+5.0):
    # (x, keel_z, keel_half_y, chine_z, chine_half_y, deck_z, gunwale_half_y)
    stations = [
        (-5.00, 0.05, 0.85, 0.45, 1.25, 1.50, 1.32),
        (-4.00, 0.00, 0.95, 0.40, 1.46, 1.52, 1.50),
        (-2.50, 0.00, 1.05, 0.38, 1.56, 1.54, 1.60),
        (-0.50, 0.00, 1.05, 0.38, 1.56, 1.56, 1.60),
        (1.50,  0.00, 0.95, 0.40, 1.48, 1.62, 1.54),
        (3.00,  0.02, 0.65, 0.48, 1.12, 1.78, 1.22),
        (4.20,  0.35, 0.24, 0.78, 0.56, 1.98, 0.65),
        (5.00,  1.05, 0.03, 1.38, 0.06, 2.15, 0.08),
    ]

    # 6 vertices around each cross-section in CCW order looking toward +X:
    # 0: stbd keel, 1: stbd chine, 2: stbd gunwale, 3: port gunwale, 4: port chine, 5: port keel
    ring_n = 6
    verts: list[Vec3] = []
    for x, kz, ky, cz, cy, dz, gy in stations:
        verts.extend([
            (x, -ky, kz),
            (x, -cy, cz),
            (x, -gy, dz),
            (x,  gy, dz),
            (x,  cy, cz),
            (x,  ky, kz),
        ])

    faces: list[Tri] = []
    for si in range(len(stations) - 1):
        b0 = si * ring_n
        b1 = (si + 1) * ring_n
        for ri in range(ring_n):
            rn = (ri + 1) % ring_n
            v00, v01 = b0 + ri, b0 + rn
            v10, v11 = b1 + ri, b1 + rn
            # Outward normals for hull sides, bottom, and deck.
            faces.append((v00, v10, v11))
            faces.append((v00, v11, v01))

    # Stern transom cap (si == 0, outward normal -X).
    stern_center = len(verts)
    s0 = stations[0]
    verts.append((s0[0], 0.0, 0.5 * (s0[1] + s0[5])))
    for ri in range(ring_n):
        rn = (ri + 1) % ring_n
        faces.append((stern_center, ri, rn))

    # Bow stem cap (si == last, outward normal +X).
    bow_center = len(verts)
    sl = stations[-1]
    lb = (len(stations) - 1) * ring_n
    verts.append((sl[0], 0.0, 0.5 * (sl[1] + sl[5])))
    for ri in range(ring_n):
        rn = (ri + 1) % ring_n
        faces.append((bow_center, lb + rn, lb + ri))

    return verts, faces


def _build_wheelhouse_mesh() -> tuple[list[Vec3], list[Tri]]:
    """Watertight aft trawler wheelhouse with sloped bridge front & roof overhang."""
    # Two horizontal slices (base at deck z=1.45, roof at z=3.00) + roof overhang lip.
    # Base rectangle: x in [-3.40, -0.80], y in [-1.05, +1.05], z = 1.45
    # Top rectangle (raked front): x in [-3.40, -1.05], y in [-0.95, +0.95], z = 3.05
    verts: list[Vec3] = [
        # Bottom ring (0..3)
        (-3.40, -1.05, 1.45),  # 0 aft-stbd
        (-0.80, -1.05, 1.45),  # 1 fwd-stbd
        (-0.80,  1.05, 1.45),  # 2 fwd-port
        (-3.40,  1.05, 1.45),  # 3 aft-port
        # Top ring (4..7)
        (-3.40, -0.95, 3.05),  # 4 aft-stbd
        (-1.05, -0.95, 3.05),  # 5 fwd-stbd
        (-1.05,  0.95, 3.05),  # 6 fwd-port
        (-3.40,  0.95, 3.05),  # 7 aft-port
    ]
    faces: list[Tri] = [
        # Bottom (-Z)
        (0, 3, 2), (0, 2, 1),
        # Top (+Z)
        (4, 5, 6), (4, 6, 7),
        # Starboard (-Y)
        (0, 1, 5), (0, 5, 4),
        # Forward (+X, sloped bridge face)
        (1, 2, 6), (1, 6, 5),
        # Port (+Y)
        (2, 3, 7), (2, 7, 6),
        # Aft (-X)
        (3, 0, 4), (3, 4, 7),
    ]
    return verts, faces


def build_sunken_ship_model(training_dir: Path) -> None:
    name = "sunken_ship"
    mdir = training_dir / name
    hull_v, hull_f = _build_trawler_hull_mesh()
    cabin_v, cabin_f = _build_wheelhouse_mesh()
    write_obj(mdir / "meshes" / "hull.obj", hull_v, hull_f, "trawler_hull", smooth=False)
    write_obj(mdir / "meshes" / "wheelhouse.obj", cabin_v, cabin_f, "trawler_wheelhouse", smooth=False)
    write_model_config(
        mdir,
        name,
        "Lightweight offline sunken trawler hull (10.0 m X x 3.2 m Y base dimensions, resting at z >= 0).",
    )
    sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="sunken_ship">
    <static>true</static>
    <link name="link">
      <!-- Multi-primitive hull, bow, wheelhouse, and mast collisions -->
      <collision name="hull_main_collision">
        <pose>-0.90 0 0.80 0 0 0</pose>
        <geometry>
          <box>
            <size>8.20 3.20 1.60</size>
          </box>
        </geometry>
      </collision>
      <collision name="hull_bow_collision">
        <pose>4.10 0 0.95 0 0 0</pose>
        <geometry>
          <box>
            <size>1.80 1.60 1.90</size>
          </box>
        </geometry>
      </collision>
      <collision name="wheelhouse_collision">
        <pose>-2.10 0 2.25 0 0 0</pose>
        <geometry>
          <box>
            <size>2.60 2.10 1.60</size>
          </box>
        </geometry>
      </collision>
      <collision name="mast_aft_collision">
        <pose>-1.60 0 3.80 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.08</radius>
            <length>1.50</length>
          </cylinder>
        </geometry>
      </collision>
      <collision name="mast_fwd_collision">
        <pose>1.80 0 2.90 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.08</radius>
            <length>2.70</length>
          </cylinder>
        </geometry>
      </collision>

      <!-- Visuals: rusted steel trawler hull, wheelhouse, windows, cargo hatch, masts -->
      <visual name="hull_visual">
        <geometry>
          <mesh>
            <uri>meshes/hull.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.18 0.12 0.09 1</ambient>
          <diffuse>0.36 0.22 0.15 1</diffuse>
          <specular>0.10 0.08 0.07 1</specular>
        </material>
      </visual>
      <visual name="wheelhouse_visual">
        <geometry>
          <mesh>
            <uri>meshes/wheelhouse.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.22 0.24 0.21 1</ambient>
          <diffuse>0.42 0.44 0.38 1</diffuse>
          <specular>0.12 0.12 0.12 1</specular>
        </material>
      </visual>
      <visual name="wheelhouse_roof_visor">
        <pose>-2.18 0 3.08 0 0 0</pose>
        <geometry>
          <box>
            <size>2.65 2.08 0.08</size>
          </box>
        </geometry>
        <material>
          <ambient>0.14 0.15 0.14 1</ambient>
          <diffuse>0.26 0.28 0.25 1</diffuse>
          <specular>0.10 0.10 0.10 1</specular>
        </material>
      </visual>
      <visual name="bridge_window_band">
        <pose>-1.35 0 2.60 0 0 0</pose>
        <geometry>
          <box>
            <size>0.92 1.98 0.38</size>
          </box>
        </geometry>
        <material>
          <ambient>0.04 0.08 0.10 1</ambient>
          <diffuse>0.07 0.14 0.18 1</diffuse>
          <specular>0.35 0.40 0.42 1</specular>
        </material>
      </visual>
      <visual name="cargo_hatch_visual">
        <pose>0.65 0 1.72 0 0 0</pose>
        <geometry>
          <box>
            <size>1.80 1.50 0.36</size>
          </box>
        </geometry>
        <material>
          <ambient>0.16 0.14 0.11 1</ambient>
          <diffuse>0.30 0.26 0.20 1</diffuse>
          <specular>0.08 0.08 0.08 1</specular>
        </material>
      </visual>
      <visual name="mast_aft_visual">
        <pose>-1.60 0 3.80 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.075</radius>
            <length>1.50</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.16 0.13 0.10 1</ambient>
          <diffuse>0.30 0.22 0.16 1</diffuse>
          <specular>0.12 0.10 0.08 1</specular>
        </material>
      </visual>
      <visual name="mast_aft_yardarm">
        <pose>-1.60 0 4.25 1.5708 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.04</radius>
            <length>1.50</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.16 0.13 0.10 1</ambient>
          <diffuse>0.30 0.22 0.16 1</diffuse>
        </material>
      </visual>
      <visual name="mast_fwd_visual">
        <pose>1.80 0 2.90 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.08</radius>
            <length>2.70</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.16 0.13 0.10 1</ambient>
          <diffuse>0.30 0.22 0.16 1</diffuse>
          <specular>0.12 0.10 0.08 1</specular>
        </material>
      </visual>
      <visual name="derrick_boom_visual">
        <pose>1.05 0 2.65 0 1.05 0</pose>
        <geometry>
          <cylinder>
            <radius>0.055</radius>
            <length>2.10</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.18 0.14 0.10 1</ambient>
          <diffuse>0.34 0.24 0.16 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Clump weight (1.0 x 1.0 x 0.5 m anchor block centered at origin + yellow ring)
# ---------------------------------------------------------------------------
def build_clump_weight_model(training_dir: Path) -> None:
    name = "clump_weight"
    mdir = training_dir / name
    mdir.mkdir(parents=True, exist_ok=True)
    write_model_config(
        mdir,
        name,
        "Seabed tether anchor clump weight (1.0 x 1.0 x 0.5 m block centered at origin).",
    )
    sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="clump_weight">
    <static>true</static>
    <link name="link">
      <collision name="clump_block_collision">
        <pose>0 0 0 0 0 0</pose>
        <geometry>
          <box>
            <size>1.0 1.0 0.5</size>
          </box>
        </geometry>
      </collision>
      <visual name="clump_block_visual">
        <pose>0 0 0 0 0 0</pose>
        <geometry>
          <box>
            <size>1.0 1.0 0.5</size>
          </box>
        </geometry>
        <material>
          <ambient>0.22 0.23 0.24 1</ambient>
          <diffuse>0.42 0.44 0.45 1</diffuse>
          <specular>0.12 0.12 0.12 1</specular>
        </material>
      </visual>
      <!-- High-visibility yellow top padeye/mooring ring (visual-only above z=+0.25) -->
      <visual name="mooring_plate_visual">
        <pose>0 0 0.27 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.16</radius>
            <length>0.04</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.65 0.52 0.05 1</ambient>
          <diffuse>0.95 0.78 0.08 1</diffuse>
          <specular>0.25 0.25 0.10 1</specular>
        </material>
      </visual>
      <visual name="mooring_eye_post_left">
        <pose>0 -0.07 0.34 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.022</radius>
            <length>0.12</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.65 0.52 0.05 1</ambient>
          <diffuse>0.95 0.78 0.08 1</diffuse>
        </material>
      </visual>
      <visual name="mooring_eye_post_right">
        <pose>0 0.07 0.34 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.022</radius>
            <length>0.12</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.65 0.52 0.05 1</ambient>
          <diffuse>0.95 0.78 0.08 1</diffuse>
        </material>
      </visual>
      <visual name="mooring_eye_bar">
        <pose>0 0 0.39 1.5708 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.024</radius>
            <length>0.16</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.65 0.52 0.05 1</ambient>
          <diffuse>0.95 0.78 0.08 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Inspection marker (orange/white floating post anchored at seabed z = 0)
# ---------------------------------------------------------------------------
def build_inspection_marker_model(training_dir: Path) -> None:
    name = "inspection_marker"
    mdir = training_dir / name
    mdir.mkdir(parents=True, exist_ok=True)
    write_model_config(
        mdir,
        name,
        "High-contrast orange/white floating inspection marker post anchored at z = 0.",
    )
    sdf = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="inspection_marker">
    <static>true</static>
    <link name="link">
      <!-- Compact weighted seabed base; post stays visual-only to avoid false tether snags -->
      <collision name="marker_base_collision">
        <pose>0 0 0.04 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.22</radius>
            <length>0.08</length>
          </cylinder>
        </geometry>
      </collision>
      <visual name="marker_base_visual">
        <pose>0 0 0.04 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.22</radius>
            <length>0.08</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.18 0.18 0.18 1</ambient>
          <diffuse>0.32 0.32 0.32 1</diffuse>
        </material>
      </visual>
      <visual name="post_band_1">
        <pose>0 0 0.38 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.045</radius>
            <length>0.60</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.75 0.25 0.04 1</ambient>
          <diffuse>0.98 0.38 0.05 1</diffuse>
          <emissive>0.18 0.06 0.01 1</emissive>
        </material>
      </visual>
      <visual name="post_band_2">
        <pose>0 0 0.98 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.045</radius>
            <length>0.60</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.75 0.75 0.75 1</ambient>
          <diffuse>0.96 0.96 0.96 1</diffuse>
          <emissive>0.10 0.10 0.10 1</emissive>
        </material>
      </visual>
      <visual name="post_band_3">
        <pose>0 0 1.58 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.045</radius>
            <length>0.60</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.75 0.25 0.04 1</ambient>
          <diffuse>0.98 0.38 0.05 1</diffuse>
          <emissive>0.18 0.06 0.01 1</emissive>
        </material>
      </visual>
      <visual name="buoy_cap_visual">
        <pose>0 0 2.00 0 0 0</pose>
        <geometry>
          <sphere>
            <radius>0.14</radius>
          </sphere>
        </geometry>
        <material>
          <ambient>0.85 0.30 0.04 1</ambient>
          <diffuse>1.0 0.42 0.05 1</diffuse>
          <emissive>0.30 0.10 0.02 1</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Procedural coral reef colonies (visual-only reef builders)
# ---------------------------------------------------------------------------
def _write_coral_albedo_png(
    path: Path,
    seed: int,
    base_rgb: tuple[float, float, float],
    accent_rgb: tuple[float, float, float],
    pattern: str,
) -> None:
    """Write a deterministic 128x128 coral colony albedo PNG (stdlib only)."""
    size = 128
    rng = random.Random(seed + 900)
    ph1 = rng.uniform(0.0, 2.0 * math.pi)
    ph2 = rng.uniform(0.0, 2.0 * math.pi)
    rows = bytearray()
    for py in range(size):
        rows.append(0)
        v = py / size
        for px in range(size):
            u = px / size
            speck = (((px * 73856093 ^ py * 19349663 ^ seed * 83492791) & 0xFF) / 255.0 - 0.5) * 0.14
            if pattern == "brain":
                warp = 0.22 * math.sin(2.0 * math.pi * (3 * u + 2 * v) + ph1)
                w = math.sin(2.0 * math.pi * (6 * u + warp) + ph2) * math.cos(2.0 * math.pi * (5 * v - warp))
                mix = max(0.0, min(1.0, 0.5 + 0.55 * w + speck * 0.6))
            elif pattern == "table":
                ring = math.sin(2.0 * math.pi * (4 * math.hypot(u - 0.5, v - 0.5)) + ph1)
                ripple = 0.5 * math.sin(2.0 * math.pi * (5 * u - 3 * v) + ph2)
                mix = max(0.0, min(1.0, 0.45 + 0.35 * ring + 0.25 * ripple + speck))
            else:
                mottle = 0.5 + 0.35 * math.sin(2.0 * math.pi * (3 * u + 2 * v) + ph1)
                mottle += 0.20 * math.cos(2.0 * math.pi * (5 * u - 4 * v) + ph2)
                mix = max(0.0, min(1.0, mottle + speck))
            shade = max(0.70, min(1.22, 0.96 + speck))
            r = max(0, min(255, int(255.0 * shade * (base_rgb[0] * (1.0 - mix) + accent_rgb[0] * mix))))
            g = max(0, min(255, int(255.0 * shade * (base_rgb[1] * (1.0 - mix) + accent_rgb[1] * mix))))
            b = max(0, min(255, int(255.0 * shade * (base_rgb[2] * (1.0 - mix) + accent_rgb[2] * mix))))
            rows.extend((r, g, b))

    path.parent.mkdir(parents=True, exist_ok=True)
    ihdr = struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(rows), level=9)
    path.write_bytes(b"".join([
        b"\x89PNG\r\n\x1a\n",
        _png_chunk(b"IHDR", ihdr),
        _png_chunk(b"IDAT", idat),
        _png_chunk(b"IEND", b""),
    ]))


def _orthonormal_frame(axis: Vec3) -> tuple[Vec3, Vec3]:
    ax = _norm(axis)
    ref = (1.0, 0.0, 0.0) if abs(ax[0]) < 0.8 else (0.0, 1.0, 0.0)
    u = _norm(_cross(ax, ref))
    v = _norm(_cross(ax, u))
    return u, v


def _add_tapered_limb(
    verts: list[Vec3], faces: list[Tri],
    p0: Vec3, p1: Vec3, r0: float, r1: float, sides: int = 5,
) -> None:
    """Append a closed tapered polygonal limb from ``p0`` to ``p1``."""
    d = _sub(p1, p0)
    u, v = _orthonormal_frame(d)
    base = len(verts)
    for k in range(sides):
        a = 2.0 * math.pi * k / sides
        ca, sa = math.cos(a), math.sin(a)
        ox = u[0] * ca + v[0] * sa
        oy = u[1] * ca + v[1] * sa
        oz = u[2] * ca + v[2] * sa
        verts.append((p0[0] + r0 * ox, p0[1] + r0 * oy, p0[2] + r0 * oz))
        verts.append((p1[0] + r1 * ox, p1[1] + r1 * oy, p1[2] + r1 * oz))
    c0_idx = len(verts)
    verts.append(p0)
    c1_idx = len(verts)
    verts.append(p1)
    for k in range(sides):
        kn = (k + 1) % sides
        b0, t0 = base + 2 * k, base + 2 * k + 1
        b1, t1 = base + 2 * kn, base + 2 * kn + 1
        faces.append((b0, b1, t1))
        faces.append((b0, t1, t0))
        faces.append((c0_idx, b1, b0))
        faces.append((c1_idx, t0, t1))


def _ground_and_center(verts: list[Vec3]) -> list[Vec3]:
    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    zs = [v[2] for v in verts]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    zmin = min(zs)
    return [(x - cx, y - cy, z - zmin) for x, y, z in verts]


def _build_coral_staghorn_mesh(seed: int = 501) -> tuple[list[Vec3], list[Tri]]:
    rng = random.Random(seed)
    verts: list[Vec3] = []
    faces: list[Tri] = []
    # Low holdfast mound at base
    _add_tapered_limb(verts, faces, (0.0, 0.0, 0.0), (0.0, 0.0, 0.14), 0.24, 0.16, sides=7)
    n_branches = 8
    for i in range(n_branches):
        ang = (2.0 * math.pi * i / n_branches) + rng.uniform(-0.22, 0.22)
        tilt = rng.uniform(0.35, 0.85)
        len1 = rng.uniform(0.28, 0.42)
        dx, dy, dz = math.sin(tilt) * math.cos(ang), math.sin(tilt) * math.sin(ang), math.cos(tilt)
        p0 = (0.08 * math.cos(ang), 0.08 * math.sin(ang), 0.10)
        p1 = (p0[0] + len1 * dx, p0[1] + len1 * dy, p0[2] + len1 * dz)
        _add_tapered_limb(verts, faces, p0, p1, 0.068, 0.044, sides=5)
        # Main upward curve
        ang2 = ang + rng.uniform(-0.35, 0.35)
        tilt2 = max(0.15, tilt - rng.uniform(0.10, 0.35))
        len2 = rng.uniform(0.24, 0.36)
        p2 = (
            p1[0] + len2 * math.sin(tilt2) * math.cos(ang2),
            p1[1] + len2 * math.sin(tilt2) * math.sin(ang2),
            p1[2] + len2 * math.cos(tilt2),
        )
        _add_tapered_limb(verts, faces, p1, p2, 0.044, 0.022, sides=5)
        # Forked secondary tip on alternate branches
        if i % 2 == 0:
            ang3 = ang + rng.uniform(0.45, 0.85) * (1 if i % 4 == 0 else -1)
            p3 = (
                p1[0] + 0.24 * math.sin(tilt + 0.2) * math.cos(ang3),
                p1[1] + 0.24 * math.sin(tilt + 0.2) * math.sin(ang3),
                p1[2] + 0.22 * math.cos(tilt + 0.1),
            )
            _add_tapered_limb(verts, faces, p1, p3, 0.036, 0.018, sides=4)
    return _ground_and_center(verts), faces


def _build_coral_table_mesh(seed: int = 502) -> tuple[list[Vec3], list[Tri]]:
    rng = random.Random(seed)
    verts: list[Vec3] = []
    faces: list[Tri] = []
    # Central reef stalk
    _add_tapered_limb(verts, faces, (0.0, 0.0, 0.0), (0.0, 0.0, 0.36), 0.22, 0.14, sides=7)
    shelves = [
        ((0.0, 0.0, 0.28), 0.62, 0.08),
        ((0.20, -0.15, 0.42), 0.48, 0.07),
        ((-0.18, 0.18, 0.53), 0.36, 0.06),
    ]
    sides = 12
    for center, radius, thick in shelves:
        cx, cy, cz = center
        base = len(verts)
        for k in range(sides):
            a = 2.0 * math.pi * k / sides
            ruffle = 1.0 + 0.16 * math.sin(3 * a + cz * 7.0) + rng.uniform(-0.06, 0.06)
            wobble_z = 0.035 * math.cos(2 * a + cz * 5.0)
            rr = radius * ruffle
            x = cx + rr * math.cos(a)
            y = cy + rr * math.sin(a)
            verts.append((x, y, cz + wobble_z))
            verts.append((x * 0.96 + cx * 0.04, y * 0.96 + cy * 0.04, cz + thick + wobble_z))
        cb, ct = len(verts), len(verts) + 1
        verts.append((cx, cy, cz - 0.02))
        verts.append((cx, cy, cz + thick + 0.03))
        for k in range(sides):
            kn = (k + 1) % sides
            b0, t0 = base + 2 * k, base + 2 * k + 1
            b1, t1 = base + 2 * kn, base + 2 * kn + 1
            faces.extend([(b0, b1, t1), (b0, t1, t0), (cb, b1, b0), (ct, t0, t1)])
    return _ground_and_center(verts), faces


def _build_coral_brain_mesh(seed: int = 503) -> tuple[list[Vec3], list[Tri]]:
    rng = random.Random(seed)
    verts, faces = _icosphere(subdivisions=2)
    ph1 = rng.uniform(0.0, 2.0 * math.pi)
    ph2 = rng.uniform(0.0, 2.0 * math.pi)
    sculpted: list[Vec3] = []
    for vx, vy, vz in verts:
        meander = math.sin(7.0 * vx + 1.8 * math.sin(5.0 * vy + ph1)) * math.cos(6.5 * vy + 1.4 * math.cos(4.5 * vx + ph2))
        r = 1.0 + 0.09 * meander + 0.05 * math.sin(4.0 * vx - 3.5 * vy + ph1)
        pz = vz * r * 0.72
        if pz < -0.18:
            pz = -0.18 + 0.15 * (pz + 0.18)
        sculpted.append((vx * r * 0.54, vy * r * 0.48, pz * 0.56))
    return _ground_and_center(sculpted), faces


def build_coral_model(
    training_dir: Path,
    name: str,
    verts: list[Vec3],
    faces: list[Tri],
    seed: int,
    base_rgb: tuple[float, float, float],
    accent_rgb: tuple[float, float, float],
    pattern: str,
) -> None:
    mdir = training_dir / name
    write_obj(mdir / "meshes" / f"{name}.obj", verts, faces, name, smooth=False, write_uvs=True)
    _write_coral_albedo_png(mdir / "materials" / f"{name}_albedo.png", seed, base_rgb, accent_rgb, pattern)
    write_model_config(
        mdir,
        name,
        f"Lightweight offline procedural coral reef colony ({name}).",
    )
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="{name}_visual">
        <geometry>
          <mesh>
            <uri>meshes/{name}.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.85 0.85 0.85 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr>
            <metal>
              <albedo_map>materials/{name}_albedo.png</albedo_map>
              <roughness>0.88</roughness>
              <metalness>0.02</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (mdir / "model.sdf").write_text(sdf, encoding="utf-8")


# ---------------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------------
def build_all_assets(training_dir: Path) -> None:
    training_dir.mkdir(parents=True, exist_ok=True)
    build_rock_model(
        training_dir, "rock_small", diameter=1.2, height_ratio=0.66, seed=101,
        diffuse_rgb=(0.35, 0.36, 0.31),
    )
    build_rock_model(
        training_dir, "rock_medium", diameter=2.4, height_ratio=0.78, seed=202,
        diffuse_rgb=(0.30, 0.31, 0.28),
    )
    build_rock_model(
        training_dir, "rock_large", diameter=3.8, height_ratio=0.88, seed=303,
        diffuse_rgb=(0.27, 0.29, 0.27),
    )
    build_rock_arch_model(training_dir)
    build_sunken_ship_model(training_dir)
    build_clump_weight_model(training_dir)
    build_inspection_marker_model(training_dir)

    sh_v, sh_f = _build_coral_staghorn_mesh(seed=501)
    build_coral_model(
        training_dir, "coral_staghorn", sh_v, sh_f, seed=501,
        base_rgb=(0.48, 0.24, 0.18), accent_rgb=(0.76, 0.52, 0.26), pattern="staghorn",
    )
    tb_v, tb_f = _build_coral_table_mesh(seed=502)
    build_coral_model(
        training_dir, "coral_table", tb_v, tb_f, seed=502,
        base_rgb=(0.36, 0.34, 0.20), accent_rgb=(0.68, 0.56, 0.32), pattern="table",
    )
    br_v, br_f = _build_coral_brain_mesh(seed=503)
    build_coral_model(
        training_dir, "coral_brain", br_v, br_f, seed=503,
        base_rgb=(0.32, 0.24, 0.30), accent_rgb=(0.62, 0.56, 0.26), pattern="brain",
    )


def main() -> int:
    default_out = Path(__file__).resolve().parents[1] / "models" / "training"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=default_out,
        help="Destination directory for training models (default: models/training).",
    )
    args = parser.parse_args()
    build_all_assets(args.out_dir)

    total_bytes = sum(p.stat().st_size for p in args.out_dir.rglob("*") if p.is_file())
    print(f"Built 10 training models in {args.out_dir} ({total_bytes / 1024:.1f} KB total)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
