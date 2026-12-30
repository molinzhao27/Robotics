"""Orthographic, depth-tested technical illustrations of the released Talon meshes.

No screen, remote API, or renderer installation is needed. The book uses the
actual fitted sleeves and assembly frames. The hardware models are illustrative.
"""

from __future__ import annotations

import json
import math
from functools import lru_cache

import numpy as np
import trimesh
from numba import njit
from PIL import Image

from deskarm.geometry import ROOT, frames

DB = json.loads((ROOT / "sim/parts.json").read_text())
POSE = frames(np.zeros(6))
# A little additional geometry for the tray icons. No printed part is modified.
SCREWS = {
    "M2x6": (1.0, 6.0, 1.9, 1.4),
    "M3x10": (1.5, 10.0, 2.85, 1.65),
    "M3x25": (1.5, 25.0, 2.85, 1.65),
    "case": (1, 5, 1.8, 1.3),
    "retainer": (1.35, 4, 3, 1.3),
}
ICONS = {"nut": 12, "washer": 10, "drive": 66, "passive": 74}
AUX = {
    140: "desk",
    141: "00a_horn",
    142: "00b_back",
    143: "00c_gauge",
    144: "00d_wire",
    145: "00f_edge",
    146: "00g_tip_fit",
    147: "41_lace",
    148: "20_block",
}
TRAY_MATES = {
    62: [63, 64, 65],
    68: [69, 70, 71],
    76: [77, 78, 79],
    84: [85, 86, 87],
    92: [93, 94],
    97: [98, 99],
    40: [41, 42, 43, 44, 45, 46],
}


def norm(x):
    return np.array(x, dtype=float) / np.linalg.norm(x)


def basis(view):
    z = norm(view)
    x = norm(np.cross([0, 0, 1], z)) if abs(z[2]) < 0.9999 else np.array([np.sign(z[2]), 0, 0])
    return np.array([x, np.cross(x, z), z])


def _rod(r, h, ax, p):
    return trimesh.creation.cylinder(
        radius=r,
        height=h,
        sections=40,
        segment=[np.array(p) - np.array(ax) * h / 2, np.array(p) + np.array(ax) * h / 2],
    )


@lru_cache(None)
def mesh(i):
    if i in SCREWS:
        r, length, rh, hh = SCREWS[i]
        # Diagram only. The case hardware is deliberately unthreaded and has no indicated size.
        v = [1, 0, 0]
        return trimesh.util.concatenate(
            [_rod(r, length, v, [length / 2, 0, 0]), _rod(rh, hh, v, [-hh / 2, 0, 0])]
        )
    if i == 140:
        return trimesh.creation.box([116, 132, 20]).apply_translation([20, 0, -10])
    if i in AUX:
        return trimesh.load_mesh(ROOT / "print/stl" / (AUX[i] + ".stl"))
    rec = DB[i]
    return trimesh.load_mesh(ROOT / rec["file"]).apply_transform(
        POSE[rec["body"]] @ np.array(rec["pose"])
    )


@lru_cache(None)
def exploded(i):
    """Add shanks to the simplified exposed heads in exploded drawings only."""
    m = mesh(i)
    if not isinstance(i, int) or i >= len(DB):
        return m
    name = DB[i]["name"]
    if name == "shaft":
        # The collision proxy includes the inner shaft. Explode only the
        # centre screw, keeping the head facing out of the horn.
        v = np.array(
            {
                67: (0, 0, 1),
                73: (0, -1, 0),
                75: (0, 1, 0),
                81: (0, -1, 0),
                83: (0, 1, 0),
                89: (0, -1, 0),
                91: (0, 1, 0),
                96: (-1, 0, 0),
                101: (0, 0, 1),
            }[i]
        )
        top = m.bounds.mean(0) + v * (m.extents @ abs(v) * 0.5)
        return trimesh.util.concatenate(
            [_rod(3.05, 1.3, v, top - 0.65 * v), _rod(1.35, 4, v, top - 3.3 * v)]
        )
    if name in ("keeper_head", "strap_head"):
        ax, r, length = (0, 0, -1), 1.5, 10
    elif name in ("hook_head", "disc_head"):
        ax, r, length = (0, 0, -1), 1, 6
    elif name == "flange_head":
        ax, r, length = (1, 0, 0), 1, 6
    elif name == "claw_tie":
        ax, r, length = (-1, 0, 0), 1.5, 25
    elif name == "back_heads":
        ax, r, length = ((0, 0, 1) if i == 119 else (-1, 0, 0)), 0.95, 5
    else:
        return m
    rods = []
    for part in m.split(only_watertight=False) if name == "back_heads" else [m]:
        v = np.array(ax)
        a = part.bounds.mean(0) + v * ((part.extents @ abs(v) + length) * 0.5 - 0.005)
        rods.append(_rod(r, length, ax, a))
    return trimesh.util.concatenate([m, *rods])


def colour(i, active, mode):
    if i == 140:
        return (232, 212, 185)
    if isinstance(i, str):
        return (132, 151, 164)
    key = (
        DB[i]["color"]
        if i < 140
        else ("393d42" if i == 147 else "ebebe7" if i == 148 else "272a2e")
    )
    actual = {
        "272a2e": (77, 92, 109),
        "222528": (78, 92, 107),
        "ebebe7": (240, 244, 244),
        "1c1f22": (50, 63, 78),
        "43464c": (117, 133, 146),
        "535860": (161, 174, 184),
        "d8a246": (230, 172, 66),
        "e4eceb": (219, 225, 223),
        "ef8747": (224, 136, 62),
        "393d42": (88, 186, 153),
        "57b86a": (82, 206, 158),
    }
    if mode in ("tray", "cover", "inventory"):
        return actual[key]
    if active:
        if key in ("535860", "d8a246") or (
            i < 140 and DB[i]["name"].endswith(("nut", "washer", "stud", "bolt", "screw"))
        ):
            return (255, 174, 56)
        if key == "ebebe7":
            return (194, 241, 233)
        if key in ("393d42", "57b86a"):
            return (86, 213, 154)
        if key == "e4eceb":
            return (237, 247, 244)
        if key == "43464c":
            return (94, 167, 182)
        return (32, 158, 152) if key != "1c1f22" else (21, 123, 127)
    return {
        "272a2e": (167, 182, 194),
        "222528": (147, 163, 177),
        "ebebe7": (236, 241, 244),
        "1c1f22": (113, 132, 152),
        "43464c": (150, 169, 181),
        "535860": (179, 194, 205),
        "d8a246": (196, 176, 135),
        "e4eceb": (237, 240, 239),
        "ef8747": (226, 167, 100),
        "393d42": (123, 174, 163),
        "57b86a": (125, 177, 164),
    }[key]


@njit(cache=True)
def _raster(vertices, faces, pid, ids, depth, normals):
    h, w = ids.shape
    for face in faces:
        i, j, k = face
        x0, y0, z0 = vertices[i]
        x1, y1, z1 = vertices[j]
        x2, y2, z2 = vertices[k]
        # Front-facing triangles have clockwise winding in screen space.
        ax, ay, az = x1 - x0, y1 - y0, z1 - z0
        bx, by, bz = x2 - x0, y2 - y0, z2 - z0
        nz = ay * bx - ax * by
        if nz < 1e-8:
            continue
        nx = az * by - ay * bz
        ny = ax * bz - az * bx
        length = math.sqrt(nx * nx + ny * ny + nz * nz)
        xmin = max(0, math.ceil(min(x0, x1, x2)))
        xmax = min(w - 1, math.floor(max(x0, x1, x2)))
        ymin = max(0, math.ceil(min(y0, y1, y2)))
        ymax = min(h - 1, math.floor(max(y0, y1, y2)))
        for y in range(ymin, ymax + 1):
            for x in range(xmin, xmax + 1):
                dx, dy = x - x0, y - y0
                a = bx * dy - by * dx
                b = ay * dx - ax * dy
                if a >= -1e-6 and b >= -1e-6 and a + b <= nz + 1e-6:
                    z = z0 + (a * az + b * bz) / nz
                    if z > depth[y, x]:
                        ids[y, x] = pid
                        depth[y, x] = z
                        normals[y, x, 0] = nx / length
                        normals[y, x, 1] = ny / length
                        normals[y, x, 2] = nz / length


@njit(cache=True)
def _shade(ids, depth, normals, colours, pixel, inner, outline, ao):
    h, w = ids.shape
    rgb = np.zeros((h, w, 4), np.uint8)
    for y in range(h):
        for x in range(w):
            i = ids[y, x]
            if not i:
                continue
            nx, ny, nz = normals[y, x]
            z = depth[y, x]
            # Hard contours, soft fold lines and a small amount of ambient occlusion.
            edge = 0.0
            for ax, ay in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = x + ax * outline, y + ay * outline
                if a < 0 or a >= w or b < 0 or b >= h or not ids[b, a]:
                    edge = 1.0
                    break
                if ids[b, a] != i and depth[b, a] < z:
                    edge = max(edge, 0.86)
                a, b = x + ax * inner, y + ay * inner
                if a < 0 or a >= w or b < 0 or b >= h:
                    continue
                rx, ry, rz = normals[b, a]
                if z - depth[b, a] > max(1.25 * pixel, inner / max(0.14, nz) * 1.6):
                    edge = max(edge, 0.9)
                d = nx * rx + ny * ry + nz * rz
                if d < 0.67:
                    edge = max(edge, 0.68)
                elif d < 0.89:
                    edge = max(edge, 0.26)
            occ = 0.0
            for sx, sy, dist in ao:
                a, b = x + int(sx), y + int(sy)
                if a < 0 or a >= w or b < 0 or b >= h or not ids[b, a]:
                    continue
                dz = depth[b, a] - z
                if dz > dist * 7 or dz < 0:
                    continue
                occ += max(
                    0.0, (nx * sx + ny * sy + nz * dz) / math.sqrt(dist * dist + dz * dz) - 0.09
                )
            # Broad studio light from upper left, plus a restrained rim.
            diffuse = 0.845 + 0.16 * (-0.64 * nx - 0.72 * ny + 0.26 * nz) + 0.072 * nz
            light = diffuse - 0.75 * occ / len(ao)
            spec = 9 * max(0.0, -0.36 * nx - 0.48 * ny + 0.80 * nz) ** 10
            for c in range(3):
                v = colours[i, c] * light + spec
                rgb[y, x, c] = min(255.0, max(0.0, v * (1.0 - edge) + (20 + 12 * c) * edge))
            rgb[y, x, 3] = 255
    return rgb


def draw_scene(parts, view, active, w, h, *, mode="main", density=3, transforms=None):
    """Keys are part IDs and values are offsets from the installed pose."""
    R = basis(view)
    vmap = {}
    shapes = {k: exploded(k) if np.any(offset) else mesh(k) for k, offset in parts.items()}
    centres = {}
    for i, offset in parts.items():
        m = shapes[i]
        v = m.vertices
        if transforms is not None and i < len(DB):
            t = transforms[DB[i]["body"]] @ np.linalg.inv(POSE[DB[i]["body"]])
            v = v @ t[:3, :3].T + t[:3, 3]
        pts = np.asarray((v + offset) @ R.T)
        vmap[i] = pts
    lo = np.min([a.min(0) for a in vmap.values()], 0)
    hi = np.max([a.max(0) for a in vmap.values()], 0)
    sc = min(w / (hi[0] - lo[0]), h / (hi[1] - lo[1])) * 0.956
    fw = round(w * density)
    fh = round(h * density)
    psc = sc * density
    shift = np.array([fw / 2, fh / 2, 0]) - (hi + lo) * psc / 2
    shape = (fh, fw)
    ids = np.zeros(shape, np.int16)
    depth = np.full(shape, -1e8, np.float32)
    normals = np.zeros((*shape, 3), np.float32)
    keys = [None, *vmap]
    for k, i in enumerate(keys[1:], 1):
        verts = vmap[i] * psc + shift
        centres[i] = ((verts.max(0) + verts.min(0)) * 0.5)[:2] / density
        _raster(verts, np.asarray(shapes[i].faces), k, ids, depth, normals)
    palette = np.float32([(255, 255, 255)] + [colour(k, k in active, mode) for k in keys[1:]])
    weight = 0.62 if mode == "tray" else 0.76 if mode == "small" else 1.04
    inner = max(1, round(density * 0.35 * weight))
    outer = max(1, round(density * 1.15 * weight))
    samples = []
    for n, r in enumerate((1.7, 4, 9)):
        d = r * density * weight
        for a in np.arange(0, math.tau, math.tau / 8) + 0.23 + n * 0.34:
            samples.append([round(d * math.cos(a)), round(d * math.sin(a)), d])
    pix = _shade(ids, depth, normals, palette, density, inner, outer, np.float32(samples))
    image = Image.fromarray(pix)
    if mode == "tray":
        image = image.crop(image.getbbox())
    return image, centres, R[:2] * sc, ids, keys
