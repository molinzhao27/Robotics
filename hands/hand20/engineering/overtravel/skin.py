"""Room under the fitted fabric skins, and what the limiters leave of it.

python -m engineering.overtravel.skin SKIN.brep POSE --out out.json           # gaps of the parts
python -m engineering.overtravel.skin SKIN.brep POSE --out out.json --room    # free radius per joint
python -m engineering.overtravel.skin --merge "Seam rest=room1.json" ... --out room.json

SKIN is the main fabric solid of a solved cover, saved as BREP in world mm.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from engineering.overtravel import release as R
from handcad.core import place
from slim import profile as S


def read(path):
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.TopoDS import TopoDS_Shape
    s = TopoDS_Shape()
    BRepTools.Read_s(s, str(path), BRep_Builder())
    return cq.Shape.cast(s)


def solid_mesh(shape, tol):
    v, f = shape.tessellate(tol, .2)
    return trimesh.Trimesh([p.toTuple() for p in v], f)


def measure(skin: trimesh.Trimesh, pose: str, joints=R.MIDDLE) -> dict:
    """Smallest gap to the skin's inner face. Negative is how far it is pushed out."""
    out, D = {}, S.delta(pose)
    for a in R.additions(joints, tuple(j for j in joints if j.endswith('_pip'))):
        if a.name.endswith(('_cheek', '_screw')):
            continue
        shape = place(a.world, D[a.link])
        F = S.drive_frame(a.joint, pose)
        pts, face = trimesh.sample.sample_surface_even(solid_mesh(shape, .02), 2500, seed=1)
        pts = np.vstack([pts, solid_mesh(shape, .02).vertices])
        near = np.linalg.norm(skin.triangles_center - F[:3, 3], axis=1) < 24
        # Rays run outward from the joint axis through each surface point.
        local = (pts - F[:3, 3]) @ F[:3, :3]
        out_dir = np.column_stack([np.zeros(len(local)), local[:, 1:]])
        depth = np.linalg.norm(out_dir, axis=1)
        d = (out_dir / depth[:, None]) @ F[:3, :3].T
        start = F[:3, 3] + np.outer(local[:, 0], F[:3, 0])
        shell = trimesh.Trimesh(skin.vertices, skin.faces[near], process=False)
        hit, ray, _ = shell.ray.intersects_location(start, d, multiple_hits=True)
        r = np.linalg.norm(hit - start[ray], axis=1)
        first = np.full(len(pts), np.inf)
        np.minimum.at(first, ray, r)
        gap = first - depth
        k = int(np.argmin(gap))
        out[a.name] = {'radial_gap_mm': round(float(gap[k]), 3),
                       'at_local': [round(float(v), 2) for v in local[k]],
                       'covered': round(float(np.isfinite(first).mean()), 3)}
    return out


ROOM_X = (2.5, 4., 5.5, 6.5, 7.75, 8.75, 9.25)
ROOM_DEG = tuple(range(30, 151, 10)) + tuple(range(200, 241, 5))


def room(skin: trimesh.Trimesh, pose: str) -> dict:
    """Radius from each bend axis to the inner face, by station X and direction."""
    out = {}
    for j in R.BENDS:
        F = S.drive_frame(j, pose)
        near = np.linalg.norm(skin.triangles_center - F[:3, 3], axis=1) < 26
        shell = trimesh.Trimesh(skin.vertices, skin.faces[near], process=False)
        a = np.radians(ROOM_DEG)
        o = np.array([F[:3, 3] + x * F[:3, 0] for x in ROOM_X for _ in a])
        d = np.array([F[:3, :3] @ [0, np.cos(t), np.sin(t)] for _ in ROOM_X for t in a])
        hit, ray, _ = shell.ray.intersects_location(o, d)
        r = np.full(len(o), 99.)
        np.minimum.at(r, ray, np.linalg.norm(hit - o[ray], axis=1))
        out[j] = np.round(r.reshape(len(ROOM_X), -1), 2).tolist()
    return out


def merge(named: dict[str, dict]) -> dict:
    """Smallest room per joint type over all covers and fingers, dorsal side only."""
    top = [t for t in ROOM_DEG if t <= 150]
    least = {k: np.array([[v[j] for j in v if j.endswith(k)] for v in named.values()])[..., :len(top)]
             .min((0, 1)).round(2).tolist() for k in ('mcp', 'pip', 'dip')}
    return {'note': 'Smallest radius from the bend axis to the inner face of a solved fabric, over four fingers '
                    'and the listed covers. Made by skin.py --room.',
            'covers': list(named), 'x_mm': list(ROOM_X), 'direction_deg': top, 'joints': least}


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('skin', type=Path, nargs='?')
    p.add_argument('pose', nargs='?')
    p.add_argument('--merge', nargs='*', help='cover name = room file')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--room', action='store_true')
    p.add_argument('--joints', nargs='*', default=list(R.MIDDLE))
    a = p.parse_args()
    if a.merge:
        pairs = [m.split('=', 1) for m in a.merge]
        a.out.write_text(json.dumps(merge({n: json.loads(Path(f).read_text()) for n, f in pairs})) + '\n')
        raise SystemExit
    body = solid_mesh(read(a.skin), .05)
    r = room(body, a.pose) if a.room else measure(body, a.pose, tuple(a.joints))
    if not a.room:
        print(json.dumps(r))
    a.out.write_text(json.dumps(r) + '\n')
