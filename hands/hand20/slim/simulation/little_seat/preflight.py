"""Verify the R120 L8 recipe and its two pad meshes without running a physics study.

    python -m slim.simulation.little_seat.preflight --working <export> --plate <export>

Success verifies the inputs and the mesh-derived press targets only. This command never emits a trajectory.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from . import check as C, recipe as R


def pads(working: Path):
    """Same mesh loader and pad transforms as check.Bench. No whole-hand model or simulation."""
    import trimesh
    from slim.simulation import rig
    from tools.working_grip import pinch_tap as T
    b = SimpleNamespace(T=T, rig=rig.load('slim'), bvh={})
    for part in json.loads((working / 'manifest.json').read_bytes())['parts']:
        name = part['name']
        if name in (C.CUP, C.PAD):
            mesh = trimesh.load_mesh(working / part['stl'], force='mesh')
            mesh.apply_transform(np.asarray(part['body_from_stl']))
            b.bvh[name] = T._make_bvh(mesh)
    if set(b.bvh) != {C.CUP, C.PAD}:
        raise R.Refused('missing pad pair')
    return b


def verify(working: Path, plate: Path) -> dict:
    r = R.load()
    identity = R.identify(r, working, plate)
    b, way = pads(working), r['waypoints_deg']
    fresh = R.plan(b, way['seat'], r['nominal_squeeze_mm'])
    if any(way[k] != fresh[k] for k in fresh):
        raise R.Refused('press or opening differs from the rounded pad planner')
    if set(way) != set(R.WAY) or any(set(q) != set(P.JOINTS) or not all(map(math.isfinite, q.values()))
                                      or P.motion_warnings(q) or G.plate_warnings(q) for q in way.values()):
        raise R.Refused('pose, curl or travel')
    if r['motor_approval'] is not False or r['inherits_checked_moves'] is not False or r['press_validated'] is not False:
        raise R.Refused('unexpected approval')
    gaps = {k: float(b.T._pad_gap_exact(b.rig, way[k], 'little_dip', b.bvh[C.CUP], b.bvh[C.PAD]))
            for k in (*R.APPROACH, 'open')}
    if not all(math.isfinite(v) and v > 0 for v in gaps.values()):
        raise R.Refused('unloaded poses must have positive pad separation')
    return dict(schema='hand20.little-seat-preflight.v1', identity=identity,
                recipe_sha256=R.FILE_SHA, all_seven_poses_in_profile=True,
                ordered_unloaded_approach=list(R.APPROACH), unloaded_mesh_gap_mm=gaps,
                release_target_meets_static_gap=gaps['open'] >= r['limits']['open_gap_mm'],
                press_and_release_match_planner=True, dynamic_study_run=False,
                motor_approval=False, press_validated=False, a2_compatible=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('working', 'plate'):
        parser.add_argument(f'--{key}', required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        result = verify(args.working, args.plate)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        print(f'REFUSED: {exc}')
        return 2
    print(json.dumps(result, indent=1, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
