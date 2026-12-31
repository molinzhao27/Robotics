"""Read the fitted 399-part GLBs as dense surface samples in Contour world mm."""
from __future__ import annotations
from pathlib import Path
import numpy as np
import trimesh

GLTF_TO_MM = np.array([[1000., 0, 0, 0], [0, 0, -1000., 0], [0, 1000., 0, 0], [0, 0, 0, 1]])
PALM = ('motor_', 'lead_', 'bracket_', 'yoke_', 'rod_', 'crank_', 'pin_carrier_', 'wire_harness_')


def group(n):
    """Digit that carries a part, or 'palm'."""
    for g in ('index', 'ring', 'little', 'thumb', 'middle'):
        if f'_{g}_' in f'_{n}_':
            if n.startswith(PALM) or n.startswith(f'c03_{g}_drum') or 'thumb_opposition' in n or n == 'thumb_seat': return 'palm'
            return g
    return 'palm'


def load(path: Path):
    """names, vertices, faces, face part index."""
    sc = trimesh.load(str(path), force='scene'); names = sorted(sc.graph.nodes_geometry); V, F, I, o = [], [], [], 0
    for i, n in enumerate(names):
        T, g = sc.graph[n]; m = sc.geometry[g]; v = trimesh.transformations.transform_points(m.vertices, GLTF_TO_MM@T)
        V.append(v); F.append(np.asarray(m.faces)+o); I.append(np.full(len(m.faces), i)); o += len(v)
    return names, np.concatenate(V), np.concatenate(F), np.concatenate(I)


def sample(V, F, I, area=.2, seed=7):
    """All mesh vertices plus roughly one random point per `area` mm2. Returns points, part index."""
    rng = np.random.default_rng(seed); t = V[F]; ar = np.linalg.norm(np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]), axis=1)/2
    k = rng.poisson(np.minimum(ar/area, 400)); j = np.repeat(np.arange(len(F)), k); a, b = rng.random((2, len(j))); s = a+b > 1
    a[s], b[s] = 1-a[s], 1-b[s]; p = t[j, 0]+a[:, None]*(t[j, 1]-t[j, 0])+b[:, None]*(t[j, 2]-t[j, 0])
    vi = np.full(len(V), -1); vi[F.ravel()] = np.repeat(I, 3)
    return np.concatenate([V[vi >= 0], p]), np.concatenate([vi[vi >= 0], I[j]])
