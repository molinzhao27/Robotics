"""Local 3D elasticity screen of the two opposition rails in the straight thumb.

Run separately from assembly verification. Optional mesh packages are libigl
2.6.3 (TetGen) and PyMeshLab 2025.7.post1. Lengths in mm, force in N.
"""
from __future__ import annotations

import argparse
import json

import cadquery as cq
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from handcad.core import place
from handcad.export_mesh import _triangles
from handcad.skeleton import drive_frame, tips
from verification.clearance.geometry import limit_occt


# Outside the boss and just before the cable guide crosses the plane.
ROOT, END = 6.65, 11.75
FORCE = np.array([2., 0., 0.])


def mesh(body, h):
    """Remesh tiny trim edges before filling the closed root with tetrahedra."""
    import pymeshlab as pm
    import trimesh
    from igl.copyleft.tetgen import tetrahedralize

    surf = _triangles(body.copy(), .006, .15)
    if not surf.is_volume or surf.body_count != 1:
        raise ValueError('Expected a single closed root')
    meshes = pm.MeshSet()
    meshes.add_mesh(pm.Mesh(np.asarray(surf.vertices), np.asarray(surf.faces, np.int32)))
    meshes.meshing_isotropic_explicit_remeshing(
        iterations=6, targetlen=pm.PureValue(h), featuredeg=35)
    m = meshes.current_mesh()
    surf = trimesh.Trimesh(m.vertex_matrix(), m.face_matrix())
    if not surf.is_volume or surf.body_count != 1 or abs(surf.volume/body.Volume() - 1) > .01:
        raise ValueError('Unreliable surface for root mesh')
    xyz, tet, faces, *_ = tetrahedralize(
        np.asarray(surf.vertices), np.asarray(surf.faces),
        flags=f'pq1.8a{.75*h**3:.7f}QS14000')
    if len(xyz) > 15_000:
        raise ValueError('Mesh exceeds the local solver budget')
    return xyz, tet, faces


def _loads(xyz, faces, tip):
    """Apply the tip wrench on both downstream cuts with area-weighted forces."""
    end = faces[(abs(xyz[faces, 1] - END) < 1e-5).all(axis=1)]
    tri = xyz[end]
    if not tri.size or tri[:, :, 2].min() >= 0 or tri[:, :, 2].max() <= 0:
        raise ValueError('Each rail needs a loaded end face')
    area = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)/2
    weight = np.bincount(end.ravel(), weights=np.repeat(area/3, 3), minlength=len(xyz))
    nodes = np.flatnonzero(weight)
    origin = np.average(xyz[nodes], axis=0, weights=weight[nodes])
    # Map each surface node's three forces to [force, moment] at the centroid.
    translation = np.tile(np.eye(3), len(nodes))
    r = np.repeat(xyz[nodes] - origin, 3, axis=0)
    balance = np.vstack((translation, np.cross(r, translation.T).T))
    weighted = np.repeat(weight[nodes], 3)[:, None] * balance.T
    wrench = np.r_[FORCE, np.cross(tip-origin, FORCE)]
    rhs = np.zeros_like(xyz)
    rhs[nodes] = (weighted @ np.linalg.solve(balance @ weighted, wrench)).reshape(-1, 3)
    np.testing.assert_allclose(rhs.sum(axis=0), FORCE, atol=1e-8)
    np.testing.assert_allclose(np.cross(xyz-tip, rhs).sum(axis=0), 0, atol=1e-8)
    return rhs.ravel(), float(area.sum())


def _elements(xyz, tet, nu):
    """Linear tetrahedra, engineering shear strains in xy, yz, zx order."""
    vectors = xyz[tet[:, 1:]] - xyz[tet[:, 0, None]]
    volume = np.linalg.det(vectors)/6
    if np.min(volume) <= 0:
        raise ValueError('Degenerate or inverted tetrahedron')
    inverse = np.linalg.inv(vectors)
    grad = np.concatenate((-inverse.sum(axis=2, keepdims=True), inverse), axis=2)
    b = np.zeros((len(tet), 6, 12))
    for i in range(3):
        j = (i + 1) % 3
        b[:, i, i::3] = grad[:, i]
        b[:, 3+i, i::3] = grad[:, j]
        b[:, 3+i, j::3] = grad[:, i]
    # 70 GPa is a trial scale for compliance only. Under prescribed forces
    # all stress results here are independent of homogeneous Young's modulus.
    mu = 70_000/(2*(1+nu))
    d = mu * np.diag([2., 2., 2., 1., 1., 1.])
    d[:3, :3] += 2*mu*nu/(1-2*nu)
    return volume, b, d


def solve(xyz, tet, fac, tip, nu=.33):
    """Clamp the root and solve for the deformation due to the applied wrench."""
    force, end_area = _loads(xyz, fac, tip)
    volume, b, d = _elements(xyz, tet, nu)
    dofs = (3*tet[..., None] + np.arange(3)).reshape(-1, 12)
    ke = (b.swapaxes(1, 2) @ d @ b) * volume[:, None, None]
    row = np.repeat(dofs, 12, axis=1)
    col = np.tile(dofs, (1, 12))
    stiffness = coo_matrix((ke.ravel(), (row.ravel(), col.ravel())),
                           shape=(xyz.size, xyz.size)).tocsr()
    del ke, row, col
    free = np.repeat(abs(xyz[:, 1] - ROOT) > 1e-5, 3)
    displacement = np.zeros_like(force)
    displacement[free] = spsolve(stiffness[free][:, free].tocsc(), force[free],
                                  permc_spec='MMD_AT_PLUS_A')
    residual = stiffness @ displacement - force
    if not np.isfinite(displacement).all() or force @ displacement <= 0:
        raise ValueError('Invalid response or nonpositive elastic strain energy')
    np.testing.assert_allclose(residual[free], 0., atol=1e-7)
    reaction = residual.reshape(-1, 3)
    np.testing.assert_allclose(reaction.sum(axis=0), -FORCE, atol=1e-6)
    np.testing.assert_allclose(np.cross(xyz-tip, reaction).sum(axis=0), 0., atol=1e-5)
    strain = np.einsum('eij,ej->ei', b, displacement[dofs])
    stress = strain @ d
    normal = stress[:, :3]
    vm = np.sqrt(.5*((normal-np.roll(normal, 1, axis=1))**2).sum(axis=1)
                 + 3*(stress[:, 3:]**2).sum(axis=1))
    # Exclude both loaded boundaries. Compare a volume percentile to reduce
    # sensitivity to tiny elements and sharp-corner singularities.
    y = xyz[tet, 1].mean(axis=1)
    inside = (y > ROOT + .65) & (y < END - .35)
    rows = np.flatnonzero(inside)
    rows = rows[np.argsort(vm[rows])]
    cumulative = np.cumsum(volume[rows])
    p99 = rows[np.searchsorted(cumulative, .99*cumulative[-1])]
    return {
        'vertices': len(xyz), 'elements': len(tet), 'volume_mm3': volume.sum(),
        'loaded_area_mm2': end_area, 'poisson': nu, 'load_N': FORCE.tolist(),
        'root_contribution_to_tip_mm': (force @ displacement)/np.linalg.norm(FORCE),
        'interior_von_mises_p99_MPa': vm[p99],
        'interior_von_mises_max_MPa': vm[rows[-1]],
        'peak_xyz_mm': xyz[tet[rows[-1]]].mean(axis=0).tolist(),
    }


def main():
    from handcad import thumb
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fine', action='store_true', help='Include 0.20 and 0.16 mm meshes')
    args = parser.parse_args()
    limit_occt()
    link = 'thumb_opposition'
    frame = np.linalg.inv(drive_frame(link))
    yoke = next(p for p in thumb.build() if p.name == link + '_yoke')
    body = place(yoke.shape, frame).intersect(
        cq.Solid.makeBox(30., END - ROOT, 28., (-4., ROOT, -14.)))
    tip = (frame @ [*tips()['thumb'], 1.])[:3]
    results = []
    for h in ([.43, .285, .20, .16] if args.fine else [.43, .285]):
        result = solve(*mesh(body, h), tip)
        if abs(result['volume_mm3']/body.Volume() - 1) > .01:
            raise ValueError('Tet volume differs from CAD by over 1%')
        results.append({'target_surface_edge_mm': h, **result})
    print(json.dumps({'cad_volume_mm3': body.Volume(), 'meshes': results},
                     allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
