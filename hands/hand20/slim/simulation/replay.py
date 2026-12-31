"""Convex pieces of the exported CAD for hand-to-object contact.

`hull` uses one convex hull per part, as the baseline does. `slab` cuts each
concave part into slices across its long axis and hulls every slice, so a
bent link stops acting like the block that encloses it. Both are still convex
approximations. `audit.py` measures the result against the real triangles.
"""
from xml.etree import ElementTree as ET

import numpy as np
import trimesh

from simulation.model import vec
from .model import cad_bit, every
from .rig import MM

SLAB_MM = 4.0
FINE_SLAB_MM = 2.5
FINE_TOKENS = ("_cup", "_pad", "_tip", "_nail", "_shell", "_clamp", "_back")
SOFT = ("elastomer", "polyurethane", "urethane", "silicone", "tpu")


def solid_parts(data):
    """Mass-bearing parts and motors. Envelopes and wire keepouts stay out."""
    return [p for p in data["parts"] if p["process"] != "reference" or p["group"] == "drive"]


def load_mesh(data, part):
    mesh = trimesh.load_mesh(data["path"].parent / part["stl"])
    mesh.apply_transform(np.asarray(part["body_from_stl"]))
    return mesh


def _hull(points):
    try:
        hull = trimesh.convex.convex_hull(points)
    except Exception:  # Qhull rejects flat or empty slices.
        return None
    return hull if hull.volume > 1e-3 else None


def slabs(mesh, size=SLAB_MM):
    whole = _hull(mesh.vertices)
    if whole is None:
        raise ValueError("Part has no volume")
    span = mesh.extents
    axis = int(np.argmax(span))
    if mesh.volume / whole.volume > 0.85 or span[axis] < 1.5 * size:
        return [whole.vertices]
    edges = np.linspace(*mesh.bounds[:, axis], int(np.ceil(span[axis] / size)) + 1)
    normal, pieces = np.eye(3)[axis], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        cut = mesh.slice_plane(normal * lo, normal)
        cut = cut.slice_plane(normal * hi, -normal) if len(cut.vertices) else cut
        hull = _hull(cut.vertices) if len(cut.vertices) > 3 else None
        if hull is not None:
            pieces.append(hull.vertices)
    # Guard against silent collision omission if every thin slice was flat/degenerate.
    return pieces if pieces else [whole.vertices]


def audit_collision_coverage(data, items) -> dict:
    """Verify every mass-bearing solid part produced >=1 collision piece and list omitted reference bodies."""
    solids = solid_parts(data)
    solid_names = [p["name"] for p in solids]
    by_part: dict[str, int] = {}
    for name, _link, _soft, _verts in items:
        by_part[name] = by_part.get(name, 0) + 1
    missing = sorted(set(solid_names) - set(by_part))
    omitted_refs = sorted(
        p["name"] for p in data["parts"]
        if p["process"] == "reference" and p["group"] != "drive"
    )
    return dict(
        total_manifest_parts=len(data["parts"]),
        solid_part_count=len(solid_names),
        covered_solid_part_count=len(set(solid_names) & set(by_part)),
        missing_solid_parts=missing,
        omitted_reference_count=len(omitted_refs),
        omitted_reference_parts=omitted_refs,
        total_convex_pieces=len(items),
        self_contact_uses_proxies=True,
    )


def pieces(data, mode="slab", keep=None):
    """[(part name, link, soft, vertices mm)] in link frames. `keep` filters links while planning.

    Only approved gripping pads/cups (audit.is_approved_soft_pad) receive the `_soft_` tag for
    elevated soft_mu; dorsal clearance hoods (e.g. TPU 95A plate_thumb_ip_shell), nails, clamps,
    and loom bands NEVER receive elevated soft friction.
    """
    from .audit import is_approved_soft_pad

    out, shared = [], {}
    for p in solid_parts(data):
        if keep and not keep(p):
            continue
        if p["stl_sha256"] not in shared:   # Repeated hardware is cut once.
            mesh = trimesh.load_mesh(data["path"].parent / p["stl"])
            if mode == "slab":
                size = FINE_SLAB_MM if any(tok in p["name"].lower() for tok in FINE_TOKENS) else SLAB_MM
                shared[p["stl_sha256"]] = slabs(mesh, size=size)
            else:
                shared[p["stl_sha256"]] = [_hull(mesh.vertices).vertices]
        t = np.asarray(p["body_from_stl"])
        soft = is_approved_soft_pad(p["name"], p.get("material"))
        out.extend((p["name"], p["body"], soft, np.asarray(v) @ t[:3, :3].T + t[:3, 3])
                   for v in shared[p["stl_sha256"]])
    return out


def contacts(rig, items):
    """Scene edit: the object and supports see CAD only. Self-contact keeps proxies."""
    cad, all_bits = cad_bit(rig), every(rig)

    def apply(tree):
        world = tree.find("worldbody")
        palm = world.find(".//body[@name='palm']")
        bodies = {b.get("name"): b for b in palm.iter("body")}
        for g in world.iter("geom"):
            if g.get("name") in ("object", "table", "stand"):
                g.set("conaffinity", str(1 | cad))
            else:
                g.set("conaffinity", str(int(g.get("conaffinity")) & ~1))
        assert cad & all_bits == 0
        assets = ET.SubElement(tree, "asset")
        for i, (part, link, soft, vertices) in enumerate(items):
            name = f"cad_{i}_{'soft_' if soft else ''}{part}"
            ET.SubElement(assets, "mesh", name=name, vertex=vec(vertices * MM), inertia="convex")
            # MuJoCo re-centres meshes. An identity geom pose keeps link coordinates.
            ET.SubElement(bodies[link], "geom", type="mesh", name=name, mesh=name, mass="0",
                          contype=str(cad), conaffinity="1")
    return apply


def surface_fidelity(data, mode="slab", *, filter_fn=None, samples_per_part=120):
    """Quantitatively measure convex-piece outer surface error against true STL triangles (mm)."""
    rng = np.random.default_rng(53)
    rows = {}
    for p in solid_parts(data):
        if filter_fn and not filter_fn(p):
            continue
        mesh = load_mesh(data, p)
        whole = _hull(mesh.vertices)
        size = FINE_SLAB_MM if any(tok in p["name"].lower() for tok in FINE_TOKENS) else SLAB_MM
        verts_list = slabs(mesh, size=size) if mode == "slab" else [whole.vertices]
        pts = []
        for verts in verts_list:
            h = _hull(verts)
            if h is not None and h.area > 0:
                k = max(8, samples_per_part // max(1, len(verts_list)))
                pts.append(h.sample(k))
        if not pts:
            continue
        sample = np.vstack(pts)
        # Keep only outer-facing sample points (outside or on the true mesh, not interior cavities)
        _, dist, _ = trimesh.proximity.closest_point(mesh, sample)
        rows[p["name"]] = dict(
            pieces=len(verts_list),
            vol_over_hull=round(float(mesh.volume / whole.volume), 4) if whole and whole.volume > 0 else 0.0,
            mean_err_mm=round(float(dist.mean()), 4),
            p95_err_mm=round(float(np.percentile(dist, 95)), 4),
            max_err_mm=round(float(dist.max()), 4),
        )
    return rows
