"""Check a finished run against the exported triangles instead of convex pieces.

Three separate questions, none of which changes the simulated result:
1. Does each contact sit on real part surface, or on a convex bridge?
2. How deep does the free object enter any real solid along the path?
3. Do real parts of different links meet that were clear in the neutral pose?
"""
from collections import defaultdict

import fcl
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from .grasp import HOLD, RAISE
from .replay import load_mesh, solid_parts
from .rig import MM

ON_SURFACE_MM = 0.3


class Solids:
    """Exported meshes in link frames with a BVH per part."""

    def __init__(self, data):
        sp = solid_parts(data)
        self.parts = {p["name"]: p["body"] for p in sp}
        self.materials = {p["name"]: str(p.get("material") or "") for p in sp}
        self.mesh = {p["name"]: load_mesh(data, p) for p in sp}
        self.bvh = {}
        for name, mesh in self.mesh.items():
            model = fcl.BVHModel()
            model.beginModel(len(mesh.vertices), len(mesh.faces))
            model.addSubModel(mesh.vertices, mesh.faces)
            model.endModel()
            self.bvh[name] = fcl.CollisionObject(model, fcl.Transform())
        self.radius = {k: (m.bounds.mean(axis=0), np.linalg.norm(m.extents) / 2) for k, m in self.mesh.items()}

        self.names = list(self.parts)
        self.size = np.array([self.radius[n][1] for n in self.names])
        link = np.array([self.parts[n] for n in self.names])
        a, b = np.triu_indices(len(link), 1)
        keep = link[a] != link[b]
        self.pairs = np.column_stack((a[keep], b[keep]))

    def place(self, frames):
        self.centre = np.empty((len(self.names), 3))
        for i, name in enumerate(self.names):
            t = frames[self.parts[name]]
            self.bvh[name].setTransform(fcl.Transform(t[:3, :3], t[:3, 3]))
            self.centre[i] = t[:3, :3] @ self.radius[name][0] + t[:3, 3]

    def meeting(self):
        """Cross-link part pairs whose triangles intersect now, as index pairs."""
        a, b = self.pairs.T
        near = np.linalg.norm(self.centre[a] - self.centre[b], axis=1) < self.size[a] + self.size[b]
        return {(i, j) for i, j in self.pairs[near].tolist()
                if fcl.collide(self.bvh[self.names[i]], self.bvh[self.names[j]], fcl.CollisionRequest(),
                               fcl.CollisionResult())}


def part_of(geom):
    """cad_<index>_[soft_]<part name>"""
    name = geom.split("_", 2)[2]
    return name.removeprefix("soft_")


def contact_surface(solids, v):
    """Distance from each held contact point to the nearest true triangle of its part."""
    rows = defaultdict(lambda: [[], []])
    for t, geom, _, force, point, _, _ in v["touches"]:
        if t >= RAISE:
            rows[part_of(geom)][0].append(point)
            rows[part_of(geom)][1].append(force)
    total = on = 0.
    worst, parts = 0., {}
    for name, (points, force) in rows.items():
        _, gap, _ = trimesh.proximity.closest_point(solids.mesh[name], np.array(points))
        force = np.array(force)
        total += force.sum()
        on += force[gap <= ON_SURFACE_MM].sum()
        worst = max(worst, gap.max())
        parts[name] = dict(share=force.sum(), max_gap_mm=round(float(gap.max()), 3))
    for row in parts.values():
        row["share"] = round(float(row["share"] / total), 4)
    return dict(force_on_real_surface=round(float(on / total), 4) if total else None,
                max_point_to_surface_mm=round(float(worst), 3), parts=dict(sorted(parts.items())))


def _shape(trial):
    if trial.shape == "sphere":
        return fcl.Sphere(trial.size_mm[0])
    if trial.shape == "cylinder":
        return fcl.Cylinder(trial.size_mm[0], 2 * trial.size_mm[1])
    return fcl.Box(*(2 * np.array(trial.size_mm)))


def _frames(rig, v, i):
    return rig.sk.frames(rig.named(np.rad2deg(v["q"][i])))


def path(rig, solids, trial, v, *, samples=24):
    """Object depth and new part-to-part contact at samples spread over the whole run."""
    body = fcl.CollisionObject(_shape(trial), fcl.Transform())
    palm = Rotation.from_quat(v["palm_quat"], scalar_first=True)
    depth, where, clashes = 0., "", {}
    solids.place(rig.sk.frames())
    mated = solids.meeting()
    times = np.unique(np.r_[0, v["t"].searchsorted(np.linspace(.2, v["t"][-1], samples))]).clip(max=len(v["t"]) - 1)
    for i in times:
        solids.place(_frames(rig, v, i))
        for i_, j_ in solids.meeting() - mated:
            clashes.setdefault((solids.names[i_], solids.names[j_]), round(float(v["t"][i]), 3))
        # Bring the object into the palm frame instead of moving every part.
        r = palm.inv() * Rotation.from_quat(v["rotation"][i], scalar_first=True)
        x = palm.inv().apply((v["center"][i] - v["wrist"][i]) / MM)
        body.setTransform(fcl.Transform(r.as_matrix(), x))
        reach = np.linalg.norm(trial.size_mm)
        for k in np.flatnonzero(np.linalg.norm(solids.centre - x, axis=1) < reach + solids.size):
            hit = fcl.CollisionResult()
            fcl.collide(solids.bvh[solids.names[k]], body,
                        fcl.CollisionRequest(num_max_contacts=200, enable_contact=True), hit)
            for c in hit.contacts:
                if c.penetration_depth > depth:
                    depth, where = float(c.penetration_depth), solids.names[k]
    return dict(samples=len(times), object_depth_mm=round(depth, 3), object_depth_part=where,
                mated_at_neutral=len(mated), new_part_contacts=[dict(parts=list(k), first_s=t) for k, t in clashes.items()])


SCREW_TOKENS = ("screw", "bolt", "fastener", "nut", "insert", "washer")
NAIL_TOKENS = ("_nail",)
CLEARANCE_HOOD_PARTS = ("plate_thumb_ip_shell",)
BACKING_TOKENS = (
    "_back", "brace", "stator", "rotor", "cheek", "guard",
    "board", "interposer", "loom", "tap", "band",
)
SHELL_TOKENS = ("_clamp", "_shell", "_spread_cap", "plate_palm", "plate_shield")
APPROVED_SOFT_PAD_SUFFIXES = ("_dip_cup", "_palm_grip", "_pad")
SOFT_ELASTOMER_TOKENS = ("elastomer", "polyurethane", "urethane", "silicone", "tpu", "rubber", "tpe")
RIGID_TIP_POLYMER_TOKENS = ("petg", "pa12", "nylon", "abs", "pla", "resin", "peek", "delrin", "pom", "polycarbonate")
HARD_STRUCTURAL_TOKENS = (
    "alum", "7075", "6061", "steel", "sus", "titan", "brass", "copper",
    "carbon", "cf", *RIGID_TIP_POLYMER_TOKENS,
)


def classify_contact_part(name: str, material: str | None) -> str:
    """Classify a CAD part by role and actual material. Fail-closed on unrecognized/missing material.

    Buckets:
      - 'clearance_hood': dorsal clearance body only (e.g. plate_thumb_ip_shell, even if TPU 95A);
        zero contact credit, never eligible for elevated soft_mu or soft pad credit.
      - 'screw', 'nail', 'backing_or_hardware', 'shell' (never reclassified)
      - 'soft_elastomer_pad': genuine approved soft elastomer gripping surface/pad ONLY
      - 'intended_rigid_tip': rigid polymer fingertip (e.g. PETG *_tip)
      - 'other_hard_part': recognized rigid structural/metal part (e.g. 7075-T6 aluminium link/blade)
      - 'unknown_material': missing or unrecognized material (fail-closed)
    """
    low = name.lower()
    if any(tok in low for tok in SCREW_TOKENS):
        return "screw"
    if any(tok in low for tok in NAIL_TOKENS):
        return "nail"
    if low in CLEARANCE_HOOD_PARTS:
        return "clearance_hood"
    if any(tok in low for tok in BACKING_TOKENS):
        return "backing_or_hardware"
    if any(tok in low for tok in SHELL_TOKENS) and not low.endswith("_grip"):
        return "shell"
    mat = (material or "").strip().lower()
    if not mat:
        return "unknown_material"
    if any(tok in mat for tok in SOFT_ELASTOMER_TOKENS):
        # Only approved gripping pads/cups qualify as soft_elastomer_pad; fail-closed otherwise
        if low.endswith(APPROVED_SOFT_PAD_SUFFIXES):
            return "soft_elastomer_pad"
        return "unknown_material"
    if low.endswith("_tip") and any(tok in mat for tok in RIGID_TIP_POLYMER_TOKENS):
        return "intended_rigid_tip"
    if any(tok in mat for tok in HARD_STRUCTURAL_TOKENS):
        return "other_hard_part"
    return "unknown_material"


def is_approved_soft_pad(name: str, material: str | None) -> bool:
    """True ONLY for approved soft elastomer gripping pads/cups (never dorsal hoods, nails, clamps, or bands)."""
    return classify_contact_part(name, material) == "soft_elastomer_pad"


def contact_hygiene(contact_report, v, *, materials=None):
    """Classify held contacts by role and actual material without mislabeling rigid tips or hoods as soft pads."""
    screw_parts, nail_parts, hood_parts, backing_parts, shell_parts = {}, {}, {}, {}, {}
    soft_parts, rigid_tip_parts, other_hard_parts, unknown_parts = {}, {}, {}, {}
    pad_parts = {}  # Compatibility bucket (non-forbidden parts); never use alone to claim soft elastomer.
    part_materials = {}
    for name, info in contact_report["parts"].items():
        share = float(info["share"])
        mat = None if materials is None else materials.get(name)
        part_materials[name] = "" if mat is None else str(mat)
        bucket = classify_contact_part(name, mat)
        if bucket == "screw":
            screw_parts[name] = share
        elif bucket == "nail":
            nail_parts[name] = share
        elif bucket == "clearance_hood":
            hood_parts[name] = share
            shell_parts[name] = share  # Compatibility: historical callers reading flank_or_shell_parts still see it
        elif bucket == "backing_or_hardware":
            backing_parts[name] = share
        elif bucket == "shell":
            shell_parts[name] = share
        else:
            pad_parts[name] = share
            if bucket == "soft_elastomer_pad":
                soft_parts[name] = share
            elif bucket == "intended_rigid_tip":
                rigid_tip_parts[name] = share
            elif bucket == "other_hard_part":
                other_hard_parts[name] = share
            else:
                unknown_parts[name] = share
    # Directional breakdown in owning link frame (+Z dorsal, -Z palmar sole, +/-X lateral flank)
    sole_f = flank_f = dorsal_f = total_f = 0.0
    for t, _, _, f, _, outward, _ in v.get("touches", ()):
        if t >= RAISE and f > 1e-4:
            total_f += f
            nx, _, nz = outward
            if nz < -0.5:
                sole_f += f
            elif nz > 0.5:
                dorsal_f += f
            else:
                flank_f += f
    orient = (
        dict(sole=round(float(sole_f / total_f), 4), flank=round(float(flank_f / total_f), 4),
             dorsal=round(float(dorsal_f / total_f), 4))
        if total_f > 1e-6 else dict(sole=0.0, flank=0.0, dorsal=0.0)
    )
    fixtures = dict(v.get("brushed", {}))
    pad_share = round(sum(pad_parts.values()), 4)
    hood_share = round(sum(hood_parts.values()), 4)
    soft_share = round(sum(soft_parts.values()), 4)
    rigid_tip_share = round(sum(rigid_tip_parts.values()), 4)
    other_hard_share = round(sum(other_hard_parts.values()), 4)
    unknown_share = round(sum(unknown_parts.values()), 4)
    functional_share = round(soft_share + rigid_tip_share, 4)
    total_share = round(sum(float(info["share"]) for info in contact_report["parts"].values()), 4)
    non_func_any = bool(
        screw_parts or nail_parts or hood_parts or backing_parts or shell_parts or other_hard_parts or unknown_parts
    )
    pure_soft = bool(total_share > 1e-6 and soft_share >= 1.0 - 1e-4 and not rigid_tip_parts and not non_func_any)
    if total_share <= 1e-6:
        mat_class = "no_contact"
    elif unknown_parts:
        mat_class = "unknown_material"
    elif pure_soft:
        mat_class = "pure_soft_elastomer"
    elif not non_func_any and soft_share > 0.0 and rigid_tip_share > 0.0:
        mat_class = "hybrid_soft_and_rigid_tip"
    elif not non_func_any and rigid_tip_share > 0.0 and soft_share == 0.0:
        mat_class = "rigid_tip_only"
    else:
        mat_class = "non_functional_or_hard"
    return dict(
        screw_head_contact=bool(screw_parts),
        fixture_contact=bool(fixtures),
        nail_contact=bool(nail_parts),
        clearance_hood_contact=bool(hood_parts),
        backing_or_hardware_contact=bool(backing_parts),
        brace_or_non_pad_contact=bool(backing_parts or nail_parts or hood_parts),
        flank_or_shell_contact=bool(shell_parts),
        other_hard_part_contact=bool(other_hard_parts),
        unknown_material_contact=bool(unknown_parts),
        pure_soft_elastomer=pure_soft,
        contact_material_class=mat_class,
        screw_head_parts=screw_parts,
        fixture_geoms=fixtures,
        nail_parts=nail_parts,
        clearance_hood_parts=hood_parts,
        backing_or_hardware_parts=backing_parts,
        brace_or_non_pad_parts=backing_parts,
        flank_or_shell_parts=shell_parts,
        soft_elastomer_parts=soft_parts,
        intended_rigid_tip_parts=rigid_tip_parts,
        other_hard_parts=other_hard_parts,
        unknown_material_parts=unknown_parts,
        part_materials=part_materials,
        pad_parts=pad_parts,
        pad_or_link_share=pad_share,
        clearance_hood_share=hood_share,
        soft_elastomer_share=soft_share,
        intended_rigid_tip_share=rigid_tip_share,
        other_hard_part_share=other_hard_share,
        unknown_material_share=unknown_share,
        functional_contact_share=functional_share,
        normal_orientation_share=orient,
    )


def audit(rig, solids, trial, v, **kw):
    held = v["t"] >= HOLD
    contact = contact_surface(solids, v)
    return dict(contact=contact, contact_hygiene=contact_hygiene(contact, v, materials=solids.materials),
                path=path(rig, solids, trial, v, **kw),
                friction_use=friction_use(v), hold_center_range_mm=round(float(np.ptp(
                    (v["center"] - v["wrist"])[held], axis=0).max() / MM), 4))


def friction_use(v):
    """Largest tangential / normal force ratio while held, by link. The limit is the friction input."""
    out = {}
    for t, _, link, force, _, _, ratio in v["touches"]:
        if t >= HOLD and force > 0.02:
            out[link] = max(out.get(link, 0.), ratio)
    return {k: round(x, 4) for k, x in sorted(out.items())}
