"""Calibrate link masses from a strict neutral export or assumed structure.

All properties of a component are expressed about its own COM in link axes.
Internal units are kg and m. The optional export path never adds the fallback
structure on top of the bill of materials.
"""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from handcad import skeleton as sk

HERE = Path(__file__).resolve().parent
PARAM = json.loads((HERE / "assumptions.json").read_text())
EVIDENCE = Path(sk.__file__).resolve().parents[1] / "config" / "actuator-evidence.json"
DRIVE = json.loads(EVIDENCE.read_text())
MM = 1e-3
GRAM = 1e-3


def endpoint(joint):
    """End of each link in its own frame, including the thumb base offset."""
    for child in sk.joints():
        if child.parent == joint.child:
            return child.origin[:3, 3]
    return np.array([0., sk.lengths(joint.digit)[-1], 0.])


def stator_frame(joint):
    """Mounting transform in the parent's frame, +X pointing at the output."""
    return np.linalg.solve(sk.frames()[joint.parent], sk.drive_frame(joint.name))


def _box(grams, center_mm, dimensions_mm, rotation=np.eye(3)):
    m = grams * GRAM
    lengths2 = np.square(np.asarray(dimensions_mm) * MM)
    tensor = np.diag(m * (lengths2.sum() - lengths2) / 12)
    return m, np.asarray(center_mm) * MM, rotation @ tensor @ rotation.T


def _combine(parts):
    """Parallel-axis theorem. MJCF expects Ixx Iyy Izz Ixy Ixz Iyz."""
    total = sum(m for m, _, _ in parts)
    if not total > 0:
        raise ValueError("Every moving link needs positive mass")
    center = sum(m * c for m, c, _ in parts) / total
    tensor = np.zeros((3, 3))
    for m, c, inertia in parts:
        r = c - center
        tensor += inertia + m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    if not np.all(np.linalg.eigvalsh(tensor) > 0):
        raise ValueError("Invalid inertia")
    return dict(mass=total, pos=center.tolist(),
                fullinertia=tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]].tolist())


def _motors(parts):
    cfg = sk.CONFIG["interface"]
    m = DRIVE["mass_g"] * GRAM
    radius = cfg["motor_diameter"] * MM / 2
    length = cfg["motor_length"] * MM
    transverse = m * (3 * radius**2 + length**2) / 12
    tensor = np.diag([m * radius**2 / 2, transverse, transverse])
    for j in sk.joints():
        t = stator_frame(j)
        r = t[:3, :3]
        parts[j.parent].append((m, t[:3, 3] * MM, r @ tensor @ r.T))


def _fallback(parts):
    cfg = PARAM["fallback_structure"]
    parts["palm"].append(_box(cfg["palm_g"], cfg["palm_center_mm"], cfg["palm_dimensions_mm"]))
    for i, j in enumerate(sk.joints()):
        end = endpoint(j)
        length = np.linalg.norm(end)
        width, depth = cfg["moving_section_mm"]
        r, _ = Rotation.align_vectors([end / length], [[0, 1, 0]])
        parts[j.child].append(_box(cfg["moving_g_by_stage"][i % 4], end / 2,
                                   [width, length, depth], r.as_matrix()))


def _density(part):
    """Assumed effective g/cm³ and whether only the process was recognised."""
    from engineering.loads.masses import DENSITIES

    material = part["material"].lower()
    for token, density in DENSITIES.items():
        if token in material:
            return density, False
    for tokens, density in [
        (("silicone", "tpu", "urethane"), 1.15),
        (("nylon", "pa12", "pa-12"), 1.01),
    ]:
        if any(t in material for t in tokens):
            return density, False
    return {"print": 0.95, "buy": 1.5, "machine": 2.7, "cast": 1.15, "textile": 0.45}[part["process"]], True


def _export(parts, path):
    """Use CAD volume for mass, watertight STL for centroid and inertia."""
    import trimesh

    data = json.loads(path.read_text())
    if (data["schema"] != "hand20.export.v1" or data["units"] != "mm"
            or data["diagnostic"] or data.get("errors") or data["pose"] != "neutral"):
        raise ValueError("Expected a strict, neutral, millimetre HAND20 export")
    required = {"finger", "thumb", "palm", "drive", "transmission", "electronics"}
    if data["variant"] != "mechanism":
        required.add(data["variant"])
    if {p["group"] for p in data["parts"]} != required:
        raise ValueError("Use --module all with exactly one variant")
    names, density_map, guessed, bounds_only = set(), {}, set(), []
    grams_by_group, adapters = Counter(), {}
    skipped, motors, drive_g = Counter(), Counter(), Counter()
    by_name = {j.name: j for j in sk.joints()}
    neutral = sk.frames()
    for p in data["parts"]:
        name, body = p["name"], p["body"]
        if name in names or body not in parts or body != p["link"]:
            raise ValueError(f"{name}: duplicate part or invalid body")
        names.add(name)
        t = np.asarray(p["body_from_stl"])
        if not np.allclose(neutral[body] @ t, p["world_from_stl"], atol=1e-5, rtol=0):
            raise ValueError(f"{name}: stale skeleton or inconsistent transforms")
        if p["group"] == "drive":
            # The split reference rotor and contacts are included in the
            # purchase. Count their individual mass shares on the right bodies.
            j = by_name[p["meta"]["joint"]]
            role = p["meta"]["role"]
            if body != (j.child if role == "rotor" else j.parent):
                raise ValueError(f"{name}: misplaced {role}")
            if p["process"] == "buy":
                motors[j.name] += 1
            drive_g[j.name] += float(p["meta"]["mass_g"])
        elif p["process"] == "reference":
            skipped[p["group"]] += 1
            continue
        if p["group"] == "transmission" and "ratio" in p["meta"]:
            if body in adapters:
                raise ValueError(f"Duplicate adapter on {body}")
            adapters[body] = p["meta"]["ratio"]
        vol = float(p["volume_mm3"])
        if "mass_g" in p.get("meta", {}):
            grams = float(p["meta"]["mass_g"])
        else:
            rho, unknown = _density(p)
            density_map[p["process"] + "/" + p["material"]] = rho
            if unknown:
                # A bare mechanism has a named density for every material.
                # Only optional covers may use a guess, and must report it.
                if p["group"] != data["variant"]:
                    raise ValueError(f"{name}: no density for {p['material']}")
                guessed.add(p["material"])
            grams = vol * 1e-3 * rho
        if not (np.isfinite(grams) and grams > 0 and vol > 0):
            raise ValueError(f"{name}: invalid mass or volume")
        grams_by_group[p["group"]] += grams
        mesh_path = path.parent / p["stl"]
        if sha256(mesh_path.read_bytes()).hexdigest() != p["stl_sha256"]:
            raise ValueError(f"{name}: incorrect STL checksum")
        mesh = trimesh.load_mesh(mesh_path)
        mesh.apply_transform(t)
        if mesh.is_volume and abs(mesh.volume / vol - 1) < 0.05:
            m = grams * GRAM
            parts[body].append((m, mesh.center_mass * MM, mesh.moment_inertia * (m / mesh.volume * MM**2)))
        else:
            bounds_only.append(name)
            parts[body].append(_box(grams, mesh.bounds.mean(axis=0), mesh.extents))
    if motors != Counter(sk.JOINTS) or any(
        not np.isclose(drive_g[j], DRIVE["mass_g"]) for j in sk.JOINTS
    ):
        raise ValueError("Drive counts or mass shares disagree with actuator evidence")
    if adapters != dict.fromkeys(sk.JOINTS, PARAM["output_servo"]["adapter_ratio"]):
        raise ValueError("Adapter ratios disagree with the servo assumption")
    return dict(source="neutral export", variant=data["variant"], n_parts=len(names),
                group_g={k: round(v, 4) for k, v in grams_by_group.items()},
                manifest_sha256=sha256(path.read_bytes()).hexdigest(),
                export_skeleton_sha256=data["skeleton_sha256"], density_g_cm3=density_map,
                density_guessed_from_process=sorted(guessed),
                bounds_only=bounds_only, skipped_references=dict(skipped))


def geometry_id():
    """Invalidate cached masses if the skeleton or drive dimensions change."""
    keys = ("digits", "spread_offset", "interface")
    inputs = {key: sk.CONFIG[key] for key in keys}
    inputs["motor_g"] = DRIVE["mass_g"]
    return sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()


def load_snapshot(path):
    data = json.loads(Path(path).read_text())
    if data["info"]["geometry_id"] != geometry_id() or set(data["links"]) != set(sk.LINKS):
        raise ValueError("Stale link properties. Regenerate from a fresh neutral manifest.")
    return data


def resolve(manifest=None):
    """Return a JSON-serializable inertial model and its provenance."""
    parts = {name: [] for name in sk.LINKS}
    if manifest is None:
        _motors(parts)
        _fallback(parts)
        info = {"source": "assumed structure plus candidate drive barrels"}
    else:
        info = _export(parts, Path(manifest))
    links = {b: _combine(items) for b, items in parts.items()}
    info["geometry_id"] = geometry_id()
    info["total_g"] = round(sum(v["mass"] for v in links.values()) / GRAM, 4)
    info["motors_g"] = len(sk.JOINTS) * DRIVE["mass_g"]
    return {"info": info, "links": links}
