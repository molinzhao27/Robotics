"""Link inertia from a strict neutral export, or a labelled assumed structure."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from engineering.loads.masses import DENSITIES
from .rig import DRIVE, GRAM, MM, PARAM

SCHEMA = "hand20.export.v1"

# Target Option C Plate part identity: 443 = 412 core + 3 palm + 28 digit parts (31 Plate skin parts).
# Pre-C Plate was 446 = 412 + 34 (included 3 cosmetic PIP clamps removed in Option C).
OPTION_C_CORE_PART_COUNT = 412
OPTION_C_PLATE_PART_COUNT = 443
PRE_C_PLATE_PART_COUNT = 446
OPTION_C_REMOVED_PIP_CLAMPS = frozenset((
    "plate_index_pip_clamp",
    "plate_middle_pip_clamp",
    "plate_ring_pip_clamp",
))
PLATE_PALM_PARTS = frozenset(("plate_palm", "plate_palm_grip", "plate_shield"))
PLATE_DIGIT_PARTS_C = frozenset((
    # 5 MCP palmar clamps (including little_mcp_clamp)
    "plate_index_mcp_clamp", "plate_middle_mcp_clamp", "plate_ring_mcp_clamp",
    "plate_little_mcp_clamp", "plate_thumb_mcp_clamp",
    # 4 finger spread caps
    "plate_index_spread_cap", "plate_middle_spread_cap", "plate_ring_spread_cap", "plate_little_spread_cap",
    # 4 finger MCP backs + 4 PIP backs
    "plate_index_mcp_back", "plate_middle_mcp_back", "plate_ring_mcp_back", "plate_little_mcp_back",
    "plate_index_pip_back", "plate_middle_pip_back", "plate_ring_pip_back", "plate_little_pip_back",
    # 4 finger DIP cups + 4 DIP nails
    "plate_index_dip_cup", "plate_middle_dip_cup", "plate_ring_dip_cup", "plate_little_dip_cup",
    "plate_index_dip_nail", "plate_middle_dip_nail", "plate_ring_dip_nail", "plate_little_dip_nail",
    # 3 thumb parts
    "plate_thumb_mcp_back", "plate_thumb_ip_shell", "plate_thumb_ip_nail",
))
PLATE_PARTS_C = PLATE_PALM_PARTS | PLATE_DIGIT_PARTS_C
PLATE_PARTS_PRE_C = PLATE_PARTS_C | OPTION_C_REMOVED_PIP_CLAMPS


def active_skeleton_sha256(rig) -> str | None:
    """Canonical Slim skeleton_sha256 (matching slim.loads.ledger.skeleton_hash / export manifest)."""
    cfg = getattr(rig.sk, "CONFIG", None)
    if cfg is None:
        return None
    return sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()


def validate_plate_parts(rig, data: dict, *, allow_archived_pre_c: bool = False) -> dict:
    """Validate Slim skeleton digest and exact Option C (31/443) vs archived pre-C (34/446) Plate identity.

    Rejects stale pre-C 446 manifests and stale-mix manifests (e.g. a 31-part set that still carries
    a removed PIP clamp while missing a kept MCP clamp) on the active Option C profile.
    """
    if rig.name != "slim":
        return dict(checked=False)
    live_skel = active_skeleton_sha256(rig)
    manifest_skel = data.get("skeleton_sha256")
    if live_skel and manifest_skel and manifest_skel != live_skel and not allow_archived_pre_c:
        raise ValueError(
            f"Export skeleton_sha256 {manifest_skel[:16]} disagrees with active {rig.name} profile "
            f"{live_skel[:16]} (use allow_archived_pre_c=True only for intentional archived pre-C reproduction)"
        )
    if data.get("variant") != "mechanical" or data.get("tips_only_study") or data.get("standin"):
        return dict(checked=True, variant=data.get("variant"), part_count=len(data["parts"]), archived_pre_c=False)

    plate_names = {p["name"] for p in data["parts"] if p.get("group") == "mechanical"}
    core_count = len(data["parts"]) - len(plate_names)
    expected_set = PLATE_PARTS_PRE_C if allow_archived_pre_c else PLATE_PARTS_C
    removed_present = sorted(plate_names & OPTION_C_REMOVED_PIP_CLAMPS)
    if not allow_archived_pre_c and removed_present:
        raise ValueError(
            f"Stale pre-C PIP clamp(s) present on active Option C profile: {removed_present}. "
            "Target Option C Plate is 443 parts (412 core + 31 Plate parts); pass allow_archived_pre_c=True "
            "only when intentionally reproducing archived pre-C 446 research."
        )
    missing_plate = sorted(expected_set - plate_names)
    extra_plate = sorted(plate_names - expected_set)
    if missing_plate or extra_plate:
        raise ValueError(
            f"Plate part identity mismatch ({len(plate_names)} mechanical parts vs expected {len(expected_set)}): "
            f"missing={missing_plate}, unexpected={extra_plate}"
        )
    expected_total = PRE_C_PLATE_PART_COUNT if allow_archived_pre_c else OPTION_C_PLATE_PART_COUNT
    if core_count >= 400 and len(data["parts"]) != expected_total:
        raise ValueError(
            f"Plate total part count mismatch: got {len(data['parts'])} "
            f"({core_count} core + {len(plate_names)} Plate), expected {expected_total}"
        )
    return dict(
        checked=True,
        variant="mechanical",
        plate_part_count=len(plate_names),
        total_part_count=len(data["parts"]),
        archived_pre_c=bool(allow_archived_pre_c),
    )


GUESS = {"print": 0.95, "buy": 1.5, "machine": 2.7, "cast": 1.15, "textile": 0.45}

# Spec-bound material densities (g/cm3) kept separate from shared assumptions.json to preserve
# pinned assumptions.json digests. Key strictly on authoritative spec tokens, never on loose labels
# such as "waxed".
# - "a-a-52081": CID A-A-52081 (supersedes MIL-T-43435 Type II) flat braided polyester (PET) lacing
#   tape; Finish C specifies 7-17 wt% synthetic rubber/elastomer (Finish B specifies microcrystalline
#   wax, so BOM text pairing "waxed" with "A-A-52081-C" is a finish-text conflict).
#   1.38 g/cm3 (solid PET, matching project "pet sheet" = 1.38) over the modeled CAD volume
#   (53.869 mm3 -> 0.0743 g) is a conservative design estimate for solid PET, NOT a guaranteed mass
#   maximum for filled, knotted, or untrimmed assemblies. Braided tape voids give a typical braided
#   envelope roughly 0.5-1.1 g/cm3 (~0.03-0.06 g on modeled volume); lot-weighing the cut-and-knotted
#   spool sample is required for measured hardware mass.
SPEC_DENSITIES_G_CM3 = {
    "a-a-52081": 1.38,
}


def density(part):
    """(g/cm3, guessed). Slim-only alloys and spec-bound tokens first, then the shared project table."""
    material = part["material"].lower()
    for table in (PARAM["extra_densities_g_cm3"], SPEC_DENSITIES_G_CM3, DENSITIES):
        for token, rho in table.items():
            if token in material:
                return rho, False
    return GUESS[part["process"]], True


def _box(grams, center_mm, size_mm, rotation=np.eye(3)):
    m, square = grams * GRAM, np.square(np.asarray(size_mm) * MM)
    return m, np.asarray(center_mm) * MM, rotation @ np.diag(m * (square.sum() - square) / 12) @ rotation.T


def _combine(parts):
    """Parallel-axis sum about the shared COM. MJCF order Ixx Iyy Izz Ixy Ixz Iyz."""
    total = sum(m for m, _, _ in parts)
    if not total > 0:
        raise ValueError("Every link needs positive mass")
    center, tensor = sum(m * c for m, c, _ in parts) / total, np.zeros((3, 3))
    for m, c, inertia in parts:
        r = c - center
        tensor += inertia + m * (r @ r * np.eye(3) - np.outer(r, r))
    if not np.all(np.linalg.eigvalsh(tensor) > 0):
        raise ValueError("Invalid inertia")
    return dict(mass=total, pos=center.tolist(),
                fullinertia=tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]].tolist())


def read_manifest(rig, path, *, provisional=False, allow_archived_pre_c=False):
    """Load an export and prove it describes this rig at neutral.

    A stand-in or partial export needs `provisional=True` and stays labelled.
    On active Option C Slim, `variant='mechanical'` requires exact 31-part Plate identity (443 total)
    and rejects pre-C 34/446 or stale-mix manifests unless `allow_archived_pre_c=True`.
    """
    path = Path(path).resolve()
    data = json.loads(path.read_text())
    if data["schema"] != SCHEMA or data["units"] != "mm" or data["pose"] != "neutral":
        raise ValueError("Expected a neutral, millimetre HAND20 export")
    profile = data.get("profile", "baseline")
    if profile != rig.name:
        raise ValueError(f"{profile} export given to the {rig.name} rig")
    standin = bool(data.get("standin"))
    groups = {"finger", "thumb", "palm", "drive", "electronics"}
    if rig.name == "baseline":
        groups.add("transmission")
    if data["variant"] != "mechanism":
        groups.add(data["variant"])
    missing = sorted(groups - {p["group"] for p in data["parts"]})
    flawed = data["diagnostic"] or data.get("errors") or missing or standin
    if flawed and not provisional:
        raise ValueError(f"Incomplete export (diagnostic, stand-in or missing {missing}). Use --provisional to study it")
    neutral, names = rig.sk.frames(), set()
    for link, t in data["world_from_body"].items():
        if link not in neutral or not np.allclose(neutral[link], t, atol=1e-5, rtol=0):
            raise ValueError(f"{link}: export frames disagree with the {rig.name} profile")
    for name, limits in data.get("joint_limits_degrees", {}).items():
        if not np.allclose(limits, dict((j.name, j.limits) for j in rig.joints)[name]):
            raise ValueError(f"{name}: export limits disagree with the profile")
    for p in data["parts"]:
        if p["name"] in names or p["body"] not in neutral or p["body"] != p["link"]:
            raise ValueError(f"{p['name']}: duplicate part or invalid body")
        names.add(p["name"])
        if p.get("pose_mode", "rigid") != "rigid":
            # slim.electronics sets module-level POSED_WORLD=True for deformable looms;
            # its reference looms/keepouts are skipped, and palm-mounted rigid PCB/band do not deform.
            ok_elec = p["group"] == "electronics" and (
                p["process"] == "reference" or (p["body"] == "palm" and not p.get("meta", {}).get("deformable"))
            )
            if not ok_elec:
                raise ValueError(f"{p['name']}: deformed cover snapshot, export the bare mechanism or a rigid cover")
        if not np.allclose(neutral[p["body"]] @ np.asarray(p["body_from_stl"]), p["world_from_stl"],
                           atol=1e-5, rtol=0):
            raise ValueError(f"{p['name']}: inconsistent transforms")
        if sha256((path.parent / p["stl"]).read_bytes()).hexdigest() != p["stl_sha256"]:
            raise ValueError(f"{p['name']}: incorrect STL checksum")
    data["provisional"] = bool(flawed)
    data["missing_groups"] = missing
    data["path"] = path
    plate_audit = validate_plate_parts(rig, data, allow_archived_pre_c=allow_archived_pre_c)
    data["archived_pre_c"] = bool(plate_audit.get("archived_pre_c", False))
    return data


def _drives(rig, rows):
    """Every axis needs one bought motor whose shares sum to the module mass."""
    joints = {j.name: j for j in rig.joints}
    bought, grams = Counter(), Counter()
    for p in rows:
        j, role = joints[p["meta"]["joint"]], p["meta"]["role"]
        if p["body"] != (j.child if role == "rotor" else j.parent):
            raise ValueError(f"{p['name']}: misplaced {role}")
        bought[j.name] += p["process"] == "buy"
        grams[j.name] += float(p["meta"]["mass_g"])
    if bought != Counter(rig.sk.JOINTS) or any(not np.isclose(grams[j], DRIVE["mass_g"]) for j in joints):
        raise ValueError("Drive counts or mass shares disagree with actuator evidence")


def _export(rig, parts, data):
    import trimesh

    _drives(rig, [p for p in data["parts"] if p["group"] == "drive"])
    by_group, densities, boxed, skipped, guessed = Counter(), {}, [], Counter(), set()
    for p in data["parts"]:
        if p["process"] == "reference" and p["group"] != "drive":
            skipped[p["group"]] += 1
            continue
        volume = float(p["volume_mm3"])
        if "mass_g" in p["meta"]:
            grams = float(p["meta"]["mass_g"])
        else:
            rho, unknown = density(p)
            densities[p["process"] + "/" + p["material"]] = rho
            if unknown:
                # The bare mechanism must name every material. Only a cover may be guessed.
                if p["group"] != data["variant"]:
                    raise ValueError(f"{p['name']}: no density for {p['material']}")
                guessed.add(p["material"])
            grams = volume * 1e-3 * rho
        if not (np.isfinite(grams) and grams > 0 and volume > 0):
            raise ValueError(f"{p['name']}: invalid mass or volume")
        by_group[p["group"]] += grams
        mesh = trimesh.load_mesh(data["path"].parent / p["stl"])
        mesh.apply_transform(np.asarray(p["body_from_stl"]))
        if mesh.is_volume and abs(mesh.volume / volume - 1) < 0.05:
            m = grams * GRAM
            parts[p["body"]].append((m, mesh.center_mass * MM,
                                     mesh.moment_inertia * (m / mesh.volume * MM**2)))
        else:
            boxed.append(p["name"])
            parts[p["body"]].append(_box(grams, mesh.bounds.mean(axis=0), mesh.extents))
    return dict(variant=data["variant"], n_parts=len(data["parts"]),
                group_g={k: round(v, 4) for k, v in by_group.items()}, density_g_cm3=densities,
                density_guessed_from_process=sorted(guessed),
                bounds_only=boxed, skipped_references=dict(skipped),
                manifest_sha256=sha256(data["path"].read_bytes()).hexdigest())


def _motors(rig, parts):
    cfg = rig.sk.CONFIG["interface"]
    m, r, length = DRIVE["mass_g"] * GRAM, cfg["motor_diameter"] * MM / 2, cfg["motor_length"] * MM
    side = m * (3 * r**2 + length**2) / 12
    for j in rig.joints:
        t = rig.stators[j.name]
        parts[j.parent].append((m, t[:3, 3] * MM, t[:3, :3] @ np.diag([m * r**2 / 2, side, side]) @ t[:3, :3].T))


def _fallback(rig, parts, *, palm=True):
    cfg = PARAM["fallback_structure"]
    if palm:
        parts["palm"].append(_box(cfg["palm_g"], cfg["palm_center_mm"], cfg["palm_dimensions_mm"]))
    for i, j in enumerate(rig.joints):
        end = rig.endpoint(j)
        length, (width, depth) = np.linalg.norm(end), cfg["moving_section_mm"]
        r, _ = Rotation.align_vectors([end / length], [[0, 1, 0]])
        parts[j.child].append(_box(cfg["moving_g_by_stage"][i % 4], end / 2, [width, length, depth], r.as_matrix()))


def resolve(rig, data=None):
    """JSON-ready inertia plus provenance. `data` comes from `read_manifest`."""
    parts = {name: [] for name in rig.sk.LINKS}
    if data is None:
        _motors(rig, parts)
        _fallback(rig, parts)
        info = dict(source="assumed structure plus candidate drive barrels", provisional=True)
    else:
        info = _export(rig, parts, data)
        info.update(source="stand-in geometry" if data.get("standin") else "neutral export",
                    provisional=data["provisional"], missing_groups=data["missing_groups"])
        if "palm" in data["missing_groups"]:
            cfg = PARAM["fallback_structure"]
            parts["palm"].append(_box(cfg["palm_g"], cfg["palm_center_mm"], cfg["palm_dimensions_mm"]))
            info["assumed_palm_g"] = cfg["palm_g"]
    links = {b: _combine(items) for b, items in parts.items()}
    info.update(rig=rig.name, geometry_id=rig.geometry_id(), motors_g=20 * DRIVE["mass_g"],
                total_g=round(sum(v["mass"] for v in links.values()) / GRAM, 4))
    return dict(info=info, links=links)


def load_snapshot(rig, path):
    data = json.loads(Path(path).read_text())
    if data["info"]["geometry_id"] != rig.geometry_id() or set(data["links"]) != set(rig.sk.LINKS):
        raise ValueError("Stale link properties. Regenerate them from a fresh neutral manifest")
    return data
