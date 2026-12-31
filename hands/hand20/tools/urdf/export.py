"""Export a portable SI URDF bundle from a strict neutral HAND20 Slim CAD export.

Consumes one validated neutral Slim mechanism export (manifest.json + local STLs),
verifies every part against slim.loads.ledger, computes exact SI mass/COM/inertia
tensors from the actual registered CAD parts, writes exact-mesh visual STLs and
documented convex collision proxy STLs, adds fingertip and wrist witness frames,
and ships companion coupled_limits.json + SHA256SUMS.txt.

Does NOT invent moving wire looms, soft skin volume, or placeholder electronics.
Clearly distinguishes the 355-part structural mechanism model (without electronics)
from a complete mechanism model when real fixed palm electronics are present.
"""

from __future__ import annotations

import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any
from xml.dom import minidom
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from slim import profile as P
from slim.loads import ledger, variants

from .limits import build_coupled_limits_spec

SUPPORTED_VARIANTS = frozenset(("mechanism", "working", "mechanical"))
MECH_GROUPS = frozenset(ledger.GROUPS.values())


def _part_grams(part: dict[str, Any]) -> tuple[float, float | None]:
    """Weigh one rigid part: mechanism parts via ledger.grams, rigid mechanical cover/cups via variants."""
    if part["group"] in MECH_GROUPS:
        return ledger.grams(part)
    rho = variants._skin_density(part["material"])
    return float(part["volume_mm3"]) * rho / 1000.0, rho


def _check_variant_header(manifest: dict[str, Any], allow_partial: bool) -> bool:
    """Validate header for mechanism (412), working (416), or mechanical/Plate (443) neutral exports."""
    variant = manifest.get("variant")
    if variant == "mechanism":
        return ledger.check_header(manifest, partial=allow_partial)
    ledger.need(variant in SUPPORTED_VARIANTS, f"unsupported URDF variant {variant!r}; expected mechanism, working, or mechanical")
    ledger.need(manifest.get("schema") == "hand20.export.v1", "not a HAND20 export manifest")
    ledger.need(manifest.get("profile") == "slim", "not a Slim export")
    ledger.need(
        manifest.get("profile_schema") == P.CONFIG["schema"] and manifest.get("skeleton_sha256") == ledger.skeleton_hash(),
        "stale export, its skeleton differs from slim/architecture/profile.json",
    )
    ledger.need(manifest.get("diagnostic") is False and manifest.get("errors") == [], "diagnostic or failed export")
    ledger.need(manifest.get("units") == "mm", "export must be in mm")
    ledger.need(manifest.get("pose") == "neutral" and not any(manifest["joint_degrees"].values()), "export the neutral pose")
    modules = set(manifest["modules"])
    expected_extra = {"fingertip_cups"} if variant == "working" else {"mechanical"}
    ledger.need(set(ledger.MECHANISM) | expected_extra == modules,
                f"{variant} export modules {sorted(modules)} disagree with expected {sorted(set(ledger.MECHANISM) | expected_extra)}")
    ledger.need({p["group"] for p in manifest["parts"]} == (MECH_GROUPS | {"mechanical"}),
                f"{variant} part groups disagree with expected mechanism + mechanical")
    frames = P.frames()
    ledger.need(
        manifest["world_from_body"].keys() == frames.keys()
        and all(np.allclose(manifest["world_from_body"][k], frames[k], atol=1e-7) for k in frames),
        "link frames differ",
    )
    if "joint_limits_degrees" in manifest:
        limits = {j.name: list(j.limits) for j in P.joints()}
        ledger.need(
            manifest["joint_limits_degrees"].keys() == limits.keys()
            and all(np.allclose(manifest["joint_limits_degrees"][k], limits[k], atol=1e-7) for k in limits),
            "joint limits differ",
        )
    return True


def _build_variant_model(rows: list[dict[str, Any]], hard_tips: dict[str, dict[str, float]], complete: bool) -> ledger.Model:
    """Build a ledger.Model for working (416) or mechanical/Plate (443) rigid exports."""
    inverse = {k: np.linalg.inv(t) for k, t in P.frames().items()}
    points, rotors = {k: [] for k in P.LINKS}, {}
    groups, assumed, skipped, advisories = defaultdict(float), defaultdict(float), [], []
    density_table: dict[str, float] = {}
    massed_parts = 0
    for p in rows:
        meta = p.get("meta") or {}
        if p["process"] == "reference" and p["group"] != "drive":
            skipped.append(p["name"])
            continue
        ledger.need(not meta.get("deformable"), f"{p['name']} is deformable and cannot be weighed as a rigid part")
        ledger.need(not meta.get("keepout"), f"{p['name']} is a keepout and cannot be weighed")
        g, rho = _part_grams(p)
        advisories.extend(ledger.material_advisories(p))
        ledger.need(np.isfinite(g) and g > 0, f"{p['name']} has no positive mass")
        c = (inverse[p["link"]] @ [*p["center_mm"], 1])[:3] / 1000.0
        points[p["link"]].append((g / 1000.0, c))
        groups[p["group"]] += g
        massed_parts += 1
        if rho:
            assumed[p["material"]] += g
            density_table[p["material"]] = rho
        if p["group"] == "drive" and meta["role"] == "rotor":
            rotors[p["link"]] = g / 1000.0, c
    links = {
        k: (sum(m for m, _ in v), sum(m * c for m, c in v) / sum(m for m, _ in v) if v else np.zeros(3))
        for k, v in points.items()
    }
    return ledger.Model(
        links, rotors, dict(groups), dict(assumed), hard_tips, sorted(skipped), complete,
        massed_parts=massed_parts, density_table=density_table, advisories=tuple(dict.fromkeys(advisories)),
    )

SCHEMA = "hand20.slim.urdf.v1"
MM_TO_M = 1e-3
# J1506 published rated torque (N*m), screening reference only — NOT a structural/bearing rating
# or verified actuator control protocol.
NOMINAL_RATED_EFFORT_NM = 0.35
# Placeholder kinematic velocity bound (rad/s) for URDF schema completeness; not calibrated.
NOMINAL_VELOCITY_RAD_S = 2.0 * math.pi
WRIST_MOUNT_M = (0.0, -0.025, 0.0)
PAD_RADIUS_MM = 8.5


def _hex_to_rgba(hex_color: str) -> str:
    h = hex_color.strip().lstrip("#")
    if len(h) != 6:
        return "0.6 0.6 0.6 1.0"
    r = int(h[0:2], 16) / 255.0
    g = int(h[2:4], 16) / 255.0
    b = int(h[4:6], 16) / 255.0
    return f"{r:.4f} {g:.4f} {b:.4f} 1.0"


def _fmt_vec(vals) -> str:
    return " ".join(f"{float(v):.12g}" for v in vals)


def _matrix_to_urdf_rpy(R: np.ndarray) -> np.ndarray:
    """Convert 3x3 rotation matrix to URDF rpy (extrinsic XYZ = Rz(y) @ Ry(p) @ Rx(r))."""
    rpy = Rotation.from_matrix(R).as_euler("xyz", degrees=False)
    R_check = Rotation.from_euler("xyz", rpy, degrees=False).as_matrix()
    err = float(np.max(np.abs(R - R_check)))
    if err > 1e-10:
        raise ValueError(f"URDF RPY round-trip error {err:.3e} exceeds 1e-10")
    return rpy


def _part_mesh_si(folder: Path, part: dict[str, Any]) -> trimesh.Trimesh:
    """Load a verified part STL (mm in link frame) and scale to SI metres."""
    path = folder / part["stl"]
    mesh = trimesh.load(path, force="mesh", process=True)
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise ValueError(f"{part['name']}: failed to load valid triangle mesh from {path}")
    mesh = mesh.copy()
    mesh.apply_scale(MM_TO_M)
    if mesh.volume < 0:
        mesh.invert()
    if not np.isfinite(mesh.volume) or mesh.volume <= 0:
        raise ValueError(f"{part['name']}: non-positive mesh volume {mesh.volume}")
    return mesh


def _part_inertia_about_com(mesh_si: trimesh.Trimesh, mass_kg: float) -> tuple[np.ndarray, np.ndarray]:
    """Return (com_m, I_com_kg_m2) for one part mesh scaled to exact CAD/stated mass."""
    props = mesh_si.mass_properties
    mesh_mass = float(props["mass"])  # density=1 -> volume in m^3
    if not np.isfinite(mesh_mass) or mesh_mass <= 0:
        raise ValueError(f"non-positive mesh mass property: {mesh_mass}")
    scale = mass_kg / mesh_mass
    com = np.asarray(props["center_mass"], dtype=float)
    I_com = np.asarray(props["inertia"], dtype=float) * scale
    I_com = 0.5 * (I_com + I_com.T)
    return com, I_com


def _check_inertia_pd(link_name: str, mass_kg: float, I_com: np.ndarray) -> dict[str, Any]:
    """Verify symmetry, positive definiteness, and triangle inequality of a 3x3 inertia tensor."""
    if not np.isfinite(mass_kg) or mass_kg <= 0:
        raise ValueError(f"{link_name}: invalid mass {mass_kg}")
    if not np.all(np.isfinite(I_com)):
        raise ValueError(f"{link_name}: non-finite inertia tensor")
    asym = float(np.max(np.abs(I_com - I_com.T)))
    if asym > 1e-12:
        raise ValueError(f"{link_name}: inertia asymmetry {asym:.3e}")
    eigvals = np.linalg.eigvalsh(0.5 * (I_com + I_com.T))
    if np.any(eigvals <= 0):
        raise ValueError(f"{link_name}: inertia not positive definite, eigvals={eigvals.tolist()}")
    if eigvals[0] + eigvals[1] <= eigvals[2] * (1.0 - 1e-9):
        raise ValueError(f"{link_name}: inertia violates triangle inequality, eigvals={eigvals.tolist()}")
    return {
        "mass_kg": float(mass_kg),
        "eigenvalues_kg_m2": [float(v) for v in eigvals],
        "positive_definite": True,
        "triangle_inequality_ok": True,
    }


def _parallel_axis(I_com: np.ndarray, mass_kg: float, r: np.ndarray) -> np.ndarray:
    """Shift inertia tensor from part COM to target point using Steiner's theorem (r = c_part - c_target)."""
    return I_com + mass_kg * (float(np.dot(r, r)) * np.eye(3) - np.outer(r, r))


def _build_collision_proxies(
    link_name: str,
    meshes_si: list[trimesh.Trimesh],
    *,
    mode: str = "vhacd",
    max_hulls: int = 8,
) -> tuple[list[trimesh.Trimesh], dict[str, Any]]:
    """Build documented convex collision proxy meshes for one link."""
    combined = trimesh.util.concatenate(meshes_si)
    vis_vol = float(sum(m.volume for m in meshes_si))
    hulls: list[trimesh.Trimesh] = []
    used_method = "convex_hull"

    if mode == "vhacd":
        try:
            import vhacdx

            verts = np.ascontiguousarray(combined.vertices, dtype=np.float64)
            faces = np.ascontiguousarray(combined.faces, dtype=np.uint32)
            raw = vhacdx.compute_vhacd(
                verts,
                faces,
                maxConvexHulls=max_hulls,
                resolution=100000,
                minimumVolumePercentErrorAllowed=1.0,
                maxRecursionDepth=10,
                shrinkWrap=True,
                fillMode="flood",
                maxNumVerticesPerCH=64,
                asyncACD=False,
                minEdgeLength=2,
                findBestPlane=False,
            )
            for hv, hf in raw:
                if len(hf) < 4:
                    continue
                hm = trimesh.Trimesh(vertices=np.asarray(hv, dtype=np.float64), faces=np.asarray(hf, dtype=np.int64), process=True)
                if hm.volume < 0:
                    hm.invert()
                if hm.volume > 1e-12:
                    hulls.append(hm.convex_hull)
            if hulls:
                used_method = f"vhacdx(max_hulls={max_hulls})"
        except Exception:
            hulls = []

    if not hulls:
        ch = combined.convex_hull
        if ch.volume < 0:
            ch.invert()
        hulls = [ch]
        used_method = "single_convex_hull"

    col_vol = float(sum(h.volume for h in hulls))
    stats = {
        "method": used_method,
        "hull_count": len(hulls),
        "collision_triangles": int(sum(len(h.faces) for h in hulls)),
        "visual_triangles": int(len(combined.faces)),
        "visual_volume_m3": vis_vol,
        "collision_volume_m3": col_vol,
        "volume_ratio": float(col_vol / vis_vol) if vis_vol > 0 else None,
    }
    return hulls, stats


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def _classify_omitted_reference(part: dict[str, Any]) -> str:
    """Categorize an unweighed reference/keepout/deformable part for explicit reporting."""
    meta = part.get("meta") or {}
    role = str(meta.get("role", "")).lower()
    if meta.get("deformable") or role == "loom":
        return "deformable_wire_looms_articulated" if part["link"] != "palm" else "deformable_wire_looms_palm"
    if role == "rear tap":
        return "rear_tap_keepouts"
    if meta.get("keepout") or role in ("wrist", "digit"):
        return "connector_keepouts"
    return "other_reference"


def load_validated_manifest(
    manifest_path: str | Path,
    *,
    allow_partial: bool = True,
    live: bool = False,
) -> tuple[dict[str, Any], ledger.Model, dict[str, dict[str, float]], dict[str, list[str]]]:
    """Validate a strict neutral Slim manifest, handling posed-world electronics honestly.

    slim/electronics.py sets POSED_WORLD=True because loose wires deform across joints,
    so every electronics part carries pose_mode='posed_world' in manifest.json.
    This validator enforces:
      - Rigid parts (fingers, thumb, palm, drives): pose_mode == 'rigid'.
      - Fixed palm electronics (e.g. wrist_interposer FR-4 PCB, wrist_loom_band elastomer tie):
        non-reference, link == 'palm', not deformable, not keepout -> included as rigid palm parts.
      - Electrical reference parts (deformable wire looms, rear tap keepouts, connector keepouts):
        explicitly omitted from URDF mass, inertia, visual, and collision geometry (never faked).
      - Any non-reference posed_world or deformable part on a moving link is REJECTED.
    """
    manifest_path = Path(manifest_path).resolve()
    src_dir = manifest_path.parent
    manifest = json.loads(manifest_path.read_text())
    variant = manifest.get("variant")
    complete = _check_variant_header(manifest, allow_partial)
    rows = manifest["parts"]
    parts_by_name = {p["name"]: p for p in rows}
    ledger.need(len(parts_by_name) == len(rows), "duplicate part names in manifest")

    omitted_by_category: dict[str, list[str]] = defaultdict(list)
    frames = P.frames()
    has_ledger_check_part = hasattr(ledger, "check_part")
    for p in rows:
        if has_ledger_check_part and p["group"] in MECH_GROUPS:
            ledger.check_part(p, frames)
        else:
            ledger.need(p["builder"].startswith(("slim.", "tools.")), f"{p['name']} comes from {p['builder']}")
            ledger.need(p["link"] in P.LINKS, f"{p['name']} rides on unknown link {p['link']!r}")
            if "body" in p:
                ledger.need(p["body"] == p["link"], f"{p['name']} body differs from link")
            if "body_from_stl" in p and "world_from_stl" in p:
                lhs = frames[p["link"]] @ np.asarray(p["body_from_stl"])
                ledger.need(np.allclose(lhs, p["world_from_stl"], atol=1e-5, rtol=0),
                            f"{p['name']} has inconsistent STL transforms")
        meta = p.get("meta") or {}
        is_ref = p["process"] == "reference" and p["group"] != "drive"
        if is_ref:
            omitted_by_category[_classify_omitted_reference(p)].append(p["name"])
            continue
        if p["pose_mode"] == "rigid":
            ledger.need(not meta.get("deformable", False), f"{p['name']} is marked deformable")
            continue
        # Allow posed_world ONLY for non-deformable, non-keepout fixed palm electronics
        fixed_palm_electronics = (
            p["pose_mode"] == "posed_world"
            and p["group"] == "electronics"
            and p["link"] == "palm"
            and not meta.get("deformable", False)
            and not meta.get("keepout", False)
        )
        ledger.need(
            fixed_palm_electronics,
            f"{p['name']} has unsupported pose_mode={p['pose_mode']!r} on link {p['link']!r} "
            "(refusing deformable or non-palm posed_world geometry)",
        )

    ledger.check_stations(parts_by_name, manifest["modules"])
    hard_tips = ledger.check_files(src_dir, rows)
    if live:
        ledger.need(variant == "mechanism", "--live CAD rebuild check is supported for bare mechanism only")
        ledger.check_live(manifest)
    ledger_model = (
        ledger.build(rows, hard_tips, complete)
        if variant == "mechanism"
        else _build_variant_model(rows, hard_tips, complete)
    )
    omitted_sorted = {k: sorted(v) for k, v in sorted(omitted_by_category.items())}
    return manifest, ledger_model, hard_tips, omitted_sorted


def _write_readme(
    out_dir: Path,
    urdf_name: str,
    model_manifest: dict[str, Any],
) -> None:
    scope = model_manifest["scope"]
    mass_g = model_manifest["total_mass_kg"] * 1000.0
    n_parts = model_manifest["weighed_part_count"]
    n_src = model_manifest["source_part_count"]
    n_omit = len(model_manifest["skipped_reference_parts"])
    omitted_cats = model_manifest.get("omitted_reference_by_category", {})
    has_elec = model_manifest["has_electronics"]
    if has_elec:
        omit_summary = ", ".join(f"{k}: {len(v)}" for k, v in omitted_cats.items()) or "none"
        elec_note = (
            f"Complete mechanism export ({n_src} CAD parts -> {n_parts} weighed rigid/fixed parts + "
            f"{n_omit} explicitly omitted electrical reference parts). Includes real fixed palm electronics "
            f"(e.g. `wrist_interposer` FR-4 PCB, `wrist_loom_band` elastomer tie). "
            f"Omitted electrical reference/keepout/deformable parts ({omit_summary}) are NEVER faked as fixed mass or rigid visuals."
        )
    else:
        elec_note = (
            "355-part structural bare mechanism ONLY (WITHOUT electronics, wiring looms, or soft skin volume). "
            "No placeholder electronics mass or geometry was invented. Re-running the exporter on a complete "
            "Slim export that includes the `electronics` module will automatically incorporate real fixed palm electronics."
        )
    text = f"""# HAND20 Slim URDF Export (`{urdf_name}`)

## Scope & Honest Limitations
- **Model scope:** `{scope}` ({n_parts} weighed CAD parts out of {n_src} source parts, total mass **{mass_g:.3f} g**).
- **Electronics & reference omissions:** {elec_note}
- **No invented geometry:** No faked fixed mass/visuals for articulated wiring, no soft silicone skin volume, and no fabricated electronics.
- **Not a grip or actuator claim:** This URDF is a kinematic, inertial, and static-load reference model only.
  It does **not** claim working grips, grasp stability, contact friction fidelity, bearing/structural ratings,
  or a verified actuator control protocol. Joint `effort="0.35"` N·m reflects the published J1506 rated torque
  as a screening reference only.

## Coordinate Conventions & Topology
- **Units:** SI throughout (metres, radians, kilograms, N·m). Source CAD is mm/degrees (`slim/architecture/profile.json`, schema `{model_manifest['profile_schema']}`).
- **Root link:** `palm` (right hand).
- **DOF:** 20 independent revolute joints (`5 digits x 4 joints`) matching `slim/profile.py` exact names, origins, signs, and limits:
  - Fingers (`index`, `middle`, `ring`, `little`): `<digit>_spread` (axis `0 0 -1`), `<digit>_mcp`, `<digit>_pip`, `<digit>_dip` (axis `-1 0 0`).
  - Thumb: `thumb_opposition` (axis `0 0 -1`), `thumb_cmc`, `thumb_mcp`, `thumb_ip` (axis `-1 0 0`).
- **Witness frames (fixed joints, zero mass):**
  - `wrist_mount` on `palm` at `(0, -0.025, 0)` m.
  - `<digit>_tip_skin` (finished nominal skin tip landmark matching `slim.profile.tips(q)`).
  - `<digit>_tip_hard_end` (measured hard core tip end from STL bounds).
  - `<digit>_tip_pad_skin` (palmar soft pad contact crest matching `slim.loads.statics`).

## Visual vs Collision Geometry
- **Visuals (`meshes/visual/*.stl`):** Exact CAD neutral STL meshes of weighed parts only, converted from mm to metres and grouped by `(link, CAD color)` with zero decimation.
- **Collisions (`meshes/collision/*.stl`):** Documented convex decomposition approximations (`vhacdx` convex hulls, max {model_manifest['collision_options']['max_hulls']} hulls per link) to preserve concave pockets (palm arch, spread yokes) while remaining strictly convex for MuJoCo, Pinocchio/coal, and PyBullet. See `model_manifest.json` for exact per-link hull counts and visual-vs-collision volume ratios.

## Coupled Limits (Cannot Be Expressed in Plain URDF)
Plain URDF only enforces independent per-joint box bounds. HAND20 Slim has coupled clearances (little-finger PIP derating vs MCP, neighbouring finger strip separation, self-curl clearance against spread drive, and 190-pair drive box clearances).
Always validate poses using `coupled_limits.json` and `tools.urdf.limits.validate_pose` (or `slim.profile.motion_warnings`).

## Reopening & Verification Outside Dev Tree
All mesh paths are portable relative paths (`meshes/visual/...`, `meshes/collision/...`).
To verify checksums:
```bash
sha256sum -c SHA256SUMS.txt
```
"""
    (out_dir / "README.md").write_text(text)


def export_urdf(
    manifest_path: str | Path,
    out_dir: str | Path,
    *,
    allow_partial: bool = True,
    live: bool = False,
    collision_mode: str = "vhacd",
    max_hulls: int = 8,
    urdf_name: str = "hand20_slim.urdf",
) -> dict[str, Any]:
    """Build a complete portable URDF package from a strict neutral Slim export manifest."""
    manifest_path = Path(manifest_path).resolve()
    src_dir = manifest_path.parent
    out_dir = Path(out_dir).resolve()

    # 1. Strict verification of source neutral Slim CAD export
    manifest, ledger_model, hard_tips, omitted_by_category = load_validated_manifest(
        manifest_path, allow_partial=allow_partial, live=live
    )
    rows = manifest["parts"]

    has_electronics = "electronics" in manifest["modules"]
    variant = manifest.get("variant", "mechanism")
    if variant == "working":
        scope = "working_hand_416_with_fingertip_cups"
    elif variant == "mechanical":
        scope = "plate_hand_443_with_rigid_cover"
    else:
        scope = (
            "complete_mechanism_with_electronics"
            if has_electronics
            else "structural_mechanism_without_electronics"
        )

    # Prepare output directories
    vis_dir = out_dir / "meshes" / "visual"
    col_dir = out_dir / "meshes" / "collision"
    vis_dir.mkdir(parents=True, exist_ok=True)
    col_dir.mkdir(parents=True, exist_ok=True)

    # 2. Aggregate per-link meshes, masses, COMs, and exact SI inertia tensors
    neutral_frames = P.frames("neutral")
    neutral_inv = {k: np.linalg.inv(T) for k, T in neutral_frames.items()}

    link_parts: dict[str, list[dict[str, Any]]] = defaultdict(list)
    skipped_reference: list[str] = []
    for p in rows:
        if p["process"] == "reference" and p["group"] != "drive":
            skipped_reference.append(p["name"])
            continue
        link_parts[p["link"]].append(p)

    link_inertials: dict[str, dict[str, Any]] = {}
    link_visuals: dict[str, list[dict[str, str]]] = {}
    link_collisions: dict[str, list[str]] = {}
    link_col_stats: dict[str, dict[str, Any]] = {}
    color_palette: dict[str, str] = {}
    mesh_com_tol_mm = float(getattr(ledger, "MESH_COM_MM", ledger.STATION_MM))
    mesh_com_drifts_mm: dict[str, float] = {}
    max_mesh_com_drift_mm = 0.0

    for link in P.LINKS:
        plist = link_parts.get(link, [])
        if not plist:
            raise ValueError(f"Link {link!r} has zero weighed parts")

        part_records = []
        meshes_si_all: list[trimesh.Trimesh] = []
        by_color: dict[str, list[trimesh.Trimesh]] = defaultdict(list)

        for p in plist:
            g, _rho = _part_grams(p)
            mass_kg = g / 1000.0
            mesh_si = _part_mesh_si(src_dir, p)
            mesh_com_m, I_part_com = _part_inertia_about_com(mesh_si, mass_kg)
            cad_com_m = (neutral_inv[link] @ [*p["center_mm"], 1.0])[:3] * MM_TO_M
            # Verify mesh COM agrees with CAD center_mm within ledger.MESH_COM_MM
            # (drive/screw stations remain strictly bounded by ledger.STATION_MM = 0.05 mm).
            com_diff_mm = float(np.linalg.norm(mesh_com_m - cad_com_m) * 1000.0)
            if com_diff_mm > mesh_com_tol_mm:
                raise ValueError(
                    f"{p['name']}: mesh COM differs from CAD COM by {com_diff_mm:.4f} mm "
                    f"(limit {mesh_com_tol_mm:.2f} mm)"
                )
            max_mesh_com_drift_mm = max(max_mesh_com_drift_mm, com_diff_mm)
            if com_diff_mm > ledger.STATION_MM:
                mesh_com_drifts_mm[p["name"]] = round(com_diff_mm, 6)
            # Use exact CAD center_mm for COM (matches ledger.py identically) and part inertia about its COM
            part_records.append((mass_kg, cad_com_m, I_part_com))
            meshes_si_all.append(mesh_si)
            col_hex = p.get("color", "#808080").upper()
            by_color[col_hex].append(mesh_si)

        total_mass = sum(m for m, _, _ in part_records)
        link_com = sum(m * c for m, c, _ in part_records) / total_mass
        # Cross-check against slim.loads.ledger exact link mass & COM
        ref_mass, ref_com = ledger_model.links[link]
        if not np.isclose(total_mass, ref_mass, rtol=1e-12, atol=1e-12):
            raise ValueError(f"{link}: mass mismatch vs ledger ({total_mass} vs {ref_mass})")
        if float(np.linalg.norm(link_com - ref_com)) > 1e-9:
            raise ValueError(f"{link}: COM mismatch vs ledger ({link_com} vs {ref_com})")

        I_link = np.zeros((3, 3), dtype=float)
        for m_i, c_i, I_i in part_records:
            I_link += _parallel_axis(I_i, m_i, c_i - link_com)
        I_link = 0.5 * (I_link + I_link.T)
        pd_info = _check_inertia_pd(link, total_mass, I_link)

        link_inertials[link] = {
            "mass_kg": float(total_mass),
            "com_m": [float(v) for v in link_com],
            "inertia_kg_m2": {
                "ixx": float(I_link[0, 0]),
                "ixy": float(I_link[0, 1]),
                "ixz": float(I_link[0, 2]),
                "iyy": float(I_link[1, 1]),
                "iyz": float(I_link[1, 2]),
                "izz": float(I_link[2, 2]),
            },
            "part_count": len(plist),
            **pd_info,
        }

        # Write exact-mesh visual STLs grouped by CAD color
        vis_entries = []
        for col_hex in sorted(by_color):
            tag = col_hex.lstrip("#").lower()
            mat_name = f"mat_{tag}"
            color_palette[mat_name] = _hex_to_rgba(col_hex)
            rel_vis = f"meshes/visual/{link}__{tag}.stl"
            merged = trimesh.util.concatenate(by_color[col_hex])
            merged.export(out_dir / rel_vis, file_type="stl")
            vis_entries.append({"filename": rel_vis, "material": mat_name, "color": col_hex})
        link_visuals[link] = vis_entries

        # Write documented convex collision proxy STLs
        hulls, cstats = _build_collision_proxies(
            link, meshes_si_all, mode=collision_mode, max_hulls=max_hulls
        )
        col_files = []
        for idx, hull in enumerate(hulls):
            rel_col = f"meshes/collision/{link}_col_{idx:02d}.stl"
            hull.export(out_dir / rel_col, file_type="stl")
            col_files.append(rel_col)
        link_collisions[link] = col_files
        link_col_stats[link] = cstats

    # 3. Build URDF XML tree
    robot = ET.Element("robot", {"name": "hand20_slim"})
    robot.append(
        ET.Comment(
            f" HAND20 Slim URDF ({scope}, {sum(len(v) for v in link_parts.values())} weighed CAD parts, "
            f"schema {P.CONFIG['schema']}, skeleton_sha256={ledger.skeleton_hash()}). "
            "SI units (m, rad, kg, N*m). Kinematic/inertial model only; not a grip or actuator protocol claim. "
        )
    )
    # MuJoCo compiler hint: preserve fixed witness links & relative mesh directories
    mj = ET.SubElement(robot, "mujoco")
    ET.SubElement(
        mj,
        "compiler",
        {"fusestatic": "false", "strippath": "false", "discardvisual": "false"},
    )

    for mat_name in sorted(color_palette):
        mat_el = ET.SubElement(robot, "material", {"name": mat_name})
        ET.SubElement(mat_el, "color", {"rgba": color_palette[mat_name]})

    # Links
    for link in P.LINKS:
        link_el = ET.SubElement(robot, "link", {"name": link})
        info = link_inertials[link]
        inert_el = ET.SubElement(link_el, "inertial")
        ET.SubElement(inert_el, "origin", {"xyz": _fmt_vec(info["com_m"]), "rpy": "0 0 0"})
        ET.SubElement(inert_el, "mass", {"value": f"{info['mass_kg']:.12g}"})
        I_d = info["inertia_kg_m2"]
        ET.SubElement(
            inert_el,
            "inertia",
            {k: f"{v:.12g}" for k, v in I_d.items()},
        )
        for vis in link_visuals[link]:
            v_el = ET.SubElement(link_el, "visual")
            ET.SubElement(v_el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            g_el = ET.SubElement(v_el, "geometry")
            ET.SubElement(g_el, "mesh", {"filename": vis["filename"]})
            ET.SubElement(v_el, "material", {"name": vis["material"]})
        for col_rel in link_collisions[link]:
            c_el = ET.SubElement(link_el, "collision")
            ET.SubElement(c_el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            g_el = ET.SubElement(c_el, "geometry")
            ET.SubElement(g_el, "mesh", {"filename": col_rel})

    # 20 Revolute joints
    joint_records: list[dict[str, Any]] = []
    for j in P.joints():
        xyz_m = j.origin[:3, 3] * MM_TO_M
        rpy_rad = _matrix_to_urdf_rpy(j.origin[:3, :3])
        lo_rad, hi_rad = math.radians(j.limits[0]), math.radians(j.limits[1])
        # Drive sign: dot(world_joint_axis, world_drive_output_x) at neutral
        F_j = neutral_frames[j.name]
        axis_world = F_j[:3, :3] @ np.asarray(j.axis, dtype=float)
        drive_x_world = P.drive_frame(j.name, "neutral")[:3, 0]
        drive_sign = int(np.sign(float(np.dot(axis_world, drive_x_world))))
        if abs(float(np.dot(axis_world, drive_x_world))) < 1.0 - 1e-9:
            raise ValueError(f"{j.name}: joint axis is not collinear with drive output X")

        j_el = ET.SubElement(robot, "joint", {"name": j.name, "type": "revolute"})
        ET.SubElement(j_el, "parent", {"link": j.parent})
        ET.SubElement(j_el, "child", {"link": j.child})
        ET.SubElement(j_el, "origin", {"xyz": _fmt_vec(xyz_m), "rpy": _fmt_vec(rpy_rad)})
        ET.SubElement(j_el, "axis", {"xyz": _fmt_vec(j.axis)})
        ET.SubElement(
            j_el,
            "limit",
            {
                "lower": f"{lo_rad:.12g}",
                "upper": f"{hi_rad:.12g}",
                "effort": f"{NOMINAL_RATED_EFFORT_NM:.6g}",
                "velocity": f"{NOMINAL_VELOCITY_RAD_S:.12g}",
            },
        )
        ET.SubElement(j_el, "dynamics", {"damping": "0.0", "friction": "0.0"})

        joint_records.append(
            {
                "name": j.name,
                "digit": j.digit,
                "parent": j.parent,
                "child": j.child,
                "origin_xyz_m": [float(v) for v in xyz_m],
                "origin_rpy_rad": [float(v) for v in rpy_rad],
                "axis": [float(v) for v in j.axis],
                "limits_deg": list(j.limits),
                "limits_rad": [lo_rad, hi_rad],
                "drive_sign": drive_sign,
            }
        )

    # Witness frames (fixed joints, zero mass)
    soft_mm = float(P.CONFIG["interface"]["tip_allowance"])
    witness_frames: list[dict[str, Any]] = [
        {
            "name": "wrist_mount",
            "parent": "palm",
            "xyz_m": list(WRIST_MOUNT_M),
            "description": "Nominal arm-mount interface face (Y = -25 mm in palm frame)",
        }
    ]
    for digit in P.DIGITS:
        distal = "thumb_ip" if digit == "thumb" else f"{digit}_dip"
        skin_len_mm = float(P.lengths(digit)[2])
        hard_end_mm = float(hard_tips[digit]["end"])
        palmar_mm = float(hard_tips[digit]["palmar"])
        witness_frames.extend(
            [
                {
                    "name": f"{digit}_tip_skin",
                    "parent": distal,
                    "xyz_m": [0.0, skin_len_mm * MM_TO_M, 0.0],
                    "description": f"Nominal finished skin tip landmark (matches slim.profile.tips()['{digit}'])",
                },
                {
                    "name": f"{digit}_tip_hard_end",
                    "parent": distal,
                    "xyz_m": [0.0, hard_end_mm * MM_TO_M, 0.0],
                    "description": "Measured hard tip core end from neutral STL bounds",
                },
                {
                    "name": f"{digit}_tip_pad_skin",
                    "parent": distal,
                    "xyz_m": [
                        0.0,
                        (skin_len_mm - PAD_RADIUS_MM) * MM_TO_M,
                        (palmar_mm - soft_mm) * MM_TO_M,
                    ],
                    "description": "Nominal palmar soft pad crest (matches slim.loads.statics pad contact)",
                },
            ]
        )

    for wf in witness_frames:
        ET.SubElement(robot, "link", {"name": wf["name"]})
        j_el = ET.SubElement(robot, "joint", {"name": f"{wf['name']}_fixed", "type": "fixed"})
        ET.SubElement(j_el, "parent", {"link": wf["parent"]})
        ET.SubElement(j_el, "child", {"link": wf["name"]})
        ET.SubElement(j_el, "origin", {"xyz": _fmt_vec(wf["xyz_m"]), "rpy": "0 0 0"})

    # Pretty-print XML
    xml_raw = ET.tostring(robot, encoding="utf-8")
    xml_pretty = minidom.parseString(xml_raw).toprettyxml(indent="  ", encoding="utf-8")
    urdf_path = out_dir / urdf_name
    urdf_path.write_bytes(xml_pretty)

    # 4. Write coupled_limits.json
    coupled = build_coupled_limits_spec()
    (out_dir / "coupled_limits.json").write_text(json.dumps(coupled, indent=2, sort_keys=True) + "\n")

    # 5. Write model_manifest.json
    total_mass_kg = float(sum(v["mass_kg"] for v in link_inertials.values()))
    model_manifest = {
        "schema": SCHEMA,
        "urdf_file": urdf_name,
        "scope": scope,
        "has_electronics": has_electronics,
        "source_manifest_sha256": _sha256_file(manifest_path),
        "source_modules": list(manifest["modules"]),
        "profile_schema": P.CONFIG["schema"],
        "skeleton_sha256": ledger.skeleton_hash(),
        "live_cad_checked": live,
        "dof": len(joint_records),
        "link_count": len(P.LINKS),
        "witness_frame_count": len(witness_frames),
        "source_part_count": len(rows),
        "weighed_part_count": int(sum(v["part_count"] for v in link_inertials.values())),
        "included_fixed_electronics_parts": sorted(
            p["name"] for p in link_parts.get("palm", []) if p["group"] == "electronics"
        ),
        "omitted_reference_count": len(skipped_reference),
        "omitted_reference_by_category": omitted_by_category,
        "skipped_reference_parts": sorted(skipped_reference),
        "total_mass_kg": total_mass_kg,
        "mass_g_by_group": ledger_model.groups,
        "mass_g_from_assumed_density": ledger_model.densities,
        "mesh_vs_cad_com_check": {
            "tolerance_mm": mesh_com_tol_mm,
            "station_tolerance_mm": float(ledger.STATION_MM),
            "max_drift_mm": round(max_mesh_com_drift_mm, 6),
            "parts_over_station_mm": mesh_com_drifts_mm,
        },
        "collision_options": {"mode": collision_mode, "max_hulls": max_hulls},
        "joints": joint_records,
        "links": link_inertials,
        "collision_stats": link_col_stats,
        "witness_frames": witness_frames,
        "assumptions": [
            "SI units (m, rad, kg, N*m); source CAD mm/degrees converted cleanly.",
            "Visual meshes are exact neutral CAD STLs grouped by link and CAD color (no decimation).",
            "Collision meshes are convex decomposition proxies (vhacdx) — documented approximation, not exact B-rep.",
            "Masses follow slim.loads.ledger: 26 g published per J1506 drive (stator+rotor+contacts), handbook densities for solid structural parts.",
            "No moving wire looms, no soft skin volume, and no invented electronics.",
            "Joint effort=0.35 N*m is the published J1506 rated torque (screening reference only); velocity=2*pi rad/s is an uncalibrated placeholder.",
            "Plain URDF cannot represent Slim coupled clearances; enforce coupled_limits.json via tools.urdf.limits.validate_pose.",
            "Not a working grip claim, grasp stability proof, structural/bearing rating, or actuator protocol.",
        ],
    }
    (out_dir / "model_manifest.json").write_text(
        json.dumps(model_manifest, indent=2, sort_keys=True) + "\n"
    )

    # 6. Write README.md and SHA256SUMS.txt
    _write_readme(out_dir, urdf_name, model_manifest)
    checksum_lines = []
    for p in sorted(out_dir.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            rel = p.relative_to(out_dir).as_posix()
            checksum_lines.append(f"{_sha256_file(p)}  {rel}")
    (out_dir / "SHA256SUMS.txt").write_text("\n".join(checksum_lines) + "\n")

    return model_manifest
