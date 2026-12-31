"""Turn strict HAND20 exports into native FreeCAD files, and check them.

    <freecad python> hand20_freecad.py build hand20.FCStd EXPORT [SKIN_EXPORT ...] --revision NAME
    <freecad python> hand20_freecad.py build hand20-pose.FCStd EXPORT --revision NAME --mode pose [--profile-json profile.json]
    <freecad python> hand20_freecad.py check hand20.FCStd EXPORT [SKIN_EXPORT ...] [--report r.json]
    <freecad python> hand20_freecad.py build plate.FCStd BARE PLATE --plate-static --revision NAME
    <freecad python> hand20_freecad.py check plate.FCStd BARE PLATE --plate-static [--report r.json]

EXPORT is the directory written by `build.py --variant all`, or one mechanism
export followed by skin exports. Run it with the Python inside FreeCAD, see
README.md. No display, network or extra package is needed. Units are mm.

Two build modes are supported:
  --mode static (default): exact flat-link App::Part tree placed at each body's
      world_from_body datum origin. Preserves the verified neutral/posed build.
  --mode pose: natively parametric 20-DOF serial-chain articulated hand driven
      by a standard FreeCAD App::VarSet (JointPose), a live PoseControl
      Spreadsheet::Sheet (bounds & coupled-rule flags + optional presets), and
      native nested App::Part Placement expressions. Zero embedded Python
      macros or scripts. Requires a neutral mechanism export.

The result holds derived B-rep solids. The parametric geometry source is the
Python/CadQuery project.
"""

import argparse
import hashlib
import importlib
import json
import math
import os
import re
import shutil
import sys
import tempfile
import time
import traceback
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

CLEANUP = []
SCHEMA = "hand20.export.v1"
ALLOWLIST_SCHEMA = "hand20.slim.motion_allowlist.v1"
INVENTORY_SCHEMA = "hand20.slim.motion_inventory.v1"
WORKING_ALLOWLIST_SCHEMA = "hand20.working_hand.motion_allowlist.v1"
WORKING_INVENTORY_SCHEMA = "hand20.working_hand.motion_inventory.v1"
BASE_VARIANTS = ("mechanism", "working")
WORKING_PROOF_SCHEMA = "hand20.working_hand.v2"
WORKING_PARTS_COUNT = 416
HEX64 = re.compile(r"^[0-9a-f]{64}$")
DIGITS = ("index", "middle", "ring", "little", "thumb")
FINGERS = ("index", "middle", "ring", "little")
WORKING_CUPS = {f"plate_{f}_dip_cup": f"{f}_dip" for f in FINGERS}
LOCAL = re.compile(rb"/(home|Users|tmp|mnt|private|root)/|[A-Z]:\\")  # keep machine paths out
FIT_MM = 1e-4           # largest allowed point error when reusing a shared part
DATUM_POS_MM = 1e-5     # largest allowed datum origin translation error
DATUM_ROT_RAD = 1e-5    # largest allowed datum origin rotation error
FK_POS_MM = 1e-5        # largest allowed serial-chain FK translation error
FK_ROT_RAD = 1e-5       # largest allowed serial-chain FK rotation error
VOLUME_REL, VOLUME_ABS, CENTRE_MM, BOUNDS_MM = 1e-4, 0.01, 0.01, 0.05
MESH_VOLUME_REL = 1e-3  # used when FreeCAD's quick integral is too coarse for a spline part

# Canonical topological serial-chain joint definitions (identical for Slim and Baseline).
# Each tuple: (joint_name, digit, parent_body, local_axis_xyz)
JOINT_CHAIN = tuple(
    item
    for digit, suffixes in (
        ("index", ("spread", "mcp", "pip", "dip")),
        ("middle", ("spread", "mcp", "pip", "dip")),
        ("ring", ("spread", "mcp", "pip", "dip")),
        ("little", ("spread", "mcp", "pip", "dip")),
        ("thumb", ("opposition", "cmc", "mcp", "ip")),
    )
    for item in (
        (f"{digit}_{suffixes[0]}", digit, "palm", (0.0, 0.0, -1.0)),
        (f"{digit}_{suffixes[1]}", digit, f"{digit}_{suffixes[0]}", (-1.0, 0.0, 0.0)),
        (f"{digit}_{suffixes[2]}", digit, f"{digit}_{suffixes[1]}", (-1.0, 0.0, 0.0)),
        (f"{digit}_{suffixes[3]}", digit, f"{digit}_{suffixes[2]}", (-1.0, 0.0, 0.0)),
    )
)
JOINT_BY_NAME = {j[0]: j for j in JOINT_CHAIN}

README_STATIC = """HAND20 {revision}: DERIVED CAD, NOT THE DESIGN SOURCE

These are finished solids imported from a strict STEP export. They have exact
faces to measure, section, move or export, but no sketches or feature history.
To change a dimension, edit the Python/CadQuery project, export again and
rebuild this file. Edits made here do not flow back.

Mode: static (exact export snapshot).
Variant: {variant}. Pose: {pose}. Profile: {profile}. Units: mm. {count} parts
({real_count} real, {wiring_count} wiring, {ref_count} reference{skin_summary}),
{solids} solids.

Mechanism  Real physical parts only (machined, printed, cast, purchased).
           Palm, then each digit, then each rigid Link subassembly. Each Link
           App::Part is placed at its joint/body datum origin from the manifest:
           toggle its Origin visible to measure from the joint axes/planes, or
           right-click the Link -> Transform to move the subassembly around its
           datum.
Wiring     Deformable wire looms grouped by digit. Select Wiring and press
           Space to show or hide all wiring harnesses at once.
Reference  Non-physical keepouts (rear taps, connector keepouts) and drive
           sub-envelopes (rotors, contacts). Toggle Reference or its subfolders
           with Space to inspect bare hardware or clearance envelopes.
Skin: ...  Alternative covers for the same mechanism (when included). Show one
           at a time. Select a folder and press Space to show or hide it.
Shared part definitions
           One master solid for each repeated part. Copies are App::Link
           instances. Keep this folder; deleting a master removes its copies.

Select any part and read the HAND20 section of its Data tab for material,
process, category, moving link and SKU. Select any Link folder for its BodyName,
JointAngleDeg and JointLimitsDeg. Materials are labels, not simulation cards.
A clean import does not certify clearance, strength, fit or motor data.

Sources:
{sources}
"""

README_POSE = """HAND20 {revision}: ARTICULATED SERIAL-CHAIN CAD (DERIVED SOLIDS)

These are finished B-rep solids imported from a strict neutral STEP export and
assembled into a true 20-DOF nested serial-chain hierarchy using standard
FreeCAD App::VarSet parameters and native Placement expressions (no embedded
Python macros or scripts). Solid geometry itself has no sketches or feature
history; the parametric geometry source is the Python/CadQuery project.

Mode: pose (natively parametric 20-DOF serial-chain articulation).
Variant: {variant}. Base export pose: {pose}. Profile: {profile}. Units: mm.
{count} parts ({real_count} real, {wiring_count} wiring, {ref_count} reference{skin_summary}),
{solids} solids.

HOW TO POSE THE HAND
1. Select `JointPose` (App::VarSet) in the Model tree and edit any of the 20
   joint angles in degrees (grouped by Index, Middle, Ring, Little, Thumb).
   Changing a proximal joint (e.g. index_mcp or thumb_opposition) automatically
   carries all distal links (PIP, DIP / CMC, MCP, IP) in exact serial-chain FK.
2. Open `PoseControl` (Spreadsheet) to inspect live angles, per-axis limits
   [Min_deg, Max_deg], live axis-bounds flags (OK / UNDER_MIN / OVER_MAX),
   coupled thumb CMC guard status, and (when provided) checked preset angles.

IMPORTANT SAFETY, GUARD AUTHORITY & DEFORMATION NOTES
* KINEMATIC PREVIEW (MANUAL / UNVERIFIED): All 20 axes in `JointPose` remain
  freely editable for manual kinematic preview. Any manual pose or unswept
  transition is EXPLICITLY UNVERIFIED and NOT collision-checked.
* STAGED PATHS & FAIL-CLOSED AUTHORITY (`StagedPaths` when included):
  - `SAMPLE_CHECKED_CLEAR` is shown ONLY when the project's own
    `slim.architecture.motion_guard` accepted the stored audit at authoring
    (same CAD, wire and pose sources, same method) and returned that exact
    route, AND the exported part inventory matched the audited one (still
    nominal geometry only; never a motor approval).
  - `BLOCKED_GUARD_UNAVAILABLE` means `motion_guard` could not be asked at
    authoring, so no stored result is shown.
  - `BLOCKED_BELOW_<target>MM_TARGET` / `BLOCKED_<CAUSE>` flags any audited
    route refused by `motion_guard` (e.g. sampled rigid gap below target).
  - `STALE_OR_UNCHECKED` is used fail-closed whenever allowlist/inventory data
    is absent, stale, or does not match the exact exported geometry inventory.
* `Wiring` (static neutral 4-wire looms), `Reference` (static neutral keepouts
  and drive envelopes), and `Skin: ...` (when present) are HIDDEN BY DEFAULT
  because static neutral solids do NOT deform when joints articulate. Show them
  only when all 20 angles in `JointPose` are reset to 0 deg (neutral).
* `Shared part definitions` holds one centered master solid per repeated part
  (fasteners, motors, contacts, keepouts). Keep this folder.

Sources:
{sources}
"""


# --- FreeCAD start-up -------------------------------------------------------
def freecad():
    """Start FreeCAD with view data (colours) but no window, using throwaway settings."""
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    os.environ["FREECAD_USER_HOME"] = settings = tempfile.mkdtemp(prefix="hand20-freecad-")
    CLEANUP.append(settings)
    bundled = Path(sys.executable).resolve().parent.parent / "lib"
    sys.path.append(os.environ.get("PATH_TO_FREECAD_LIBDIR", str(bundled)))
    import FreeCAD
    import FreeCADGui

    FreeCADGui.showMainWindow()
    # A thumbnail needs a graphics context.
    FreeCAD.ParamGet("User parameter:BaseApp/Preferences/Document").SetBool("SaveThumbnail", False)
    return FreeCAD, FreeCADGui


def _load_working_hand_module():
    """Return tools.working_hand.core from this project if available, else None."""
    root = Path(__file__).resolve().parents[2]
    if str(root) not in sys.path:
        sys.path.append(str(root))
    try:
        mod = importlib.import_module("tools.working_hand.core")
    except Exception:
        return None
    if root not in Path(mod.__file__).resolve().parents:
        return None
    return mod


def _check_stl_path(path: Path, row: dict, verify_hash: bool = False) -> str:
    """Validate safe relative STL/reference path (stl/<name>.stl or reference/<name>.stl)."""
    stl_raw = row.get("stl") or ""
    if not stl_raw:
        return ""
    stl_norm = Path(stl_raw).as_posix()
    expected = (f"stl/{row['name']}.stl", f"reference/{row['name']}.stl")
    if stl_norm not in expected or stl_norm.startswith("/") or ".." in Path(stl_raw).parts:
        raise SystemExit(f"{path}: {row['name']}: unsafe or unexpected STL path {stl_raw!r}")
    if verify_hash:
        stl_file = path / stl_norm
        if not stl_file.is_file():
            raise SystemExit(f"{path}: {row['name']}: missing mesh file {stl_norm}")
        if row.get("stl_sha256") and hashlib.sha256(stl_file.read_bytes()).hexdigest() != row["stl_sha256"]:
            raise SystemExit(f"{path}: {row['name']}: mesh file {stl_norm} differs from manifest stl_sha256")
    return stl_norm


def _verify_working_provenance(path: Path, manifest_raw: bytes, m: dict, interim: bool = False) -> dict:
    """Fail-closed provenance check for a 416-part tools.working_hand export."""
    wh_mod = _load_working_hand_module()
    want_schema = getattr(wh_mod, "PROOF_SCHEMA", WORKING_PROOF_SCHEMA)
    want_variant = getattr(wh_mod, "VARIANT", "working")
    want_cups = getattr(wh_mod, "CUPS", WORKING_CUPS)

    if m.get("variant") != want_variant:
        raise SystemExit(f"{path}: expected variant={want_variant!r}")
    if "sources_sha256" in m:
        raise SystemExit(
            f"{path}: working export carries Plate sources_sha256, which could spoof a Plate motion audit"
        )
    motion = m.get("motion")
    if not isinstance(motion, dict) or motion.get("inherits_motion_pins") is not False:
        raise SystemExit(f"{path}: working export must declare motion.inherits_motion_pins = false")

    proof_path = path / "working_hand.json"
    if not proof_path.is_file():
        raise SystemExit(f"{path}: working export missing required working_hand.json provenance proof")
    proof = json.loads(proof_path.read_text())
    if proof.get("schema") != want_schema or proof.get("variant") != want_variant:
        raise SystemExit(f"{path}: working_hand.json schema/variant mismatch")
    if proof.get("pose") != m.get("pose"):
        raise SystemExit(f"{path}: working_hand.json pose differs from manifest")
    rows = m.get("parts") or []
    if len(rows) != WORKING_PARTS_COUNT or proof.get("parts") != len(rows):
        raise SystemExit(
            f"{path}: working export must have {WORKING_PARTS_COUNT} parts (got manifest={len(rows)}, proof={proof.get('parts')})"
        )
    solids = sum(r["solids"] for r in rows)
    if proof.get("solids") != solids:
        raise SystemExit(f"{path}: working_hand.json solids={proof.get('solids')} differs from manifest solids={solids}")
    manifest_sha = hashlib.sha256(manifest_raw).hexdigest()
    if proof.get("manifest_sha256") != manifest_sha:
        raise SystemExit(f"{path}: working_hand.json manifest_sha256 does not match manifest.json")
    if proof.get("motion") != motion:
        raise SystemExit(f"{path}: working_hand.json motion policy differs from manifest")

    parents = proof.get("parents") or {}
    for k in ("bare_manifest_sha256", "plate_manifest_sha256", "skeleton_sha256", "sources_table_sha256"):
        if not HEX64.match(str(parents.get(k) or "")):
            raise SystemExit(f"{path}: working_hand.json parents.{k} is not a 64-hex SHA-256")
    if parents.get("skeleton_sha256") != m.get("skeleton_sha256"):
        raise SystemExit(f"{path}: working_hand.json parents.skeleton_sha256 differs from manifest")
    if not str(parents.get("wire_stamp") or "").strip():
        raise SystemExit(f"{path}: working_hand.json missing parents.wire_stamp")

    by_name = {r["name"]: r for r in rows}
    for cup_name, cup_link in want_cups.items():
        cup = by_name.get(cup_name)
        if cup is None:
            raise SystemExit(f"{path}: working export missing cast contact cup {cup_name}")
        if cup.get("link") != cup_link or cup.get("group") != "mechanical" or cup.get("process") != "cast":
            raise SystemExit(
                f"{path}: {cup_name} must be link={cup_link}, group='mechanical', process='cast' "
                f"(got link={cup.get('link')}, group={cup.get('group')}, process={cup.get('process')})"
            )

    if not interim:
        for r in rows:
            _check_stl_path(path, r, verify_hash=True)
        sums_path = path / "SHA256SUMS"
        if not sums_path.is_file():
            raise SystemExit(f"{path}: working export missing required SHA256SUMS")
        recorded = {}
        for line in sums_path.read_text().splitlines():
            line = line.strip()
            if not line:
                continue
            parts_line = line.split(None, 1)
            if len(parts_line) != 2 or not HEX64.match(parts_line[0]):
                raise SystemExit(f"{path}: malformed SHA256SUMS entry")
            recorded[parts_line[1].strip()] = parts_line[0]
        for req_rel in ("manifest.json", "working_hand.json", m["step"]):
            if req_rel not in recorded:
                raise SystemExit(f"{path}: SHA256SUMS missing {req_rel}")
            actual_sha = hashlib.sha256((path / req_rel).read_bytes()).hexdigest()
            if recorded[req_rel] != actual_sha:
                raise SystemExit(f"{path}: {req_rel} differs from SHA256SUMS")
    return proof


# --- Inputs & classification ------------------------------------------------
class PlateStaticPair:
    """Explicit, pinned full Plate snapshot. Never passed through skin merging."""

    def __init__(self, args):
        if __package__:
            from . import plate_static
        else:
            import plate_static

        self.source = plate_static.load_pair(args, _check_stl_path)
        self.step_sha = plate_static.PLATE_STEP
        self.provenance = plate_static.PROVENANCE


def load(paths, interim=False):
    """Return [(directory, manifest, rows to use)], mechanism or working base first."""
    if isinstance(paths, PlateStaticPair):
        if interim:
            raise SystemExit("Plate static requires both complete production exports")
        return [paths.source]
    paths = [Path(p).resolve() for p in paths]
    if len(paths) == 1 and not (paths[0] / "manifest.json").exists():
        root = paths[0]
        paths = [root / "mechanism"]
        paths += sorted(p.parent for p in root.glob("*/manifest.json") if p.parent != paths[0])
    sets, seen = [], set()
    for path in paths:
        manifest_raw = (path / "manifest.json").read_bytes()
        m = json.loads(manifest_raw)
        if m.get("schema") != SCHEMA or m["units"] != "mm":
            raise SystemExit(f"{path}: not a {SCHEMA} export in mm")
        if (m["diagnostic"] or m["errors"]) and not interim:
            raise SystemExit(f"{path}: diagnostic export, incomplete. Use --interim to accept it")
        variant = m["variant"]
        if (variant in BASE_VARIANTS) != (not sets) or variant in seen:
            raise SystemExit("give one mechanism (or working) export first, then one export for each skin")
        if sets and sets[0][1]["variant"] == "working":
            raise SystemExit("skin overlays require a bare mechanism base export, not working")
        seen.add(variant)
        if variant == "working":
            m = {
                **m,
                "_manifest_sha256": hashlib.sha256(manifest_raw).hexdigest(),
                "_working_proof": _verify_working_provenance(path, manifest_raw, m, interim=interim),
            }
        rows = m["parts"]
        for r in rows:
            _check_stl_path(path, r, verify_hash=False)
        if sets:
            base = sets[0][1]
            for key in ("pose", "profile", "skeleton_sha256"):
                if m.get(key) != base.get(key):
                    raise SystemExit(f"{variant}: {key} differs from the mechanism")
            # A full skin export repeats the mechanism. It must be the same one.
            # Mesh hashes vary between runs, so compare the geometry figures.
            known = {r["name"]: r for r in base["parts"]}
            for r in rows:
                if r["group"] != variant and not same_part(r, known.get(r["name"])):
                    raise SystemExit(f"{variant}: {r['name']} differs from the mechanism export")
            rows = [r for r in rows if r["group"] == variant]
        if not rows:
            raise SystemExit(f"{path}: no {variant} parts")
        sets.append((path, m, rows))
    names = Counter(r["name"] for _, _, rows in sets for r in rows)
    repeated = [n for n, k in names.items() if k > 1]
    if repeated:
        raise SystemExit(f"part names used twice: {repeated[:5]}")
    return sets


def same_part(a, b):
    exact = ("material", "color", "link", "solids")
    return (
        b is not None
        and all(a[k] == b[k] for k in exact)
        and abs(a["volume_mm3"] - b["volume_mm3"]) <= max(VOLUME_ABS, VOLUME_REL * b["volume_mm3"])
        and max(abs(p - q) for p, q in zip(a["center_mm"], b["center_mm"])) <= CENTRE_MM
    )


def rgb(row):
    return tuple(int(row["color"][i : i + 2], 16) / 255 for i in (1, 3, 5))


def classify(row, variant):
    """Return (top_name, category) separating real parts, wiring, reference and skins."""
    # Only the explicit full Plate input retains non-cover rows in this variant.
    if variant not in BASE_VARIANTS and (variant != "mechanical" or row["group"] == variant):
        return f"skin_{variant}", "skin"
    if row["process"] != "reference":
        return "mechanism", "real"
    meta = row.get("meta") or {}
    role = str(meta.get("role") or "").lower()
    if role == "loom" or row["name"].startswith("loom_"):
        return "wiring", "wiring"
    if meta.get("keepout") or row["name"].startswith(("tap_", "interposer_")):
        return "reference", "keepout"
    if row["group"] == "drive":
        return "reference", "drive_reference"
    return "reference", "reference"


def digit_of(row):
    meta = row.get("meta") or {}
    d = meta.get("digit")
    if d in ("palm", *DIGITS):
        return d
    link = row["link"]
    return "palm" if link == "palm" else link.split("_")[0]


def digit_title(digit):
    return "Palm" if digit == "palm" else "Thumb" if digit == "thumb" else f"{digit.title()} finger"


def matrix_to_placement(app, mat4):
    """Convert a 4x4 row-major rigid transform list into a FreeCAD Placement."""
    flat = [float(v) for row in mat4 for v in row]
    return app.Placement(app.Matrix(*flat))


def placement_error(a, b):
    """Return (translation_mm, rotation_rad) between two FreeCAD Placements."""
    delta = a.inverse().multiply(b)
    return float(delta.Base.Length), float(abs(delta.Rotation.Angle))


def joint_expression(rel_pl, axis_xyz, joint_name, varset_name="JointPose"):
    """Build a native FreeCAD Placement expression: rel_origin * R(axis, angle)."""
    bx, by, bz = rel_pl.Base.x, rel_pl.Base.y, rel_pl.Base.z
    jx, jy, jz = axis_xyz
    ang_deg = math.degrees(rel_pl.Rotation.Angle)
    if abs(ang_deg) < 1e-12:
        return (
            f"create(<<placement>>; vector({bx:.15g}; {by:.15g}; {bz:.15g}); "
            f"rotation(vector({jx:g}; {jy:g}; {jz:g}); {varset_name}.{joint_name}))"
        )
    ox, oy, oz = rel_pl.Rotation.Axis.x, rel_pl.Rotation.Axis.y, rel_pl.Rotation.Axis.z
    return (
        f"create(<<placement>>; vector({bx:.15g}; {by:.15g}; {bz:.15g}); "
        f"rotation(vector({ox:.15g}; {oy:.15g}; {oz:.15g}); {ang_deg:.15g} deg)) * "
        f"create(<<placement>>; vector(0; 0; 0); "
        f"rotation(vector({jx:g}; {jy:g}; {jz:g}); {varset_name}.{joint_name}))"
    )


def analytical_fk(app, body_placements, q_deg):
    """Compute exact serial-chain Placements for all 21 bodies from neutral frames."""
    frames = {"palm": body_placements["palm"]}
    for jname, _, parent, axis in JOINT_CHAIN:
        rel_origin = body_placements[parent].inverse().multiply(body_placements[jname])
        rot = app.Placement(app.Vector(0, 0, 0), app.Rotation(app.Vector(*axis), float(q_deg.get(jname, 0.0))))
        frames[jname] = frames[parent].multiply(rel_origin).multiply(rot)
    return frames


# --- Build helpers ----------------------------------------------------------
def points(shape):
    """Corresponding points for copies of one part: along edges, and face centres."""
    import numpy as np

    out = [p for e in shape.Edges if not e.Degenerated for p in e.discretize(5)]
    return np.array([tuple(p) for p in out + [f.CenterOfMass for f in shape.Faces]])


def rigid(a, b):
    """Best proper rigid motion from a to b and its largest point error."""
    import numpy as np

    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    flip = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
    r = vt.T @ flip @ u.T
    t = cb - r @ ca
    return r, t, float(np.linalg.norm(a @ r.T + t - b, axis=1).max())


def share(rows, shapes):
    """Group exact copies: [[(row, rotation, translation), ...], ...]."""
    import numpy as np

    groups, buckets = [], defaultdict(list)
    for row in rows:
        s = shapes[row["name"]]
        p = points(s)
        key = (row["solids"], row["color"], row["material"], len(s.Faces), len(s.Edges), len(p))
        for master, group in buckets[key]:
            if abs(group[0][0]["volume_mm3"] - row["volume_mm3"]) > 1e-3:
                continue
            r, t, error = rigid(master, p)
            if error <= FIT_MM:
                group.append((row, r, t))
                break
        else:
            group = [(row, np.eye(3), np.zeros(3))]
            buckets[key].append((p, group))
            groups.append(group)
    return groups


def read_step(app, path, rows):
    """Import one STEP with exact names. Return shapes and the parts whose colour it lost."""
    import ImportGui

    doc = app.newDocument("step")
    # Without merge, FreeCAD splits multi-solid parts and renames their parent.
    ImportGui.insert(name=str(path), docName=doc.Name, merge=True, useLinkGroup=False)
    found = {o.Label: o for o in doc.Objects if o.isDerivedFrom("Part::Feature")}
    missing = [r["name"] for r in rows if r["name"] not in found]
    if missing:
        raise SystemExit(f"{path}: missing or renamed parts {missing[:5]}")
    shapes, recoloured = {}, []
    for r in rows:
        o = found[r["name"]]
        shapes[r["name"]] = o.Shape.copy()
        colours = [c.DiffuseColor[:3] for c in o.ViewObject.ShapeAppearance]
        if any(abs(a - b) > 0.003 for c in colours for a, b in zip(c, rgb(r))):
            recoloured.append(r["name"])
    app.closeDocument(doc.Name)
    return shapes, recoloured


def label_part(obj, row, variant, revision):
    _, category = classify(row, variant)
    for name, value in {
        "PartMaterial": row["material"],
        "PartProcess": row["process"],
        "PartCategory": category,
        "MovingLink": row["link"],
        "PartGroup": row["group"],
        "SourceSTL": row.get("stl") or "",
        "SKU": row.get("sku") or "",
        "Revision": revision,
        "Notes": json.dumps(row["meta"], sort_keys=True),
    }.items():
        obj.addProperty("App::PropertyString", name, "HAND20")
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    obj.addProperty("App::PropertyBool", "IsReference", "HAND20")
    obj.IsReference = row["process"] == "reference"
    obj.setEditorMode("IsReference", 1)


def label_body_folder(part_obj, body_name, manifest, pose_mode=False):
    """Attach read-only body/joint metadata to a Link or Palm App::Part."""
    if "BodyName" in part_obj.PropertiesList:
        return
    part_obj.addProperty("App::PropertyString", "BodyName", "HAND20")
    part_obj.BodyName = body_name
    part_obj.setEditorMode("BodyName", 1)
    if pose_mode and body_name in JOINT_BY_NAME:
        part_obj.addProperty("App::PropertyString", "DrivenBy", "HAND20")
        part_obj.DrivenBy = f"JointPose.{body_name}"
        part_obj.setEditorMode("DrivenBy", 1)
    angles = manifest.get("joint_degrees") or {}
    if body_name in angles:
        part_obj.addProperty("App::PropertyFloat", "JointAngleDeg", "HAND20")
        part_obj.JointAngleDeg = float(angles[body_name])
        part_obj.setEditorMode("JointAngleDeg", 1)
    limits = manifest.get("joint_limits_degrees") or {}
    if body_name in limits:
        lo, hi = limits[body_name]
        part_obj.addProperty("App::PropertyString", "JointLimitsDeg", "HAND20")
        part_obj.JointLimitsDeg = f"[{lo:g}, {hi:g}]"
        part_obj.setEditorMode("JointLimitsDeg", 1)


def _canonical_sha256(obj) -> str:
    return hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()


def _waypoint_sha256(path_row: dict) -> str:
    """Match slim.architecture.motion_guard._waypoint_sha exactly."""
    pts = [[round(float(v), 6) for v in w["q_deg"]] for w in (path_row.get("waypoints") or [])]
    return _canonical_sha256(pts)


def _export_inventory(rows) -> dict:
    """Match slim.architecture.motion_guard.inventory(manifest) exactly."""
    return {
        p["name"]: [
            p["link"],
            p["group"],
            p.get("pose_mode", "rigid"),
            (p.get("meta") or {}).get("role"),
            p.get("stl_sha256"),
        ]
        for p in rows
    }


def _working_export_inventory(rows) -> dict:
    """Match tools.working_hand.motion.inventory(manifest) 8-column schema exactly."""
    return {
        p["name"]: [
            p["link"],
            p["group"],
            p.get("pose_mode", "rigid"),
            (p.get("meta") or {}).get("role"),
            p.get("stl_sha256"),
            p.get("process"),
            p.get("material"),
            p.get("sku"),
        ]
        for p in rows
    }


def load_working_motion_guard():
    """(CadQuery-free tools.working_hand.motion_reader of this project, "") or (None, why)."""
    root = Path(__file__).resolve().parents[2]
    if str(root) not in sys.path:
        sys.path.append(str(root))
    try:
        try:
            guard = importlib.import_module("tools.working_hand.motion_reader")
        except ModuleNotFoundError:
            guard = importlib.import_module("tools.working_hand.motion")
        reader = importlib.import_module("slim.reach")
    except Exception as exc:
        return None, f"working_hand.motion cannot be loaded ({type(exc).__name__})"
    if any(root not in Path(m.__file__).resolve().parents for m in (guard, reader)):
        return None, "working_hand.motion was loaded from another project"
    return guard, ""


def load_motion_guard():
    """(motion_guard of the project this script lives in, "") or (None, why it cannot be asked)."""
    root = Path(__file__).resolve().parents[2]
    if str(root) not in sys.path:
        sys.path.append(str(root))
    try:
        guard = importlib.import_module("slim.architecture.motion_guard")
        reader = importlib.import_module("slim.reach")
    except Exception as exc:  # the type only: a message can hold a machine path
        return None, f"motion_guard cannot be loaded ({type(exc).__name__})"
    if any(root not in Path(m.__file__).resolve().parents for m in (guard, reader)):
        return None, "motion_guard was loaded from another project"
    return guard, ""


def _guard_refusal(exc) -> str:
    """The guard's own words. Of any other error the type only, its text can hold a machine path."""
    return str(exc.args[0]) if isinstance(exc, (ValueError, KeyError)) and exc.args else type(exc).__name__


def _guard_accepts_audit(guard, allowlist_cfg, inventory_cfg) -> str:
    """Empty if motion_guard accepts the stored audit now and it is the supplied one."""
    try:
        same = guard.allowlist() == allowlist_cfg and guard.pinned() == inventory_cfg
    except Exception as exc:
        return f"motion_guard refuses the stored audit: {_guard_refusal(exc)}"
    return "" if same else "supplied allowlist/inventory are not the files motion_guard reads"


def _guard_accepts_route(guard, rid, wpt_sha, al_row) -> str:
    """Empty if `staged_move` returns exactly this route, with this result, as clear."""
    try:
        row = guard.staged_move(*rid.split(">"))
    except Exception as exc:
        return f"motion_guard refuses this route: {_guard_refusal(exc)}"
    same = row["id"] == rid and _waypoint_sha256(row) == wpt_sha and row["guard"] == al_row
    return "" if same and row["guard"]["verdict"] == "clear" else "motion_guard returned another route or result"


def evaluate_staged_paths(base_manifest, all_rows, waypoints_cfg, allowlist_cfg=None, inventory_cfg=None):
    """Fail-closed authoring-time classification of staged routes against motion_guard artifacts.

    Never raises on missing/stale/mismatched allowlist or inventory; instead downgrades
    approvals to STALE_OR_UNCHECKED while still surfacing matched BLOCKED routes when
    motion_guard accepts the audit and waypoints_sha256 match.

    The hashes in the two files only show that they fit each other. Whether they still fit
    this CAD, its wires and its poses is decided by `motion_guard`, for the audit and again
    for each clear route. Without an answer from it nothing here is shown as clear.
    """
    skel_sha = str(base_manifest.get("skeleton_sha256") or "")
    paths = list((waypoints_cfg or {}).get("paths") or [])
    meta = {
        "authority_status": "STALE_OR_UNCHECKED",
        "authority_detail": "no motion_allowlist/motion_inventory supplied at authoring",
        "skeleton_sha256": skel_sha,
        "inventory_sha256": "",
        "scene_sha256": "",
        "required_rigid_gap_mm": 0.40,
        "counts": {"clear": 0, "blocked_below_target": 0, "blocked_other": 0, "stale_or_unchecked": 0},
    }
    guard = None

    allow_ok = False
    exact_inv_match = False
    inv_mismatch_note = ""
    moves = {}

    if allowlist_cfg is not None and inventory_cfg is not None:
        al_schema = allowlist_cfg.get("schema")
        inv_schema = inventory_cfg.get("schema")
        inv_sha = _canonical_sha256(inventory_cfg)
        meta["inventory_sha256"] = inv_sha
        meta["scene_sha256"] = str(allowlist_cfg.get("scene_sha256") or "")
        req = allowlist_cfg.get("required_gap_mm") or {}
        if "rigid" in req:
            meta["required_rigid_gap_mm"] = float(req["rigid"])

        is_working = base_manifest.get("variant") == "working"
        if is_working:
            if (
                inventory_cfg.get("variant") != "working"
                or allowlist_cfg.get("variant") != "working"
                or al_schema != WORKING_ALLOWLIST_SCHEMA
                or inv_schema != WORKING_INVENTORY_SCHEMA
            ):
                # Working hand (416 parts) must NEVER inherit 443-part Plate or 412-part bare pins.
                meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                meta["authority_detail"] = (
                    f"working hand ({len(all_rows)} parts) does not inherit "
                    f"{inventory_cfg.get('variant', 'other')} ({len(inventory_cfg.get('parts') or {})}-part) "
                    "motion pins; requires independent tools.working_hand.motion audit"
                )
            elif base_manifest.get("pose") != "neutral":
                meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                meta["authority_detail"] = (
                    f"working hand pose={base_manifest.get('pose')!r} is not neutral; "
                    "tools.working_hand.motion audits neutral exports only"
                )
            elif allowlist_cfg.get("skeleton_sha256") != skel_sha or inventory_cfg.get("skeleton_sha256") != skel_sha:
                meta["authority_detail"] = "skeleton_sha256 mismatch with working allowlist/inventory (stale)"
            elif allowlist_cfg.get("inventory_sha256") != inv_sha:
                meta["authority_detail"] = "working allowlist inventory_sha256 does not match pinned motion_inventory.json (stale)"
            elif "parts" in allowlist_cfg and allowlist_cfg.get("parts") != len(inventory_cfg.get("parts") or {}):
                meta["authority_detail"] = (
                    f"working allowlist parts={allowlist_cfg.get('parts')} disagrees with "
                    f"inventory parts={len(inventory_cfg.get('parts') or {})} (stale)"
                )
            else:
                guard, why = load_working_motion_guard()
                if guard is None:
                    meta["authority_status"], meta["authority_detail"] = "BLOCKED_GUARD_UNAVAILABLE", why
                else:
                    refusal = _guard_accepts_audit(guard, allowlist_cfg, inventory_cfg)
                    allow_ok = not refusal
                    meta["authority_detail"] = refusal or meta["authority_detail"]
            if allow_ok:
                moves = allowlist_cfg.get("moves") or {}
                proof = base_manifest.get("_working_proof") or {}
                exp_msha = base_manifest.get("_manifest_sha256") or proof.get("manifest_sha256")
                pin_msha = inventory_cfg.get("manifest_sha256")
                exp_parents = proof.get("parents")
                pin_parents = inventory_cfg.get("parents")
                exp_inv = _working_export_inventory(all_rows)
                pin_parts = inventory_cfg.get("parts") or {}
                id_errs = guard.identity_errors(base_manifest) if hasattr(guard, "identity_errors") else []
                if id_errs:
                    inv_mismatch_note = f"working hand identity mismatch: {'; '.join(id_errs[:4])}"
                    meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                    meta["authority_detail"] = inv_mismatch_note
                elif not exp_msha or exp_msha != pin_msha:
                    inv_mismatch_note = (
                        f"working manifest_sha256 mismatch (export {str(exp_msha or '')[:12]} "
                        f"!= pinned {str(pin_msha or '')[:12]})"
                    )
                    meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                    meta["authority_detail"] = inv_mismatch_note
                elif not exp_parents or exp_parents != pin_parents:
                    inv_mismatch_note = "working_hand.json parents/wire_stamp disagree with pinned working inventory"
                    meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                    meta["authority_detail"] = inv_mismatch_note
                elif exp_inv == pin_parts:
                    exact_inv_match = True
                    meta["authority_status"] = "EXACT_INVENTORY_MATCH"
                    meta["authority_detail"] = (
                        f"exact {len(pin_parts)}-part audited working-hand inventory match "
                        "(manifest, parents, wrist/wire stamp, meshes, materials, SKUs; nominal only, not motor approval)"
                    )
                else:
                    same_bytes = sum(1 for k, v in exp_inv.items() if pin_parts.get(k) == v)
                    inv_mismatch_note = (
                        f"working export has {len(exp_inv)} parts vs audited {len(pin_parts)}-part "
                        f"working inventory ({same_bytes}/{len(pin_parts)} exact 8-column matches)"
                    )
                    meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                    meta["authority_detail"] = inv_mismatch_note
        else:
            if al_schema != ALLOWLIST_SCHEMA or inv_schema != INVENTORY_SCHEMA:
                meta["authority_detail"] = f"unsupported schema allowlist={al_schema!r} inventory={inv_schema!r}"
            elif allowlist_cfg.get("skeleton_sha256") != skel_sha or inventory_cfg.get("skeleton_sha256") != skel_sha:
                meta["authority_detail"] = "skeleton_sha256 mismatch with allowlist/inventory (stale)"
            elif allowlist_cfg.get("inventory_sha256") != inv_sha:
                meta["authority_detail"] = "allowlist inventory_sha256 does not match pinned motion_inventory.json (stale)"
            elif "parts" in allowlist_cfg and allowlist_cfg.get("parts") != len(inventory_cfg.get("parts") or {}):
                meta["authority_detail"] = (
                    f"allowlist parts={allowlist_cfg.get('parts')} disagrees with "
                    f"inventory parts={len(inventory_cfg.get('parts') or {})} (stale)"
                )
            else:
                guard, why = load_motion_guard()
                if guard is None:
                    meta["authority_status"], meta["authority_detail"] = "BLOCKED_GUARD_UNAVAILABLE", why
                else:
                    refusal = _guard_accepts_audit(guard, allowlist_cfg, inventory_cfg)
                    allow_ok = not refusal
                    meta["authority_detail"] = refusal or meta["authority_detail"]
            if allow_ok:
                moves = allowlist_cfg.get("moves") or {}
                exp_inv = _export_inventory(all_rows)
                pin_parts = inventory_cfg.get("parts") or {}
                if exp_inv == pin_parts:
                    exact_inv_match = True
                    meta["authority_status"] = "EXACT_INVENTORY_MATCH"
                    meta["authority_detail"] = (
                        f"exact {len(pin_parts)}-part audited inventory match "
                        f"(nominal geometry only; not a motor approval)"
                    )
                else:
                    same_bytes = sum(1 for k, v in exp_inv.items() if pin_parts.get(k) == v)
                    inv_mismatch_note = (
                        f"export has {len(exp_inv)} parts vs audited {len(pin_parts)}-part "
                        f"{inventory_cfg.get('variant', 'audited')} inventory ({same_bytes}/{len(pin_parts)} exact STL matches)"
                    )
                    meta["authority_status"] = "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
                    meta["authority_detail"] = inv_mismatch_note
    elif allowlist_cfg is not None or inventory_cfg is not None:
        meta["authority_detail"] = "both --allowlist-json and --inventory-json are required for fail-closed authority"

    evaluated = []
    for entry in paths:
        rid = str(entry.get("id", ""))
        wps = entry.get("waypoints") or []
        seq = " -> ".join(w.get("name", "") for w in wps)
        wpt_sha = _waypoint_sha256(entry)
        rigid_gap = ""

        if not allow_ok:
            status = meta["authority_status"]
            detail = meta["authority_detail"]
            meta["counts"]["stale_or_unchecked"] += 1
        else:
            al_row = moves.get(rid)
            if al_row is None:
                status = "STALE_OR_UNCHECKED"
                detail = "route not present in motion_allowlist.json"
                meta["counts"]["stale_or_unchecked"] += 1
            elif al_row.get("waypoints_sha256") != wpt_sha:
                status = "STALE_OR_UNCHECKED"
                detail = f"waypoints_sha256 mismatch (stale: got {wpt_sha[:12]}, allowlist {str(al_row.get('waypoints_sha256',''))[:12]})"
                meta["counts"]["stale_or_unchecked"] += 1
            else:
                gap_info = (al_row.get("smallest_sampled_gap") or {}).get("rigid") or {}
                if "gap_mm" in gap_info:
                    rigid_gap = f"{float(gap_info['gap_mm']):.4f}"
                verdict = al_row.get("verdict")
                cause = al_row.get("cause")
                reasons = "; ".join(al_row.get("reasons") or [])
                if verdict == "blocked" and cause == "below_target":
                    suffix = "" if exact_inv_match else " (EXPORT_UNAUDITED)"
                    status = f"BLOCKED_BELOW_{meta['required_rigid_gap_mm']:.2f}MM_TARGET{suffix}"
                    detail = reasons or f"rigid gap {rigid_gap} mm below {meta['required_rigid_gap_mm']:.2f} mm target"
                    meta["counts"]["blocked_below_target"] += 1
                elif verdict != "clear":
                    status = f"BLOCKED_{str(cause or verdict).upper()}"
                    detail = reasons or "refused by motion_guard"
                    meta["counts"]["blocked_other"] += 1
                elif exact_inv_match and (refusal := _guard_accepts_route(guard, rid, wpt_sha, al_row)):
                    status, detail, rigid_gap = "STALE_OR_UNCHECKED", refusal, ""
                    meta["counts"]["stale_or_unchecked"] += 1
                elif exact_inv_match:
                    status = "SAMPLE_CHECKED_CLEAR"
                    pair = gap_info.get("pair") or []
                    pair_txt = f" ({pair[0]} vs {pair[1]})" if len(pair) == 2 else ""
                    detail = (
                        f"sample-checked clear on pinned {len(inventory_cfg.get('parts') or {})}-part inventory; "
                        f"min rigid gap {rigid_gap} mm{pair_txt}; nominal only, not motor approval"
                    )
                    meta["counts"]["clear"] += 1
                else:
                    status = "STALE_OR_UNCHECKED"
                    detail = (
                        f"clear only on audited {len(inventory_cfg.get('parts') or {})}-part inventory, "
                        f"NOT this export ({inv_mismatch_note})"
                    )
                    meta["counts"]["stale_or_unchecked"] += 1

        evaluated.append({
            "id": rid,
            "fan": str(entry.get("fan", "")),
            "travel_deg": float(entry.get("slowest_joint_travel_deg", 0.0)),
            "waypoints": seq,
            "status": status,
            "rigid_gap_mm": rigid_gap,
            "waypoints_sha256": wpt_sha,
            "detail": detail,
        })
    return meta, evaluated


def build_pose_controls(doc, base_manifest, all_rows=None, profile_cfg=None, waypoints_cfg=None, allowlist_cfg=None, inventory_cfg=None):
    """Create native JointPose (App::VarSet), PoseControl, and optional StagedPaths."""
    limits = base_manifest.get("joint_limits_degrees") or {}
    varset = doc.addObject("App::VarSet", "JointPose")
    varset.Label = "JointPose (20-DOF kinematic preview, deg)"

    sheet = doc.addObject("Spreadsheet::Sheet", "PoseControl")
    sheet.Label = "PoseControl (kinematic preview bounds, guards & presets)"

    headers = ("Joint", "Digit", "Angle_deg", "Min_deg", "Max_deg", "Axis_Status", "Local_Axis")
    for col_idx, text in enumerate(headers):
        col = chr(ord("A") + col_idx)
        sheet.set(f"{col}1", text)

    for row_idx, (jname, digit, _, axis) in enumerate(JOINT_CHAIN, start=2):
        lo, hi = limits.get(jname, (-180.0, 180.0))
        axis_str = "-Z (spread/opp)" if axis == (0.0, 0.0, -1.0) else "-X (flexion)"
        tip = f"{digit.title()} {jname.split('_', 1)[1]} angle in deg (manual kinematic preview); bounds [{lo:g}, {hi:g}]"
        varset.addProperty("App::PropertyAngle", jname, digit.title(), tip)
        setattr(varset, jname, 0.0)

        sheet.set(f"A{row_idx}", jname)
        sheet.set(f"B{row_idx}", digit)
        sheet.set(f"C{row_idx}", f"=JointPose.{jname}")
        sheet.set(f"D{row_idx}", f"{lo:g}")
        sheet.set(f"E{row_idx}", f"{hi:g}")
        sheet.set(
            f"F{row_idx}",
            f"=C{row_idx} >= D{row_idx} * 1 deg ? (C{row_idx} <= E{row_idx} * 1 deg ? <<OK>> : <<OVER_MAX>>) : <<UNDER_MIN>>",
        )
        sheet.set(f"G{row_idx}", axis_str)

    # Summary & coupled-guard rows (rows 23, 24, 25)
    r = len(JOINT_CHAIN) + 3
    sheet.set(f"A{r}", "Active_Pose_Status")
    any_oob = " + ".join(f"(F{i} == <<OK>> ? 0 : 1)" for i in range(2, 2 + len(JOINT_CHAIN)))
    sheet.set(f"B{r}", f"=({any_oob}) == 0 ? <<ALL_AXES_WITHIN_BOUNDS>> : <<AXIS_OUT_OF_BOUNDS>>")
    sheet.set(f"C{r}", "KINEMATIC PREVIEW ONLY (MANUAL / UNVERIFIED) — NOT COLLISION-CHECKED")

    r += 1
    sheet.set(f"A{r}", "Thumb_CMC_Coupled_Guard")
    opp_row = 2 + next(i for i, j in enumerate(JOINT_CHAIN) if j[0] == "thumb_opposition")
    cmc_row = 2 + next(i for i, j in enumerate(JOINT_CHAIN) if j[0] == "thumb_cmc")
    sheet.set(
        f"B{r}",
        f"=(C{opp_row} >= 20 deg ? (C{opp_row} <= 70 deg ? (C{cmc_row} < 5 deg ? <<WARN_CMC_BELOW_5_DEG>> : <<OK>>) : <<OK>>) : <<OK>>)",
    )
    sheet.set(f"C{r}", "Slim rule: thumb_cmc >= 5 deg for thumb_opposition in [20, 70] deg")

    r += 1
    sheet.set(f"A{r}", "Static_Wires_Status")
    any_nonzero = " + ".join(f"(abs(C{i}) > 0.001 deg ? 1 : 0)" for i in range(2, 2 + len(JOINT_CHAIN)))
    sheet.set(
        f"B{r}",
        f"=({any_nonzero}) == 0 ? <<NEUTRAL_WIRES_VALID>> : <<STALE_AT_NONZERO_POSE_KEEP_HIDDEN>>",
    )
    sheet.set(f"C{r}", "Wiring, Reference and Skins are frozen at neutral and do not deform in pose mode.")

    # Optional named poses reference table (explicitly labeled static kinematic preview endpoints)
    if profile_cfg and isinstance(profile_cfg.get("poses"), dict):
        r += 2
        sheet.set(f"A{r}", "Named_Pose_Presets (KINEMATIC PREVIEW ONLY — static endpoints, not swept clearance)")
        r += 1
        sheet.set(f"A{r}", "Preset")
        for idx, (jname, _, _, _) in enumerate(JOINT_CHAIN):
            sheet.set(f"{_excel_col(idx + 2)}{r}", jname)
        presets = {"neutral": {d: [0, 0, 0, 0] for d in DIGITS}, **profile_cfg["poses"]}
        for pname, pdict in presets.items():
            r += 1
            sheet.set(f"A{r}", pname)
            vals = [float(v) for d in DIGITS for v in pdict[d]]
            for idx, val in enumerate(vals):
                sheet.set(f"{_excel_col(idx + 2)}{r}", f"{val:g}")
        if waypoints_cfg and isinstance(waypoints_cfg.get("endpoints"), dict):
            for pname in ("pregrasp_index", "pregrasp_middle", "pregrasp_ring", "pregrasp_little"):
                if pname in waypoints_cfg["endpoints"]:
                    r += 1
                    sheet.set(f"A{r}", pname)
                    for idx, val in enumerate(waypoints_cfg["endpoints"][pname]):
                        sheet.set(f"{_excel_col(idx + 2)}{r}", f"{float(val):g}")

    # Optional StagedPaths passive reference sheet with fail-closed motion_guard authority
    if waypoints_cfg and isinstance(waypoints_cfg.get("paths"), list):
        gmeta, rows = evaluate_staged_paths(
            base_manifest,
            all_rows if all_rows is not None else base_manifest.get("parts") or [],
            waypoints_cfg,
            allowlist_cfg=allowlist_cfg,
            inventory_cfg=inventory_cfg,
        )
        psheet = doc.addObject("Spreadsheet::Sheet", "StagedPaths")
        psheet.Label = f"StagedPaths ({len(rows)} routes, {gmeta['authority_status']})"
        psheet.set("A1", "Authority_Status")
        psheet.set("B1", gmeta["authority_status"])
        psheet.set("C1", gmeta["authority_detail"])
        psheet.set("A2", "Skeleton_SHA256")
        psheet.set("B2", gmeta["skeleton_sha256"])
        psheet.set("C2", "Inventory_SHA256")
        psheet.set("D2", gmeta["inventory_sha256"] or "NONE")
        psheet.set("E2", "Scene_SHA256")
        psheet.set("F2", gmeta["scene_sha256"] or "NONE")
        psheet.set("A3", "Counts")
        c = gmeta["counts"]
        psheet.set(
            "B3",
            f"clear={c['clear']} below_target={c['blocked_below_target']} "
            f"blocked_other={c['blocked_other']} stale_or_unchecked={c['stale_or_unchecked']}",
        )
        psheet.set("C3", f"Rigid target gap: {gmeta['required_rigid_gap_mm']:.2f} mm (nominal only, not motor approval)")

        hdr = ("Route_ID", "Fan", "Travel_deg", "Waypoint_Order", "Guard_Status", "Smallest_Rigid_Gap_mm", "Waypoints_SHA256_12", "Detail")
        for idx, text in enumerate(hdr):
            psheet.set(f"{_excel_col(idx + 1)}5", text)
        for row_i, item in enumerate(rows, start=6):
            psheet.set(f"A{row_i}", item["id"])
            psheet.set(f"B{row_i}", item["fan"])
            psheet.set(f"C{row_i}", f"{item['travel_deg']:g}")
            psheet.set(f"D{row_i}", item["waypoints"])
            psheet.set(f"E{row_i}", item["status"])
            psheet.set(f"F{row_i}", item["rigid_gap_mm"])
            psheet.set(f"G{row_i}", item["waypoints_sha256"][:12])
            psheet.set(f"H{row_i}", item["detail"])
    return varset, sheet


def _excel_col(n):
    out = ""
    while n > 0:
        n, rem = divmod(n - 1, 26)
        out = chr(ord("A") + rem) + out
    return out


# --- Build ------------------------------------------------------------------
def build(args):
    plate = isinstance(args.exports, PlateStaticPair)
    if plate and args.mode != "static":
        raise SystemExit("Plate static cannot be articulated")
    sets = load(args.exports, args.interim)
    base = sets[0][1]
    pose_mode = args.mode == "pose"
    if pose_mode:
        if base.get("pose") != "neutral":
            raise SystemExit(f"--mode pose requires a neutral mechanism export, got pose={base.get('pose')!r}")
        missing_frames = [b for b in ("palm", *(j[0] for j in JOINT_CHAIN)) if b not in (base.get("world_from_body") or {})]
        if missing_frames:
            raise SystemExit(f"--mode pose requires world_from_body frames for all 21 bodies; missing {missing_frames[:5]}")

    profile_cfg = None
    if args.profile_json:
        profile_cfg = json.loads(args.profile_json.resolve().read_text())
    waypoints_cfg = None
    if args.waypoints_json:
        waypoints_cfg = json.loads(args.waypoints_json.resolve().read_text())
    allowlist_cfg = None
    if args.allowlist_json:
        allowlist_cfg = json.loads(args.allowlist_json.resolve().read_text())
    inventory_cfg = None
    if args.inventory_json:
        inventory_cfg = json.loads(args.inventory_json.resolve().read_text())

    app, gui = freecad()
    import numpy as np
    import Part

    out = args.file.resolve()
    if out.suffix != ".FCStd":
        raise SystemExit("output must end in .FCStd")
    doc = app.newDocument("HAND20")
    doc.UndoMode = 0
    note = doc.addObject("App::TextDocument", "README")
    note.Label = (
        "READ ME: articulated poseable CAD, not the design source"
        if pose_mode
        else "READ ME: derived CAD, not the design source"
    )

    body_frames = base.get("world_from_body") or {}
    body_placements = {k: matrix_to_placement(app, m) for k, m in body_frames.items()}

    if pose_mode:
        all_rows = [r for _, _, rows in sets for r in rows]
        build_pose_controls(
            doc, base, all_rows=all_rows, profile_cfg=profile_cfg,
            waypoints_cfg=waypoints_cfg, allowlist_cfg=allowlist_cfg, inventory_cfg=inventory_cfg,
        )

    folders = {}

    def folder(parent, name, label, placement=None):
        if name not in folders:
            folders[name] = doc.addObject("App::Part", name)
            folders[name].Label = label
            if placement is not None:
                folders[name].Placement = placement
            if parent:
                parent.addObject(folders[name])
        return folders[name]

    # Pre-build the nested serial-chain hierarchy in pose mode so every Link App::Part
    # sits inside its kinematic parent with a native Placement expression.
    if pose_mode:
        mech = folder(None, "mechanism", "Mechanism")
        mech.setEditorMode("Placement", 1)
        palm = folder(mech, "mechanism_palm", "Palm", placement=body_placements["palm"])
        palm.setEditorMode("Placement", 1)
        label_body_folder(palm, "palm", base, pose_mode=True)
        for digit in DIGITS:
            d_folder = folder(palm, f"mechanism_{digit}", digit_title(digit))
            d_folder.setEditorMode("Placement", 1)
        for jname, digit, parent_body, axis in JOINT_CHAIN:
            parent_folder = folders[f"mechanism_{digit}"] if parent_body == "palm" else folders[f"link_{parent_body}"]
            rel_pl = body_placements[parent_body].inverse().multiply(body_placements[jname])
            link_folder = folder(parent_folder, f"link_{jname}", f"Link: {jname}", placement=rel_pl)
            link_folder.setExpression("Placement", joint_expression(rel_pl, axis, jname))
            link_folder.setEditorMode("Placement", 1)
            label_body_folder(link_folder, jname, base, pose_mode=True)
        doc.recompute()

    def home(row, variant):
        """Folder for a part: separates Mechanism (real), Wiring, Reference, and Skins."""
        top_name, category = classify(row, variant)
        link = row["link"]
        digit = link.split("_")[0] if link != "palm" else "palm"
        title = digit_title(digit)

        if top_name.startswith("skin_"):
            label = f"Skin: {variant} (static neutral — hidden)" if pose_mode else f"Skin: {variant}"
            top = folder(None, top_name, label)
            return folder(top, f"{top_name}_{digit}", f"{title} ({variant})")

        if top_name == "wiring":
            label = "Wiring (static neutral — hidden in pose mode)" if pose_mode else "Wiring"
            top = folder(None, "wiring", label)
            w_digit = digit_of(row)
            return folder(top, f"wiring_{w_digit}", f"Wiring: {digit_title(w_digit)}")

        if top_name == "reference":
            label = "Reference (static neutral — hidden in pose mode)" if pose_mode else "Reference"
            top = folder(None, "reference", label)
            if category == "keepout":
                sub = folder(top, "reference_keepouts", "Reference: keepouts")
                if row["name"].startswith("interposer_"):
                    return folder(sub, "keepouts_connectors", "Keepouts: connectors")
                if row["name"].startswith("tap_"):
                    return folder(sub, "keepouts_taps", "Keepouts: rear taps")
                return sub
            if category == "drive_reference":
                sub = folder(top, "reference_drives", "Reference: drive envelopes")
                role = str((row.get("meta") or {}).get("role") or "").lower()
                if role == "rotor" or row["name"].endswith("_rotor"):
                    return folder(sub, "drive_ref_rotors", "Drive: rotors")
                if role == "contacts" or row["name"].endswith("_contacts"):
                    return folder(sub, "drive_ref_contacts", "Drive: contacts")
                return sub
            return folder(top, "reference_other", "Reference: other")

        # Real physical mechanism parts.
        top = folder(None, "mechanism", "Mechanism")
        if digit == "palm":
            palm = folder(top, "mechanism_palm", "Palm", placement=body_placements.get("palm"))
            label_body_folder(palm, "palm", base, pose_mode=pose_mode)
            return folder(palm, f"palm_{row['group']}_parts", f"Palm: {row['group']}")
        if pose_mode:
            return folders[f"link_{link}"]
        middle = folder(top, f"mechanism_{digit}", title)
        link_folder = folder(middle, f"link_{link}", f"Link: {link}", placement=body_placements.get(link))
        label_body_folder(link_folder, link, base, pose_mode=False)
        return link_folder

    # Create folders in reading order, whatever the part order.
    order = {d: i for i, d in enumerate(("palm", *DIGITS))}
    cat_order = {"real": 0, "wiring": 1, "keepout": 2, "drive_reference": 3, "reference": 4, "skin": 5}
    masters = doc.addObject("App::DocumentObjectGroup", "shared_parts")
    masters.Label = "Shared part definitions (hidden, keep)"
    sources, recoloured, worst, shared = [], [], 0.0, 0

    for path, manifest, rows in sets:
        variant, step = manifest["variant"], path / manifest["step"]
        started = time.time()
        shapes, lost = read_step(app, step, rows)
        recoloured += lost
        digest = hashlib.sha256(step.read_bytes()).hexdigest()
        sources.append(f"{variant}: {len(rows)} parts, STEP sha256 {digest}")
        if plate:
            if digest != args.exports.step_sha:
                raise SystemExit("Plate STEP changed during import")
            sources.append(args.exports.provenance)
        if variant == "working" and isinstance(manifest.get("_working_proof"), dict):
            pr = manifest["_working_proof"]
            par = pr.get("parents") or {}
            sources.append(
                f"working provenance ({pr.get('schema')}): bare_manifest={par.get('bare_manifest_sha256', '')[:16]} "
                f"plate_manifest={par.get('plate_manifest_sha256', '')[:16]} wire_stamp={par.get('wire_stamp', '')}"
            )
            sources.append(
                "working motion policy: does NOT inherit bare (412) or Plate (443) motion pins; "
                "requires independent 416-part audit"
            )
        for row in sorted(
            rows,
            key=lambda r: (
                cat_order[classify(r, variant)[1]],
                order.get(r["link"].split("_")[0], 9),
                r["link"],
                r["name"],
            ),
        ):
            home(row, variant)

        for group in share(rows, shapes):
            first = group[0][0]
            shape, master = shapes[first["name"]], None
            if len(group) > 1:
                # Centre the master so each copy's Placement is the part's own centre.
                centre = app.Vector(*first["center_mm"])
                shift = app.Matrix()
                shift.move(-centre)
                shape = shape.copy()
                shape.transformShape(shift, True)
                master = doc.addObject("Part::Feature", f"shared_{first['name']}")
                master.Label = f"Shared: {first['name']} (x{len(group)})"
                master.Shape = shape
                master.ViewObject.ShapeColor = rgb(first)
                master.Visibility = False
                masters.addObject(master)
                shared += 1
            for row, r, t in group:
                target_folder = home(row, variant)
                parent_global = target_folder.getGlobalPlacement()
                if master:
                    obj = doc.addObject("App::Link", row["name"])
                    obj.LinkedObject = master
                    m = app.Matrix(*r[0], t[0], *r[1], t[1], *r[2], t[2], 0, 0, 0, 1)
                    world_pl = app.Placement(m) * app.Placement(centre, app.Rotation())
                    obj.Placement = parent_global.inverse().multiply(world_pl)
                else:
                    obj = doc.addObject("Part::Feature", row["name"])
                    local_shape = shape.copy()
                    if not parent_global.isIdentity():
                        local_shape.transformShape(parent_global.inverse().toMatrix(), True)
                    obj.Shape = local_shape
                    obj.ViewObject.ShapeColor = rgb(row)
                    if classify(row, variant)[1] == "skin":
                        obj.ViewObject.DisplayMode = "Shaded"
                obj.Label = row["name"]
                label_part(obj, row, variant, args.revision)
                target_folder.addObject(obj)
                # Verify global placement matches the STEP shape before saving.
                check_shape = Part.getShape(obj)
                if not parent_global.isIdentity():
                    check_shape.Placement = parent_global * check_shape.Placement
                error = points(check_shape) - points(shapes[row["name"]])
                worst = max(worst, float(np.linalg.norm(error, axis=1).max()))
                if worst > 2 * FIT_MM:
                    raise SystemExit(f"{row['name']}: placed shape is off by {worst:g} mm")
        print(f"{variant}: {len(rows)} parts in {time.time() - started:.1f} s", flush=True)

    # Alternative skins start hidden. A dedicated static Plate includes its fitted cover.
    # In pose mode, static neutral
    # Wiring and Reference layers are also hidden by default since they cannot deform.
    for name, item in folders.items():
        if item.getParentGeoFeatureGroup() is None:
            if name.startswith("skin_"):
                item.Visibility = plate
            elif pose_mode and name in ("wiring", "reference"):
                item.Visibility = False
                item.setEditorMode("Placement", 1)
    masters.Visibility = False

    everything = [(r, m["variant"]) for _, m, rows in sets for r in rows]
    cat_counts = Counter(classify(r, v)[1] for r, v in everything)
    real_count = cat_counts["real"]
    wiring_count = cat_counts["wiring"]
    ref_count = cat_counts["keepout"] + cat_counts["drive_reference"] + cat_counts["reference"]
    skin_count = cat_counts["skin"]
    skin_summary = f", {skin_count} skin" if skin_count else ""

    failed = [f"{m['variant']}: {e}" for _, m, _ in sets for e in m["errors"]]
    if failed or any(m["diagnostic"] for _, m, _ in sets):
        sources += ["", "INTERIM: some exports were incomplete. Left out:", *(failed or ["nothing listed"])]
    readme_tpl = README_POSE if pose_mode else README_STATIC
    note.Text = readme_tpl.format(
        revision=args.revision,
        variant=base["variant"],
        pose=base["pose"],
        profile=base.get("profile", "baseline"),
        count=len(everything),
        real_count=real_count,
        wiring_count=wiring_count,
        ref_count=ref_count,
        skin_summary=skin_summary,
        solids=sum(r["solids"] for r, _ in everything),
        sources="\n".join(sources),
    )
    doc.License = doc.LicenseURL = ""  # FreeCAD would claim "All rights reserved"
    doc.Comment = (
        "Articulated derived solids (20-DOF VarSet + native Placement expressions). "
        "The parametric geometry source is the Python/CadQuery project."
        if pose_mode
        else "Derived solids. The parametric source is the Python/CadQuery project."
    )
    doc.recompute()
    view = gui.getDocument(doc.Name).ActiveView
    view.viewIsometric()
    view.fitAll()
    out.parent.mkdir(parents=True, exist_ok=True)
    doc.saveAs(str(out))
    links = sum(o.TypeId == "App::Link" for o in doc.Objects)
    datums = sum("BodyName" in o.PropertiesList for o in doc.Objects)
    print(
        f"{out} [{args.mode}]: {len(everything)} parts ({real_count} real, {wiring_count} wiring, "
        f"{ref_count} ref{skin_summary}), {links} links to {shared} shared solids, "
        f"{datums} datum subassemblies, worst placement error {worst:.1e} mm, "
        f"{out.stat().st_size / 1e6:.1f} MB"
    )
    print(f"colours restored from the manifest: {len(recoloured)}")
    for error in failed:
        print(f"interim, left out: {error}")
    return 0


# --- Check ------------------------------------------------------------------
def mesh(shape, chord):
    """Surface points and enclosed volume from a triangle mesh."""
    import numpy as np

    vertices, faces = shape.copy().tessellate(chord)
    vertices = np.array([tuple(v) for v in vertices])
    a, b, c = np.moveaxis((vertices - vertices.mean(0))[np.array(faces)], 1, 0)
    return vertices, float((a * np.cross(b, c)).sum() / 6)


def check_pose_kinematics(app, doc, base_manifest):
    """Verify VarSet, PoseControl, hidden static layers, and 20-DOF serial-chain FK."""
    errors = []
    varset = doc.getObject("JointPose")
    sheet = doc.getObject("PoseControl")
    if varset is None or varset.TypeId != "App::VarSet":
        return {"enabled": False}, ["missing JointPose App::VarSet"]
    if sheet is None or sheet.TypeId != "Spreadsheet::Sheet":
        errors.append("missing PoseControl Spreadsheet::Sheet")

    # Verify static non-deforming layers are suppressed by default in pose mode.
    for static_name in ("wiring", "reference"):
        obj = doc.getObject(static_name)
        if obj is not None and obj.Visibility:
            errors.append(f"{static_name}: expected hidden by default in pose mode")
    for obj in doc.Objects:
        if obj.Name.startswith("skin_") and obj.getParentGeoFeatureGroup() is None and obj.Visibility:
            errors.append(f"{obj.Name}: expected hidden by default in pose mode")

    # Verify all 20 joint properties exist and start at 0 deg.
    for jname, _, _, _ in JOINT_CHAIN:
        if jname not in varset.PropertiesList:
            errors.append(f"JointPose missing property {jname}")
        else:
            val = float(getattr(varset, jname).getValueAs("deg"))
            if abs(val) > 1e-9:
                errors.append(f"JointPose.{jname}: expected 0 deg at neutral, got {val}")

    if sheet is not None:
        status = str(sheet.get("B23"))
        if status != "ALL_AXES_WITHIN_BOUNDS":
            errors.append(f"PoseControl neutral status unexpected: {status}")
        wire_status = str(sheet.get("B25"))
        if wire_status != "NEUTRAL_WIRES_VALID":
            errors.append(f"PoseControl neutral wire status unexpected: {wire_status}")

    # Verify pose locks (read-only Placement) on Palm and all 20 articulated links.
    locked_ok = True
    for body_name in ("palm", *(j[0] for j in JOINT_CHAIN)):
        fname = "mechanism_palm" if body_name == "palm" else f"link_{body_name}"
        fobj = doc.getObject(fname)
        if fobj is not None and "ReadOnly" not in fobj.getEditorMode("Placement"):
            locked_ok = False
            errors.append(f"{fname}: Placement is not pose-locked (ReadOnly)")

    body_frames = base_manifest.get("world_from_body") or {}
    body_placements = {k: matrix_to_placement(app, m) for k, m in body_frames.items()}
    limits = base_manifest.get("joint_limits_degrees") or {}

    # Sample all 20 actuations individually and verify full 21-body FK against analytical chain.
    worst_fk_pos, worst_fk_rot = 0.0, 0.0
    tested_joints = 0
    stale_wire_verified = False
    for jname, _, _, _ in JOINT_CHAIN:
        lo, hi = limits.get(jname, (-15.0, 45.0))
        # Pick a non-zero test angle well inside [lo, hi]
        test_angle = 15.0 if lo <= 15.0 <= hi else (hi * 0.5 if abs(hi) >= abs(lo) else lo * 0.5)
        if abs(test_angle) < 1.0:
            test_angle = hi if abs(hi) >= abs(lo) else lo
        setattr(varset, jname, test_angle)
        doc.recompute()
        if sheet is not None and not stale_wire_verified:
            if str(sheet.get("B25")) == "STALE_AT_NONZERO_POSE_KEEP_HIDDEN":
                stale_wire_verified = True
        expected = analytical_fk(app, body_placements, {jname: test_angle})
        for body_name, exp_pl in expected.items():
            fname = "mechanism_palm" if body_name == "palm" else f"link_{body_name}"
            fobj = doc.getObject(fname)
            if fobj is None:
                errors.append(f"missing articulated folder {fname}")
                continue
            pos_err, rot_err = placement_error(fobj.getGlobalPlacement(), exp_pl)
            worst_fk_pos = max(worst_fk_pos, pos_err)
            worst_fk_rot = max(worst_fk_rot, rot_err)
            if pos_err > FK_POS_MM or rot_err > FK_ROT_RAD:
                errors.append(
                    f"actuation {jname}={test_angle:g}deg -> {fname} off by {pos_err:.3e} mm, {rot_err:.3e} rad"
                )
        setattr(varset, jname, 0.0)
        tested_joints += 1
    doc.recompute()
    if sheet is not None and not stale_wire_verified:
        errors.append("PoseControl Static_Wires_Status did not flag stale wires at non-zero pose")

    psheet = doc.getObject("StagedPaths")
    staged_rows = 0
    staged_authority = None
    if psheet is not None:
        # Support both new authority-header layout (data starts row 6) and legacy layout (row 2).
        try:
            a1 = str(psheet.get("A1"))
        except Exception:
            a1 = ""
        start_row = 6 if a1 == "Authority_Status" else 2
        if a1 == "Authority_Status":
            try:
                staged_authority = str(psheet.get("B1"))
            except Exception:
                staged_authority = ""
        while True:
            try:
                val = psheet.get(f"A{staged_rows + start_row}")
                if not str(val).strip():
                    break
                staged_rows += 1
            except Exception:
                break

    info = {
        "enabled": True,
        "joints_actuated": tested_joints,
        "pose_locks_ok": locked_ok,
        "stale_wire_notice_verified": stale_wire_verified,
        "staged_paths_rows": staged_rows,
        "staged_paths_authority": staged_authority,
        "worst_fk_position_mm": worst_fk_pos,
        "worst_fk_rotation_rad": worst_fk_rot,
    }
    return info, errors


def _step_digest(path, manifest, rows, readme):
    """Use precisely the export recorded at build time, including for skin overlays."""
    step = path / manifest["step"]
    with step.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    prefix = f"{manifest['variant']}: "
    sources = [line for line in readme.splitlines() if line.startswith(prefix) and ", STEP sha256 " in line]
    if sources != [f"{prefix}{len(rows)} parts, STEP sha256 {digest}"]:
        raise ValueError("STEP identity differs from the saved source record")
    return digest


def _registered_volume(path, row):
    """Measure the signed volume of the registered binary STL, never guess its sign."""
    import numpy as np

    raw = (path / _check_stl_path(path, row)).read_bytes()
    if hashlib.sha256(raw).hexdigest() != row.get("stl_sha256"):
        raise ValueError("STL digest mismatch")
    count = int.from_bytes(raw[80:84], "little")
    if count == 0 or count != row["triangles"] or len(raw) != 84 + 50 * count:
        raise ValueError("STL triangle count or size mismatch")
    # Each record contains 12 normal bytes, three float32 vertices, then two attribute bytes.
    xyz = np.ndarray((count, 3, 3), "<f4", raw, 96, (50, 12, 4)).astype(float)
    transform = np.asarray(row["world_from_stl"])
    placed = xyz.reshape(-1, 3) @ transform[:3, :3].T + transform[:3, 3]
    bounds = np.array([placed.min(0), placed.max(0)])
    if not np.allclose(bounds, row["bounds_mm"], atol=BOUNDS_MM, rtol=0):
        raise ValueError("registered STL world bounds mismatch")
    a, b, c = np.moveaxis(xyz - xyz.mean(axis=(0, 1)), 1, 0)
    volume = float((a * np.cross(b, c)).sum() / 6)
    gap = abs(volume / row["volume_mm3"] - 1)
    # Same 0.5% ceiling as handcad.export_mesh.write_stl. Also reproduce its measured gap.
    if not (volume > 0 and gap <= 0.005 and math.isclose(gap, row["stl_volume_relative_error"], abs_tol=1e-10)):
        raise ValueError("registered STL volume mismatch")
    return volume


def _spline_bound(a, b, axes):
    """Bound world displacement between two corresponding rational splines in mm."""
    import numpy as np

    p, q = np.array(a.getPoles(), float), np.array(b.getPoles(), float)
    u, v = np.array(a.getWeights()), np.array(b.getWeights())
    if p.shape != q.shape or u.shape != v.shape or u.shape != p.shape[:-1] or min(u.min(), v.min()) <= 0:
        raise ValueError("incompatible control nets")
    # Map corresponding knot spans linearly. At each de Boor level the change in
    # blend fraction is bounded by the largest relative change in span length.
    blend = 0.0
    for axis in axes:
        degree = getattr(a, axis + "Degree")
        if (degree != getattr(b, axis + "Degree")
                or getattr(a, "is" + axis + "Periodic")() != getattr(b, "is" + axis + "Periodic")()
                or getattr(a, "get" + axis + "Multiplicities")() != getattr(b, "get" + axis + "Multiplicities")()):
            raise ValueError("spline basis changed")
        x, y = (np.diff(getattr(g, "get" + axis + "Knots")()) for g in (a, b))
        if x.shape != y.shape or not (np.all(x > 0) and np.all(y > 0)):
            raise ValueError("invalid knot spans")
        blend += degree * np.max(abs(x - y) / np.minimum(x, y))
    # Positive rational weights keep the image in the control hull. Bound the
    # change in normalized coefficients using its diameter and minimum weight.
    pole = np.max(np.linalg.norm(p - q, axis=-1))
    diameter = np.linalg.norm(np.ptp(q.reshape(-1, 3), axis=0))
    bound = pole + diameter * (np.max(abs(u - v)) + 2 * blend * v.max()) / u.min()
    if not math.isfinite(bound) or bound > FIT_MM:
        raise ValueError(f"STEP boundary differs by up to {bound:g} mm")
    return float(bound)


def _brep_pair(native, step, row):
    """Check closed solids in their assembled frames, without alignment or re-fitting."""
    import numpy as np

    def topology(s):
        def wire(w):
            return w.Orientation, [(e.Orientation, e.Degenerated) for e in w.Edges]

        def face(f):
            return f.Orientation, [wire(w) for w in f.Wires]

        return [(shell.Orientation, [face(f) for f in shell.Faces]) for shell in s.Shells]

    for shape in (native, step):
        if (not shape.isValid() or not shape.Solids or len(shape.Solids) != row["solids"]
                or not all(s.isClosed() and s.Volume > 0 for s in shape.Solids)):
            raise ValueError("invalid, open or missing solid")
    # Pair like integrals per constituent so quadrature bias cancels but opposite
    # changes in different solids cannot cancel. Check all oriented boundaries too.
    delta = 0.0
    bound = 0.0
    for a, b in zip(native.Solids, step.Solids):
        if a.Orientation != b.Orientation or topology(a) != topology(b):
            raise ValueError("STEP trim topology mismatch")
        delta += abs(a.Volume - b.Volume)
        x, y = a.toNurbs(), b.toNurbs()
        for f, g in zip(x.Faces, y.Faces, strict=True):
            bound = max(bound, _spline_bound(f.Surface, g.Surface, ("U", "V")))
        for e, h in zip(x.Edges, y.Edges, strict=True):
            if not e.Degenerated:
                bound = max(bound, _spline_bound(e.Curve, h.Curve, ("",)))
    # Check physical trim extents as well as the supporting curves and surfaces.
    features = float(np.linalg.norm(points(native) - points(step), axis=1).max())
    if not (features <= FIT_MM and delta <= max(VOLUME_ABS, VOLUME_REL * row["volume_mm3"])):
        raise ValueError("STEP trim or constituent volume mismatch")
    return {"brep_delta_mm3": delta, "spline_bound_mm": bound, "feature_delta_mm": features}


def _volume_pair(path, row, native, step, measured):
    registered = _registered_volume(path, row)
    evidence = _brep_pair(native, step, row)
    reference = mesh(step, 0.005)[1]
    delta = abs(measured - reference)
    if not (measured > 0 and reference > 0 and delta <= MESH_VOLUME_REL * row["volume_mm3"]):
        raise ValueError("same-resolution STEP mesh volume mismatch")
    return dict(evidence, registered_stl_mm3=registered, native_mesh_mm3=measured,
                step_mesh_mm3=reference, mesh_delta_mm3=delta, stl_sha256=row["stl_sha256"])


def _legacy_target(row, measured):
    """Original unsigned STL-gap comparator, retained only for the discrepancy record."""
    gap = row["stl_volume_relative_error"]
    return min((row["volume_mm3"] * k for k in (1, 1 + gap, 1 - gap)), key=lambda v: abs(v - measured))


def check(args):
    """Reopen the file and compare every part, datum (and pose-mode FK) with the exporter."""
    sets = load(args.exports, args.interim)
    app, _ = freecad()
    import numpy as np
    import Part

    started = time.time()
    doc = app.openDocument(str(args.file.resolve()))
    opened = time.time() - started
    pose_mode = doc.getObject("JointPose") is not None
    errors, by_mesh, worst, valid, surface = [], [], Counter(), {}, {}
    pending, evidence, step_digests = {}, {}, {}
    readme = getattr(doc.getObject("README"), "Text", "")
    for path, manifest, part in sets:
        variant = manifest["variant"]
        try:
            step_digests[variant] = _step_digest(path, manifest, part, readme)
        except (ValueError, OSError) as exc:
            errors.append(f"{variant}: {exc}")
        if not args.interim:
            for row in part:
                if not row.get("stl") or not HEX64.fullmatch(row.get("stl_sha256") or ""):
                    errors.append(f"{row['name']}: missing registered STL")
                elif variant != "working":  # load() already verifies working export bytes
                    _check_stl_path(path, row, verify_hash=True)
    rows = {r["name"]: (r, m["variant"]) for _, m, part in sets for r in part}
    actual = {o.Name: o for o in doc.Objects if "PartMaterial" in o.PropertiesList}
    errors += [f"missing {n}" for n in sorted(rows.keys() - actual.keys())]
    errors += [f"unexpected {n}" for n in sorted(actual.keys() - rows.keys())]

    # Reject any scripted/live FeaturePython objects that could fail or run code on open.
    scripted = [o.Name for o in doc.Objects if "Python" in o.TypeId]
    if scripted:
        errors.append(f"unexpected scripted objects: {scripted[:5]}")

    with zipfile.ZipFile(args.file) as archive:
        errors += [f"{n}: contains a local path" for n in archive.namelist() if LOCAL.search(archive.read(n))]

    # Verify datum placements on Palm and every Link App::Part against world_from_body.
    base = sets[0][1]
    body_frames = base.get("world_from_body") or {}
    datum_checked = 0
    worst_datum_pos, worst_datum_rot = 0.0, 0.0
    for body_name, mat4 in sorted(body_frames.items()):
        folder_name = "mechanism_palm" if body_name == "palm" else f"link_{body_name}"
        folder_obj = doc.getObject(folder_name)
        if folder_obj is None:
            if any(
                r["link"] == body_name and classify(r, v)[0] == "mechanism"
                for r, v in rows.values()
            ):
                errors.append(f"missing datum folder {folder_name}")
            continue
        expected_pl = matrix_to_placement(app, mat4)
        pos_err, rot_err = placement_error(folder_obj.getGlobalPlacement(), expected_pl)
        worst_datum_pos = max(worst_datum_pos, pos_err)
        worst_datum_rot = max(worst_datum_rot, rot_err)
        datum_checked += 1
        if pos_err > DATUM_POS_MM or rot_err > DATUM_ROT_RAD:
            errors.append(f"{folder_name}: datum placement off by {pos_err:.3e} mm, {rot_err:.3e} rad")

    lo, hi = [1e9] * 3, [-1e9] * 3
    by_category = Counter()
    for name in sorted(rows.keys() & actual.keys()):
        (row, variant), obj = rows[name], actual[name]
        expected_top, expected_cat = classify(row, variant)
        by_category[expected_cat] += 1
        chain, node = [], obj
        while node := node.getParentGeoFeatureGroup():
            chain.append(node.Name)
        shape = Part.getShape(obj)
        if chain:
            shape.Placement = doc.getObject(chain[0]).getGlobalPlacement() * shape.Placement
        source = obj.LinkedObject if obj.TypeId == "App::Link" else obj
        if source.Name not in valid:
            # Mesh each distinct solid once, then place its points for every copy.
            valid[source.Name] = source.Shape.isValid()
            local = source.Shape.copy()
            local.Placement = app.Placement()
            surface[source.Name] = mesh(local, 0.05)[0]
        # FreeCAD's bounding boxes are loose on splines, so use surface points.
        m = np.array(shape.Placement.Matrix.A).reshape(4, 4)
        vertices = surface[source.Name] @ m[:3, :3].T + m[:3, 3]
        bounds = [vertices.min(0).tolist(), vertices.max(0).tolist()]
        expected = row["volume_mm3"]
        volume, allowed = shape.Volume, max(VOLUME_ABS, VOLUME_REL * expected)
        if not (math.isfinite(volume) and volume > 0 and math.isfinite(expected) and expected > 0):
            errors.append(f"{name}: invalid volume")
        elif abs(volume - expected) > allowed:
            # Retain the old cross-tessellator discrepancy for diagnosis. Certify
            # these parts separately against their named STEP and registered STL.
            volume, allowed = mesh(shape, 0.005)[1], MESH_VOLUME_REL * expected
            expected = _legacy_target(row, volume)
            pending[name] = shape.copy(), volume
            evidence[name] = {"legacy_delta_mm3": abs(volume - expected), "mesh_limit_mm3": allowed}
        lo, hi = list(map(min, lo, bounds[0])), list(map(max, hi, bounds[1]))
        off = {
            "volume_mm3": abs(volume - expected),
            "centre_mm": (shape.CenterOfGravity - app.Vector(*row["center_mm"])).Length,
            "bounds_mm": max(abs(a - b) for p, q in zip(bounds, row["bounds_mm"]) for a, b in zip(p, q)),
        }
        for key, value in off.items():
            worst[key] = max(worst[key], value)
        colour = source.ViewObject.ShapeColor[:3]
        actual_cat = getattr(obj, "PartCategory", None)
        actual_ref = getattr(obj, "IsReference", None)
        wrong = [
            text
            for text, bad in {
                "folder": not chain or chain[-1] != expected_top,
                "label": obj.Label != name,
                "invalid solid": not valid[source.Name],
                "solid count": len(shape.Solids) != row["solids"],
                "material or link": (
                    obj.PartMaterial, obj.PartProcess, obj.MovingLink, obj.PartGroup, getattr(obj, "SourceSTL", "")
                )
                != (row["material"], row["process"], row["link"], row["group"], row.get("stl") or ""),
                "category or reference flag": (actual_cat, actual_ref)
                != (expected_cat, row["process"] == "reference"),
                "colour": any(abs(a - b) > 0.003 for a, b in zip(colour, rgb(row))),
                "volume": name not in pending and off["volume_mm3"] > allowed,
                "centre": off["centre_mm"] > CENTRE_MM,
                "bounds": off["bounds_mm"] > BOUNDS_MM,
            }.items()
            if bad
        ]
        if wrong:
            errors.append(f"{name}: {', '.join(wrong)} {off}")

    pose_report = {"enabled": False}
    if pose_mode:
        pose_report, pose_errors = check_pose_kinematics(app, doc, base)
        errors.extend(pose_errors)

    # Avoid opening the full native assembly and its imported STEP together.
    links = sum(o.TypeId == "App::Link" for o in actual.values())
    app.closeDocument(doc.Name)
    for path, manifest, part in sets:
        selected = [r for r in part if r["name"] in pending]
        if not selected or manifest["variant"] not in step_digests:
            continue
        refs, _ = read_step(app, path / manifest["step"], selected)
        if _step_digest(path, manifest, part, readme) != step_digests[manifest["variant"]]:
            raise SystemExit("STEP source changed during check")
        for row in selected:
            name = row["name"]
            shape, volume = pending[name]
            try:
                evidence[name].update(_volume_pair(path, row, shape, refs[name], volume))
                by_mesh.append(name)
            except (ValueError, OSError, RuntimeError) as exc:
                errors.append(f"{name}: volume verification failed ({exc})")
    if set(pending) != set(by_mesh):
        errors.append(f"unverified volume: {sorted(set(pending) - set(by_mesh))}")

    report = {
        "file": args.file.name,
        "file_sha256": hashlib.sha256(args.file.read_bytes()).hexdigest(),
        "source_step_sha256": step_digests,
        "source_manifest_sha256": {
            m["variant"]: hashlib.sha256((path / "manifest.json").read_bytes()).hexdigest() for path, m, _ in sets
        },
        "mode": "pose" if pose_mode else "static",
        "freecad": ".".join(app.Version()[:3]),
        "open_seconds": round(opened, 2),
        "parts": len(actual),
        "by_variant": dict(Counter(v for _, v in rows.values())),
        "by_category": dict(by_category),
        "solids": sum(r["solids"] for r, _ in rows.values()),
        "distinct_solids_checked": len(valid),
        "links": links,
        "datum_subassemblies_checked": datum_checked,
        "worst_datum_error": {"position_mm": worst_datum_pos, "rotation_rad": worst_datum_rot},
        "pose_kinematics": pose_report,
        "bounds_mm": [[round(v, 3) for v in lo], [round(v, 3) for v in hi]],
        "worst_difference_from_manifest": dict(worst),
        "volume_confirmed_by_mesh": sorted(by_mesh),
        "volume_comparisons": evidence,
        "left_out_by_interim_exports": [e for _, m, _ in sets for e in m["errors"]],
        "errors": errors,
    }
    text = json.dumps(report, indent=2)
    if args.report:
        args.report.write_text(text + "\n")
    print(text)
    return 1 if errors else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    commands = parser.add_subparsers(required=True)
    for run in (build, check):
        command = commands.add_parser(run.__name__, help=run.__doc__)
        command.add_argument("file", type=Path)
        command.add_argument("exports", nargs="+")
        command.add_argument("--plate-static", action="store_true",
                             help="exact neutral 412 + 443 pair, using only the complete Plate STEP")
        command.add_argument("--interim", action="store_true", help="accept incomplete diagnostic exports")
        command.set_defaults(run=run)
        if run is build:
            command.add_argument("--revision", required=True, help="label for this design revision")
            command.add_argument(
                "--mode",
                choices=("static", "pose"),
                default="static",
                help="static: exact export snapshot; pose: 20-DOF articulated serial-chain hand",
            )
            command.add_argument(
                "--profile-json",
                type=Path,
                help="optional profile.json to include checked named presets in PoseControl spreadsheet",
            )
            command.add_argument(
                "--waypoints-json",
                type=Path,
                help="optional slim/reach/results/waypoints.json to include pregrasp presets and StagedPaths sheet",
            )
            command.add_argument(
                "--allowlist-json",
                type=Path,
                help="optional slim/architecture/motion_allowlist.json for fail-closed StagedPaths authority",
            )
            command.add_argument(
                "--inventory-json",
                type=Path,
                help="optional slim/architecture/motion_inventory.json pinned inventory for fail-closed authority",
            )
        else:
            command.add_argument("--report", type=Path)
    args = parser.parse_args()
    try:
        if args.plate_static:
            args.exports = PlateStaticPair(args)
        code = args.run(args)
    except SystemExit as stop:
        print(f"error: {stop}")
        code = 2
    except Exception:
        traceback.print_exc()
        code = 2
    for folder in CLEANUP:
        shutil.rmtree(folder, ignore_errors=True)
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)          # skip FreeCAD's window teardown, which needs a display


if __name__ == "__main__":
    # FreeCAD's start-up scripts delete names from __main__, so run as a module.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import hand20_freecad

    hand20_freecad.main()
