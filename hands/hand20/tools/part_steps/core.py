"""Cut fabricated parts out of strict neutral exports and audit every file."""

from __future__ import annotations

import hashlib
import json
import subprocess
from importlib import import_module
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np

from . import cad

SCHEMA = "hand20.part_steps.v1"
PROFILES = {
    # handcad package holding the assembly, module with frames, source roots
    "baseline": ("handcad", "handcad.skeleton", ("handcad", "config")),
    "slim": ("slim", "slim.profile", ("handcad", "config", "slim")),
}
FABRICATED = ("print", "machine", "cast", "textile")
EXCLUDED = {
    "buy": "purchased item",
    "reference": "reference geometry, wire or keepout, not a part to make",
}
LABELS = {
    "prototype": "PROTOTYPE, for fit checks only",
    "fabrication": "FABRICATION CANDIDATE, review before ordering",
}
NOT_CHECKED = [
    "tolerances, surface finish and machinability",
    "clearance, strength and fit to a measured motor or fastener",
    "print shrinkage, mould design, draft and textile flat patterns",
]
MESH_TOLERANCE = 0.05  # mm between CAD limits and the exported mesh limits


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_revision(root, profile):
    """Digest the code and configuration that define the geometry."""
    digest = hashlib.sha256()
    names = []
    for top in PROFILES[profile][2]:
        for path in sorted((root / top).rglob("*")):
            name = path.relative_to(root)
            if path.suffix in (".py", ".json") and not {"tests", "docs"} & set(name.parts):
                names.append(name.as_posix())
                digest.update(f"{name.as_posix()}\0{sha256(path)}\n".encode())
    git = subprocess.run(
        ["git", "describe", "--always", "--dirty", "--exclude=*"],
        cwd=root, capture_output=True, text=True, check=False,
    )
    return {
        "sha256": digest.hexdigest(),
        "files": len(names),
        "git": git.stdout.strip() or None if git.returncode == 0 else None,
    }


class Export:
    """One strict neutral export folder, checked against its own manifest."""

    def __init__(self, folder, profile, variant, partial):
        assembly = import_module(f"{PROFILES[profile][0]}.assembly")
        skeleton = import_module(PROFILES[profile][1])
        self.folder, self.variant = folder, variant
        path = folder / "manifest.json"
        if not path.is_file():
            raise ValueError(f"no strict export at {folder}")
        data = self.data = json.loads(path.read_text())
        config = json.dumps(skeleton.CONFIG, sort_keys=True).encode()
        whole = list(assembly.selection(variant))
        faults = {
            "not a hand20.export.v1 manifest": data.get("schema") != "hand20.export.v1",
            f"not a {profile} export": data.get("profile", "baseline") != profile,
            f"not the {variant} variant": data.get("variant") != variant,
            "diagnostic export": data.get("diagnostic") is not False,
            "export has errors": data.get("errors") != [],
            "not neutral": data.get("pose") != "neutral"
            or any(data.get("joint_degrees", {"": 1}).values()),
            "not in mm": data.get("units") != "mm",
            "stale skeleton": data.get("skeleton_sha256") != hashlib.sha256(config).hexdigest(),
            "only some modules, use --partial": not partial and data.get("modules") != whole,
        }
        if found := [name for name, bad in faults.items() if bad]:
            raise ValueError(f"{folder}: {', '.join(found)}")
        self.modules = data["modules"]
        self.rows = {row["name"]: row for row in data["parts"]}
        if unknown := {r["process"] for r in data["parts"]} - {*FABRICATED, *EXCLUDED}:
            raise ValueError(f"unknown processes {sorted(unknown)}")
        self.made = [n for n, r in self.rows.items() if r["process"] in FABRICATED]
        self.digests = {"manifest_sha256": sha256(path),
                        "step_sha256": sha256(folder / data["step"])}
        frames = {k: t.tolist() for k, t in skeleton.frames().items()}
        shapes = cad.read_assembly(folder / data["step"])
        if set(shapes) != set(self.rows):
            raise ValueError(f"{folder}: STEP and manifest list different parts")
        self.parts = {}
        for name in self.made:
            row = self.rows[name]
            part = self.parts[name] = cad.Measured(shapes[name])
            limits = np.abs(np.subtract(part.bounds(), row["bounds_mm"])).max()
            if limits > MESH_TOLERANCE:
                # Trimmed BSpline lofts can overshoot AddOptimal via untrimmed poles;
                # fall back to fine surface tessellation with the same strict tolerance.
                limits = np.abs(np.subtract(part.mesh_bounds(), row["bounds_mm"])).max()
            if (
                not part.valid
                or part.solids != row["solids"]
                or abs(part.volume - row["volume_mm3"]) > cad.volume_tolerance(part.volume)
                or np.abs(part.centre - row["center_mm"]).max() > cad.CENTRE_TOLERANCE
                or limits > MESH_TOLERANCE
                or not np.allclose(row["world_from_stl"], frames[row["link"]], atol=1e-9)
                or sha256(folder / row["stl"]) != row["stl_sha256"]
            ):
                raise ValueError(f"{name}: assembly.step, STL and manifest disagree")
            if "included_in" in row["meta"]:
                raise ValueError(f"{name}: part of a purchased item, cannot be fabricated")

    def check_source(self, sources, built):
        """Compare with freshly built geometry, so an old export cannot pass.

        `built` keeps measurements of mechanism parts shared between variants."""
        sources = {p.name: p for p in sources}
        if set(sources) != set(self.rows):
            changed = sorted(set(sources) ^ set(self.rows))
            raise ValueError(f"stale {self.variant} export, parts changed: {changed[:6]}")
        self.source_delta = {}
        for name in self.made:
            part, row = sources[name], self.rows[name]
            for key in ("link", "process", "material", "color", "group", "meta"):
                if json.loads(json.dumps(getattr(part, key))) != row[key]:
                    raise ValueError(f"stale {self.variant} export, {name}: {key} changed")
            try:
                if part not in built:
                    built[part] = cad.Measured(part.shape)
                self.source_delta[name] = self.parts[name].compare(built[part])
            except ValueError as exc:
                raise ValueError(f"stale {self.variant} export, {name}: {exc}") from exc


def _flags(row, root):
    meta, process = row["meta"], row["process"]
    drawing = meta.get("drawing")
    tests = {
        "nominal_size_no_tolerances": True,
        "thread_not_modelled": "thread" in meta,
        "confirm_on_sample": "uncertainty" in meta,
        "no_shrink_allowance": process in ("print", "cast"),
        "no_mould_or_draft": process == "cast",
        "no_flat_pattern": process == "textile",
        "several_solids": row["solids"] > 1,
        "no_drawing": not (drawing and (root / drawing).is_file()),
    }
    return [name for name, on in tests.items() if on]


def _write_part(out, export, name, label, root):
    row, reference = export.rows[name], export.parts[name]
    world = np.array(row["world_from_stl"])
    local = cad.moved(reference.shape, np.linalg.inv(world))
    path = out / f"{name}.step"
    # Slashes and quotes never occur in names, labels or variants.
    profile = export.data.get("profile", "baseline")
    cad.write_part(path, local, name, row["color"],
                   f"HAND20 {profile} {export.variant} {name}. {LABELS[label]}")
    reopened = cad.read_part(path, name)
    try:
        delta = cad.Measured(cad.moved(reopened, world)).compare(reference)
    except ValueError as exc:
        raise ValueError(f"{name}: reopened STEP does not match the assembly, {exc}") from exc
    measured = cad.Measured(reopened)
    return measured, {
        **{k: row[k] for k in ("name", "link", "group", "builder", "process", "material",
                               "color", "solids", "pose_mode", "meta")},
        "file": path.name,
        "sha256": sha256(path),
        "label": label,
        "units": "mm",
        "volume_mm3": measured.volume,
        "faces": len(measured.faces),
        "bbox_link_mm": measured.bounds(),
        "bbox_world_mm": reference.bounds(),
        "world_from_step": world.tolist(),
        "step_from_world": np.linalg.inv(world).tolist(),
        "flags": _flags(row, root),
        "delta_from_assembly": delta,
        "delta_assembly_from_source": export.source_delta[name],
    }


def _mark_repeats(measured, rows):
    """Point repeated parts at the first file with the same shape in its link frame."""
    first = []
    for row in rows:
        row["same_shape_as"] = None
        for other in first:
            if all(row[k] == other[k] for k in ("process", "material", "color")):
                try:
                    measured[row["name"]].compare(measured[other["name"]])
                except ValueError:
                    continue
                row["same_shape_as"] = other["name"]
                break
        else:
            first.append(row)
    return len(first)


def _write_variant(out, export, mechanism, profile, label, source, root):
    out.mkdir(parents=True)
    shared = {}
    if export is not mechanism:
        # Both exports matched the same freshly built parts, so one file serves both.
        shared = {n: f"../mechanism/{n}.step" for n in export.made if n in mechanism.parts}
    measured, rows = {}, []
    for name in export.made:
        if name not in shared:
            measured[name], row = _write_part(out, export, name, label, root)
            rows.append(row)
    if not rows:
        raise ValueError(f"{export.variant}: no fabricated parts in this export")
    unique = _mark_repeats(measured, rows)
    data = {
        "schema": SCHEMA,
        "profile": profile,
        "variant": export.variant,
        "complete": export.modules == list(
            import_module(f"{PROFILES[profile][0]}.assembly").selection(export.variant)
        ),
        "modules": export.modules,
        "label": label,
        "label_note": LABELS[label],
        "units": "mm",
        "pose": "neutral",
        "step_frame": "neutral frame of the part's link",
        "source": source,
        "export": {**export.digests, "skeleton_sha256": export.data["skeleton_sha256"]},
        "parts": rows,
        "unique_shapes": unique,
        "shared_parts": shared,
        "excluded": {
            process: {"reason": reason, "names": [
                n for n, r in export.rows.items() if r["process"] == process]}
            for process, reason in EXCLUDED.items()
        },
        "not_checked": NOT_CHECKED,
        "tolerances": {"face_mm": cad.FACE_TOLERANCE, "centre_mm": cad.CENTRE_TOLERANCE,
                       "volume": "larger of 0.001 mm3 and 1e-5 of the part"},
        "versions": {"cadquery": cq.__version__},
    }
    text = json.dumps(data, indent=2, sort_keys=True, allow_nan=False)
    (out / "manifest.json").write_text(text + "\n")
    return data


def _check_target(folder):
    """Replace only a folder this tool wrote, with nothing added to it."""
    if folder.is_symlink():
        raise ValueError(f"refusing symlink {folder}")
    if not folder.exists() or not any(folder.iterdir()):
        return
    old = folder / "manifest.json"
    data = json.loads(old.read_text()) if old.is_file() else {}
    if data.get("schema") != SCHEMA:
        raise ValueError(f"{folder} was not written by this tool")
    known = {"manifest.json": None, **{r["file"]: r["sha256"] for r in data["parts"]}}
    for path in folder.iterdir():
        if path.name not in known:
            raise ValueError(f"{folder} holds another file, {path.name}")
        if known[path.name] and sha256(path) != known[path.name]:
            raise ValueError(f"{path} was edited, move it before rebuilding")


def _export_folder(exports, variant):
    folder = exports / variant
    if not folder.exists() and variant == "mechanism" and (exports / "manifest.json").is_file():
        return exports
    return folder


def generate(profile, exports, out, variant="mechanism", *, label="prototype", partial=False,
             root=None):
    """Audit the exports, write all part files beside the target, then swap them in."""
    root = Path(root or Path(__file__).parents[2])
    assembly = import_module(f"{PROFILES[profile][0]}.assembly")
    if partial and label == "fabrication":
        raise ValueError("a partial hand cannot be labelled fabrication")
    # Every cover shares the mechanism files, so the mechanism always comes along.
    variants = assembly.VARIANTS if variant == "all" else tuple(
        dict.fromkeys(("mechanism", variant)))
    target = Path(out).absolute() / profile
    names = {v: f"{v}-partial" if partial else v for v in variants}
    if partial and variants != ("mechanism",):
        raise ValueError("--partial covers the mechanism only")
    for name in names.values():
        _check_target(target / name)
    source, mechanism, results = source_revision(root, profile), None, []
    cache, built = {}, {}
    target.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target, prefix=".parts-") as tmp:
        for v in variants:
            export = Export(_export_folder(Path(exports), v), profile, v, partial)
            export.check_source(assembly.collect(v, export.modules, cache=cache), built)
            mechanism = mechanism or export
            results.append(_write_variant(
                Path(tmp) / v, export, mechanism, profile, label, source, root))
        if source_revision(root, profile)["sha256"] != source["sha256"]:
            raise ValueError("source changed during the run, export again and rerun")
        for v, name in names.items():
            _check_target(target / name)
            if (target / name).exists():
                (target / name).rename(Path(tmp) / f"old-{v}")
            (Path(tmp) / v).rename(target / name)
    return results
