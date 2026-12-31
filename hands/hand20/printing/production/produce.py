"""Slice real HAND20 exports into checked, editable Kobra X projects. Offline, never contacts a printer."""

import argparse
import json
import re
import subprocess
import sys
import tempfile
from collections import defaultdict
from fnmatch import fnmatchcase
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import geometry
import kobra
import plan
import toolpaths
from production import preflight

RECIPES = {None: HERE / "recipes.json", "slim": HERE / "recipes-slim.json"}  # by manifest profile
CONFIG = HERE.parents[1] / "config/printer.json"
SUPPORT = {"none": None, "bed": "1", "part": "0"}  # value of support_on_build_plate_only
PRIVATE = re.compile(rb"/Users/|/private/|/var/folders|/tmp/|file://|[\w.]+@[\w-]+\.\w|plate_\d+\.gcode")
CORE = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
APP = str(kobra.APP / "MacOS/AnycubicSlicerNext")
LINK = "{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}path"


def recipe(name, sets):
    hits = [s for s in sets if any(fnmatchcase(name, m) for m in s["match"])]
    if len(hits) > 1:
        raise ValueError(f"{name}: matched by {[s['name'] for s in hits]}")
    return hits[0] if hits else None


def declared(meta):
    """Bed face stated by the CAD source, or None. Vectors and faces are in STL axes."""
    faces = set()
    if up := meta.get("print_up_local"):
        faces |= {k for k, v in geometry.AXES.items() if np.allclose(v, -np.array(up, float))} or {None}
    if face := meta.get("print_face"):
        faces.add(face.lower())
    if len(faces) > 1 or not faces <= geometry.AXES.keys():
        raise ValueError(f"unclear print direction {sorted(map(str, faces))}")
    return faces.pop() if faces else None


def book_for(folder, path):
    """Baseline and Slim reuse part names for different shapes, so the export picks its recipes."""
    if path is None:
        profile = json.loads((folder / "manifest.json").read_text()).get("profile")
        if profile not in RECIPES:
            raise ValueError(f"no recipes for profile {profile!r}")
        path = RECIPES[profile]
    book = json.loads(path.read_text())
    if book["schema"] != "hand20.recipes.v1":
        raise ValueError("unknown recipe schema")
    return path, book


def changes_for(support):
    """Slicer settings that differ from the shared base in config/printer.json."""
    changes = {"initial_layer_line_width": "0.42"}
    if support != "none":
        changes["support_on_build_plate_only"] = SUPPORT[support]
    return changes


def load(folder, book, trials):
    """Validate and orient with the parent planner, then group by recipe, spool and support."""
    data = json.loads((folder / "manifest.json").read_text())
    if data.get("profile") != book.get("profile"):
        raise ValueError(f"recipes for {book.get('profile')!r} used on export {data.get('profile')!r}")
    sets, chosen, down = book["sets"], {}, {}
    for row in data["parts"]:
        if not row["printable"]:
            continue
        name = row["name"]
        spec, face = recipe(name, sets), declared(row.get("meta") or {})
        if spec and face and spec.get("down") != face:
            raise ValueError(f"{name}: recipe puts {spec.get('down')} on the bed, the CAD says {face}")
        chosen[name] = spec
        if face := face or (spec or {}).get("down"):
            down[name] = face
    stated = set(down)
    report, found, _ = plan.inputs(folder, False, down, trials)
    groups = defaultdict(list)
    for (_, preset, color, review, material), items in found.items():
        for item in items:
            spec = chosen[item.info["name"]]
            item.info["orientation"] = (
                "recipe" if spec and spec.get("down")
                else "from the CAD, needs review" if item.info["name"] in stated
                else "automatic, needs review"
            )
            name, support = (
                (spec["name"], spec["support"]) if spec else ("unassigned", "bed" if review else "none")
            )
            if support not in SUPPORT:
                raise ValueError(f"unknown support mode {support}")
            groups[name, preset, color, material, support].append(item)
    order = [s["name"] for s in sets] + ["unassigned"]
    return report, dict(sorted(groups.items(), key=lambda g: (order.index(g[0][0]), g[0])))


def tint(src, dst, color):
    """Show the design colour. Leave plate names empty: slicer 2.0.0.3 crashes on them from the CLI."""
    with ZipFile(src) as archive, ZipFile(dst, "w", ZIP_DEFLATED) as out:
        for name in archive.namelist():
            data = archive.read(name)
            if name.endswith("project_settings.config"):
                settings = json.loads(data)
                settings["filament_colour"] = [color]
                data = json.dumps(settings, indent=4).encode()
            out.writestr(name, data)


def idle():
    """Leave an open slicer window alone, and never compete with another slice."""
    if subprocess.run(["pgrep", "-f", APP], capture_output=True, check=False, timeout=5).returncode != 1:
        raise RuntimeError("Anycubic Slicer Next is already running, close it or wait")


def affine(text):
    values = np.array([float(v) for v in text.split()]).reshape(4, 3)
    return values[:3], values[3]


def verify(project, items, preset, color):
    """Read the saved project back: contents, labels, spool, and every mesh in its bed position."""
    errors = []
    with ZipFile(project) as archive:
        for name in archive.namelist():
            if PRIVATE.search(archive.read(name)) or PRIVATE.search(name.encode()):
                errors.append(f"path, address or toolpath text in {name}")
        config = ET.fromstring(archive.read("Metadata/model_settings.config"))
        settings = json.loads(archive.read("Metadata/project_settings.config"))
        spool = [f"Anycubic {preset} @{kobra.MACHINE}"]
        if settings["filament_settings_id"] != spool or settings["filament_colour"] != [color]:
            errors.append("wrong spool preset or colour")
        if names := preflight.plate_names(project):
            errors.append(f"plate name {names} would crash the slicer")
        meta = {
            o.get("id"): {m.get("key"): m.get("value") for m in o.findall("metadata")}
            for o in config.findall("object")
        }
        root = ET.fromstring(archive.read("3D/3dmodel.model"))
        objects = {o.get("id"): o for o in root.iter(CORE + "object")}
        wanted = {p.info["name"]: p.mesh for p in items}
        placed = {}
        for entry in root.find(CORE + "build"):
            turn, move = affine(entry.get("transform"))
            uid = entry.get("objectid")
            name = meta[uid]["name"].removesuffix(".stl")
            if meta[uid]["extruder"] != "1":
                errors.append(f"{name}: assigned to spool {meta[uid]['extruder']}")
            points, triangles = [], 0
            for part in objects[uid].iter(CORE + "component"):
                own, shift = affine(part.get("transform"))
                model = ET.fromstring(archive.read(part.get(LINK).lstrip("/")))
                mesh = next(o for o in model.iter(CORE + "object") if o.get("id") == part.get("objectid"))
                xyz = [[float(v.get(k)) for k in "xyz"] for v in mesh.iter(CORE + "vertex")]
                points.append((np.array(xyz) @ own + shift) @ turn + move)
                triangles += sum(1 for _ in mesh.iter(CORE + "triangle"))
            if name in placed or name not in wanted:
                errors.append(f"unexpected or repeated object {name}")
                continue
            points = np.vstack(points)
            placed[name] = [points.min(0), points.max(0)]
            if triangles != len(wanted[name].faces) or not np.allclose(
                placed[name], wanted[name].bounds, atol=0.01
            ):
                errors.append(f"{name}: saved mesh or bed position differs from the plan")
    if placed.keys() != wanted.keys():
        errors.append(f"missing objects {sorted(wanted.keys() - placed.keys())}")
    return errors


def judge(info, seen, support, preset):
    """Split audit results into blockers and points that a person must inspect."""
    stop, look = [], []
    if seen["bodies"] != 1:
        stop.append(f"toolpaths form {seen['bodies']} separate bodies")
    if seen["floating"]:
        stop.append(f"{len(seen['floating'])} beads start in air, first at z {seen['floating'][0]['z_mm']}")
    if gaps := seen["missing_edge"]:
        worst = max(gaps, key=lambda r: r["mm2"])
        text = f"{len(gaps)} uncovered wall areas, largest {worst['mm2']} mm² at z {worst['z_mm']}"
        # A dropped wall repeats through the stack or is large. Lone specks go to review.
        (stop if worst["mm2"] >= 0.5 or len({g["z_mm"] for g in gaps}) >= 3 else look).append(text)
    shut = [h for h in seen["vertical_holes"] if h["clear_mm"] < 0.3]
    shut += [h for h in seen["horizontal_bores"] if h["slicer_clear_mm"] < 0.3]
    if shut:
        stop.append(f"{len(shut)} holes closed by extrusion")
    if any(h["support_inside"] for h in seen["horizontal_bores"]):
        stop.append("support enters a horizontal bore")
    if info["orientation"] != "recipe":
        look.append("orientation has no recipe, check it and record one")
    if info["poor_contact"]:
        look.append(f"poor bed contact, {info['contact_mm2']} mm²")
    if seen["overhang"]:
        worst = seen["overhang"][0]
        look.append(f"unsupported reach {worst['reach_mm']} mm at z {worst['z_mm']}, box {worst['box_mm']}")
    if seen["enclosed_support_mm3"] > 1:
        look.append(f"{seen['enclosed_support_mm3']} mm³ of support inside closed outlines, confirm it pulls out")
    if support != "none" and preset.startswith("TPU"):
        look.append("flexible part with supports, try removal on scrap")
    return stop, look


def inspect_code(code, items, support, preset, picture, title):
    """Audit and draw one sliced plate. Needs no slicer."""
    import preview

    layers = toolpaths.read(code, {i.info["name"] for i in items})
    audit, stop, look = {}, [], []
    for item in items:
        name = item.info["name"]
        audit[name] = toolpaths.audit(item, layers)
        for found, kind in zip(judge(item.info, audit[name], support, preset), (stop, look)):
            kind += [f"{name}: {s}" for s in found]
    preview.draw(layers, items, audit, picture, title)
    return {"audit": audit, "review": look, "preview": picture.name}, stop


def slice_set(items, preset, color, support, config, dest, title):
    changes = changes_for(support)
    with tempfile.TemporaryDirectory(prefix="hand20_") as tmp:
        root = Path(tmp)
        idle()
        result, expected = kobra.first(root, items, preset, config, support != "none", changes, None)
        errors = result["errors"]
        result["warnings"] = kobra.clean(root / "plate.3mf", root / "clean.3mf")
        project = root / "project.3mf"
        tint(root / "clean.3mf", project, color)
        if faults := verify(project, items, preset, color):
            result["errors"] = errors + ["project: " + e for e in faults]
            return result | {"review": []}  # never open a faulty project
        preflight.require(project)
        idle()
        code, log = kobra.run(root / "again", [project])
        check = kobra.inspect(code, items, expected)
        result["reslice"] = {"grams": check["grams"], "time": check["time"], "cli_messages": log}
        errors += ["reslice: " + e for e in check["errors"]]
        errors += [f"reslice changed {k}" for k in ("settings", "model_layer_counts") if result[k] != check[k]]
        if abs(result["grams"] - check["grams"]) > 0.02 * result["grams"]:
            errors.append("reslice mass changed by more than 2%")
        # Audit the re-sliced project, which is the file a person opens.
        found, stop = inspect_code(code, items, support, preset, dest.with_suffix(".png"), title)
        result |= found
        errors += stop
        if not errors:
            dest.write_bytes(project.read_bytes())
            result.update(project=dest.name, project_sha256=kobra.sha(dest))
    return result


def minutes(text):
    unit = {"d": 1440, "h": 60, "m": 1, "s": 1 / 60}
    return sum(int(n) * unit[u] for n, u in re.findall(r"(\d+)([dhms])", text))


def produce(args):
    path, book = book_for(args.export, args.recipes)
    report, groups = load(args.export, book, dict(args.trial_material))
    if args.only:
        if unknown := set(args.only) - {k[0] for k in groups}:
            raise ValueError(f"no printable parts in set {sorted(unknown)}")
        groups = {k: v for k, v in groups.items() if k[0] in args.only}
    args.out.mkdir(parents=True, exist_ok=True)
    if any(args.out.iterdir()):
        raise ValueError("choose an empty output directory")
    config = json.loads(CONFIG.read_text()) if args.slice else None
    report.update(schema="hand20.production.v1", recipes_sha256=kobra.sha(path), only=args.only)
    report.update(recipes=path.name, profile=book.get("profile"))
    errors, halted = [], False
    for (name, preset, color, material, support), parts in groups.items():
        for items, clearance in geometry.shelves(parts):
            title = f"{len(report['plates']) + 1:02}_{name}_{preset.replace(' ', '_')}_{color.lstrip('#')}"
            if any(i.info["trial_substitution"] for i in items):
                title += "_trial"
            plate = {
                "label": title,
                "set": name,
                "filament": preset,
                "source_material": material,
                "color": color,
                "support": support,
                "changes": changes_for(support) | {"enable_support": str(int(support != "none"))},
                "gap_mm": clearance,
                "parts": [i.info for i in items],
            }
            report["plates"].append(plate)
            print(title, f"{len(items)} parts, support {support}", flush=True)
            if not args.slice:
                continue
            if halted:
                plate["slice"] = {"errors": ["not attempted after an earlier slicer failure"], "review": []}
                errors.append(f"{title}: not attempted")
                continue
            try:
                result = slice_set(items, preset, color, support, config, args.out / f"{title}.3mf", title)
            except (ValueError, RuntimeError, OSError, KeyError, subprocess.TimeoutExpired) as error:
                halted = isinstance(error, (RuntimeError, subprocess.TimeoutExpired))
                result = {"errors": [f"{type(error).__name__}: {error}"], "review": []}
            plate["slice"] = result
            errors += [f"{title}: {e}" for e in result["errors"]]
            print(f"  {result.get('grams')} g, {result.get('time')}", flush=True)
            for kind in ("errors", "review"):
                for text in result[kind]:
                    print(f"  {'STOP' if kind == 'errors' else 'look'}  {text}", flush=True)
    done = [p["slice"] for p in report["plates"] if p.get("slice", {}).get("project")]
    report["total"] = {
        "projects": len(done),
        "grams": round(sum(s["grams"] for s in done), 2),
        "minutes": round(sum(minutes(s["time"]) for s in done), 1),
    }
    report["status"] = "failed" if errors else "sliced_for_review" if args.slice else "geometry_only"
    (args.out / "manifest.json").write_text(json.dumps(report, indent=1, allow_nan=False) + "\n")
    print(report["status"], report["total"])
    return int(bool(errors))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path, required=True, help="strict HAND20 export folder")
    parser.add_argument("--out", type=Path, required=True, help="new or empty folder")
    parser.add_argument("--slice", action="store_true", help="run Anycubic Slicer Next, macOS only")
    parser.add_argument("--only", action="append", metavar="SET", help="repeat to pick recipe sets")
    parser.add_argument("--recipes", type=Path, help="default follows the export profile")
    parser.add_argument("--trial-material", action="append", type=plan.pair, default=[], metavar="PA12=PETG")
    try:
        raise SystemExit(produce(parser.parse_args()))
    except (ValueError, OSError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")
