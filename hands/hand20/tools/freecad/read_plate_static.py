"""Independent FreeCAD reopen and nominal fit checks for a pinned static Plate.

Run with the same bundled Python as hand20_freecad.py. All negative controls
use in-memory copies or a reversible transform. The native project is never saved.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import sys
import traceback
import zipfile

if __package__:
    from . import hand20_freecad as core, plate_static as plate
else:
    import hand20_freecad as core
    import plate_static as plate


def world_shape(obj):
    import Part

    shape = Part.getShape(obj)
    parent = obj.getParentGeoFeatureGroup()
    if parent:
        shape.Placement = parent.getGlobalPlacement().multiply(shape.Placement)
    return shape


def ring(shape, xy, z, radius, surface):
    """Find an actual circular B-rep boundary, including its plane normal."""
    candidates = []
    for edge in shape.Edges:
        if edge.Degenerated:
            continue
        curve = edge.Curve
        if type(curve).__name__ != "Circle":
            continue
        x, y, height = curve.Center
        error = max(math.dist((x, y), xy), abs(height - z), abs(curve.Radius - radius),
                    abs(curve.Axis.x), abs(curve.Axis.y))
        candidates.append((error, x, y, height, curve.Radius))
    plate.require(candidates and min(candidates)[0] <= 1e-5, f"{surface} axis or circular edge mismatch")
    error, x, y, height, actual_radius = min(candidates)
    return {"xyz_mm": [x, y, height], "radius_mm": actual_radius, "max_error": error}


def screw_fit(screw, guard, shield, xy):
    bounds = screw.BoundBox
    plate.require(abs(bounds.ZLength - 8) <= 1e-5, "guard screw length")
    measured = {}
    for key, shape, z, radius in (
        ("tip", screw, 4.1, 1.0), ("head_start", screw, 11.2, 1.0), ("head", screw, 12.1, 1.9),
        ("guard_land", guard, 8.2, 1.2), ("guard_bore", guard, 9.4, 1.2),
        ("guard_rim", guard, 10.2, 2.0), ("shield_back", shield, 10.2, 1.2),
        ("shield_bore", shield, 11.4, 1.2), ("shield_rim", shield, 12.2, 2.0),
    ):
        measured[key] = ring(shape, xy, z, radius, key)
    z = {k: r["xyz_mm"][2] for k, r in measured.items()}
    return {"edges": measured, "length_mm": z["head"] - z["tip"],
            "grip_mm": z["head"] - z["guard_land"], "head_recess_mm": z["shield_rim"] - z["head"],
            "depth_below_land_mm": z["guard_land"] - z["tip"]}


def datum(app, folder, frame):
    pos, rot = core.placement_error(folder.getGlobalPlacement(), core.matrix_to_placement(app, frame))
    plate.require(pos <= core.DATUM_POS_MM and rot <= core.DATUM_ROT_RAD, "datum transform")
    return {"position_mm": pos, "rotation_rad": rot}


def rejection(function, reason):
    try:
        function()
    except SystemExit as exc:
        if reason in str(exc):
            return str(exc)
        raise
    raise RuntimeError(f"negative control passed: {reason}")


def inspect(args):
    _, manifest, rows = core.PlateStaticPair(args).source
    digest = plate.sha256(args.file)
    with zipfile.ZipFile(args.file) as z:
        plate.require(z.testzip() is None, "bad archive CRC")
        plate.require(not any(core.LOCAL.search(z.read(n)) for n in z.namelist()), "local path in project")
        entries = len(z.namelist())

    app, _ = core.freecad()
    doc = app.openDocument(str(args.file.resolve()))
    native = {o.Name: o for o in doc.Objects if "PartMaterial" in o.PropertiesList}
    plate.require(set(native) == {r["name"] for r in rows}, "native ID set mismatch")
    plate.require(doc.skin_mechanical.Visibility and not doc.shared_parts.Visibility, "cover or master visibility")
    plate.require(plate.PROVENANCE in doc.README.Text, "missing pinned parent provenance")
    solids, sources, invalid = 0, set(), []
    for row in rows:
        name = row["name"]
        obj = native[name]
        shape = world_shape(obj)
        sources.add(obj.LinkedObject.Name if obj.TypeId == "App::Link" else name)
        plate.require(obj.SKU == (row["sku"] or "") and obj.Revision == args.revision, f"{name} metadata")
        plate.require(len(shape.Solids) == row["solids"], f"{name} solid count")
        solids += len(shape.Solids)
        if shape.isNull() or not shape.isValid():
            invalid.append(name)
    plate.require(not invalid and solids == 658, f"invalid geometry {invalid}")
    frames = manifest["world_from_body"]
    datums = {o.BodyName: o for o in doc.Objects if "BodyName" in o.PropertiesList}
    plate.require(datums.keys() == frames.keys(), "body frame inventory")
    errors = {k: datum(app, datums[k], f) for k, f in frames.items()}
    guard = world_shape(native["palm_guard"])
    shield = world_shape(native["plate_shield"])
    fitted = {}
    for name, xy in plate.GUARDS.items():
        screw = world_shape(native[name])
        fitted[name] = screw_fit(screw, guard, shield, xy)
    plate.require({k for k, v in native.items() if v.SKU == plate.PLATE_SKU} == plate.GUARDS.keys(),
                  "unexpected installed M2x8 screws")

    # Perturb copies, then one actual native datum. Do not save or alter the production file.
    screw = screw.copy()
    screw.translate(app.Vector(0.25, 0, 0))
    controls = {"off_axis_screw_0.25mm": rejection(lambda: screw_fit(screw, guard, shield, xy), "tip axis")}
    displaced = shield.copy()
    displaced.translate(app.Vector(0, 0, 0.1))
    controls["lifted_shield_0.10mm"] = rejection(
        lambda: screw_fit(world_shape(native[name]), guard, displaced, xy), "shield_back axis")
    folder = datums["ring_dip"]
    original = folder.Placement
    try:
        folder.Placement = app.Placement(app.Vector(0.25, 0, 0), app.Rotation()) * original
        controls["ring_dip_offset_0.25mm"] = rejection(
            lambda: datum(app, folder, frames["ring_dip"]), "datum transform")
    finally:
        folder.Placement = original
    datum(app, folder, frames["ring_dip"])
    result = {
        "file": args.file.name, "sha256": digest, "revision": args.revision,
        "freecad": ".".join(app.Version()[:3]), "mode": "static", "parts": len(native),
        "logical_solids": solids, "distinct_shape_sources": len(sources), "invalid_instances": invalid,
        "links": sum(o.TypeId == "App::Link" for o in native.values()),
        "cover_visible": bool(doc.skin_mechanical.Visibility), "master_group_hidden": not doc.shared_parts.Visibility,
        "archive_entries": entries, "local_path_matches": 0, "body_datum_errors": errors,
        "installed_guard_screws": fitted, "in_memory_controls_rejected": controls,
        "scope": "Nominal digital geometry. Independent of the full per-part volume check. No motion or hardware approval.",
    }
    app.closeDocument(doc.Name)
    plate.require(plate.sha256(args.file) == digest, "native file changed during inspection")
    return result


def main():
    cmd = argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("file", type=Path)
    cmd.add_argument("exports", nargs=2, type=Path)
    cmd.add_argument("--revision", required=True)
    cmd.add_argument("--report", type=Path, required=True)
    cmd.set_defaults(interim=False)
    args = cmd.parse_args()
    code = 1
    try:
        result = inspect(args)
        args.report.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        print(f"Verified {result['parts']} placements and {result['logical_solids']} solids")
        code = 0
    except BaseException:
        traceback.print_exc()
    finally:
        for directory in core.CLEANUP:
            shutil.rmtree(directory, ignore_errors=True)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)


if __name__ == "__main__":
    import read_plate_static

    read_plate_static.main()
