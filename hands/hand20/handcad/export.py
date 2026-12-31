"""Build one portable, self-contained HAND20 export directory at a time."""

from __future__ import annotations

import csv
import hashlib
import json
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer, BRepCheck_NoError

from . import assembly, skeleton
from .core import Part, place
from .export_mesh import write_glb, write_stl
from .export_step import write_step

SCHEMA = "hand20.export.v1"


@dataclass(frozen=True)
class Project:
    """Builders and frames of one design. The default is the handcad baseline.

    `assembly` supplies GROUPS, selection() and components(). `skeleton` supplies
    CONFIG, frames(), joints() and pose(). `check` returns release errors for the
    selected neutral components. `extra` adds top-level manifest fields.
    """

    assembly: Any = assembly
    skeleton: Any = skeleton
    package: str = "handcad"
    title: str = "hand20"
    check: Callable[[list, tuple], list[str]] | None = None
    extra: dict[str, Any] = field(default_factory=dict)

    def builder(self, group):
        module = next(m for m, g in self.assembly.GROUPS.items() if g == group)
        return f"{self.package}.{module}.build"


BASELINE = Project()


@dataclass
class Batch:
    """In-process only. Reuse the same mechanism instances and their validated meshes."""

    builders: dict[str, list[Part]] = field(default_factory=dict)
    meshes: dict[Part, tuple[Path, dict]] = field(default_factory=dict)


def _json(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + "\n")


def _bom(out, parts):
    fields = ("name", "quantity", "sku", "process", "material", "group", "link", "stl")
    items = [{k: row[k] for k in fields} for row in parts]
    quantities = Counter()
    by_sku = Counter()
    for item in items:
        quantities[item["process"]] += item["quantity"]
        if item["sku"] and item["process"] != "reference":
            by_sku[item["sku"]] += item["quantity"]
    _json(out / "bom.json", {"items": items, "by_process": quantities, "by_sku": by_sku})
    with (out / "bom.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(items)


def _check_shape(shape, printable):
    count = len(shape.Solids())
    if count == 0 or (printable and count != 1):
        raise ValueError(
            f"expected {'one printable solid' if printable else 'solid geometry'}, got {count}"
        )
    check = BRepCheck_Analyzer(shape.wrapped)
    if not check.IsValid():
        for entities in (shape.Wires, shape.Faces, shape.Edges, shape.Solids):
            for entity in entities():
                result = check.Result(entity.wrapped)
                if result:
                    for status in result.Status():
                        if status != BRepCheck_NoError:
                            raise ValueError(f"invalid CAD {entity.ShapeType()}: {status.name}")
        raise ValueError("invalid CAD, check B-rep topology")
    return count


def _part(out, source, pose, neutral, world, step, batch, project):
    part = source.part
    name, link, shape = part.name, part.link, part.shape
    # A deployed cover is a snapshot in the current link frame. Rigid meshes
    # always use the neutral geometry so their STL bytes stay pose-independent.
    source_frame = world[link] if source.posed_world else neutral[link]
    local = place(shape, np.linalg.inv(source_frame))
    posed = source.world_part(pose).shape
    if batch and part in batch.meshes:
        cached_path, previous = batch.meshes[part]
        if previous["world_from_stl"] == world[link].tolist():
            binary = cached_path.read_bytes()
            if hashlib.sha256(binary).hexdigest() != previous["stl_sha256"]:
                raise ValueError("mechanism mesh changed during batch")
            target = out / previous["stl"]
            target.parent.mkdir(exist_ok=True)
            target.write_bytes(binary)
            step.add(posed, name=name, color=cq.Color(part.color))
            return previous.copy()
    printable = part.process == "print"
    count = _check_shape(shape, printable)
    volume = shape.Volume(1e-6)
    if not np.isfinite(volume) or volume <= 0:
        raise ValueError("invalid CAD volume")
    stl = f"{'stl' if printable else 'reference'}/{name}.stl"
    mesh = write_stl(out / stl, local, volume, printable, world[link])
    step.add(posed, name=name, color=cq.Color(part.color))
    return dict(
        name=name,
        link=link,
        body=link,
        group=part.group,
        kind=part.group,
        pose_mode="posed_world" if source.posed_world else "rigid",
        material=part.material,
        process=part.process,
        color=part.color,
        builder=project.builder(part.group),
        meta=part.meta,
        quantity=1,
        sku=part.meta.get("sku", part.meta.get("SKU")),
        solids=count,
        volume_mm3=volume,
        center_mm=posed.Center().toTuple(),
        printable=printable,
        stl=stl,
        body_from_stl=np.eye(4).tolist(),
        world_from_stl=world[link].tolist(),
        **mesh,
    )


def _drive_errors(parts, skeleton):
    purchases = [p for p in parts if p.group == "drive" and p.process == "buy"]
    parents = {j.name: j.parent for j in skeleton.joints()}
    if len(purchases) != 20 or len(parents) != 20:
        return [f"expected 20 purchased drives, got {len(purchases)} for {len(parents)} axes"]
    for p in purchases:
        joint = p.meta.get("joint", p.name.removeprefix("drive_").removesuffix("_stator"))
        if parents.pop(joint, None) != p.link:
            return [f"{p.name}: repeated, missing or mis-parented drive for {joint}"]
    return []


def _write(out, variant, modules, pose, diagnostic, cache, project):
    assembly, skeleton = project.assembly, project.skeleton
    errors = []
    sources = assembly.components(
        variant,
        pose,
        modules,
        cache=cache.builders if cache else None,
        errors=errors if diagnostic else None,
    )
    if "drives" in modules:
        errors.extend(_drive_errors((s.part for s in sources), skeleton))
    if project.check:
        errors.extend(project.check(sources, modules))
    if errors and not diagnostic:
        raise ValueError("; ".join(errors))
    neutral, world = skeleton.frames(), skeleton.frames(pose)
    step = cq.Assembly(name=f"{project.title}_{variant}")
    rows = []
    for source in sources:
        part = source.part
        try:
            rows.append(_part(out, source, pose, neutral, world, step, cache, project))
        except Exception as exc:
            if not diagnostic:
                raise ValueError(f"{part.name}: {exc}") from exc
            errors.append(f"{part.name}: {exc}")
    if not rows:
        raise ValueError("no exportable parts. " + "; ".join(errors))

    manifest = {
        "schema": SCHEMA,
        "variant": variant,
        "module": "all" if modules == assembly.selection(variant) else ",".join(modules),
        "modules": list(modules),
        "pose": pose,
        "diagnostic": diagnostic,
        "errors": errors,
        "units": "mm",
        "glb_units": "m",
        "step": None,
        "glb": None,
        "joint_degrees": skeleton.pose(pose),
        "world_from_body": {k: t.tolist() for k, t in world.items()},
        "parts": rows,
        "versions": {"cadquery": cq.__version__, "trimesh": trimesh.__version__},
        "skeleton_sha256": hashlib.sha256(
            json.dumps(skeleton.CONFIG, sort_keys=True).encode()
        ).hexdigest(),
        **project.extra,
    }
    for kind in ("step", "glb"):
        path = out / f"assembly.{kind}"
        try:
            if kind == "step":
                manifest["step_readback"] = write_step(path, step, rows)
            else:
                write_glb(path, rows)
            manifest[kind] = path.name
        except Exception as exc:
            if not diagnostic:
                raise
            errors.append(f"{kind}: {exc}")
            path.unlink(missing_ok=True)
    _bom(out, rows)
    _json(out / "manifest.json", manifest)
    return manifest


def _check_destination(out, project):
    """Only replace a previous export directory with no unrelated files."""
    if out.is_symlink():
        raise ValueError(f"refusing symlink destination {out}")
    if not out.exists() or not any(out.iterdir()):
        return
    old = out / "manifest.json"
    if old.is_file():
        data = json.loads(old.read_text())
        if data.get("schema") == SCHEMA and data.get("profile") == project.extra.get("profile"):
            known = {
                "manifest.json",
                "bom.csv",
                "bom.json",
                "assembly.step",
                "assembly.glb",
                "stl",
                "reference",
                *(r["stl"] for r in data["parts"]),
            }
            if all(p.relative_to(out).as_posix() in known for p in out.rglob("*")):
                return
    raise ValueError(f"use a dedicated empty export directory, found other files in {out}")


def export(
    out,
    variant="mechanism",
    modules=None,
    pose="neutral",
    *,
    diagnostic=False,
    cache=None,
    project=BASELINE,
):
    """Validate in a sibling staging directory before replacing a previous export."""
    modules = project.assembly.selection(variant, modules)
    project.skeleton.pose(pose, check_limits=True)
    out = Path(out).expanduser().absolute()
    _check_destination(out, project)
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix=".hand20-") as tmp:
        staged = Path(tmp) / "ready"
        staged.mkdir()
        manifest = _write(staged, variant, modules, pose, diagnostic, cache, project)
        backup = Path(tmp) / "previous"
        _check_destination(out, project)
        if out.exists():
            out.rename(backup)
        try:
            staged.rename(out)
        except OSError:
            if backup.exists():
                backup.rename(out)
            raise
    if cache and variant == "mechanism" and not manifest["errors"]:
        by_name = {p.name: p for items in cache.builders.values() for p in items}
        cache.meshes = {by_name[r["name"]]: (out / r["stl"], r) for r in manifest["parts"]}
    return manifest
