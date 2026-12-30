"""Regenerate fabrication files and the simulation geometry manifest."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from collections import Counter
from dataclasses import replace

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepMesh import BRepMesh_IncrementalMesh

from deskarm.geometry import ASSEMBLIES, EXAMPLE, ROOT, frames

from .assembly import build
from .common import PRINT, transform
from .plates import plates


def tessellate(shape, *, fine=False):
    # Absolute chord error keeps small mounting holes round on big plates.
    # The long channel has thin curved flanges. Refine both sides to keep
    # the volume of a tessellated wall close to that of the exact solid.
    tol, angle = (0.004, 0.075) if fine else (0.022, 0.16)
    BRepMesh_IncrementalMesh(shape.wrapped, tol, False, angle, True)
    vs, fs = shape.tessellate(tol if fine else 0.025, angle)
    m = trimesh.Trimesh(np.round([v.toTuple() for v in vs], 6), fs, process=True)
    m.update_faces(m.nondegenerate_faces(height=1e-7))
    m.remove_unreferenced_vertices()
    return m


def color(c):
    return tuple(x / 255 for x in bytes.fromhex(c))


def print_files(d):
    path = ROOT / "print/stl"
    path.mkdir(exist_ok=True, parents=True)
    names = Counter(it.name for it in d.items if it.up)
    meshes = {}
    beds = {}
    with (ROOT / "print/parts.csv").open("w", newline="") as stream:
        out = csv.writer(stream, lineterminator="\n")
        out.writerow(
            [
                "part",
                "quantity",
                "group",
                "render_color",
                "x_mm",
                "y_mm",
                "z_mm",
                "solid_cm3_each",
                "print_note",
            ]
        )
        for name in sorted(names):
            item = next(i for i in d.items if i.name == name)
            beds[name] = item.bed_pose()
            mesh = tessellate(
                transform(item.shape, beds[name]),
                fine=name.startswith(("06_", "07_", "36_", "37_", "38_", "00g_")),
            )
            file = path / (name + ".stl")
            file.write_bytes(mesh.export(file_type="stl"))
            # Validate the files the slicer will see, including float32 conversion.
            m = trimesh.load_mesh(file)
            assert m.is_volume and m.body_count == 1, f"invalid STL: {name}"
            assert abs(m.volume / item.shape.Volume() - 1) < 0.002, name
            assert abs(m.bounds[0, 2]) < 0.001
            out.writerow(
                [
                    name,
                    names[name],
                    item.group,
                    PRINT[item.color],
                    *np.round(m.extents, 2),
                    round(m.volume / 1000, 3),
                    item.note,
                ]
            )
            meshes[name] = m
            print(name, names[name], np.round(m.extents, 2), flush=True)
    assert Counter(plates(meshes)) == names
    return meshes, beds


def assembly_files(d, meshes, beds, write_step=True):
    pos = frames(EXAMPLE)
    steps = {name: cq.Assembly(name=name) for name in ASSEMBLIES}
    ref_dir = ROOT / "sim/reference"
    ref_dir.mkdir(exist_ok=True, parents=True)
    components = []
    scenes = {name: trimesh.Scene() for name in steps}
    known = {}
    for n, it in enumerate(d.items):
        if it.body not in pos:
            continue
        # Model each sleeve after its pocket expands to the rigid tongue.
        # Keep the free geometry and its sliced mass for manufacturing.
        if it.name == "38_round_tip_TPU":
            from .talon import print_cap

            it = replace(it, shape=print_cap(seated=True), up=None)
        unique = f"{it.body}_{n:03d}_{it.name}"
        if it.up:
            file = ROOT / f"print/stl/{it.name}.stl"
            matrix = it.pose @ np.linalg.inv(beds[it.name])
            mesh = meshes[it.name]
        else:
            matrix = it.pose
            mesh = tessellate(it.shape, fine=it.name == "38_round_tip_TPU")
            binary = mesh.export(file_type="stl")
            key = hashlib.sha1(binary).hexdigest()
            if key not in known:
                file = ref_dir / (unique + ".stl")
                file.write_bytes(binary)
                known[key] = file
            file = known[key]
        components.append(
            dict(
                name=it.name,
                body=it.body,
                file=file.relative_to(ROOT).as_posix(),
                pose=np.round(matrix, 8).tolist(),
                color=it.color,
                grams=it.mass_g,
            )
        )
        for name, scene in scenes.items():
            if write_step:
                steps[name].add(
                    transform(it.shape, pos[it.body] @ it.pose),
                    name=unique,
                    color=cq.Color(*color(it.color)),
                )
            gl = mesh.copy()
            gl.visual.face_colors = (*bytes.fromhex(it.color), 255)
            gl.apply_transform(pos[it.body] @ matrix)
            # glTF uses metres and Y up. Preserve right-handedness.
            gl.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0]))
            gl.apply_scale(0.001)
            scene.add_geometry(gl, node_name=unique, geom_name=unique)
    dist = ROOT / "assembly"
    dist.mkdir(exist_ok=True)
    for name, scene in scenes.items():
        if write_step:
            steps[name].export(str(dist / (name + ".step")))
        (dist / (name + ".glb")).write_bytes(scene.export(file_type="glb"))
    (ROOT / "sim/parts.json").write_text(json.dumps(components, indent=1) + "\n")
    for f in ref_dir.glob("*.stl"):
        if f not in known.values():
            f.unlink()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--skip-step", action="store_true")
    args = parser.parse_args()
    d = build()
    m, beds = print_files(d)
    assembly_files(d, m, beds, not args.skip_step)


if __name__ == "__main__":
    main()
