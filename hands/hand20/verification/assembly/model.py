"""Load a HAND20 revision and find its fasteners and units from the solids.

Nothing here depends on finger pitch, link lengths or screw positions, so the
same study reruns on any revision that keeps the contract part names.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
from hashlib import sha256
from importlib import import_module
from pathlib import Path
import pickle
from types import SimpleNamespace

import cadquery as cq
import manifold3d as m3
import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.OSD import OSD_ThreadPool
from OCP.TopLoc import TopLoc_Location
import trimesh

# Package, its frames module and the files that set the bare geometry.
DESIGNS = {
    "baseline": ("handcad", "skeleton", ("handcad/*.py", "config/skeleton.json")),
    "slim": ("slim", "profile", ("slim/**/*.py", "slim/architecture/*.json", "handcad/*.py")),
}
IGNORED = ("export", "test_", "build.py", "balanced", "organic", "mechanical")
TOL, ANGLE = .03, .35
OSD_ThreadPool.DefaultPool_s(1).SetNbDefaultThreadsToLaunch(1)      # one CPU, meshing included


def revision(root: Path, design: str = "baseline") -> tuple[str, dict[str, str]]:
    """Hash of the inputs that set the bare geometry. Covers do not count."""
    paths = {p for g in DESIGNS[design][2] for p in root.glob(g)
             if not p.name.startswith(IGNORED) and not {"loads", "mockup"} & set(p.parts)}
    files = {str(p.relative_to(root)): sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
    text = "".join(f"{n}:{h}\n" for n, h in files.items())
    return sha256(text.encode()).hexdigest()[:10], files


def _mesh(shape):
    """Vertices and triangles per solid, in the frame the shape was drawn in."""
    result = []
    for solid in shape.Solids():
        clean = cq.Shape.cast(BRepBuilderAPI_Copy(solid.wrapped, True, False).Shape())
        points, faces = clean.tessellate(TOL, ANGLE)
        mesh = trimesh.Trimesh([p.toTuple() for p in points], faces, process=True)
        mesh.merge_vertices(digits_vertex=6)
        result.append((np.asarray(mesh.vertices), np.asarray(mesh.faces, np.uint32)))
    return result


def _solidify(vertices, faces):
    body = m3.Manifold(m3.Mesh(np.asarray(vertices, np.float32), faces))
    if body.status() != m3.Error.NoError or body.volume() <= 0:
        raise ValueError(f"mesh is not a closed solid: {body.status()}")
    return body


def _tessellate(parts):
    """Mesh each distinct shape once. The hand repeats most of its hardware."""
    seen, out = [], []
    for part in parts:
        w = part.shape.wrapped
        T = np.array([[w.Location().Transformation().Value(r, c) for c in range(1, 5)]
                      for r in range(1, 4)])
        local = next((m for s, m in seen if s.IsPartner(w)), None)
        if local is None:
            local = _mesh(cq.Shape.cast(w.Located(TopLoc_Location())))
            seen.append((w, local))
        out.append([(v @ T[:, :3].T + T[:, 3], f) for v, f in local])
    return out


@dataclass(frozen=True)
class Lane:
    """Screw axis. `top` is the centre of the head, `out` points to the tool."""
    top: np.ndarray
    out: np.ndarray
    head: float
    length: float
    shank: float = 0.
    grip: float = 0.        # tip to the underside of the head


class Item:
    """One part, placed by a rigid matrix that starts at identity."""

    def __init__(self, part, mesh):
        self.mesh = mesh
        self.name, self.link, self.group = part.name, part.link, part.group
        self.meta, self.shape = part.meta, part.shape
        self.joint = part.meta.get("joint")

    @cached_property
    def solids(self):
        return [_solidify(*m) for m in self.mesh]

    @cached_property
    def box(self):
        b = self.shape.BoundingBox()
        return np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]])

    @property
    def is_screw(self):
        return "_screw_" in self.name or self.name.endswith("_screw")

    @cached_property
    def lane(self) -> Lane:
        """Axis from any coaxial cylinder, then head and shank from the profile.

        Lobes of the drive recess are cylinders too, but off the screw axis.
        """
        centre, axis = np.array(self.shape.Center().toTuple()), None
        for f in self.shape.Faces():
            if f.geomType() == "CYLINDER":
                c = f._geomAdaptor().Cylinder()
                p, d = c.Axis().Location(), c.Axis().Direction()
                p, d = np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()])
                if np.linalg.norm(np.cross(centre - p, d)) < .05:
                    axis = d
                    break
        if axis is None:
            raise ValueError(f"{self.name} has no axis")
        points = np.vstack([v for v, _ in self.mesh]) - centre
        h = points @ axis
        r = np.linalg.norm(points - np.outer(h, axis), axis=1)
        if h[r > r.max() - .05].mean() < (h.min() + h.max()) / 2:
            axis, h = -axis, -h
        length = h.max() - h.min()
        shank = r[h < h.min() + length / 3].max()
        wide = h[r > shank + .1]
        grip = wide.min() - h.min() if len(wide) else length      # an insert has no head
        return Lane(centre + axis * h.max(), axis, float(r.max()), float(length),
                    float(shank), float(grip))


class Hand:
    """Every part, grouped into the units that are built on the bench."""

    def __init__(self, root: Path, cache: Path | None = None, design: str = "baseline",
                 modules=None):
        package, frames, _ = DESIGNS[design]
        assembly = import_module(f"{package}.assembly")
        self.sk = skeleton = import_module(f"{package}.{frames}")
        self.root, self.design = root, design
        self.rev, self.files = revision(root, design)
        self.modules = tuple(modules or assembly.MECHANISM)
        self.absent = tuple(m for m in assembly.MECHANISM if m not in self.modules)
        scope = "+".join(self.modules)
        store = cache and cache / f"{design}-{self.rev}-{scope}-{TOL}-{ANGLE}.pickle"
        if store and store.exists():
            parts, meshes = pickle.loads(store.read_bytes())
        else:
            # Plain records. Slim builds its Part class at run time, so it will not pickle.
            parts = [SimpleNamespace(name=p.name, link=p.link, shape=p.shape, group=p.group,
                                     meta=p.meta) for p in assembly.collect(modules=modules)]
            if revision(root, design)[0] != self.rev:
                raise RuntimeError("Sources changed during the build. Use a snapshot.")
            meshes = _tessellate(parts)
            if store:
                cache.mkdir(parents=True, exist_ok=True)
                store.write_bytes(pickle.dumps((parts, meshes)))
        self.items = {p.name: Item(p, m) for p, m in zip(parts, meshes, strict=True)}
        self.joints = {j.name: j for j in skeleton.joints()}
        self.digits = {}
        for j in self.joints.values():
            self.digits.setdefault(j.digit, []).append(j.name)
        self.child_of = {j.parent: j.name for j in self.joints.values() if j.parent != "palm"}

    def unit_of(self, item: Item) -> str:
        """`palm`, `base:DIGIT` or `link:JOINT`, by who carries it on the bench.

        A motor output rides with its own motor. Adapters and rotor screws
        join two units and are listed as `join:JOINT`.
        """
        if "_rotor_screw_" in item.name or "_rotor_adapter" in item.name:
            return f"join:{item.joint}"
        joint = self.joints.get(item.joint)
        if joint and item.group == "drive" or item.name.startswith("tap_"):
            return self._holder(joint)
        if item.link != "palm":
            return f"link:{item.link}"
        if joint and joint.parent == "palm":
            return f"base:{joint.digit}"
        return "palm"

    def _holder(self, joint):
        return f"base:{joint.digit}" if joint.parent == "palm" else f"link:{joint.parent}"

    def units(self):
        out = {}
        for item in self.items.values():
            out.setdefault(self.unit_of(item), []).append(item)
        return out


def placed(items, matrices=None):
    """Pairs of (item, 4x4). `matrices` maps a link to its displacement."""
    eye = np.eye(4)
    return [(i, eye if matrices is None else matrices[i.link]) for i in items]


def transform_box(box, T):
    corners = np.array(np.meshgrid(*box.T)).reshape(3, -1).T @ T[:3, :3].T + T[:3, 3]
    return np.array([corners.min(0), corners.max(0)])
