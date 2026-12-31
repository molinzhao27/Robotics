"""Turn an export's triangles into Blender meshes, one object per part.

Only the released triangles are used. Vertices stay in each part's link frame,
in metres, so textures are attached to the part and do not swim between poses.
"""

import re

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

from release import COVERS

# CAD (+Y distal, +Z dorsal) to a hand standing upright with its back to -Y.
UPRIGHT = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
# Purchased screws whose drive is known: NBK low heads with a size 4 hexalobular socket.
T4 = re.compile(r"SNZCXS-M1\.6-\d+")


def revolved(v, f):
    """Axis of a turned part from its own surface: the direction its normals treat differently.

    Used where an export has no joint for the part. Marks only, a wrong guess moves no metal.
    """
    cross = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]).astype(float)
    area = np.linalg.norm(cross, axis=1)
    n = cross / np.maximum(area, 1e-20)[:, None]
    values, vectors = np.linalg.eigh((n * area[:, None]).T @ n)
    k = 0 if values[1] - values[0] > values[2] - values[1] else 2
    return (v[f].mean(1) * area[:, None]).sum(0) / area.sum(), vectors[:, k]


def lathe(export, row, T):
    """Axis of the drive a part belongs to: (origin, axis) in the part frame.

    A joint keeps its own origin and axis fixed as it turns, so its child frame
    also locates the stator on the parent link.
    """
    if row["group"] == "contour":
        return revolved(*export.meshes[row["name"]][:2])
    joint = row["meta"].get("joint")
    if joint not in export.manifest["world_from_body"]:
        return None
    J = np.linalg.inv(T) @ export.frame(joint)
    kind = joint.rsplit("_", 1)[1]
    axis = {"spread": (0, 0, 1), "opposition": (0, 0, -1)}.get(kind, (1, 0, 0))
    return J[:3, 3], J[:3, :3] @ axis


def socket(export, row):
    """(centre, distal, axis) of a verified T4 screw whose CAD head is a blank disc.

    None for every other part, and for screws that already have a modelled socket.
    """
    meta = row["meta"]
    if meta.get("manufacturer") != "NBK" or not T4.fullmatch(str(meta.get("sku"))):
        return None
    v, f, _ = export.meshes[row["name"]]
    v = v * 1e3
    cross = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(cross, axis=1) / 2
    n = cross / np.maximum(2 * area, 1e-12)[:, None]
    best = None
    for k in np.argsort(-area)[:24]:  # the head top is the largest single flat
        flat = (n @ n[k] > 0.9999) & (np.abs((v[f[:, 0]] - v[f[k, 0]]) @ n[k]) < 0.003)
        if best is None or area[flat].sum() > area[best[1]].sum():
            best = n[k], flat
    axis, flat = best
    centre = (v[f[flat]].mean(1) * area[flat, None]).sum(0) / area[flat].sum()
    radius = np.linalg.norm(v[f[flat]].reshape(-1, 3) - centre, axis=1).max()
    if abs(radius - 1.2) > 0.1 or area[flat].sum() < 0.95 * np.pi * radius**2:
        return None
    # A lobe points along the finger, as on the sockets modelled in the baseline.
    distal = np.array([0, 1.0, 0]) if abs(axis[1]) < 0.9 else np.array([1.0, 0, 0])
    distal = distal - axis * (distal @ axis)
    return centre, distal / np.linalg.norm(distal), axis


def vertex_normals(v, f):
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    out = np.zeros_like(v, float)
    for k in range(3):
        np.add.at(out, f[:, k], n)
    return out / np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-20)


def _vectors(mesh, name, values):
    mesh.attributes.new(name, "FLOAT_VECTOR", "POINT").data.foreach_set(
        "vector", np.asarray(values, "f4").ravel())


def make_object(export, row, material, collection, stage, smooth=30.0):
    """One CAD part as one object. `stage` places CAD world in the studio."""
    v, f, T = export.meshes[row["name"]]
    # A triangle that names one vertex twice has no area and upsets Blender's edge builder.
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    mesh = bpy.data.meshes.new(row["name"])
    mesh.vertices.add(len(v))
    mesh.vertices.foreach_set("co", np.asarray(v, "f4").ravel())
    mesh.loops.add(3 * len(f))
    mesh.loops.foreach_set("vertex_index", np.asarray(f, "i4").ravel())
    mesh.polygons.add(len(f))
    mesh.polygons.foreach_set("loop_start", np.arange(0, 3 * len(f), 3, "i4"))
    mesh.update(calc_edges=True)
    # Linear in position, hence exact on every triangle however coarse.
    _vectors(mesh, "cad", v * 1e3)
    if row["group"] in (*COVERS, "glove"):
        rest, facing = export.straighten(row, v, vertex_normals(v, f))
        _vectors(mesh, "rest", rest)
        _vectors(mesh, "rest_normal", facing)
        _vectors(mesh, "strain", np.repeat(export.strain(v, f, rest)[:, None], 3, 1))
    turned = lathe(export, row, T)
    if turned:
        origin, axis = turned
        p = v - origin
        along = p @ axis
        side = np.cross(axis, (1.0, 0, 0) if abs(axis[0]) < 0.7 else (0, 1.0, 0))
        side /= np.linalg.norm(side)
        _vectors(mesh, "lathe", np.c_[along, p @ side, p @ np.cross(axis, side)] * 1e3)
        _vectors(mesh, "turning", np.cross(axis, p) * 1e3)
    head = socket(export, row)
    if head:
        centre, distal, axis = head
        p = v * 1e3 - centre
        _vectors(mesh, "socket", np.c_[p @ distal, p @ np.cross(axis, distal), p @ axis])
        _vectors(mesh, "socket_x", np.tile(distal, (len(v), 1)))
        _vectors(mesh, "socket_z", np.tile(axis, (len(v), 1)))
    mesh.polygons.foreach_set("use_smooth", np.ones(len(f), bool))
    mesh.set_sharp_from_angle(angle=np.radians(smooth))
    mesh.materials.append(material)
    ob = bpy.data.objects.new(row["name"], mesh)
    ob.matrix_world = Matrix(stage @ T)
    # Flat faces stay flat beside the narrow triangles of a fillet.
    mod = ob.modifiers.new("Normals", "WEIGHTED_NORMAL")
    mod.mode, mod.keep_sharp = "FACE_AREA_WITH_ANGLE", True
    ob["cad_group"], ob["cad_link"] = row["group"], row["link"]
    ob["cad_material"], ob["cad_stl_sha256"] = row["material"], row["stl_sha256"]
    collection.objects.link(ob)
    return ob


def section(ob, point, normal, cap_material):
    """Remove the solid on the +normal side of a world plane and cap the cut."""
    inverse = ob.matrix_world.inverted()
    co = inverse @ Vector(point)
    no = (ob.matrix_world.to_3x3().transposed() @ Vector(normal)).normalized()
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    cut = bmesh.ops.bisect_plane(bm, geom=[*bm.verts, *bm.edges, *bm.faces],
                                 plane_co=co, plane_no=no, clear_outer=True, dist=1e-8)
    if not bm.faces:
        bm.free()
        bpy.data.objects.remove(ob)
        return None
    edges = [e for e in cut["geom_cut"] if isinstance(e, bmesh.types.BMEdge) and e.is_boundary]
    if edges:
        ob.data.materials.append(cap_material)
        cap = bmesh.ops.triangle_fill(bm, edges=edges, use_beauty=True, normal=no)
        for face in cap["geom"]:
            if isinstance(face, bmesh.types.BMFace):
                face.material_index, face.smooth = 1, False
                for e in face.edges:
                    e.smooth = False
    bm.to_mesh(ob.data)
    bm.free()
    return ob
