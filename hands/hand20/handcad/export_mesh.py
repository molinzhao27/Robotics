"""HAND20 visual and manufacturing meshes. Keep CAD and slicer inputs in mm."""

import hashlib

import numpy as np
import trimesh
from OCP.BRepMesh import BRepMesh_IncrementalMesh

# Rotate about +X by -90 degrees. GLB node translations and vertices are in m.
Y_UP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])


def _triangles(shape, chord, angle):
    # Absolute deflection avoids coarse holes on large parts. Mesh serially.
    BRepMesh_IncrementalMesh(shape.wrapped, chord, False, angle, False)
    vertices, faces = shape.tessellate(chord, angle)
    mesh = trimesh.Trimesh(np.round([v.toTuple() for v in vertices], 6), faces)
    mesh.update_faces(mesh.nondegenerate_faces(height=1e-7))
    mesh.remove_unreferenced_vertices()
    return mesh


def write_stl(path, local, volume, printable, world):
    """Validate actual float32 STL triangles, including seams and winding."""
    path.parent.mkdir(exist_ok=True)
    for chord, angle in ((0.018, 0.15), (0.005, 0.075)):
        mesh = _triangles(local.copy(), chord, angle)
        binary = mesh.export(file_type="stl")
        path.write_bytes(binary)
        disk = trimesh.load_mesh(path)
        error = abs(disk.volume / volume - 1)
        if disk.is_volume and error <= 0.005 and (not printable or disk.body_count == 1):
            disk.apply_transform(world)
            return {
                "triangles": len(disk.faces),
                "bounds_mm": disk.bounds.tolist(),
                "stl_volume_relative_error": float(error),
                "stl_sha256": hashlib.sha256(binary).hexdigest(),
            }
    path.unlink()
    raise ValueError(
        f"STL volume mesh={disk.is_volume}, bodies={disk.body_count}, "
        f"relative volume error={error:.4%}"
    )


def _linear_colors(tree):
    # glTF factors are linear. CadQuery colors and trimesh's RGBA bytes are sRGB.
    for material in tree.get("materials", []):
        pbr = material["pbrMetallicRoughness"]
        rgb = np.array(pbr["baseColorFactor"][:3])
        linear = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
        pbr["baseColorFactor"] = [*linear.tolist(), 1.0]


def write_glb(path, rows):
    scene = trimesh.Scene()
    for row in rows:
        mesh = trimesh.load_mesh(path.parent / row["stl"])
        mesh.apply_scale(0.001)
        color = row["color"]
        material = trimesh.visual.material.PBRMaterial(
            name=color,
            baseColorFactor=[*bytes.fromhex(color[1:]), 255],
            metallicFactor=0.0,
            roughnessFactor=0.55,
        )
        mesh.visual = trimesh.visual.TextureVisuals(material=material)
        transform = Y_UP @ np.array(row["world_from_stl"])
        transform[:3, 3] *= 0.001
        scene.add_geometry(mesh, node_name=row["name"], geom_name=row["name"], transform=transform)
    path.write_bytes(
        trimesh.exchange.gltf.export_glb(
            scene, include_normals=False, tree_postprocessor=_linear_colors
        )
    )
    del scene
    loaded = trimesh.load_scene(path, process=False)
    if set(loaded.graph.nodes_geometry) != {r["name"] for r in rows}:
        raise ValueError("GLB node names changed")
    for row in rows:
        transform, geometry = loaded.graph[row["name"]]
        mesh = loaded.geometry[geometry]
        transform = Y_UP.T @ transform
        mesh.apply_transform(transform)
        if len(mesh.faces) != row["triangles"] or not np.allclose(
            mesh.bounds * 1000, row["bounds_mm"], atol=0.001, rtol=0
        ):
            raise ValueError(f"{row['name']}: GLB triangle count or placement changed")
