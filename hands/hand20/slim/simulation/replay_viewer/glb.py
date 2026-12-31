"""Use an export's assembly.glb when its part files were not kept.

A GLB holds the same triangles as the STLs. It is accepted only when the
export's own SHA256SUMS lists it with this manifest, and every part has the
place, size, triangle count and volume the manifest gives it.
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
import struct

import numpy as np

from .contract import need

STL = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
Y_UP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])


def meshes(raw: bytes) -> dict:
    """{node name: (4 x 4 node matrix, triangles in millimetres)}"""
    need(raw[:4] == b"glTF" and struct.unpack("<I", raw[8:12])[0] == len(raw), "the assembly file is not a whole GLB")
    size = struct.unpack("<I", raw[12:16])[0]
    doc, start = json.loads(raw[20:20 + size]), 28 + size

    def read(i, kind, width):
        a = doc["accessors"][i]
        view = doc["bufferViews"][a["bufferView"]]
        need(a["componentType"] == {np.float32: 5126, np.uint32: 5125}[kind] and not view.get("byteStride"), "the GLB is packed in an unexpected way")
        return np.frombuffer(raw, kind, a["count"] * width, start + view.get("byteOffset", 0) + a.get("byteOffset", 0)).reshape(-1, width)

    out = {}
    for node in doc["nodes"]:
        (part,) = doc["meshes"][node["mesh"]]["primitives"]
        points = read(part["attributes"]["POSITION"], np.float32, 3).astype(float) * 1e3
        need(node["name"] not in out, "two GLB parts share a name")
        out[node["name"]] = np.array(node["matrix"]).reshape(4, 4).T, points[read(part["indices"], np.uint32, 1).reshape(-1, 3)]
    return out


def unpack(manifest, folder) -> tuple[Path, str]:
    """Write the parts as STLs in `folder` with a manifest naming them. Returns that manifest and the GLB's hash."""
    manifest = Path(manifest)
    doc, raw = json.loads(manifest.read_text()), (manifest.parent / "assembly.glb").read_bytes()
    listed = dict(line.split()[::-1] for line in (manifest.parent / "SHA256SUMS").read_text().splitlines() if line.strip())
    sha = sha256(raw).hexdigest()
    need(listed.get("assembly.glb") == sha and listed.get("manifest.json") == sha256(manifest.read_bytes()).hexdigest(), "SHA256SUMS does not list this manifest and GLB together")
    found = meshes(raw)
    need(set(found) == {p["name"] for p in doc["parts"]} and len(found) == len(doc["parts"]), "the GLB and the manifest list different parts")
    for p in doc["parts"]:
        at, tri = found[p["name"]]
        world = np.array(doc["world_from_body"][p["body"]]) @ np.array(p["body_from_stl"])
        want = Y_UP @ world
        want[:3, 3] /= 1e3
        points = tri.reshape(-1, 3) @ world[:3, :3].T + world[:3, 3]
        volume = abs(np.einsum("ij,ij->", tri[:, 0], np.cross(tri[:, 1], tri[:, 2]))) / 6
        ok = (np.abs(at - want).max() < 1e-9 and len(tri) == p["triangles"]
              and np.abs(np.array([points.min(0), points.max(0)]) - p["bounds_mm"]).max() < 1e-4
              and abs(abs(volume / p["volume_mm3"] - 1) - p["stl_volume_relative_error"]) < 1e-4)
        need(ok, f"{p['name']}: the GLB shape is not the one the manifest describes")
        rows = np.zeros(len(tri), STL)
        rows["v"] = tri
        data = bytes(80) + struct.pack("<I", len(tri)) + rows.tobytes()
        out = Path(folder) / p["stl"]
        need(out.resolve().is_relative_to(Path(folder).resolve()), "a part path leaves the export")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(data)
        p["stl_sha256"] = sha256(data).hexdigest()
    copy = Path(folder) / "manifest.json"
    copy.write_text(json.dumps(doc))
    return copy, sha
