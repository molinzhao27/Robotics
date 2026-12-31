"""Swap one mesh inside a binary glTF. The bytes of every other mesh, and all placements, stay as they are."""
from __future__ import annotations

from collections import Counter
from hashlib import sha256
import json


class GlbError(ValueError):
    """The file is not laid out as handcad.export_mesh writes it."""


def read(raw: bytes) -> tuple[dict, bytes]:
    n = int.from_bytes(raw[12:16], "little")
    if raw[:4] != b"glTF" or raw[16:20] != b"JSON" or raw[24 + n:28 + n] != b"BIN\0" \
            or int.from_bytes(raw[8:12], "little") != len(raw) \
            or int.from_bytes(raw[20 + n:24 + n], "little") != len(raw) - 28 - n:
        raise GlbError("not a two-chunk GLB")
    return json.loads(raw[20:20 + n]), raw[28 + n:]


def _write(tree: dict, data: bytes) -> bytes:
    text = json.dumps(tree, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    size = 28 + len(text) + len(data)
    return b"".join([b"glTF", (2).to_bytes(4, "little"), size.to_bytes(4, "little"), len(text).to_bytes(4, "little"),
                     b"JSON", text, len(data).to_bytes(4, "little"), b"BIN\0", data])


def _mesh(tree, name):
    found = [n for n in tree["nodes"] if n.get("name") == name]
    if len(found) != 1:
        raise GlbError(f"expected one node {name}, found {len(found)}")
    mesh = tree["meshes"][found[0]["mesh"]]
    if len(mesh["primitives"]) != 1:
        raise GlbError(f"{name}: expected one primitive")
    prim = mesh["primitives"][0]
    return found[0], mesh, {"indices": prim["indices"], **prim["attributes"]}


def _view(tree, data, accessor) -> bytes:
    v = tree["bufferViews"][tree["accessors"][accessor]["bufferView"]]
    return data[v.get("byteOffset", 0):v.get("byteOffset", 0) + v["byteLength"]]


def replace(raw: bytes, name: str, new_name: str, donor: bytes) -> bytes:
    """Put the one mesh of `donor` in the place of `name`. Node placement and material are kept."""
    (tree, data), (other, more) = read(raw), read(donor)
    node, mesh, old = _mesh(tree, name)
    _, _, new = _mesh(other, new_name)
    if set(old) != set(new):
        raise GlbError("the meshes store different data")
    uses = Counter(i for m in tree["meshes"] for p in m["primitives"] for i in (p["indices"], *p["attributes"].values()))
    views, fresh, prim = Counter(x["bufferView"] for x in tree["accessors"]), {}, mesh["primitives"][0]
    for k in old:
        at = old[k]
        if uses[at] > 1 or views[tree["accessors"][at]["bufferView"]] > 1:      # equal parts share data, leave theirs
            at = len(tree["accessors"])
            tree["accessors"].append({"bufferView": len(tree["bufferViews"])})
            tree["bufferViews"].append(dict(tree["bufferViews"][tree["accessors"][old[k]]["bufferView"]]))
            (prim if k == "indices" else prim["attributes"])[k] = at
        view = tree["accessors"][at]["bufferView"]
        fresh[view] = _view(other, more, new[k])
        tree["accessors"][at] = dict(other["accessors"][new[k]], bufferView=view)
    out, at = [], 0
    for i, v in enumerate(tree["bufferViews"]):
        start = v.get("byteOffset", 0)
        part = fresh.get(i, data[start:start + v["byteLength"]])
        v["byteOffset"], v["byteLength"] = at, len(part)
        pad = -len(part) % 4
        out += [part, b"\0" * pad]
        at += len(part) + pad
    node["name"] = mesh["name"] = new_name
    if "extras" in mesh:
        mesh["extras"].update(name=f"{new_name}.stl", node=f"{new_name}.stl")
    tree["buffers"][0]["byteLength"] = at
    return _write(tree, b"".join(out))


def contents(raw: bytes) -> dict[str, tuple]:
    """Node name -> placement, material, mode and the hash of its mesh data."""
    tree, data = read(raw)
    out = {}
    for n in tree["nodes"]:
        _, mesh, use = _mesh(tree, n["name"])
        prim = mesh["primitives"][0]
        out[n["name"]] = (n.get("matrix"), tree["materials"][prim["material"]], prim["mode"], {
            k: ({a: b for a, b in tree["accessors"][i].items() if a != "bufferView"},
                sha256(_view(tree, data, i)).hexdigest()) for k, i in use.items()})
    return out


def untouched(stock: bytes, result: bytes, name: str, new_name: str) -> dict:
    """Prove from the two files alone that nothing but the one mesh and its name changed."""
    a, b = contents(stock), contents(result)
    if set(a) - {name} != set(b) - {new_name} or name in b or new_name not in b:
        raise GlbError("the nodes differ by more than the one part")
    changed = sorted(n for n in set(a) - {name} if a[n] != b[n])
    if changed:
        raise GlbError(f"{len(changed)} other parts changed: {changed[0]}")
    if a[name][:3] != b[new_name][:3]:
        raise GlbError(f"{new_name}: placement or material changed")
    return {"meshes_identical": len(a) - 1, "meshes_replaced": 1}
