"""Read HAND20 exports with numpy only. Nothing here needs Blender.

An `Export` is what the studio photographs: released triangles in link frames,
metres, with the manifest that describes them. Three ways to get one:

  load(DIR)               a complete hand20.export.v1 directory
  dress(cover, hardware)  a cover-only export on the hardware export of the same pose
  contour(GLB, pose)      the separate Contour assembly, which has no manifest
"""

import hashlib
import importlib.util
import json
import re
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SCHEMA = "hand20.export.v1"
COVERS = ("balanced", "organic", "mechanical")
# glTF Y up to CAD Z up, both right handed.
Z_UP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
# CAD (+Y distal, +Z dorsal) to a hand standing upright with its back to -Y.
UPRIGHT = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
# Skin end beyond the last bend, contract v1 (mm).
TIP = dict(index=24.610, middle=26.187, ring=23.857, little=21.455, thumb=28.396)

CHAINS = {d: tuple(f"{d}_{j}" for j in ("spread", "mcp", "pip", "dip"))
          for d in ("index", "middle", "ring", "little")}
CHAINS["thumb"] = tuple(f"thumb_{j}" for j in ("opposition", "cmc", "mcp", "ip"))


BLEND = 0.006  # metres over which a posed surface passes from one bone to the next


@dataclass
class Export:
    path: Path
    manifest: dict
    glb_sha256: str
    meshes: dict = field(repr=False)
    sources: list = field(default_factory=list, repr=False)
    _neutral: dict = field(default=None, repr=False)

    @property
    def variant(self):
        return self.manifest["variant"]

    @property
    def pose(self):
        """A named pose, or "custom" for one given as joint angles."""
        pose = self.manifest["pose"]
        return pose if isinstance(pose, str) else "custom"

    @property
    def profile(self):
        """Slim exports name themselves. Frames always come from the file."""
        return self.manifest.get("profile", "baseline")

    @property
    def broken(self):
        return bool(self.manifest["diagnostic"] or self.manifest["errors"])

    @property
    def incomplete(self):
        return self.broken or self.manifest["module"] != "all"

    @property
    def look(self):
        """What the picture shows: the cover's name, or the bare mechanism."""
        return self.manifest.get("look", self.variant)

    @property
    def title(self):
        """Name in file names. The Contour fork revision is told apart from the hand before it."""
        return self.look + "_fork" * (self.manifest.get("revision") == "fork")

    def matches(self, other):
        """Same skeleton and same joint angles, so the two sets of parts share one space."""
        a, b = self.manifest, other.manifest
        return (a["skeleton_sha256"] == b["skeleton_sha256"] and a["joint_degrees"].keys() == b["joint_degrees"].keys()
                and all(abs(v - b["joint_degrees"][k]) < 1e-6 for k, v in a["joint_degrees"].items()))

    def frame(self, link):
        """Link to CAD world, metres."""
        T = np.array(self.manifest["world_from_body"][link], float)
        T[:3, 3] *= 1e-3
        return T

    def neutral(self):
        """Straight-hand frames recovered from the pose, metres. Contract v1 axes."""
        if self._neutral is None:
            out = {"palm": self.frame("palm")}
            for digit, names in CHAINS.items():
                parent = "palm"
                for name in names:
                    kind = name.rsplit("_", 1)[1]
                    axis = 2 if kind in ("spread", "opposition") else 0
                    # Positive joint angles turn about the negative local axis.
                    a = np.radians(self.manifest["joint_degrees"][name])
                    c, s, undo = np.cos(a), np.sin(a), np.eye(4)
                    i, j = ((0, 1), None, (1, 2))[2 - axis]
                    undo[[i, i, j, j], [i, j, i, j]] = c, -s, s, c
                    step = np.linalg.inv(self.frame(parent)) @ self.frame(name) @ undo
                    out[name], parent = out[parent] @ step, name
            self._neutral = out
        return self._neutral

    def bones(self):
        """Posed link centre lines: name, start, end."""
        out = [("palm", np.array([0, 0.005, 0.0]), np.array([0, 0.068, 0.0]))]
        # The palm is broad: without a line to each knuckle its edges would follow the thumb or a finger.
        knuckles = [self.point(names[0]) for digit, names in CHAINS.items() if digit != "thumb"]
        out += [("palm", k * (0.6, 0, 0) + (0, 0.005, 0), k) for k in knuckles]
        for digit, names in CHAINS.items():
            for a, b in zip(names, names[1:]):
                out.append((a, self.point(a), self.point(b)))
            out.append((names[-1], self.point(names[-1]), self.point(names[-1], (0, TIP[digit], 0))))
        return out

    def straighten(self, row, v, n):
        """Neutral world position (mm) and normal of vertices in the part frame.

        Rigid parts use their own link. A cover solved in this pose is blended
        between the nearest bones, which keeps its surface pattern on the skin.
        """
        W, N = self.frame(row["link"]), self.neutral()
        if row.get("pose_mode", "rigid") == "rigid" or self.pose == "neutral":
            T = N[row["link"]]
            return (v @ T[:3, :3].T + T[:3, 3]) * 1e3, n @ T[:3, :3].T
        p, m = v @ W[:3, :3].T + W[:3, 3], n @ W[:3, :3].T
        d = []
        for _, a, b in self.bones():
            t = np.clip((p - a) @ (b - a) / max((b - a) @ (b - a), 1e-12), 0, 1)
            d.append(np.linalg.norm(p - a - t[:, None] * (b - a), axis=1))
        d = np.array(d)
        w = np.exp(-(d - d.min(0)) / BLEND)
        w /= w.sum(0)
        q, r = np.zeros_like(p, float), np.zeros_like(p, float)
        for k, (link, _, _) in zip(w, self.bones()):
            T = N[link] @ np.linalg.inv(self.frame(link))
            q += k[:, None] * (p @ T[:3, :3].T + T[:3, 3])
            r += k[:, None] * (m @ T[:3, :3].T)
        return q * 1e3, r / np.maximum(np.linalg.norm(r, axis=1, keepdims=True), 1e-9)

    @staticmethod
    def strain(v, f, rest):
        """How far the straightened surface (mm) is stretched or squeezed at each vertex (m), as |log ratio|.

        Where a digit turns away from the palm no pattern can follow both. It fades out there.
        """
        e = f[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
        a, b = (np.linalg.norm(p[e[:, 0]] - p[e[:, 1]], axis=1) for p in (v * 1e3, rest))
        s = np.abs(np.log(np.maximum(b, 1e-6) / np.maximum(a, 1e-6)))
        s[a < 0.02] = 0  # slivers say nothing
        out = np.zeros(len(v))
        for side in (0, 1):
            np.maximum.at(out, e[:, side], s)
        return out

    def point(self, link, xyz_mm=(0, 0, 0)):
        return (self.frame(link) @ [*(np.array(xyz_mm) * 1e-3), 1])[:3]

    def envelope(self, wrist=-0.025):
        """Pose silhouette from the skeleton, so every cover gets one camera."""
        out = [((x, wrist, z), 0.0) for x in (-0.034, 0.034) for z in (-0.018, 0.018)]
        for digit, length in TIP.items():
            last = f"{digit}_{'ip' if digit == 'thumb' else 'dip'}"
            out.append((self.point(last, (0, length - 9, 0)), 0.009))
            out += [(self.point(j), 0.0145) for j in self.manifest["world_from_body"]
                    if j.startswith(digit)]
        return out


def _glb(blob):
    """Meshes of a plain trimesh GLB, one single-primitive mesh per named node."""
    magic, version, size = struct.unpack_from("<4sII", blob)
    if magic != b"glTF" or version != 2 or size != len(blob):
        raise ValueError("not a complete glTF 2 binary")
    n, _ = struct.unpack_from("<I4s", blob, 12)
    tree, start = json.loads(blob[20 : 20 + n]), 20 + n + 8

    def array(i):
        a = tree["accessors"][i]
        view = tree["bufferViews"][a["bufferView"]]
        kind = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[a["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
        if view.get("byteStride", 0) not in (0, width * np.dtype(kind).itemsize):
            raise ValueError("interleaved GLB buffers are not supported")
        at = start + view.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(blob, kind, a["count"] * width, at).reshape(-1, width)

    out = {}

    def visit(i, parent):
        node = tree["nodes"][i]
        if {"rotation", "scale", "translation"} & set(node):
            raise ValueError(f"{node.get('name')}: expected matrix transforms")
        T = parent @ np.array(node.get("matrix", np.eye(4).ravel())).reshape(4, 4).T
        if "mesh" in node:
            (p,) = tree["meshes"][node["mesh"]]["primitives"]
            out[node["name"]] = (array(p["attributes"]["POSITION"]),
                                 array(p["indices"]).reshape(-1, 3), T)
        for child in node.get("children", ()):
            visit(child, T)

    for root in tree["scenes"][tree.get("scene", 0)]["nodes"]:
        visit(root, Z_UP)
    return out


def load(path):
    path = Path(path).resolve()
    listing = (path / "manifest.json").read_bytes()
    manifest = json.loads(listing)
    if manifest.get("schema") != SCHEMA or not manifest.get("glb"):
        raise ValueError(f"{path} is not a {SCHEMA} export with a GLB")
    blob = (path / manifest["glb"]).read_bytes()
    meshes = _glb(blob)
    rows = {p["name"]: p for p in manifest["parts"]}
    if set(rows) != set(meshes):
        raise ValueError(f"{path}: GLB and manifest list different parts")
    for name, (v, f, T) in meshes.items():
        world = v @ T[:3, :3].T + T[:3, 3]
        box = np.array([world.min(0), world.max(0)]) * 1e3
        if len(f) != rows[name]["triangles"] or not np.allclose(box, rows[name]["bounds_mm"], atol=0.01):
            raise ValueError(f"{path}: {name} is not the geometry the manifest describes")
    sha = hashlib.sha256(blob).hexdigest()
    source = dict(role=manifest["variant"], module=manifest["module"], glb_sha256=sha,
                  manifest_sha256=hashlib.sha256(listing).hexdigest(), parts=len(rows))
    return Export(path, manifest, sha, meshes, [source])


def dress(cover, hardware):
    """A cover on the hardware it was fitted to. Both keep their own coordinates.

    `cover` may hold the cover alone (built with --module). `hardware` is any
    complete export of the same skeleton and pose. Its own cover, if any, is left off.
    """
    if cover.variant not in COVERS:
        raise ValueError(f"{cover.variant} is not a cover")
    if hardware.incomplete:
        raise ValueError("the hardware export is incomplete")
    if not cover.matches(hardware):
        raise ValueError(f"{cover.variant} and the hardware differ in skeleton or joint angles")
    skin = [r for r in cover.manifest["parts"] if r["group"] == cover.variant]
    metal = [r for r in hardware.manifest["parts"] if r["group"] not in COVERS]
    if not skin or not metal or {r["name"] for r in skin} & {r["name"] for r in metal}:
        raise ValueError("cover and hardware do not make one hand")
    manifest = {**cover.manifest, "module": "all" if cover.manifest["module"] in ("all", cover.variant)
                else cover.manifest["module"], "parts": metal + skin}
    meshes = {**{r["name"]: hardware.meshes[r["name"]] for r in metal},
              **{r["name"]: cover.meshes[r["name"]] for r in skin}}
    sources = [dict(cover.sources[0], shown=len(skin)), dict(hardware.sources[0], role="hardware", shown=len(metal))]
    return Export(cover.path, manifest, cover.glb_sha256, meshes, sources)


# ------------------------------------------------------------------- Contour
CONTOUR = Path(__file__).resolve().parent.parent / "contour" / "layout"
# Which moving link carries a part. Only the grain direction and the close-up
# crops depend on it: every vertex is placed by the GLB.
CONTOUR_LINKS = ((r"carrier_body|mcp_(motor|cap|bush|ear|dowel)|gear_\w+_mcp_(?!joint)", "spread"),
                 (r"proximal_body|pip_(motor|cap|bush|ear|dowel)|gear_\w+_(mcp_joint|pip_(?!joint))|mcp_wheel", "mcp"),
                 (r"middle_body|bridge|gear_\w+_pip_joint|pip_wheel|pip_keeper|dip_bush", "pip"),
                 (r"^metal_\w+(distal|tip_screw|dip_axle)|stop_tip", "dip"))
THUMB_LINKS = ((r"^thumb_opposition|cmc_(stator|contacts)", "thumb_opposition"),
               (r"^thumb_cmc|cmc_rotor|mcp_(stator|contacts)", "thumb_cmc"),
               (r"^thumb_mcp|mcp_rotor|ip_(stator|contacts)", "thumb_mcp"), (r"^thumb_ip|ip_rotor", "thumb_ip"))


def _contour_frames():
    """The Contour kinematics module by file, so its CAD dependencies are not needed."""
    spec = importlib.util.spec_from_file_location("contour_layout_frames", CONTOUR / "frames.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses look the module up by name
    spec.loader.exec_module(module)
    return module


def contour_link(name):
    """(digit or None, link) for a Contour part name. `bearing` is not a `ring`."""
    digit = next((w for w in name.split("_") if w in CHAINS), None)
    if name.startswith(("thumb_seat", "drive_thumb_opposition")) or not digit:
        return digit, "palm"
    table = THUMB_LINKS if digit == "thumb" else CONTOUR_LINKS
    if digit != "thumb" and not name.startswith(("metal", "gear", "c03")):
        return digit, "palm"  # spread and tip motors ride the palm
    link = next((k for pattern, k in table if re.search(pattern, name)), "palm")
    return digit, link if link == "palm" or digit == "thumb" else f"{digit}_{link}"


# The fork revision replaced the four tips, forks and tip screws, and the glove is cut for those.
# Part names and finger length stayed, so the seat tells the hands apart: where the tip starts,
# the metal fork ends and the tip screw starts, mm beyond the last joint, in any pose.
FORK_SEAT = (("distal_tip", "min", 12.85), ("distal_fork", "max", 17.30), ("tip_screw", "min", 14.10))


def contour_revision(meshes):
    for digit in ("index", "middle", "ring", "little"):
        for part, side, want in FORK_SEAT:
            mesh = meshes.get(f"metal_{digit}_{part}")
            if mesh is None or abs(getattr(mesh[0][:, 1], side)() * 1e3 - want) > 0.05:
                return "earlier"
    return "fork"


def contour(path, pose, cover=None, bom=None):
    """The Contour hand from its assembled GLB, and optionally the glove GLB for the same pose.

    `bom`: its JSON parts list. It must name the same parts, and gives each its material.

    The GLB is world space in the pose. Its material name is the CAD colour and
    is all it says about finish, so `finishes.CONTOUR` maps by part name.
    """
    path = Path(path).resolve()
    kin = _contour_frames()
    degrees = kin.pose(pose)
    world = {k: np.asarray(T, float) for k, T in kin.frames(pose).items()}
    skeleton = hashlib.sha256((CONTOUR / "config" / "profile.json").read_bytes()).hexdigest()
    rows, meshes, sources, placed = [], {}, [], {}
    for role, file in (("mechanism", path), ("glove", cover and Path(cover).resolve())):
        if not file:
            continue
        blob = file.read_bytes()
        count, repeated = len(rows), 0
        for name, (v, f, T) in _glb(blob).items():
            p = v @ T[:3, :3].T + T[:3, 3]
            if name in meshes:
                if role != "glove":
                    raise ValueError(f"{name} appears twice")
                q, g = placed[name]  # a combined GLB repeats the hardware, which must agree
                if p.shape != q.shape or not np.array_equal(f, g) or np.abs(p - q).max() > 1e-6:
                    raise ValueError(f"the glove file was built on another hand: {name} differs")
                repeated += 1
                continue
            placed[name] = p, f
            digit, link = contour_link(name) if role == "mechanism" else (None, "palm")
            at = world[link].copy()
            at[:3, 3] *= 1e-3
            meshes[name] = ((p - at[:3, 3]) @ at[:3, :3], f, at)
            rows.append(dict(name=name, link=link, group="contour" if role == "mechanism" else "glove",
                             process="reference", material="", color="#808080", stl_sha256="",
                             triangles=len(f), pose_mode="rigid" if role == "mechanism" else "posed_world",
                             bounds_mm=[(p.min(0) * 1e3).tolist(), (p.max(0) * 1e3).tolist()],
                             meta=dict(digit=digit)))
        sources.append(dict(role=role, glb_sha256=hashlib.sha256(blob).hexdigest(), parts=len(rows) - count,
                            **({"hardware_repeated_exactly": repeated} if repeated else {})))
    tips = {d: kin.lengths(d)[2] for d in CHAINS}
    for d, want in kin.tips(pose).items():  # the pose named must be the pose in the file
        near = min(float(np.linalg.norm(m[0] @ m[2][:3, :3].T * 1e3 + m[2][:3, 3] * 1e3 - want, axis=1).min())
                   for n, m in meshes.items() if contour_link(n)[0] == d and "tip" in n)
        if near > 12:
            raise ValueError(f"{path.name} is not in the {pose} pose: {d} tip is {near:.0f} mm off")
    revision = contour_revision(meshes)
    if cover and revision != "fork":
        raise ValueError("the Contour glove fits the fork revision only, and this is another Contour hand")
    if bom:
        blob = Path(bom).read_bytes()
        table = json.loads(blob)
        if "fork_revision" in table.get("schema", "") and revision != "fork":
            raise ValueError("this BOM lists the fork revision, and the GLB is another Contour hand")
        listed = {p["name"]: p for p in table["all_399_parts"]}
        hand = [r for r in rows if r["group"] == "contour"]
        if set(listed) != {r["name"] for r in hand}:
            raise ValueError("the BOM and the GLB list different parts")
        for r in hand:
            r.update(material=listed[r["name"]]["material"], process=listed[r["name"]]["process"])
        # Placeholders: the list marks them by the name their STEP bodies carry.
        envelopes = sorted(table.get("step_names_that_differ", {}))
        sources[0].update(bom_sha256=hashlib.sha256(blob).hexdigest(), bom_schema=table.get("schema"),
                          bom_status=table.get("status"), reference_envelopes=envelopes)
    manifest = dict(schema=SCHEMA, variant="contour", look="contour_glove" if cover else "contour",
                    profile="contour", revision=revision, module="all",
                    diagnostic=False, errors=[], pose=pose, joint_degrees=degrees, tip_mm=tips,
                    skeleton_sha256=skeleton, world_from_body={k: T.tolist() for k, T in world.items()}, parts=rows)
    return Export(path, manifest, sources[0]["glb_sha256"], meshes, sources)
