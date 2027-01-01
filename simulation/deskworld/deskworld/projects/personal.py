"""Personal Right Hand (19-DOF tendon-actuated hand) for Deskworld.

Loads directly from the checked-in `hands/personal/hardware/grip/sim/hand.zip`
archive in memory (zero unpack to disk), strips MuJoCo `<skin>` elements for
fast startup and clean rigid-body streaming, mounts the wrist base on a sleek
dark pedestal over a Deskworld desk slab, and exposes the 19 studio joints,
7 keyframe poses, 4 camera presets, and toggleable 65 mm bottle guide.
"""

from __future__ import annotations

from functools import cache
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import mujoco as mj
import numpy as np

from .base import REPO_ROOT, CameraPreset, HandWorld, JointSpec, OptionSpec

BUNDLE: Path = REPO_ROOT / "hands" / "personal" / "hardware" / "grip" / "sim" / "hand.zip"

# Elevation (m) of `mount` above the z = 0 desk plane so the palm wrist base
# (z_min = -0.0002 m in mount frame) seats flush atop the 26 mm dark pedestal.
MOUNT_Z: float = 0.026

# Clean readable PBR palette mapped from the original `joints.xml` PALETTE values:
# - White PETG links: crisp warm off-white plastic
# - Dark steel hardware & pins: low-saturation dark grey (triggers metallic shading in look.js)
# - Knuckle carriers & palm chassis: deep teal / dark teal-slate
# - Soft grip foam pads & wraps: distinct muted sage-grey
RGBA_MAP: dict[str, str] = {
    ".86 .87 .84 1": "0.91 0.91 0.89 1",  # white PETG phalanges
    ".58 .65 .67 1": "0.34 0.37 0.39 1",  # clamps, bolts, screws, nuts (metallic steel)
    ".48 .56 .58 1": "0.26 0.29 0.31 1",  # hinge & pivot pins (dark steel)
    ".16 .46 .45 1": "0.16 0.43 0.44 1",  # knuckle carriers & bases
    ".075 .23 .25 1": "0.10 0.22 0.25 1",  # palm chassis frame
    ".72 .77 .72 1": "0.72 0.77 0.72 1",  # soft foam grip pads & wraps
}

C_DESK: str = "0.79 0.68 0.55 1"
C_STAND_BASE: str = "0.16 0.18 0.20 1"
C_STAND_COLLAR: str = "0.11 0.13 0.15 1"

POSE_ORDER: tuple[str, ...] = (
    "rest",
    "straight",
    "spread",
    "curl",
    "fist",
    "point",
    "bottle",
)

JOINT_LABELS: dict[str, str] = {
    "side": "Side",
    "mcp": "MCP",
    "pip": "PIP",
    "dip": "DIP",
    "ip": "IP",
}


def _vec(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in np.asarray(values, dtype=float).ravel())


def _look_at(eye: tuple[float, float, float], target: tuple[float, float, float]) -> dict[str, str]:
    e = np.asarray(eye, dtype=float)
    t = np.asarray(target, dtype=float)
    back = (e - t) / np.linalg.norm(e - t)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    return {"pos": _vec(e), "xyaxes": _vec(np.r_[right, up])}


def _build_xml_and_assets(bundle_path: Path = BUNDLE) -> tuple[str, dict[str, bytes]]:
    """Read `joints.xml` and STL meshes straight from `hand.zip` and patch for Deskworld."""
    if not bundle_path.is_file():
        raise FileNotFoundError(f"Personal hand archive not found: {bundle_path}")

    with ZipFile(bundle_path, "r") as arc:
        xml_text = arc.read("joints.xml").decode("utf-8")
        assets = {
            name: arc.read(name)
            for name in arc.namelist()
            if name.lower().endswith(".stl")
        }

    root = ET.fromstring(xml_text)

    # Strip MuJoCo <skin> elements (Three.js viewer streams rigid meshes; skipping skin
    # also speeds up compilation and reduces memory).
    for deformable in list(root.findall("deformable")):
        for skin in list(deformable.findall("skin")):
            deformable.remove(skin)
        if len(deformable) == 0:
            root.remove(deformable)
    for skin in list(root.findall("skin")):
        root.remove(skin)

    # Smooth, jitter-free 50 Hz stepping (10 substeps of 2 ms).
    opt = root.find("option")
    if opt is None:
        opt = ET.SubElement(root, "option")
    opt.set("timestep", "0.002")

    wb = root.find("worldbody")
    if wb is None:
        raise ValueError("joints.xml is missing <worldbody>")

    mount = wb.find("body[@name='mount']")
    if mount is None:
        raise ValueError("joints.xml is missing <body name='mount'>")

    # Ensure all mechanism STL meshes and foam pads live in visible group 1 with crisp colors.
    for geom in mount.iter("geom"):
        if geom.get("type") == "mesh":
            geom.set("group", "1")
            orig = geom.get("rgba")
            if orig in RGBA_MAP:
                geom.set("rgba", RGBA_MAP[orig])

    # Move the 65 mm bottle guide into group 2 (toggled via the "bottle" option).
    # Replace the ellipsoid shoulder with a sphere so Deskworld's primitive renderer draws it.
    bottle = mount.find("body[@name='Bottle guide']")
    if bottle is not None:
        for geom in bottle.findall("geom"):
            geom.set("group", "2")
            if geom.get("type") == "ellipsoid":
                geom.set("type", "sphere")
                geom.set("size", "0.0315")
                geom.set("pos", "0 0 0.061")

    # Raise mount onto the sleek dark stand resting on z = 0.
    mount.set("pos", f"0 0 {MOUNT_Z:.4f}")

    # Flat desk slab at z = 0 on worldbody (b == 0) for Deskworld's Contact shadows.
    table = ET.Element(
        "geom",
        name="table",
        type="box",
        pos="0 0 -0.01",
        size="0.35 0.35 0.01",
        group="1",
        rgba=C_DESK,
        contype="0",
        conaffinity="0",
    )
    wb.insert(0, table)

    # Sleek dark pedestal resting flush on z = 0 and cradling the wrist base at z = MOUNT_Z.
    stand = ET.Element("body", name="stand", pos="0 0 0")
    ET.SubElement(
        stand,
        "geom",
        name="stand_base",
        type="cylinder",
        pos="0 0.002 0.005",
        size="0.052 0.005",
        group="1",
        rgba=C_STAND_BASE,
        contype="0",
        conaffinity="0",
    )
    ET.SubElement(
        stand,
        "geom",
        name="stand_collar",
        type="box",
        pos="0 0.001 0.018",
        size="0.031 0.015 0.008",
        group="1",
        rgba=C_STAND_COLLAR,
        contype="0",
        conaffinity="0",
    )
    wb.insert(1, stand)

    # Populate actuator forcerange metadata (forcelimited stays false) so load_fraction()
    # reports smooth normalized motor effort during 220 deg/s slews.
    for act in root.findall("./actuator/position"):
        act.set("forcerange", "-0.002 0.002")
        act.set("forcelimited", "false")

    # Add matching offscreen MuJoCo cameras (updated with exact bounds below after compile,
    # or placed around the rest center so /api/look works out of the box).
    default_target = (0.0, 0.006, 0.106)
    for cname, eye in (
        ("home", (-0.287, 0.453, 0.258)),
        ("palm", (0.0, 0.544, 0.149)),
        ("back", (0.0, -0.532, 0.149)),
        ("side", (-0.538, 0.017, 0.149)),
    ):
        ET.SubElement(wb, "camera", name=cname, fovy="32", **_look_at(eye, default_target))

    return ET.tostring(root, encoding="unicode"), assets


@cache
def _cached_xml_and_assets(bundle_path: Path = BUNDLE) -> tuple[str, dict[str, bytes]]:
    return _build_xml_and_assets(bundle_path)


def compile_model(bundle_path: Path = BUNDLE) -> mj.MjModel:
    """Compile the Personal Right Hand MuJoCo model directly from `hand.zip`."""
    xml_str, assets = _cached_xml_and_assets(bundle_path)
    return mj.MjModel.from_xml_string(xml_str, assets)


def _compute_posed_bounds(
    m: mj.MjModel, pose_name: str = "rest"
) -> tuple[list[float], list[list[float]]]:
    """Compute world-space center and 8-corner bounding box of the posed hand + stand."""
    d = mj.MjData(m)
    kid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY, pose_name)
    if kid >= 0:
        d.qpos[:] = m.key_qpos[kid]
        d.ctrl[:] = m.key_ctrl[kid]
    mj.mj_forward(m, d)

    pts: list[np.ndarray] = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == 0 or int(m.geom_group[g]) != 1:
            continue
        gtype = int(m.geom_type[g])
        rot_t = d.geom_xmat[g].reshape(3, 3).T
        pos = d.geom_xpos[g]
        if gtype == mj.mjtGeom.mjGEOM_MESH:
            mid = int(m.geom_dataid[g])
            v0 = int(m.mesh_vertadr[mid])
            vn = int(m.mesh_vertnum[mid])
            verts = m.mesh_vert[v0 : v0 + vn]
            pts.append(verts @ rot_t + pos)
        else:
            s = m.geom_size[g]
            if gtype == mj.mjtGeom.mjGEOM_CYLINDER:
                half = np.array([s[0], s[0], s[1]], dtype=float)
            elif gtype == mj.mjtGeom.mjGEOM_SPHERE:
                half = np.array([s[0], s[0], s[0]], dtype=float)
            else:
                half = np.asarray(s, dtype=float)
            corners = np.array(
                [
                    [sx * half[0], sy * half[1], sz * half[2]]
                    for sx in (-1.0, 1.0)
                    for sy in (-1.0, 1.0)
                    for sz in (-1.0, 1.0)
                ],
                dtype=float,
            )
            pts.append(corners @ rot_t + pos)

    stacked = np.vstack(pts)
    lo = stacked.min(axis=0)
    hi = stacked.max(axis=0)
    center = [round(float(v), 4) for v in (lo + hi) * 0.5]
    extent = [
        [round(float(x), 4), round(float(y), 4), round(float(z), 4)]
        for x in (lo[0], hi[0])
        for y in (lo[1], hi[1])
        for z in (lo[2], hi[2])
    ]
    return center, extent


def _make_cameras(center: list[float], extent: list[list[float]]) -> list[CameraPreset]:
    """Build home, palm, back, and side camera presets framed from the posed hand bounds."""
    ctr = np.asarray(center, dtype=float)
    pts = np.asarray(extent, dtype=float)
    diag = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))

    # Aim slightly above geometric center so fingertips have breathing room in straight pose.
    target = (round(float(ctr[0]), 4), round(float(ctr[1]), 4), round(float(ctr[2] + 0.008), 4))
    tgt = np.asarray(target, dtype=float)

    def eye(direction: tuple[float, float, float], scale: float) -> tuple[float, float, float]:
        u = np.asarray(direction, dtype=float)
        u = u / np.linalg.norm(u)
        p = tgt + (diag * scale) * u
        return (round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4))

    # Right hand with palm facing +Y, dorsum -Y, thumb toward -X, fingers pointing +Z.
    return [
        CameraPreset("home", "Home", eye((-0.52, 0.80, 0.28), 2.25), target),
        CameraPreset("palm", "Palm", eye((0.0, 1.0, 0.08), 2.15), target),
        CameraPreset("back", "Back", eye((0.0, -1.0, 0.08), 2.15), target),
        CameraPreset("side", "Side", eye((-1.0, 0.02, 0.08), 2.15), target),
    ]


class PersonalHandWorld(HandWorld):
    """Interactive 19-DOF Personal Right Hand world loaded directly from `hand.zip`."""

    project_id = "personal"
    visible_groups: tuple[int, ...] = (0, 1)

    def __init__(self, bundle_path: Path = BUNDLE) -> None:
        self._bundle_path = Path(bundle_path)
        m = compile_model(self._bundle_path)

        # Build 19 JointSpecs grouped by digit in exact MuJoCo joint order.
        joints: list[JointSpec] = []
        for i in range(m.njnt):
            jname = m.joint(i).name
            group, suffix = jname.split("_", 1)
            label = "Opp" if (group == "thumb" and suffix == "side") else JOINT_LABELS[suffix]
            lo, hi = m.actuator_ctrlrange[i]
            body_name = m.body(int(m.jnt_bodyid[i])).name
            joints.append(
                JointSpec(
                    name=jname,
                    label=label,
                    group=group,
                    min=round(float(lo), 4),
                    max=round(float(hi), 4),
                    unit="deg",
                    body=body_name,
                )
            )

        # Extract the 7 curated poses directly from `joints.xml` keyframes (in degrees).
        poses: dict[str, list[float]] = {}
        for name in POSE_ORDER:
            kid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY, name)
            if kid < 0:
                raise ValueError(f"missing keyframe {name!r} in {self._bundle_path}")
            poses[name] = [float(v) for v in m.key_ctrl[kid]]

        center, extent = _compute_posed_bounds(m, "rest")
        cameras = _make_cameras(center, extent)
        options = [OptionSpec("bottle", "Bottle Guide", False)]

        self._show_bottle: bool = False
        self.visible_groups = (0, 1)

        self._init_sim(
            m=m,
            joints=joints,
            poses=poses,
            default_pose="rest",
            cameras=cameras,
            extent=extent,
            center=center,
            options=options,
            speed=220.0,
        )
        self.reset()

    # --- Degree-geared actuator overrides (gear = 57.2957795131 -> d.ctrl is in degrees) ---

    def _apply_pose_immediate(self, vals: np.ndarray) -> None:
        arr = np.asarray(vals, dtype=float)
        self.d.qvel[:] = 0.0
        for i, adr in enumerate(self._jnt_qposadr):
            if adr >= 0:
                self.d.qpos[adr] = float(np.radians(arr[i]))
        self.apply_ctrl(arr)

    def apply_ctrl(self, vals: np.ndarray) -> None:
        arr = np.asarray(vals, dtype=float)
        for i, aid in enumerate(self._act_ids):
            if 0 <= aid < self.m.nu:
                self.d.ctrl[aid] = float(arr[i])

    def q_units(self) -> list[float]:
        out: list[float] = []
        for i, adr in enumerate(self._jnt_qposadr):
            v = float(np.degrees(self.d.qpos[adr])) if adr >= 0 else float(self.setpoint[i])
            out.append(round(v, 2))
        return out

    # --- Options & visibility ---

    def set_option(self, key: str, value: bool) -> bool:
        changed = super().set_option(key, value)
        if key == "bottle":
            self._show_bottle = bool(value)
            self.visible_groups = (0, 1, 2) if self._show_bottle else (0, 1)
        return changed

    def is_geom_visible(self, g: int) -> bool:
        return int(self.m.geom_group[g]) in self.visible_groups

    def body_kind(self, b: int) -> str:
        return "desk" if b == 0 else "arm"


__all__ = ["PersonalHandWorld", "BUNDLE", "compile_model"]
