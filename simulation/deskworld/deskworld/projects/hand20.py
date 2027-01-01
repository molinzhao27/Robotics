"""HAND20 Slim R120 L8 (20-DOF cycloidal dexterous hand) for Deskworld.

Uses compact decimated link-local CAD visual meshes exported from the 416-part
Working HAND20 assembly (warm-white structural finish + Option C fingertip cups
+ brushed steel Mosrac J1506 cycloidal actuators) in `assets/hand20/`.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from functools import cache
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .base import REPO_ROOT, CameraPreset, HandWorld, JointSpec, OptionSpec

MM = 1e-3
ASSETS_DIR = Path(__file__).resolve().parent / "assets" / "hand20"
MANIFEST_JSON = ASSETS_DIR / "manifest.json"
PROFILE_PATH = REPO_ROOT / "hands/hand20/slim/architecture/profile.json"
PROFILE_PY = REPO_ROOT / "hands/hand20/slim/profile.py"

# Studio environment palette:
# - Minimalist dark-slate wrist pedestal (#26292E, matte rubber/anodized)
# - Brushed satin steel pedestal trim ring (classified as metal by web/look.js)
# - Warm neutral wood desk surface
C_SLATE = "0.145 0.155 0.172 1"
C_STEEL_TRIM = "0.495 0.500 0.505 1"
C_DESK = "0.790 0.755 0.700 1"
C_COLL = "0.20 0.72 0.62 0.35"

# Minimalist pedestal top height (m); palm mount Z is computed from the exact
# measured wrist bottom (`palm_bounds_m[0][1]`) so the wrist rests flush on top.
PEDESTAL_TOP_Z = 0.056

# Palm frame -> world frame:
# Palm +Y (distal) -> world +Z (up)
# Palm -Z (palmar) -> world -Y (facing viewer)
# Palm -X (radial/thumb) -> world +X (viewer's right, anatomically right hand)
# Rotation matrix: [[-1, 0, 0], [0, 0, 1], [0, 1, 0]] -> unit quat (w, x, y, z) = (0, 0, s, s)
PALM_QUAT = (0.0, 0.0, float(np.sqrt(0.5)), float(np.sqrt(0.5)))

DIGIT_GROUPS = {
    "index": "Index",
    "middle": "Middle",
    "ring": "Ring",
    "little": "Little",
    "thumb": "Thumb",
}

JOINT_LABELS = {
    "spread": "Spread",
    "mcp": "MCP",
    "pip": "PIP",
    "dip": "DIP",
    "opposition": "Opposition",
    "cmc": "CMC",
    "ip": "IP",
}

POSE_ORDER = (
    "rest",
    "open",
    "spread",
    "hero",
    "personal",
    "pinch_index",
    "pinch_middle",
    "pinch_ring",
    "pinch_little",
    "fist",
    "neutral",
)

CAMERAS: list[CameraPreset] = [
    CameraPreset("home", "Home", (0.31, -0.49, 0.24), (0.0, -0.01, 0.145)),
    CameraPreset("palm", "Palm", (0.0, -0.54, 0.165), (0.0, -0.01, 0.145)),
    CameraPreset("back", "Back", (0.0, 0.54, 0.185), (0.0, 0.0, 0.145)),
    CameraPreset("side", "Side", (0.52, -0.06, 0.165), (0.0, -0.01, 0.145)),
]


@cache
def _load_profile_module():
    """Load the authoritative HAND20 Slim profile module without mutating sys.path."""
    mod_name = "_deskworld_hand20_slim_profile"
    if mod_name in sys.modules:
        return sys.modules[mod_name]
    spec = importlib.util.spec_from_file_location(mod_name, PROFILE_PY)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load HAND20 slim profile from {PROFILE_PY}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


@cache
def _load_manifest() -> dict:
    if not MANIFEST_JSON.exists():
        raise FileNotFoundError(
            f"Missing {MANIFEST_JSON}. Run deskworld/projects/build_hand20_assets.py first."
        )
    return json.loads(MANIFEST_JSON.read_text())


def _vec(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in np.asarray(values, dtype=float).ravel())


def _mat_to_quat(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4, dtype=float)
    mj.mju_mat2Quat(q, np.asarray(R, dtype=float).reshape(9))
    return q


def _look_at(eye: tuple[float, float, float], target: tuple[float, float, float]) -> dict[str, str]:
    e = np.asarray(eye, dtype=float)
    t = np.asarray(target, dtype=float)
    back = (e - t) / np.linalg.norm(e - t)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    return {"pos": _vec(e), "xyaxes": _vec(np.r_[right, up])}


def _add_env_vis(parent_el: ET.Element, name: str, rgba: str, **attrs) -> None:
    ET.SubElement(
        parent_el,
        "geom",
        name=name,
        rgba=rgba,
        group="0",
        contype="0",
        conaffinity="0",
        **attrs,
    )


def _add_link_meshes(body_el: ET.Element, link_name: str, manifest: dict) -> None:
    """Attach all decimated CAD visual STL meshes belonging to `link_name` (group=1)."""
    for entry in manifest["links"].get(link_name, ()):
        mesh_name = Path(entry["file"]).stem
        ET.SubElement(
            body_el,
            "geom",
            name=f"vis_{mesh_name}",
            type="mesh",
            mesh=mesh_name,
            rgba=_vec(entry["rgba"]),
            group="1",
            contype="0",
            conaffinity="0",
        )


def _add_coll(
    parent_el: ET.Element,
    name: str,
    contype: int,
    conaffinity: int,
    **attrs,
) -> None:
    ET.SubElement(
        parent_el,
        "geom",
        name=name,
        rgba=C_COLL,
        group="3",
        contype=str(contype),
        conaffinity=str(conaffinity),
        **attrs,
    )


@cache
def _build_xml() -> str:
    """Build the complete HAND20 Slim R120 L8 MJCF XML string backed by CAD meshes."""
    prof = _load_profile_module()
    manifest = _load_manifest()
    joints = prof.joints()

    root = ET.Element("mujoco", model="HAND20 Slim R120 L8")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true", meshdir=str(ASSETS_DIR))
    ET.SubElement(
        root,
        "option",
        timestep="0.002",
        integrator="implicitfast",
        gravity="0 0 -9.81",
    )
    ET.SubElement(root, "visual").append(
        ET.Element("global", offwidth="1600", offheight="1200")
    )

    defaults = ET.SubElement(root, "default")
    ET.SubElement(
        defaults,
        "geom",
        condim="3",
        friction="0.4 0.005 0.0001",
        solref="0.006 1",
        solimp="0.9 0.96 0.002",
    )
    servo = ET.SubElement(defaults, "default", {"class": "h20"})
    ET.SubElement(
        servo,
        "joint",
        type="hinge",
        armature="0.00025",
        damping="0.008",
        solreflimit="0.005 1",
    )
    ET.SubElement(
        servo,
        "position",
        kp="4.0",
        kv="0.12",
        forcerange="-0.35 0.35",
    )

    # Register compact binary CAD STL meshes from manifest.json
    asset = ET.SubElement(root, "asset")
    for entries in manifest["links"].values():
        for entry in entries:
            ET.SubElement(asset, "mesh", name=Path(entry["file"]).stem, file=entry["file"])

    world = ET.SubElement(root, "worldbody")
    actuators = ET.SubElement(root, "actuator")

    # Studio lighting for MuJoCo Renderer (/api/look)
    ET.SubElement(world, "light", pos="0.38 -0.55 0.72", dir="-0.45 0.65 -0.80", directional="true")
    ET.SubElement(world, "light", pos="-0.42 0.48 0.55", dir="0.45 -0.50 -0.60", diffuse="0.38 0.38 0.40")

    # Studio cameras for MuJoCo Renderer (/api/look)
    for cam in CAMERAS:
        ET.SubElement(world, "camera", name=cam.name, fovy="32", **_look_at(cam.pos, cam.target))
    ET.SubElement(
        world,
        "camera",
        name="front",
        fovy="32",
        **_look_at(CAMERAS[0].pos, CAMERAS[0].target),
    )

    # Flat desk slab on worldbody (b == 0) so Deskworld Contact shadow plane aligns at z = 0
    ET.SubElement(
        world,
        "geom",
        name="table",
        type="box",
        pos="0 0 -0.01",
        size="0.35 0.35 0.01",
        rgba=C_DESK,
        group="0",
        contype="1",
        conaffinity="0",
    )

    # Minimalist dark-slate wrist pedestal rising from z = 0 to z = PEDESTAL_TOP_Z (flush under wrist base)
    ped = ET.SubElement(world, "body", name="pedestal", pos="0 0 0")
    _add_env_vis(ped, "pedestal_base", C_SLATE, type="cylinder", pos="0 0 0.006", size="0.062 0.006")
    _add_env_vis(ped, "pedestal_trim", C_STEEL_TRIM, type="cylinder", pos="0 0 0.0135", size="0.042 0.0015")
    _add_env_vis(ped, "pedestal_stem", C_SLATE, type="cylinder", pos="0 0 0.0335", size="0.018 0.0185")
    _add_env_vis(ped, "pedestal_plate", C_SLATE, type="box", pos="0 0 0.054", size="0.029 0.0145 0.002")

    # Collision bitmasks:
    # bit 1 = palm core (collides only with distal tips so fist/pinch never snags palm)
    # bits 2,4,8,16,32 = index, middle, ring, little, thumb (inter-digit active, intra-digit off)
    palm_bit = 1
    digit_bits = {"index": 2, "middle": 4, "ring": 8, "little": 16, "thumb": 32}
    all_digits = sum(digit_bits.values())

    # Align palm_frame wrist base (y = palm_min_y) flush onto pedestal top (z = PEDESTAL_TOP_Z)
    palm_min_y_m = float(manifest["palm_bounds_m"][0][1])
    palm_pos = (0.0, 0.0, PEDESTAL_TOP_Z - palm_min_y_m)

    palm = ET.SubElement(
        world,
        "body",
        name="palm",
        pos=_vec(palm_pos),
        quat=_vec(PALM_QUAT),
    )
    ET.SubElement(palm, "inertial", pos="0.005 0.032 0", mass="0.110", diaginertia="8e-5 6e-5 1.1e-4")
    _add_link_meshes(palm, "palm", manifest)

    # Inset palm collision core (only active against distal tips)
    _add_coll(
        palm,
        "palm_coll",
        palm_bit,
        all_digits,
        type="box",
        pos=_vec(np.array([5.0, 31.0, 0.0]) * MM),
        size=_vec(np.array([29.0, 24.0, 8.2]) * MM),
    )

    bodies: dict[str, ET.Element] = {"palm": palm}
    stage_masses = {
        "spread": 0.006,
        "opposition": 0.006,
        "mcp": 0.008,
        "cmc": 0.008,
        "pip": 0.005,
        "dip": 0.005,
        "ip": 0.005,
    }

    by_digit: dict[str, list] = {d: [] for d in prof.DIGITS}
    for j in joints:
        by_digit[j.digit].append(j)

    for digit in prof.DIGITS:
        a_len, b_len, c_len = prof.lengths(digit)
        chain = by_digit[digit]
        dbit = digit_bits[digit]
        other_digits = all_digits ^ dbit

        for idx, j in enumerate(chain):
            suffix = j.name.split("_", 1)[1]
            parent_el = bodies[j.parent]

            # Create child link body at exact Slim R120 L8 joint origin
            child_el = ET.SubElement(
                parent_el,
                "body",
                name=j.child,
                pos=_vec(j.origin[:3, 3] * MM),
                quat=_vec(_mat_to_quat(j.origin[:3, :3])),
            )
            bodies[j.child] = child_el

            # Realistic link inertial
            mass = stage_masses[suffix]
            if idx == 0:
                com = (0.0, 12.0, -4.0) if digit == "thumb" else (0.0, 12.0, 0.0)
            elif idx == 1:
                com = (0.0, a_len * 0.5, -1.5 if digit == "thumb" else 0.0)
            elif idx == 2:
                com = (0.0, b_len * 0.5, 0.0)
            else:
                com = (0.0, c_len * 0.45, 0.0)
            ET.SubElement(
                child_el,
                "inertial",
                pos=_vec(np.array(com) * MM),
                mass=f"{mass:.5f}",
                diaginertia="3.5e-6 2.5e-6 3.5e-6",
            )

            # Hinge joint + position actuator
            lo_rad, hi_rad = np.deg2rad(j.limits)
            lim_str = _vec([lo_rad, hi_rad])
            ET.SubElement(child_el, "joint", {"class": "h20"}, name=j.name, axis=_vec(j.axis), range=lim_str)
            ET.SubElement(actuators, "position", {"class": "h20"}, name=f"{j.name}_act", joint=j.name, ctrlrange=lim_str)

            # Real link-local CAD visual meshes (group="1")
            _add_link_meshes(child_el, j.child, manifest)

            # Lightweight inter-digit collision capsules (group="3") & fingertip witness site
            if digit != "thumb":
                if idx == 1:
                    _add_coll(
                        child_el,
                        f"{j.name}_coll",
                        dbit,
                        other_digits,
                        type="capsule",
                        fromto=_vec(np.array([0.0, 10.5, 0.0, 0.0, a_len - 10.5, 0.0]) * MM),
                        size=_vec([6.0 * MM]),
                    )
                elif idx == 2:
                    _add_coll(
                        child_el,
                        f"{j.name}_coll",
                        dbit,
                        other_digits,
                        type="capsule",
                        fromto=_vec(np.array([0.0, 8.5, 0.0, 0.0, b_len - 8.5, 0.0]) * MM),
                        size=_vec([5.8 * MM]),
                    )
                elif idx == 3:
                    tip_c = c_len - 7.0
                    _add_coll(
                        child_el,
                        f"{j.name}_coll",
                        dbit,
                        other_digits | palm_bit,
                        type="capsule",
                        fromto=_vec(np.array([0.0, 9.0, 0.0, 0.0, tip_c, 0.0]) * MM),
                        size=_vec([5.9 * MM]),
                    )
                    ET.SubElement(
                        child_el,
                        "site",
                        name=f"{digit}_tip",
                        pos=_vec(np.array([0.0, c_len, 0.0]) * MM),
                        size="0.0012",
                        rgba="0.98 0.95 0.85 1",
                        group="3",
                    )
            else:
                if idx == 1:
                    mcp_pos = chain[2].origin[:3, 3]
                    _add_coll(
                        child_el,
                        "thumb_cmc_coll",
                        dbit,
                        other_digits,
                        type="capsule",
                        fromto=_vec(np.r_[mcp_pos * 0.25, mcp_pos * 0.78] * MM),
                        size=_vec([5.8 * MM]),
                    )
                elif idx == 2:
                    _add_coll(
                        child_el,
                        "thumb_mcp_coll",
                        dbit,
                        other_digits,
                        type="capsule",
                        fromto=_vec(np.array([0.0, 9.5, 0.0, 0.0, b_len - 9.5, 0.0]) * MM),
                        size=_vec([6.0 * MM]),
                    )
                elif idx == 3:
                    tip_c = c_len - 7.4
                    _add_coll(
                        child_el,
                        "thumb_ip_coll",
                        dbit,
                        other_digits | palm_bit,
                        type="capsule",
                        fromto=_vec(np.array([0.0, 9.0, 0.0, 0.0, tip_c, 0.0]) * MM),
                        size=_vec([6.2 * MM]),
                    )
                    ET.SubElement(
                        child_el,
                        "site",
                        name="thumb_tip",
                        pos=_vec(np.array([0.0, c_len, 0.0]) * MM),
                        size="0.0012",
                        rgba="0.98 0.95 0.85 1",
                        group="3",
                    )

    return ET.tostring(root, encoding="unicode")


class Hand20World(HandWorld):
    """Interactive 20-DOF HAND20 Slim R120 L8 MuJoCo simulation world."""

    project_id = "hand20"

    def __init__(self) -> None:
        self._prof = _load_profile_module()
        m = mj.MjModel.from_xml_string(_build_xml())

        joints = [
            JointSpec(
                name=j.name,
                label=JOINT_LABELS[j.name.split("_", 1)[1]],
                group=DIGIT_GROUPS[j.digit],
                min=float(j.limits[0]),
                max=float(j.limits[1]),
                unit="deg",
                body=j.child,
            )
            for j in self._prof.joints()
        ]
        self._joint_names = tuple(j.name for j in joints)
        self._jnt_min = np.array([j.min for j in joints], dtype=float)
        self._jnt_max = np.array([j.max for j in joints], dtype=float)

        poses: dict[str, list[float]] = {}
        for name in POSE_ORDER:
            pdict = self._prof.POSES[name]
            poses[name] = [float(pdict[jn]) for jn in self._joint_names]

        extent = [
            [-0.10, -0.10, 0.00],
            [0.11, -0.10, 0.00],
            [-0.10, 0.08, 0.29],
            [0.11, 0.08, 0.29],
        ]
        center = [0.0, -0.01, 0.155]
        options = [OptionSpec("collision", "Collision Proxies", False)]

        self._tick_count = 0
        self._last_warn_q: np.ndarray | None = None
        self._target_warnings: list[str] = []
        self._q_warnings: list[str] = []

        self._init_sim(
            m=m,
            joints=joints,
            poses=poses,
            default_pose="rest",
            cameras=CAMERAS,
            extent=extent,
            center=center,
            options=options,
            speed=220.0,
        )
        self.reset()

    def _eval_warnings(self, angles_deg: np.ndarray) -> list[str]:
        clamped = np.clip(angles_deg, self._jnt_min, self._jnt_max)
        use = np.where(np.abs(angles_deg - clamped) < 0.25, clamped, angles_deg)
        q_map = dict(zip(self._joint_names, (float(v) for v in use), strict=True))
        return list(self._prof.motion_warnings(q_map))

    def reset(self, pose: str | None = None) -> None:
        self._tick_count = 0
        self._last_warn_q = None
        self._target_warnings = []
        self._q_warnings = []
        super().reset(pose)

    def set_joint(self, i: int, value: float) -> None:
        super().set_joint(i, value)
        self._target_warnings = self._eval_warnings(self.target)
        self.warnings = list(self._q_warnings or self._target_warnings)

    def set_pose(self, name: str) -> None:
        if name == "pinch":
            name = "pinch_index"
        super().set_pose(name)
        self._target_warnings = self._eval_warnings(self.target)
        self.warnings = list(self._q_warnings or self._target_warnings)

    def set_option(self, key: str, value: bool) -> bool:
        changed = super().set_option(key, value)
        if key == "collision" and changed:
            self.visible_groups = (0, 1, 2, 3) if value else (0, 1, 2)
        return changed

    def update_warnings(self) -> None:
        """Screen current pose against HAND20 Slim coupled-clearance rules.

        Caches evaluations when joints are steady so 100 physics ticks stay well
        under 20 ms while still reporting live warnings immediately on arrival
        or slider drag.
        """
        self._tick_count += 1
        q_deg = np.degrees(self.d.qpos[: len(self.joints)])
        moving = not np.allclose(self.setpoint, self.target, atol=1e-4)

        if self._last_warn_q is None:
            should_check = True
        else:
            delta = float(np.max(np.abs(q_deg - self._last_warn_q)))
            if moving:
                should_check = (self._tick_count % 8 == 0) and delta > 0.5
            else:
                should_check = delta > 0.25

        if should_check:
            self._last_warn_q = q_deg.copy()
            self._q_warnings = self._eval_warnings(q_deg)

        self.warnings = list(self._q_warnings or self._target_warnings)
