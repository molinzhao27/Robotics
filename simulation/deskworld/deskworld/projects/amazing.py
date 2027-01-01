"""AmazingHand (AH_Right_5F_3S_Wrist: 5-finger 3-segment + 2-DOF wrist) for Deskworld.

Fast open-chain MuJoCo representation (~21 hinge joints, 12 actuators, 9 polynomial
linkage couplings, 0 ball joints, 0 3D loop-closure constraints) backed by compact
decimated visual assets in `assets/amazing/`.
"""

from __future__ import annotations

import json
from functools import cache
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .base import CameraPreset, HandWorld, JointSpec, OptionSpec

ASSETS_DIR = Path(__file__).resolve().parent / "assets" / "amazing"
MODEL_JSON = ASSETS_DIR / "model.json"

# Studio material palette tuned for Deskworld's Three.js PBR classifier (web/look.js):
# - r > 0.5 plastic (roughness 0.5, metalness 0): pearl shells, light structural cores
# - r <= 0.20 plastic: velvety black TPU pads, matte dark charcoal servos/plates
# - 0.21 < r < 0.50 neutral grey -> metallic steel/aluminum (roughness 0.36, metalness 0.9, +0.25 albedo)
C_SHELL = "0.945 0.945 0.955 1"
C_SHELL_PALM = "0.925 0.930 0.942 1"
C_PAD = "0.085 0.088 0.098 1"
C_FRAME = "0.155 0.162 0.178 1"
C_CORE = "0.740 0.755 0.785 1"
C_CORE_MID = "0.640 0.660 0.695 1"
C_METAL = "0.420 0.430 0.455 1"
C_DESK = "0.790 0.755 0.700 1"
C_COLL = "0.20 0.72 0.62 0.30"

# Coupled wrist ROM parameters (cad/five_finger/wrist/wrist_design.py)
WRIST_FLEX_MAX_DEG = 60.0
WRIST_DEV_MAX_DEG = 25.0
WRIST_ROM_FULL_DEV_UP_TO_DEG = 40.0
WRIST_ROM_DEV_AT_MAX_FLEX_DEG = 15.0

POSE_ORDER = (
    "rest",
    "open",
    "spread",
    "fist",
    "ok",
    "victory",
    "point",
    "pinch",
    "peace",
)

JOINT_ORDER = (
    ("wrist_flex", "Flexion", "wrist", "wrist_ring"),
    ("wrist_dev", "Deviation", "wrist", "palm"),
    ("thumb_flex", "Flexion", "thumb", "thumb_prox"),
    ("thumb_abd", "Abduction", "thumb", "thumb_prox"),
    ("index_flex", "Flexion", "index", "index_p1"),
    ("index_abd", "Abduction", "index", "index_p1"),
    ("middle_flex", "Flexion", "middle", "middle_p1"),
    ("middle_abd", "Abduction", "middle", "middle_p1"),
    ("ring_flex", "Flexion", "ring", "ring_p1"),
    ("ring_abd", "Abduction", "ring", "ring_p1"),
    ("pinky_flex", "Flexion", "pinky", "pinky_p1"),
    ("pinky_abd", "Abduction", "pinky", "pinky_p1"),
)

# Hand stands upright on z=0 (forearm z=0..0.221, palm z=0.221..0.37, tips z~0.46),
# palm facing -Y (toward viewer), thumb on +X, fingers up +Z.
CAMERAS: list[CameraPreset] = [
    CameraPreset("home", "Home", (0.48, -0.86, 0.40), (0.0, 0.0, 0.225)),
    CameraPreset("palm", "Palm", (0.0, -0.88, 0.25), (0.0, 0.0, 0.225)),
    CameraPreset("back", "Back", (0.0, 0.88, 0.25), (0.0, 0.0, 0.225)),
    CameraPreset("side", "Side", (0.86, -0.10, 0.25), (0.0, 0.0, 0.225)),
]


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


def _poly_eval(polycoef: list[float], x: float) -> float:
    """Evaluate MuJoCo ascending-power polynomial c0 + c1*x + c2*x^2 + c3*x^3 + c4*x^4."""
    acc = 0.0
    for c in reversed(polycoef):
        acc = acc * x + c
    return acc


def _clamp_wrist_deg(flex_deg: float, dev_deg: float) -> tuple[float, float]:
    """Enforce wrist_design.clamp_wrist operating ROM in degrees."""
    phi = float(np.clip(flex_deg, -WRIST_FLEX_MAX_DEG, WRIST_FLEX_MAX_DEG))
    a = abs(phi)
    if a <= WRIST_ROM_FULL_DEV_UP_TO_DEG:
        lim = WRIST_DEV_MAX_DEG
    else:
        t = min(
            1.0,
            (a - WRIST_ROM_FULL_DEV_UP_TO_DEG) / (WRIST_FLEX_MAX_DEG - WRIST_ROM_FULL_DEV_UP_TO_DEG),
        )
        lim = WRIST_DEV_MAX_DEG + t * (WRIST_ROM_DEV_AT_MAX_FLEX_DEG - WRIST_DEV_MAX_DEG)
    return phi, float(np.clip(dev_deg, -lim, lim))


def _point_in_polygon(pt: np.ndarray, poly: np.ndarray) -> bool:
    """Ray-casting point-in-polygon test for a 2D closed vertex loop."""
    x, y = float(pt[0]), float(pt[1])
    n = len(poly)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i, 0], poly[i, 1]
        xj, yj = poly[j, 0], poly[j, 1]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-15) + xi):
            inside = not inside
        j = i
    return inside


def _clamp_to_polygon(pt: np.ndarray, poly: np.ndarray) -> tuple[float, float]:
    """Return pt if inside poly, else the nearest point on poly's boundary."""
    if _point_in_polygon(pt, poly):
        return float(pt[0]), float(pt[1])
    a = poly
    b = np.roll(poly, -1, axis=0)
    ab = b - a
    denom = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
    t = np.clip(np.sum((pt - a) * ab, axis=1) / denom, 0.0, 1.0)
    proj = a + t[:, None] * ab
    d2 = np.sum((proj - pt) ** 2, axis=1)
    best = proj[int(np.argmin(d2))]
    return float(best[0]), float(best[1])


@cache
def _load_meta() -> dict:
    if not MODEL_JSON.exists():
        raise FileNotFoundError(
            f"Missing {MODEL_JSON}. Run build_amazing_assets.py first to generate compact assets."
        )
    return json.loads(MODEL_JSON.read_text())


def _build_xml(meta: dict) -> str:
    """Construct the fast open-chain AmazingHand MJCF XML from compact assets."""
    root = ET.Element("mujoco", model="amazing_hand_5f_3s_wrist")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true", meshdir=str(ASSETS_DIR))
    ET.SubElement(
        root,
        "option",
        timestep="0.004",
        integrator="implicitfast",
        iterations="16",
        ls_iterations="8",
        gravity="0 0 -9.81",
    )

    default = ET.SubElement(root, "default")
    ET.SubElement(default, "joint", damping="0.025", armature="0.002", frictionloss="0.002")
    ET.SubElement(default, "geom", condim="3", friction="0.9 0.005 0.0001")
    ET.SubElement(default, "equality", solref="0.004 1", solimp="0.95 0.99 0.001 0.5 2")

    vis_def = ET.SubElement(default, "default", **{"class": "visual"})
    ET.SubElement(vis_def, "geom", type="mesh", contype="0", conaffinity="0", group="1")

    shell_def = ET.SubElement(default, "default", **{"class": "palm_shell"})
    ET.SubElement(shell_def, "geom", type="mesh", contype="0", conaffinity="0", group="2")

    coll_def = ET.SubElement(default, "default", **{"class": "coll"})
    ET.SubElement(coll_def, "geom", group="3", contype="1", conaffinity="1", rgba=C_COLL)

    # Register compact binary STL meshes
    asset = ET.SubElement(root, "asset")
    for mname, info in meta["meshes"].items():
        ET.SubElement(asset, "mesh", name=mname, file=info["file"])

    worldbody = ET.SubElement(root, "worldbody")
    ET.SubElement(worldbody, "light", pos="0.4 -0.6 0.9", dir="-0.4 0.6 -0.9", directional="true")
    ET.SubElement(worldbody, "light", pos="-0.4 0.5 0.7", dir="0.4 -0.5 -0.7", diffuse="0.35 0.35 0.35")

    # Flat desk surface at z = 0 for Deskworld Contact shadows
    ET.SubElement(
        worldbody,
        "geom",
        name="table",
        type="box",
        pos="0 0 -0.01",
        size="0.35 0.35 0.01",
        rgba=C_DESK,
        group="0",
        contype="1",
        conaffinity="1",
    )

    for cam in CAMERAS:
        ET.SubElement(worldbody, "camera", name=cam.name, fovy="34", **_look_at(cam.pos, cam.target))

    # --- Forearm (fixed standing upright on z = 0)
    forearm = ET.SubElement(worldbody, "body", name="forearm", pos="0 0 0")
    ET.SubElement(forearm, "inertial", pos="0 0 0.11", mass="0.44", diaginertia="0.0016 0.0016 0.0005")
    ET.SubElement(forearm, "geom", name="forearm_shell", **{"class": "visual"}, mesh="forearm_shell", rgba=C_SHELL)
    ET.SubElement(forearm, "geom", name="forearm_frame", **{"class": "visual"}, mesh="forearm_frame", rgba=C_FRAME)
    ET.SubElement(forearm, "geom", name="forearm_metal", **{"class": "visual"}, mesh="forearm_metal", rgba=C_METAL)
    ET.SubElement(
        forearm,
        "geom",
        name="forearm_coll",
        **{"class": "coll"},
        type="capsule",
        fromto="0 0 0.03 0 0 0.19",
        size="0.036",
    )

    # --- 2-DOF Wrist Gimbal Ring (flexion about +X: palm-ward toward -Y)
    wrist_ring = ET.SubElement(forearm, "body", name="wrist_ring", pos=_vec(meta["wrist_pos"]))
    ET.SubElement(wrist_ring, "inertial", pos="0 0 0", mass="0.005", diaginertia="2e-7 2e-7 3.5e-7")
    wflex_lo, wflex_hi = np.radians(meta["joint_ranges_deg"]["wrist_flex"])
    ET.SubElement(
        wrist_ring,
        "joint",
        name="wrist_flex",
        type="hinge",
        axis="1 0 0",
        range=_vec([wflex_lo, wflex_hi]),
        damping="0.16",
        armature="0.01",
    )
    ET.SubElement(
        wrist_ring,
        "geom",
        name="wrist_ring_metal",
        **{"class": "visual"},
        mesh="wrist_ring_metal",
        rgba=C_METAL,
    )

    # --- Palm (deviation about +Y: radial/thumb-ward toward +X)
    palm = ET.SubElement(wrist_ring, "body", name="palm", pos="0 0 0")
    ET.SubElement(palm, "inertial", pos="0 0.005 0.085", mass="0.355", diaginertia="8e-4 3e-4 6.5e-4")
    wdev_lo, wdev_hi = np.radians(meta["joint_ranges_deg"]["wrist_dev"])
    ET.SubElement(
        palm,
        "joint",
        name="wrist_dev",
        type="hinge",
        axis="0 1 0",
        range=_vec([wdev_lo, wdev_hi]),
        damping="0.16",
        armature="0.01",
    )
    # Internal structure & 10 palm servos (group="1", always visible)
    ET.SubElement(palm, "geom", name="palm_metal", **{"class": "visual"}, mesh="palm_metal", rgba=C_METAL)
    ET.SubElement(palm, "geom", name="palm_frame", **{"class": "visual"}, mesh="palm_frame", rgba=C_FRAME)
    ET.SubElement(palm, "geom", name="palm_mounts", **{"class": "visual"}, mesh="palm_mounts", rgba=C_CORE)
    # Removable palm/back shells & grip pad (group="2", toggled by OptionSpec("shells", ...))
    ET.SubElement(palm, "geom", name="palm_shell", **{"class": "palm_shell"}, mesh="palm_shell", rgba=C_SHELL_PALM)
    ET.SubElement(palm, "geom", name="palm_pad", **{"class": "palm_shell"}, mesh="palm_pad", rgba=C_PAD)
    # Solid palm collision proxy (group="3")
    ET.SubElement(
        palm,
        "geom",
        name="palm_coll",
        **{"class": "coll"},
        type="box",
        pos="0.0 0.004 0.095",
        size="0.048 0.015 0.044",
    )

    equality = ET.SubElement(root, "equality")
    contact = ET.SubElement(root, "contact")
    ET.SubElement(contact, "exclude", body1="forearm", body2="palm")
    ET.SubElement(contact, "exclude", body1="forearm", body2="wrist_ring")

    kin = meta["kinematics"]
    ranges = meta["joint_ranges_deg"]

    # --- 3-segment fingers: index, middle, ring (std) & pinky (x0.88)
    for fname in ("index", "middle", "ring", "pinky"):
        is_pinky = fname == "pinky"
        k = kin["pinky"] if is_pinky else kin["std"]
        pfx = "pk" if is_pinky else "std"
        rad_scale = 0.88 if is_pinky else 1.0
        L1, L2, L3t, tip_z = k["L1"], k["L2"], k["L3_tip"], k["tip_z"]
        f_pose = meta["fingers"][fname]

        p1 = ET.SubElement(
            palm,
            "body",
            name=f"{fname}_p1",
            pos=_vec(f_pose["pos"]),
            quat=_vec(f_pose["quat"]),
        )
        ET.SubElement(p1, "inertial", pos=_vec([0.0, L1 * 0.5, 0.002]), mass="0.009", diaginertia="1.8e-6 4.5e-7 1.8e-6")
        abd_lo, abd_hi = np.radians(ranges[f"{fname}_abd"])
        flex_lo, flex_hi = np.radians(ranges[f"{fname}_flex"])
        ET.SubElement(
            p1,
            "joint",
            name=f"{fname}_abd",
            type="hinge",
            axis="0 0 1",
            range=_vec([abd_lo, abd_hi]),
            damping="0.03",
            armature="0.002",
        )
        ET.SubElement(
            p1,
            "joint",
            name=f"{fname}_flex",
            type="hinge",
            axis="-1 0 0",
            range=_vec([flex_lo, flex_hi]),
            damping="0.03",
            armature="0.002",
        )
        ET.SubElement(p1, "geom", name=f"{fname}_p1_shell", **{"class": "visual"}, mesh=f"{pfx}_p1_shell", rgba=C_SHELL)
        ET.SubElement(p1, "geom", name=f"{fname}_p1_pad", **{"class": "visual"}, mesh=f"{pfx}_p1_pad", rgba=C_PAD)
        ET.SubElement(p1, "geom", name=f"{fname}_p1_core", **{"class": "visual"}, mesh=f"{pfx}_p1_core", rgba=C_CORE)
        ET.SubElement(
            p1,
            "geom",
            name=f"{fname}_p1_coll",
            **{"class": "coll"},
            type="capsule",
            fromto=_vec([0.0, 0.011, 0.0, 0.0, L1 - 0.008, 0.0]),
            size=f"{0.0072 * rad_scale:.5f}",
        )

        p2 = ET.SubElement(p1, "body", name=f"{fname}_p2", pos=_vec([0.0, L1, 0.0]))
        ET.SubElement(p2, "inertial", pos=_vec([0.0, L2 * 0.5, 0.0]), mass="0.004", diaginertia="3.1e-7 1.1e-7 3.2e-7")
        ET.SubElement(
            p2,
            "joint",
            name=f"{fname}_pip",
            type="hinge",
            axis="-1 0 0",
            range="-0.55 1.55",
            damping="0.006",
            armature="0.0005",
        )
        ET.SubElement(p2, "geom", name=f"{fname}_p2_shell", **{"class": "visual"}, mesh=f"{pfx}_p2_shell", rgba=C_SHELL)
        ET.SubElement(p2, "geom", name=f"{fname}_p2_pad", **{"class": "visual"}, mesh=f"{pfx}_p2_pad", rgba=C_PAD)
        ET.SubElement(p2, "geom", name=f"{fname}_p2_core", **{"class": "visual"}, mesh=f"{pfx}_p2_core", rgba=C_CORE_MID)
        ET.SubElement(
            p2,
            "geom",
            name=f"{fname}_p2_coll",
            **{"class": "coll"},
            type="capsule",
            fromto=_vec([0.0, 0.006, 0.0, 0.0, L2 - 0.005, 0.0]),
            size=f"{0.0066 * rad_scale:.5f}",
        )

        p3 = ET.SubElement(p2, "body", name=f"{fname}_p3", pos=_vec([0.0, L2, 0.0]))
        ET.SubElement(p3, "inertial", pos=_vec([0.0, L3t * 0.45, 0.0]), mass="0.0035", diaginertia="2.6e-7 7.5e-8 2.5e-7")
        ET.SubElement(
            p3,
            "joint",
            name=f"{fname}_dip",
            type="hinge",
            axis="-1 0 0",
            range="-0.45 1.15",
            damping="0.004",
            armature="0.0003",
        )
        ET.SubElement(p3, "geom", name=f"{fname}_p3_shell", **{"class": "visual"}, mesh=f"{pfx}_p3_shell", rgba=C_SHELL)
        ET.SubElement(p3, "geom", name=f"{fname}_p3_pad", **{"class": "visual"}, mesh=f"{pfx}_p3_pad", rgba=C_PAD)
        ET.SubElement(p3, "geom", name=f"{fname}_p3_core", **{"class": "visual"}, mesh=f"{pfx}_p3_core", rgba=C_CORE)
        ET.SubElement(
            p3,
            "geom",
            name=f"{fname}_p3_coll",
            **{"class": "coll"},
            type="capsule",
            fromto=_vec([0.0, 0.005, 0.0, 0.0, L3t - 0.001, -0.001]),
            size=f"{0.0058 * rad_scale:.5f}",
        )
        ET.SubElement(p3, "site", name=f"tip_{fname}", pos=_vec([0.0, L3t, tip_z]), size="0.0015", group="3")

        # Polynomial linkage couplings: pip(mcp) and dip(pip)
        ET.SubElement(
            equality,
            "joint",
            name=f"{fname}_pip_eq",
            joint1=f"{fname}_pip",
            joint2=f"{fname}_flex",
            polycoef=_vec(k["pip_of_mcp"]),
        )
        ET.SubElement(
            equality,
            "joint",
            name=f"{fname}_dip_eq",
            joint1=f"{fname}_dip",
            joint2=f"{fname}_pip",
            polycoef=_vec(k["dip_of_pip"]),
        )
        ET.SubElement(contact, "exclude", body1="palm", body2=f"{fname}_p1")
        ET.SubElement(contact, "exclude", body1=f"{fname}_p1", body2=f"{fname}_p2")
        ET.SubElement(contact, "exclude", body1=f"{fname}_p2", body2=f"{fname}_p3")

    # --- Thumb (2-segment slim mount)
    tk = kin["thumb"]
    t_L1 = tk["L1"]
    t_pose = meta["fingers"]["thumb"]
    t_prox = ET.SubElement(
        palm,
        "body",
        name="thumb_prox",
        pos=_vec(t_pose["pos"]),
        quat=_vec(t_pose["quat"]),
    )
    ET.SubElement(t_prox, "inertial", pos="0 0.026 0.002", mass="0.010", diaginertia="2.4e-6 5e-7 2.4e-6")
    tabd_lo, tabd_hi = np.radians(ranges["thumb_abd"])
    tflex_lo, tflex_hi = np.radians(ranges["thumb_flex"])
    ET.SubElement(
        t_prox,
        "joint",
        name="thumb_abd",
        type="hinge",
        axis="0 0 1",
        range=_vec([tabd_lo, tabd_hi]),
        damping="0.03",
        armature="0.002",
    )
    ET.SubElement(
        t_prox,
        "joint",
        name="thumb_flex",
        type="hinge",
        axis="-1 0 0",
        range=_vec([tflex_lo, tflex_hi]),
        damping="0.03",
        armature="0.002",
    )
    ET.SubElement(t_prox, "geom", name="thumb_prox_shell", **{"class": "visual"}, mesh="thumb_prox_shell", rgba=C_SHELL)
    ET.SubElement(t_prox, "geom", name="thumb_prox_pad", **{"class": "visual"}, mesh="thumb_prox_pad", rgba=C_PAD)
    ET.SubElement(t_prox, "geom", name="thumb_prox_core", **{"class": "visual"}, mesh="thumb_prox_core", rgba=C_CORE)
    ET.SubElement(
        t_prox,
        "geom",
        name="thumb_prox_coll",
        **{"class": "coll"},
        type="capsule",
        fromto=_vec([0.0, 0.012, 0.0, 0.0, t_L1 - 0.008, 0.0]),
        size="0.0085",
    )

    t_dist = ET.SubElement(t_prox, "body", name="thumb_dist", pos=_vec([0.0, t_L1, 0.0]))
    ET.SubElement(t_dist, "inertial", pos="0 0.020 0.0", mass="0.0055", diaginertia="5.5e-7 3.6e-7 7.5e-7")
    ET.SubElement(
        t_dist,
        "joint",
        name="thumb_ip",
        type="hinge",
        axis="-1 0 0",
        range="-0.45 1.35",
        damping="0.006",
        armature="0.0005",
    )
    ET.SubElement(t_dist, "geom", name="thumb_dist_shell", **{"class": "visual"}, mesh="thumb_dist_shell", rgba=C_SHELL)
    ET.SubElement(t_dist, "geom", name="thumb_dist_pad", **{"class": "visual"}, mesh="thumb_dist_pad", rgba=C_PAD)
    ET.SubElement(t_dist, "geom", name="thumb_dist_core", **{"class": "visual"}, mesh="thumb_dist_core", rgba=C_CORE)
    ET.SubElement(
        t_dist,
        "geom",
        name="thumb_dist_coll",
        **{"class": "coll"},
        type="capsule",
        fromto="0 0.008 0 0 0.036 -0.001",
        size="0.0068",
    )
    ET.SubElement(t_dist, "site", name="tip_thumb", pos=_vec([0.0, tk["L2_tip"], -0.003]), size="0.0015", group="3")

    ET.SubElement(
        equality,
        "joint",
        name="thumb_ip_eq",
        joint1="thumb_ip",
        joint2="thumb_flex",
        polycoef=_vec(tk["ip_of_mcp"]),
    )
    ET.SubElement(contact, "exclude", body1="palm", body2="thumb_prox")
    ET.SubElement(contact, "exclude", body1="thumb_prox", body2="thumb_dist")

    # --- 12 Position Actuators (2 wrist + 10 digit flex/abd)
    actuator = ET.SubElement(root, "actuator")
    for jname, _, group, _ in JOINT_ORDER:
        lo, hi = np.radians(ranges[jname])
        if group == "wrist":
            ET.SubElement(
                actuator,
                "position",
                name=jname,
                joint=jname,
                kp="26.0",
                kv="1.4",
                ctrlrange=_vec([lo, hi]),
                forcerange="-3.2 3.2",
            )
        else:
            ET.SubElement(
                actuator,
                "position",
                name=jname,
                joint=jname,
                kp="3.8",
                kv="0.18",
                ctrlrange=_vec([lo, hi]),
                forcerange="-0.85 0.85",
            )

    return ET.tostring(root, encoding="unicode")


class AmazingHandWorld(HandWorld):
    """Interactive 12-DOF AmazingHand (AH_Right_5F_3S_Wrist) MuJoCo world."""

    project_id = "amazing-hand"

    def __init__(self) -> None:
        meta = _load_meta()
        self._meta = meta
        self._thumb_poly = np.asarray(meta["kinematics"]["thumb"]["envelope_deg"], dtype=float)
        self._kin = meta["kinematics"]

        m = mj.MjModel.from_xml_string(_build_xml(meta))

        ranges = meta["joint_ranges_deg"]
        joints = [
            JointSpec(
                name=jname,
                label=label,
                group=group,
                min=float(ranges[jname][0]),
                max=float(ranges[jname][1]),
                unit="deg",
                body=body,
            )
            for jname, label, group, body in JOINT_ORDER
        ]
        self._joint_index = {j.name: idx for idx, j in enumerate(joints)}

        raw_poses = meta["poses_deg"]
        poses: dict[str, list[float]] = {
            pname: [float(raw_poses[pname][jname]) for jname, _, _, _ in JOINT_ORDER]
            for pname in POSE_ORDER
            if pname in raw_poses
        }

        extent = [
            [-0.09, -0.09, 0.00],
            [0.09, -0.09, 0.00],
            [-0.09, 0.09, 0.46],
            [0.09, 0.09, 0.46],
        ]
        center = [0.0, 0.0, 0.255]
        options = [OptionSpec("shells", "Palm Shells", True)]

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

        # Cache passive coupled joint qpos addresses for exact frame-0 reset initialization
        self._coupled_qpos: dict[str, int] = {}
        for fname in ("index", "middle", "ring", "pinky"):
            for sfx in ("pip", "dip"):
                jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, f"{fname}_{sfx}")
                self._coupled_qpos[f"{fname}_{sfx}"] = int(m.jnt_qposadr[jid])
        jid_tip = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, "thumb_ip")
        self._coupled_qpos["thumb_ip"] = int(m.jnt_qposadr[jid_tip])

        self.reset()

    def clamp_target(self, vals: np.ndarray) -> np.ndarray:
        out = super().clamp_target(vals).copy()
        # 1. Coupled wrist operating ROM (wrist_design.clamp_wrist)
        i_wf = self._joint_index["wrist_flex"]
        i_wd = self._joint_index["wrist_dev"]
        out[i_wf], out[i_wd] = _clamp_wrist_deg(out[i_wf], out[i_wd])

        # 2. Slim-mount thumb shell-clearing envelope (layout.THUMB_ENVELOPE["slim"])
        i_tf = self._joint_index["thumb_flex"]
        i_ta = self._joint_index["thumb_abd"]
        out[i_tf], out[i_ta] = _clamp_to_polygon(np.array([out[i_tf], out[i_ta]]), self._thumb_poly)
        return out

    def _apply_pose_immediate(self, vals: np.ndarray) -> None:
        super()._apply_pose_immediate(vals)
        # Initialize coupled distal hinges directly from linkage polynomials for zero frame-0 lag
        for fname in ("index", "middle", "ring", "pinky"):
            k = self._kin["pinky"] if fname == "pinky" else self._kin["std"]
            mcp = float(np.radians(vals[self._joint_index[f"{fname}_flex"]]))
            pip = _poly_eval(k["pip_of_mcp"], mcp)
            dip = _poly_eval(k["dip_of_pip"], pip)
            self.d.qpos[self._coupled_qpos[f"{fname}_pip"]] = pip
            self.d.qpos[self._coupled_qpos[f"{fname}_dip"]] = dip
        tmcp = float(np.radians(vals[self._joint_index["thumb_flex"]]))
        self.d.qpos[self._coupled_qpos["thumb_ip"]] = _poly_eval(self._kin["thumb"]["ip_of_mcp"], tmcp)

    def set_option(self, key: str, value: bool) -> bool:
        changed = super().set_option(key, value)
        if key == "shells" and changed:
            self.visible_groups = (0, 1, 2) if value else (0, 1)
        return changed
