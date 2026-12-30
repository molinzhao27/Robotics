"""Generate the complete contact scene from the CAD manifest and measured slice estimates."""

from __future__ import annotations

import json
import os
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from deskarm.geometry import (
    AXES,
    CHEEK,
    CX,
    CZ,
    ECC,
    FORE,
    FORE_FACE,
    HIGH,
    LOW,
    NAMES,
    PLATE,
    POKE,
    ROLL_X,
    ROOT,
    ROUND_CENTRE,
    SHOULDER,
    TIP,
    UPPER,
    UPPER_FACE,
)
from deskarm.settings import CAP, DT, HOME, KP, KV, XML

from .dynamics import bodies


def numbers(v):
    return " ".join(f"{x:.10g}" for x in np.atleast_1d(v))


def quat(r):
    return numbers(np.roll(r.as_quat(), 1))


def add(parent, kind, **kw):
    return ET.SubElement(
        parent, kind, {k: v if isinstance(v, str) else numbers(v) for k, v in kw.items()}
    )


def proxy(b, name, centre, dims, *, pad=False):
    attr = dict(
        name=name,
        type="box",
        pos=np.array(centre) * 0.001,
        size=np.array(dims) * 0.0005,
        rgba="0.25 0.4 0.6 0.35",
        density=0,
        group=3,
        contype=4,
        conaffinity=7,
    )
    if pad:
        attr.update(
            friction=[1.15, 0.002, 0.0001],
            condim=4,
            priority=2,
            solref=[0.005, 1],
            solimp=[0.92, 0.98, 0.0006],
        )
    add(b, "geom", **attr)


def sleeve_contacts(g, assets):
    """Use the fitted sleeve hull on each finger.

    Convex decomposition along each bend keeps the inside of the claw open.
    The thin cap skirts are present in the exported meshes and exact replay.
    """
    from scipy.spatial import ConvexHull

    from .dynamics import mesh

    data = json.loads((ROOT / "sim/parts.json").read_text())
    for b, side, s, filename in (
        ("hand", "right", -1, "36_cradle"),
        ("hook", "left", 1, "37_hook"),
    ):
        part = next(p for p in data if p["name"] == filename)
        shape = mesh(part["file"]).copy().apply_transform(part["pose"])
        # The wrist pocket guard already covers the fixed cradle up to X=119.6.
        cuts = [119.601] if b == "hand" else [90.0, 112.0, 119.0, 123.0]
        cuts.extend([130, 138, 141, 144, 151, 157, 160, 162, 165, 168])
        for i, (a, z) in enumerate(zip(cuts, cuts[1:])):
            vertices = (
                shape.slice_plane([a, 0, 0], [1, 0, 0]).slice_plane([z, 0, 0], [-1, 0, 0]).vertices
            )
            hull = ConvexHull(vertices)
            key = f"{side}_bar_{i}"
            add(assets, "mesh", name=key, vertex=vertices[hull.vertices].flatten() / 1000)
            add(
                g[b],
                "geom",
                name=key,
                type="mesh",
                mesh=key,
                contype=4,
                conaffinity=7,
                group=3,
                density=0,
                rgba="0.25 0.4 0.6 0.35",
            )
        centre = np.array([ROUND_CENTRE[0], s * ROUND_CENTRE[1], 0])
        # A single convex sleeve keeps the 6 mm nose in plan and 12 mm
        # nose in elevation. Its internal recess faces the PLA tongue.
        boot = next(p for p in data if p["body"] == b and p["name"] == "38_round_tip_TPU")
        pts = mesh(boot["file"]).copy().apply_transform(boot["pose"]).vertices
        key = side + "_sleeve"
        add(assets, "mesh", name=key, vertex=pts[ConvexHull(pts).vertices].flatten() / 1000)
        shape_args = dict(type="mesh", mesh=key)
        add(
            g[b],
            "geom",
            name=side + "_pad",
            **shape_args,
            friction=[1.15, 0.002, 0.0001],
            condim=4,
            priority=2,
            solref=[0.005, 1],
            solimp=[0.92, 0.98, 0.0006],
            density=0,
            group=3,
            contype=4,
            conaffinity=7,
            rgba="0.1 0.7 0.5 0.4",
        )
        add(
            g[b],
            "site",
            name="hook_tip" if s > 0 else "fixed_tip",
            pos=centre / 1000,
            size=0.00055,
            rgba="0 0 0 0",
        )
    add(g["hand"], "site", name="poke", pos=np.asarray(POKE) / 1000, size=0.0005, rgba="0 0 0 0")
    add(g["hand"], "site", name="tcp", pos=[TIP / 1000, 0, 0], size=0.0015, rgba="0 0 0 0")


def collision(g, assets):
    # Bounding volumes follow the material in active regions. The central fork gap
    # stays open. Exact STL interference is checked separately by cad.verify.
    # The printed mount is rigid in the scene. These boxes are only contact proxies.
    proxy(g["base"], "saddle_top", (-15, 0, 7.8), (90, 72, 12.4))
    proxy(g["base"], "saddle_back", (-51, 0, -24.8), (18, 72, 49.6))
    proxy(g["base"], "saddle_return", (-30.5, 0, -59.6), (59, 72, 20))
    proxy(g["base"], "pressure_pad", (-18, 0, -25), (35.6, 71.6, 10))
    proxy(g["base"], "jack_pair", (-18, 0, -39.8), (33, 80, 19.6))
    add(
        g["base"],
        "geom",
        type="cylinder",
        name="base_rim",
        pos=[0, 0, 0.04225],
        size=[0.040, 0.02825],
        density=0,
        contype=4,
        conaffinity=7,
        group=3,
        rgba="0.3 0.4 0.5 0.25",
    )
    # The turntable sits below the ring. A solid cylinder to Z=80 would
    # incorrectly lock the rotating shoulder inside its own base.
    for i, t in enumerate(np.arange(16) * np.pi / 8):
        add(
            g["base"],
            "geom",
            name=f"top_ring_{i}",
            type="box",
            pos=[0.034075 * np.cos(t), 0.034075 * np.sin(t), 0.074075],
            size=[0.005925, 0.0071, 0.003575],
            euler=[0, 0, t],
            density=0,
            contype=4,
            conaffinity=7,
            group=3,
            rgba="0.3 0.4 0.5 0.25",
        )
    proxy(g["base"], "electronics_cover", (-72.55, 0, -26), (25.1, 69, 48))
    proxy(g["turret"], "shoulder_case", (0, 0, 109), (34, 40, 76))
    for b, L in [("upper", UPPER), ("fore", FORE)]:
        face = UPPER_FACE if b == "upper" else FORE_FACE
        lip = 13.0 + face - FORE_FACE
        for sign in (-1, 1):
            proxy(
                g[b],
                f"{b}_web_{sign}",
                ((L - 51.6) / 2, sign * (face - PLATE / 2), 0),
                (L - 19.0, PLATE, 32.6),
            )
            if b == "upper":
                proxy(g[b], f"shoulder_boss_{sign}", (0, sign * 23.35, 0), (21, 6.2, 21))
                proxy(
                    g[b],
                    f"elbow_land_{sign}",
                    (L - 51, sign * (CHEEK + face - PLATE) / 2, 0),
                    (30, face - PLATE - CHEEK, 31),
                )
            for edge in (-1, 1):
                start = 74 if b == "fore" and edge == -1 else 38
                stop = L - (73 if b == "upper" else 69)
                proxy(
                    g[b],
                    f"{b}_lip_{sign}_{edge}",
                    ((start + stop) / 2, sign * (lip + face - PLATE) / 2, edge * 13.5),
                    (stop - start, face - PLATE - lip, 5.4),
                )
        proxy(g[b], b + "_body", (L - 26, 0, 0), (80, 40, 33.2))
        proxy(g[b], b + "_bridge", (L - 51, 0, 0), (30.6, 44.5, 33.2))
    for s in (-1, 1):
        proxy(g["wrist"], f"wrist_rail_{s}", (6.6, s * 29.3, 0), (45, 6.25, 31.5))
    proxy(g["wrist"], "roll_yoke", (24.5, 0, 0), (9, 53, 29.3))
    proxy(g["hand"], "palm", (56.4, 0, 0), (52.2, 51.2, 41.6))
    proxy(g["hand"], "pocket", (101.05, 0, -4.5), (37.1, 52, 39))
    proxy(g["hand"], "flange", (84.25, 0, 0), (3.5, 51.2, 41.6))
    return sleeve_contacts(g, assets)


def create(path=XML):
    model = ET.Element("mujoco", model="Deskarm")
    add(model, "compiler", angle="radian", autolimits="true", inertiafromgeom="auto")
    add(
        model,
        "option",
        timestep=DT,
        integrator="implicitfast",
        cone="elliptic",
        iterations=60,
        impratio=5,
        gravity=[0, 0, -9.81],
    )
    add(model, "statistic", center=[0.10, 0, 0.12], extent=0.58)
    vis = add(model, "visual")
    add(vis, "global", azimuth=119, elevation=-24, offwidth=960, offheight=720)
    add(vis, "headlight", ambient=[0.44, 0.44, 0.46], diffuse=[0.57, 0.57, 0.55])
    add(vis, "map", znear=0.008, zfar=6)
    assets = add(model, "asset")
    add(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=[0.57, 0.7, 0.73],
        rgb2=[0.93, 0.96, 0.96],
        width=256,
        height=256,
    )
    add(assets, "material", name="surface", rgba=[0.62, 0.71, 0.72, 1], specular=0.04)
    world = add(model, "worldbody")
    add(world, "light", pos=[0.1, -0.3, 0.85], dir=[-0.1, 0.3, -1], diffuse=[0.65, 0.65, 0.65])
    add(
        world,
        "camera",
        name="overhead",
        pos=[0.275, 0, 0.9],
        xyaxes=[0, -1, 0, 1, 0, 0],
        fovy=36,
    )
    add(
        world,
        "camera",
        name="desk",
        pos=[0.61, -0.78, 0.51],
        xyaxes=[0.86, 0.51, 0, -0.21, 0.35, 0.916],
        fovy=37,
    )
    add(
        world,
        "geom",
        name="table",
        type="box",
        pos=[0.286, 0, -0.010],
        size=[0.324, 0.49, 0.010],
        material="surface",
        contype=1,
        conaffinity=6,
        friction=[0.74, 0.003, 0.0001],
    )
    add(
        world,
        "site",
        name="target",
        type="cylinder",
        pos=[0.2, 0.07, 0.00016],
        size=[0.028, 0.00015],
        rgba=[0.08, 0.69, 0.57, 0.45],
    )
    g = {"base": add(world, "body", name="base")}

    drive = add(model, "actuator")
    offsets = [(0, 0, 0), (0, 0, SHOULDER), (UPPER, 0, 0), (FORE, 0, 0), (0, 0, 0), (0, 0, 0)]
    parent = g["base"]
    for i, b in enumerate(("turret", "upper", "fore", "wrist", "hand", "hook")):
        r = Rotation.from_rotvec(np.array(AXES[i]) * HOME[i])
        g[b] = add(parent, "body", name=b, pos=np.array(offsets[i]) / 1000, quat=quat(r))
        add(
            g[b],
            "joint",
            type="hinge",
            name=NAMES[i],
            axis=AXES[i],
            ref=HOME[i],
            pos=[ROLL_X / 1000, ECC / 1000, 0]
            if i == 4
            else [CX / 1000, ECC / 1000, CZ / 1000]
            if i == 5
            else [0, 0, 0],
            range=[LOW[i], HIGH[i]],
            armature=[0.001, 0.002, 0.001, 0.00065, 0.0003, 0.00007][i],
            damping=[0.07, 0.06, 0.05, 0.03, 0.015, 0.003][i],
        )
        add(
            drive,
            "position",
            name=NAMES[i],
            joint=NAMES[i],
            kp=KP[i],
            kv=KV[i],
            forcerange=[-CAP[i], CAP[i]],
            ctrlrange=[LOW[i], HIGH[i]],
        )
        parent = g[b]
    for body, values in bodies().items():
        if body == "base":
            continue
        a = values["inertia"]
        add(
            g[body],
            "inertial",
            mass=values["mass"],
            pos=values["com"],
            fullinertia=[a[0, 0], a[1, 1], a[2, 2], a[0, 1], a[0, 2], a[1, 2]],
        )
    collision(g, assets)
    known = {}
    for i, p in enumerate(json.loads((ROOT / "sim/parts.json").read_text())):
        source = p["file"]
        if source not in known:
            key = f"part_{i:03d}"
            add(
                assets,
                "mesh",
                name=key,
                file=os.path.relpath(ROOT / source, path.parent),
                scale=[0.001] * 3,
            )
            known[source] = key
        pose = np.array(p["pose"])
        color = np.array(list(bytes.fromhex(p["color"]))) / 255
        add(
            g[p["body"]],
            "geom",
            type="mesh",
            mesh=known[source],
            group=2,
            contype=0,
            conaffinity=0,
            density=0,
            pos=pose[:3, 3] / 1000,
            quat=quat(Rotation.from_matrix(pose[:3, :3])),
            rgba=np.r_[color, 1],
        )
    # A free 24 mm practice cube. The hand has no weld or attachment to it.
    cube = add(world, "body", name="block", pos=[0.20, -0.060, 0.0122])
    add(cube, "freejoint", name="block_joint")
    add(
        cube,
        "geom",
        name="block",
        type="box",
        size=[0.012] * 3,
        mass=0.007,
        contype=2,
        conaffinity=5,
        friction=[0.72, 0.002, 0.0001],
        condim=4,
        solref=[0.005, 1],
        rgba=[0.97, 0.37, 0.13, 1],
    )
    key = add(model, "keyframe")
    add(key, "key", name="ready", ctrl=HOME)
    ET.indent(model, space="  ")
    path.write_text(ET.tostring(model, encoding="unicode") + "\n")


if __name__ == "__main__":
    create()
    # Both fixtures must have identical arm inertias and contact guards.
    from .switches import create as create_switches

    create_switches()
