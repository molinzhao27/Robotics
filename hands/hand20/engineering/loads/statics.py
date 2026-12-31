"""HAND20 quasi-static loads. Run from the hand root with python -m engineering.loads.statics."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from handcad import skeleton as sk
from . import masses

HERE = Path(__file__).resolve().parent
DRIVE = json.loads((Path(sk.__file__).resolve().parents[1] /
                    "config/actuator-evidence.json").read_text())
G = 9.80665
RATED = DRIVE["rated_torque_Nm"]
CAPS = {"40pct": .4*RATED, "60pct": .6*RATED, "rated": RATED,
        "instant": DRIVE["max_torque_Nm"]}
DOWNS = dict(zip(("little_down", "tips_down", "palm_up",
                  "thumb_down", "tips_up", "palm_down"), np.vstack([np.eye(3), -np.eye(3)])))
CHAINS = {d: [j for j in sk.joints() if j.digit == d] for d in sk.DIGITS}
POSES = dict(sk.POSES)
for label, fingers, thumb in [
    ("reach", (0, 40, 0, 0), (25, 10, 0, 0)),
    ("hook", (0, 5, 85, 55), (25, 15, 50, 45)),
]:
    POSES[label] = sk.pose({j.name: a for d, chain in CHAINS.items()
                            for j, a in zip(chain, thumb if d == "thumb" else fingers, strict=True)},
                           check_limits=True)
FACE = sk.CONFIG["interface"]["adapter_x"][0] * .001
MOUNT = np.array([0, sk.CONFIG["interface"]["wrist_y"][0], 0]) * .001


def world(frame, point):
    """Transform mass and local CoM in SI using a shared millimetre transform."""
    m, c = point
    return m, frame[:3, 3]*.001 + frame[:3, :3] @ c


def limit(names, gravity, slope, cap):
    """First saturation from rest under increasing positive force.

    Both vectors are external (Nm and Nm/N). At zero load every axis must
    already hold. Solve both signs without assuming gravity always hurts.
    """
    if np.any(np.abs(gravity) > cap):
        return 0., names[np.argmax(np.abs(gravity))]
    bounds = np.full(len(names), np.inf)
    np.divide(cap - np.sign(slope)*gravity, np.abs(slope), out=bounds,
              where=np.abs(slope) > 1e-12)
    i = np.argmin(bounds)
    return bounds[i], names[i] if np.isfinite(bounds[i]) else "unbounded"


def bending_limit(names, base, slope, cap):
    """First positive boundary of |base + F*slope| <= cap on all flanges."""
    a = np.sum(slope*slope, axis=1)
    b = np.sum(base*slope, axis=1)
    c = np.sum(base*base, axis=1) - cap*cap
    if np.any(c > 0):
        return 0., names[np.argmax(c)]
    bounds = np.full(len(names), np.inf)
    np.divide(-b + np.sqrt(b*b - a*c), a, out=bounds, where=a > 1e-24)
    i = np.argmin(bounds)
    return bounds[i], names[i] if np.isfinite(bounds[i]) else "unbounded"


def chain_data(chain, frames, q, bodies, rotors):
    """Distal first mass moments about each pivot, plus own rotor separately."""
    links = [j.child for j in chain]
    origins = np.array([frames[k][:3, 3]*.001 for k in links])
    axes = np.array([frames[j.child][:3, :3] @ j.axis for j in chain])
    out = np.array([sk.drive_frame(j.name, q)[:3, 0] for j in chain])
    center = np.array([bodies[k][1] for k in links])
    m = np.array([bodies[k][0] for k in links])
    # Row i only carries links i..end, including its own rotor and next stator.
    dm = np.triu(np.broadcast_to(m, (len(m), len(m))))
    first = dm @ center - origins*dm.sum(axis=1)[:, None]
    rotor = [world(frames[k], rotors[k]) for k in links]
    rm = np.array([r[0] for r in rotor])
    rf = (np.array([r[1] for r in rotor]) - origins)*rm[:, None]
    return origins, axes, out, dm.sum(axis=1), first, rm, rf


def contacts(tip, frame, pad_mm):
    z = frame[:3, 2]
    yield "tip", tip, z
    yield "pad", (frame @ [*pad_mm, 1])[:3]*.001, z
    yield "side", tip, frame[:3, 0]


def transverse(v, axis):
    return norm(np.cross(axis, v), axis=1)


def wrenches(out, force, moment, own_f, own_m):
    """Center includes own moving rotor. Flange is the external interface only."""
    axial = np.sum(force*out, axis=1)
    face_f = force - own_f
    face_m = moment - own_m - np.cross(FACE*out, face_f)
    return dict(axial_N=axial, radial_N=transverse(force, out),
                bend_Nm=transverse(moment, out),
                flange_axial_N=np.sum(face_f*out, axis=1),
                flange_radial_N=transverse(face_f, out),
                flange_bend_Nm=transverse(face_m, out))


def evaluate(links, rotors, pad_path=HERE / "pads.json"):
    """Yield independent single-digit scenarios and gravity-only hand results."""
    pads = json.loads(pad_path.read_text())["pads"]
    total = sum(m for m, _ in links.values())
    for label, q in POSES.items():
        f = sk.frames(sk.pose(q, check_limits=True))
        tips = sk.tips(q)
        bodies = {k: world(f[k], v) for k, v in links.items()}
        com = sum(m*c for m, c in bodies.values()) / total
        for orientation, down in DOWNS.items():
            weight = total*G*down
            yield "wrist", dict(pose=label, down=orientation, mass_kg=total,
                                **dict(zip(("x_m", "y_m", "z_m"), com)),
                                crease_Nm=norm(np.cross(com, weight)),
                                mount_Nm=norm(np.cross(com - MOUNT, weight)),
                                mount_worst_Nm=norm(com - MOUNT)*total*G)
        for digit, chain in CHAINS.items():
            names = [j.name for j in chain]
            o, a, out, m, h, rm, rh = chain_data(chain, f, q, bodies, rotors)
            jac_g = np.cross(a, h)
            worst = G*norm(jac_g, axis=1)
            tip = tips[digit]*.001
            tip_j = np.cross(a, tip - o)
            for contact, point, n in contacts(tip, f[names[-1]], pads[digit]["local_mm"]):
                slope = np.cross(a, point - o) @ n
                adverse = {}
                for name, cap in CAPS.items():
                    # An orientation can align gravity with the adverse sign for
                    # whichever joint saturates first. Check unloaded hold too.
                    bias = np.where(slope < 0, -worst, worst)
                    force, joint = limit(names, bias, slope, cap)
                    adverse["worst_" + name + "_N"] = force
                    adverse["worst_" + name + "_joint"] = joint
                # Flange gravity excludes the current rotor and uses the face datum.
                face_h = h - rh - FACE*out*(m - rm)[:, None]
                bend_slope = np.cross(out, np.cross(point - o - FACE*out, n))
                for orientation, down in DOWNS.items():
                    key = dict(pose=label, down=orientation, digit=digit, contact=contact)
                    g = G*down
                    gravity = jac_g @ g
                    limits = {}
                    for name, cap in CAPS.items():
                        force, joint = limit(names, gravity, slope, cap)
                        limits[name + "_N"] = force
                        limits[name + "_joint"] = joint
                    bend_base = np.cross(out, np.cross(face_h, g))
                    for tag, trial in (("025", .25), ("050", .50)):
                        force, joint = bending_limit(names, bend_base, bend_slope, trial)
                        limits["flange_" + tag + "_N"] = force
                        limits["flange_" + tag + "_joint"] = joint
                    added = gravity + .005*(tip_j @ g)
                    yield "forces", dict(**key, **limits, **adverse,
                                         extra_5g_rated_N=limit(names, added, slope, RATED)[0])
                    # Side and pad are torque sensitivities. Resolve bearings for tip only.
                    if contact != "tip":
                        continue
                    for case, load in (("gravity", 0.), ("probe", 2.), ("imposed", 5.),
                                       ("rated", limits["rated_N"])):
                        F = m[:, None]*g + load*n
                        M = np.cross(h, g) + np.cross(point - o, load*n)
                        metrics = wrenches(out, F, M, rm[:, None]*g, np.cross(rh, g))
                        for i, joint in enumerate(names):
                            yield "bearings", dict(
                                pose=label, down=orientation, joint=joint,
                                case=case, tip_N=load,
                                distal_kg=m[i], gravity_Nm=gravity[i], worst_gravity_Nm=worst[i],
                                lever_m=slope[i], hold_Nm=-(gravity[i] + slope[i]*load),
                                **{k: v[i] for k, v in metrics.items()})


def generate(output, model):
    results = {"wrist": [], "forces": [], "bearings": []}
    for name, row in evaluate(*model):
        results[name].append(row)
    output.mkdir(parents=True, exist_ok=True)
    for name, rows in results.items():
        with (output / (name + ".csv")).open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=rows[0], lineterminator="\n")
            writer.writeheader()
            for row in rows:
                writer.writerow({k: f"{0. if abs(v) < 1e-12 else v:.8g}" if isinstance(v, float) else v
                                 for k, v in row.items()})
    f = sk.frames("pinch")
    t = sk.tips("pinch")
    dot = f["index_dip"][:3, 2] @ f["thumb_ip"][:3, 2]
    print("Pinch gap (mm)", norm(t["index"] - t["thumb"]),
          "normal angle (deg)", np.degrees(np.arccos(np.clip(dot, -1, 1))))
    print("Mass (kg)", results["wrist"][0]["mass_kg"])
    for task in ("tip", "pad", "side"):
        row = min((r for r in results["forces"] if r["contact"] == task),
                  key=lambda r: r["worst_rated_N"])
        print(task, row["pose"], row["worst_rated_joint"], row["worst_rated_N"], "N")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--refresh", action="store_true", help="rebuild mass ledger from CAD")
    cli.add_argument("--out", type=Path, default=HERE)
    args = cli.parse_args()
    ledger = masses.LEDGER
    if args.refresh:
        args.out.mkdir(parents=True, exist_ok=True)
        ledger = args.out / ledger.name
        masses.refresh(ledger, DRIVE["mass_g"])
    generate(args.out, (*masses.read(ledger), ledger.with_name("pads.json")))
