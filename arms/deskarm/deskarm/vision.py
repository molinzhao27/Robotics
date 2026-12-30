"""Locate a tagged practice block with a fixed camera. Local processing, no motor I/O."""

from __future__ import annotations

import json
from argparse import ArgumentParser

import cv2
import numpy as np

# (X,Y) in mm, +X up the printed mat, +Y to its left.
CENTRES = {
    0: (257, 107),
    1: (257, -107),
    2: (117, -107),
    3: (117, 107),
    4: (187, 107),
    5: (187, -107),
}
BOARD_SIDE = 24.0
TAG_SIDE = 16.0
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MARK = 10


def corners(centre, side):
    return np.array(centre) + side / 2 * np.array(
        [[1.0, 1.0], [1.0, -1.0], [-1.0, -1.0], [-1.0, 1.0]]
    )


def detect(image):
    if image is None:
        raise ValueError("no image to read")
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    quads, ids, _ = cv2.aruco.ArucoDetector(DICTIONARY, params).detectMarkers(image)
    if ids is None or not ids.size:
        raise ValueError("no Deskarm markers detected")
    result = {}
    for q, idx in zip(quads, ids.ravel()):
        if idx not in CENTRES and idx != MARK:
            continue
        if idx in result:
            raise ValueError(f"duplicate tag {idx}")
        result[int(idx)] = q.reshape(4, 2).astype(float)
    if not result:
        raise ValueError("no Deskarm markers detected")
    return result


def calibrate(tags):
    missing = set(CENTRES) - tags.keys()
    if missing:
        raise ValueError(f"mat markers missing: {sorted(missing)}")
    uv = np.vstack([tags[i] for i in range(4)])
    xy = np.vstack([corners(CENTRES[i], BOARD_SIDE) for i in range(4)])
    H, _ = cv2.findHomography(uv, xy, method=0)
    if H is None or not np.isfinite(H).all():
        raise ValueError("degenerate view")
    errors = []
    for i in CENTRES:
        mapped = cv2.perspectiveTransform(tags[i][None].astype(float), H)[0]
        errors.extend(np.linalg.norm(mapped - corners(CENTRES[i], BOARD_SIDE), axis=1))
    worst = float(max(errors))
    if not np.isfinite(worst) or worst > 1.5:
        raise ValueError(f"mat error {worst:.2f} mm exceeds 1.5 mm, including check tags 4 and 5")
    return H, worst


def localize(tags, camera_xyz, top_z=24.0):
    """Intersect rays from the measured lens centre with the marker's elevated top plane."""
    H, error = calibrate(tags)
    if MARK not in tags:
        raise ValueError("missing tag 10 on the block")
    c = np.asarray(camera_xyz, dtype=float)
    if c.shape != (3,) or not np.isfinite(c).all() or not 0 <= top_z < c[2]:
        raise ValueError("measure lens XYZ in the base frame, with Z above the tag")
    floor = cv2.perspectiveTransform(tags[MARK][None].astype(float), H)[0]
    top = c[:2] + (floor - c[:2]) * (1 - top_z / c[2])
    sides = np.roll(top, -1, axis=0) - top
    if not np.isfinite(top).all() or np.max(np.abs(np.linalg.norm(sides, axis=1) - TAG_SIDE)) > 1.3:
        raise ValueError("tag size inconsistent with elevation or scale")
    centre = top.mean(0)
    fwd = top[:2].mean(0) - top[2:].mean(0)
    yaw = np.arctan2(fwd[1], fwd[0])
    return centre, float(yaw), error


def capture(device):
    stream = cv2.VideoCapture(device)
    try:
        for _ in range(10):
            ok, frame = stream.read()
            if not ok:
                raise OSError(f"no frame from local webcam {device}")
        return frame
    finally:
        stream.release()


def main():
    p = ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", help="a saved, unmirrored frame")
    source.add_argument("--device", type=int, help="read one frame from a local camera index")
    p.add_argument("--check", action="store_true", help="check empty mat, no object needed")
    p.add_argument(
        "--camera-xyz", type=float, nargs=3, metavar=("X", "Y", "Z"), help="lens centre, mm"
    )
    p.add_argument("--top", type=float, default=24.0, help="height of tag above mat, mm")
    p.add_argument("--simulate", action="store_true", help="run the estimated pose in MuJoCo")
    p.add_argument("--grasp", help="simulation-only .json grasp profile")
    args = p.parse_args()
    if args.grasp and not args.simulate:
        p.error("--grasp requires --simulate")
    if not args.check and args.camera_xyz is None:
        p.error("supply measured --camera-xyz or use --check")
    if args.simulate and (args.check or args.top != 24):
        p.error("simulation requires the tagged 24 mm cube")
    try:
        tags = detect(cv2.imread(args.image) if args.image else capture(args.device))
        if args.check:
            _, err = calibrate(tags)
            print(f"Mat detected. Maximum reprojection error {err:.3f} mm.")
            return
        point, yaw, err = localize(tags, args.camera_xyz, args.top)
        print(
            json.dumps(
                dict(
                    center_mm=point.round(2).tolist(),
                    angle_deg=round(float(np.degrees(yaw)), 2),
                    mat_error_mm=round(err, 3),
                ),
                indent=2,
            )
        )
        if args.simulate:
            from .demo import transfer
            from .geometry import ROOT
            from .grasp import Grasp
            from .plant import Plant, Task
            from .train import Policy

            x, y = point
            yaw = (yaw + np.pi / 4) % (np.pi / 2) - np.pi / 4
            if not (155 <= x <= 215 and 26 <= abs(y) <= 88):
                raise ValueError("start outside the marked practice area")
            goal = (190.0, -np.sign(y) * 65.0)
            metrics = transfer(
                Plant(audit=True),
                Task((x, y), goal, yaw),
                Policy.load(ROOT / "sim/tabletop.npz"),
                grasp=Grasp.load(args.grasp) if args.grasp else Grasp(),
            )
            print(json.dumps(metrics, indent=2))
            if not metrics["success"]:
                raise SystemExit(1)
    except (ValueError, OSError, cv2.error) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
