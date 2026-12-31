#!/usr/bin/env python3
"""Optional independent FCL and segment checks on a saved HAND20 reach run."""
from __future__ import annotations

import argparse
from itertools import product
import json
from pathlib import Path

import study  # Installs numeric thread limits before importing NumPy.
import fcl
import numpy as np

from reach_model import HERE, Hand, norm, segment_distance, sha


def fcl_check(hand, q):
    """Use skeleton.drive_frame directly, independently of batched FK."""
    angle = hand.qmap(q)
    to_x = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
    objects = []
    for name in hand.names:
        t = hand.sk.drive_frame(name, angle)
        R, c = t[:3, :3], t[:3, 3]

        def cylinder(a, b, r):
            tf = fcl.Transform(R @ to_x, c + R[:, 0]*(a+b)/2)
            return fcl.CollisionObject(fcl.Cylinder(r, b-a), tf)

        ears = fcl.Box(hand.ear_hi-hand.ear_lo, 2*hand.r, 2*hand.r)
        ear_center = c + R[:, 0]*(hand.ear_lo+hand.ear_hi)/2
        objects.append([cylinder(-hand.tail, hand.half, hand.r),
                        cylinder(hand.half, hand.front, hand.head_r),
                        fcl.CollisionObject(ears, fcl.Transform(R, ear_center))])
    actual = []
    for i, j in zip(*hand.ij):
        actual.append(min(fcl.distance(a, b) for a, b in product(objects[i], objects[j])))
    lower = hand.gaps(hand.fk(q))
    if np.min(actual) < 0. or np.max(lower-actual) > 2.e-5:
        raise ArithmeticError("FCL found an overlap or an invalid projection bound")
    return min(actual), np.max(lower-actual)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE.parents[1])
    parser.add_argument("--profile")
    parser.add_argument("--run", type=Path, default=HERE/"baseline")
    args = parser.parse_args()
    file = args.run/"poses.json"
    data = json.loads(file.read_text())
    results = json.loads((args.run/"results.json").read_text())
    if sha(file) != results["pose_file_sha256"]:
        raise ValueError("Pose file hash mismatch")
    with study.selected(args.root.resolve(), args.profile, args.run) as root:
        hand = Hand(root, json.loads((HERE/"targets.json").read_text()))
        poses, _, _, via = study.unpack(data, study.fingerprint(hand))
        points = list(hand.named.values()) + list(poses.values()) + sum(via.values(), [])
        gaps = [fcl_check(hand, q) for q in points]
        # Known exact distances, including parallel and degenerate segments.
        cases = np.array([[[0, 0, 0], [1, 0, 0], [0, 2, 0], [1, 2, 0]],
                          [[0, 0, 0], [1, 0, 0], [.5, -1, 0], [.5, 1, 0]],
                          [[0, 0, 0], [0, 0, 0], [3, 4, 0], [3, 4, 0]],
                          [[0, 0, 0], [1, 0, 0], [.5, -1, 1], [.5, 1, 1]]], float)
        np.testing.assert_allclose(segment_distance(*cases.swapaxes(0, 1)), [2., 0., 5., 1.])
        # Sampling must never beat the analytic segment minimum.
        rng = np.random.default_rng(20)
        a, b, c, d = rng.normal(size=(4, 100, 3))
        x = np.linspace(0., 1., 60)[:, None, None]
        grid = norm((a+x*(b-a))[:, None]-(c+x*(d-c))[None, :]).min(axis=(0, 1))
        true = segment_distance(a, b, c, d)
        if (grid < true-1.e-9).any() or (grid-true > (norm(b-a)+norm(d-c))/118.+1.e-9).any():
            raise ArithmeticError("Segment distance does not bracket the grid")
        print(f"{len(points)} poses and waypoints, {len(points)*hand.N} station pairs, "
              f"minimum FCL gap {min(g[0] for g in gaps):.6f} mm, "
              f"maximum bound excess {max(g[1] for g in gaps):.3g} mm, 104 segment checks passed")


if __name__ == "__main__":
    main()
