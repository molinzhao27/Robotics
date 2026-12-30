"""Replay contact tasks against the exported solids, independently of MuJoCo's collision primitives."""

from __future__ import annotations

import json

import numpy as np
from scipy.spatial import ConvexHull

from deskarm.demo import expert
from deskarm.geometry import ROOT
from deskarm.keypad import POSITIONS, SwitchRig, press

from .dynamics import mesh


def key_clearance():
    # The lowest point along a plane normal is always a hull vertex.
    # Reduce the point count once in link coordinates. The result is exact
    # for a planar limit regardless of how the link rotates.
    layers = {}
    for p in json.loads((ROOT / "sim/parts.json").read_text()):
        body = p["body"]
        if body in ("base", "turret"):
            continue
        transform = np.asarray(p["pose"])
        xyz = mesh(p["file"]).vertices @ transform[:3, :3].T + transform[:3, 3]
        key = "bumper" if p["name"] == "tap_bumper" else body
        if body == "hand":
            if p["name"] == "38_round_tip_TPU":
                key = "bumper"
            if p["name"] == "36_cradle":
                # Check the enclosed PLA pin against the moving target surface
                # as long as the entire clipped end stays over its 17 mm key.
                # All other solids must clear the idle plane on every tick.
                face = mesh(p["file"]).copy().apply_transform(transform)
                pin = face.slice_plane([165.5, 0, 0], [1, 0, 0]).vertices
                layers["post"] = [pin]
                xyz = face.slice_plane([165.5, 0, 0], [-1, 0, 0]).vertices
        layers.setdefault(key, []).append(xyz)
    hulls = {}
    for group, chunks in layers.items():
        points = np.vstack(chunks)
        hulls[group] = points[ConvexHull(points).vertices]
    bumper = hulls.pop("bumper")
    hull = ConvexHull(bumper)
    edges = np.unique(
        np.sort(np.vstack([hull.simplices[:, pair] for pair in [[0, 1], [1, 2], [0, 2]]]), axis=1),
        axis=0,
    )
    post = hulls.pop("post", None)
    rig = SwitchRig()
    policy = expert
    hard = inside = 1e6
    states = 0
    peak = 0.0

    def probe():
        nonlocal inside, hard, states
        states += 1
        for body, points in hulls.items():
            link = rig.d.body(body)
            z_min = np.min(points @ link.xmat[6:]) + 1000.0 * link.xpos[2]
            hard = min(hard, z_min - 17)
        link = rig.d.body("hand")
        rubber = bumper @ link.xmat.reshape(3, 3).T + link.xpos * 1000
        if post is not None:
            xyz = post @ link.xmat.reshape(3, 3).T + link.xpos * 1000
            edge = 8.5 - np.max(np.abs(xyz[:, :2] - POSITIONS[rig.key - 1]))
            z = xyz[:, 2].min()
            hard = min(hard, z - 17 + (rig.travel[rig.key - 1] if edge > 0 else 0))
        if rubber[:, 2].min() <= 17.0:
            # Only the end of the sleeve can reach the belt of key tops.
            # Clip the convex envelope at the idle plane, keeping all cut
            # edges so that a neighbouring key can never hide between samples.
            a, b = rubber[edges[:, 0]], rubber[edges[:, 1]]
            crossing = (a[:, 2] < 17) != (b[:, 2] < 17)
            a, b = a[crossing], b[crossing]
            delta = b - a
            cuts = a + delta * ((17 - a[:, 2:]) / delta[:, 2:])
            rubber = np.vstack([rubber[rubber[:, 2] <= 17], cuts])
            inside = min(inside, 8.5 - np.max(np.abs(rubber[:, :2] - POSITIONS[rig.key - 1])))

    for i in range(1, len(POSITIONS) + 1):
        metrics = press(rig, i, probe, policy)
        assert metrics["success"] and metrics["touches"] == [i] and metrics["neighbor_mm"] == 0, (
            metrics
        )
        peak = max(peak, max(metrics["max_travel_mm"]))
    print(
        f"Keys: {len(POSITIONS)} switches, {states} ticks. Peak travel {peak:.3f} mm. "
        f"Rigid clearance over keys {hard:.3f} mm, bumper inside key edge {inside:.3f} mm.",
        flush=True,
    )
    # Keep the rounded contact patch inside the intended key.
    assert hard > 1 and inside > (2.5)
    return dict(
        keys=len(POSITIONS),
        states=states,
        max_travel_mm=round(float(peak), 3),
        min_key_edge_mm=round(float(inside), 3),
        min_rigid_gap_mm=round(float(hard), 3),
    )


if __name__ == "__main__":
    key_clearance()
