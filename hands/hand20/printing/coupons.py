"""Probe the HAND20 qualification kit against the slicer's declared bead widths."""

import numpy as np


def inspect_coupon(name, matrix, tracks, dims):
    # Transform sample points from coupon coordinates to absolute bed XY.
    paths = np.asarray(tracks)
    vector = paths[:, 4:] - paths[:, 2:4]
    length2 = (vector * vector).sum(1)

    def edge(point):
        delta = paths[:, 2:4] - (matrix @ [*point, 0, 1])[:2]
        t = np.clip(-(delta * vector).sum(1) / length2, 0, 1)
        return np.linalg.norm(delta + t[:, None] * vector, axis=1) - paths[:, 1] / 2

    def diameter(point):
        return round(float(2 * edge(point).min()), 4)

    if name == "01_ladder":
        cols = (10.5, 19.25, 28, 36.75, 45.5)
        return {
            "hole_openings_mm": [[diameter((x, y)) for x in cols] for y in (8.5, 14.5, 20.5, 26.5)],
            "slot_mid_openings_mm": [diameter((x, 38)) for x in cols],
        }
    seat = np.array([67, 17])
    webs = []
    if dims["witness_web"] is not None:
        for i in (-1, 1):
            for j in (-1, 1):
                direction = np.array([i, j]) / np.sqrt(2)
                centre = seat + direction * dims["pcd"] / 2
                dist = edge(seat + direction * (dims["bore"] + dims["witness_web"]) / 2)
                by_z = {float(z): float(dist[paths[:, 0] == z].min()) for z in np.unique(paths[:, 0])}
                webs.append(
                    {
                        "direction": [i, j],
                        "hole_opening_mm": diameter(centre),
                        "missed_midpoint_z_mm": [z for z, v in by_z.items() if v > 0],
                        "worst_midpoint_to_bead_edge_mm": round(max(by_z.values()), 4),
                    }
                )
    return {
        "bore_opening_mm": diameter(seat),
        "pivot_opening_mm": diameter([17, 17]),
        "nominal_web_mm": dims["witness_web"],
        "witnesses": webs,
    }


def flex_strip(path):
    """Three flexible thickness stations. Keep the uninterrupted broad face down."""
    import cadquery as cq

    shape = (
        cq.Workplane("XZ")
        .polyline([(0, 0), (45, 0), (45, 1.6), (30, 1.6), (30, 1.2), (15, 1.2), (15, 0.8), (0, 0.8)])
        .close()
        .extrude(10)
        .val()
    )
    shape.exportStl(str(path))
    return shape.Volume()
