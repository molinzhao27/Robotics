"""Build a standalone offline assembly viewer from the export, with all fit parts hidden."""

import base64
import json
import subprocess
from html import escape

import numpy as np
import trimesh

from deskarm import geometry as g
from deskarm.reach import INWARD_LEAN, Z_GRIP, station
from scripts.scene import staged


def pack(source):
    shape = trimesh.graph.smooth_shade(
        trimesh.load_mesh(g.ROOT / source), angle=0.55, facet_minarea=None
    )
    vertices = np.rint(shape.vertices * 100)
    if np.abs(vertices).max() > 32767 or len(vertices) > 65535:
        raise ValueError(source)
    return [
        base64.b64encode(data.tobytes()).decode("ascii")
        for data in (vertices.astype("<i2"), shape.faces.astype("<u2"))
    ]


def make():
    parts = json.loads((g.ROOT / "sim/parts.json").read_text())
    for p in parts:
        p["near"] = staged(p, "claw") is not None
    pickups = {"pickup": (400, 0), "straight": (160, 0), "tilted": (80, INWARD_LEAN)}
    toolposes = {
        "upright": g.EXAMPLE,
        "reach": np.radians([4, 69, -84, -72, 80, 6]),
        **{
            name: station(radius, Z_GRIP, 0, 24, lean=lean)
            for name, (radius, lean) in pickups.items()
        },
    }
    poses = {
        name: {b: t.round(8).tolist() for b, t in g.frames(q).items()}
        for name, q in toolposes.items()
    }
    data = dict(
        parts=parts,
        pickups=pickups,
        poses=poses,
        pivot=[g.CX, g.ECC, g.CZ],
        angles=g.opening_angle(np.arange(2, 49)).tolist(),
        shapes={file: pack(file) for file in sorted({p["file"] for p in parts})},
    )
    app = g.SOURCE / "viewer"
    js = subprocess.run(
        [
            str(app / "node_modules/.bin/esbuild"),
            "talon.js",
            "--bundle",
            "--minify",
            "--legal-comments=inline",
            "--target=es2020",
        ],
        cwd=app,
        timeout=45,
        capture_output=True,
        check=True,
        text=True,
    ).stdout
    doc = (
        (app / "talon.html")
        .read_text()
        .replace("%%APP%%", js.replace("</script", r"<\/script"))
        .replace("%%DATA%%", json.dumps(data, separators=(",", ":")))
        .replace("%%LICENSE%%", escape((app / "node_modules/three/LICENSE").read_text()))
    )
    dest = g.ROOT / "output/Deskarm-Talon.html"
    dest.write_text(doc)
    print(dest, len(parts), len(doc))


if __name__ == "__main__":
    make()
