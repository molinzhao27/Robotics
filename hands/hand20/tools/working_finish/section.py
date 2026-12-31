"""Make a dimensioned service sheet from the actual neutral STL sections and the STEP fit report."""
from __future__ import annotations

import argparse
from html import escape
from pathlib import Path

import numpy as np

from . import core, fit

PAPER, TEXT, GREY = "#ffffff", "#172b39", "#415867"
PAD, TIP, METAL, WARN = "#eed497", "#9bcbe0", "#a8b0b9", "#b42b35"


def rings(mesh, plane):
    """Intersect triangles at X=plane. Join cut edges by the original vertex IDs."""
    v = np.asarray(mesh.vertices)
    distance = v[:, 0] - plane
    fit.require(np.min(abs(distance)) > 1.e-10, "slice exactly on a vertex")
    side = distance[mesh.faces] > 0.
    xy, graph = {}, {}
    for face in mesh.faces[side.any(axis=1) & ~side.all(axis=1)]:
        ends = []
        for i, j in zip(face, (face[1], face[2], face[0])):
            if distance[i] * distance[j] >= 0.:
                continue
            key = min(i,j), max(i,j)
            if key not in xy:
                t = distance[i] / (distance[i] - distance[j])
                xy[key] = (v[i] + t * (v[j] - v[i]))[1:]
            ends.append(key)
        a, b = ends
        graph.setdefault(a, []).append(b)
        graph.setdefault(b, []).append(a)
    fit.require(all(len(n) == 2 for n in graph.values()), "branched or open intersection")
    remaining = set(graph)
    while remaining:
        start = min(remaining)
        ring, prev, cur = [], None, start
        while True:
            remaining.remove(cur)
            ring.append(xy[cur])
            a, b = graph[cur]
            prev, cur = cur, (a if a != prev else b)
            if cur == start:
                break
        yield np.array([*ring, ring[0]])


def draw(export: Path, service: Path, file: Path):
    report = core.read(service)
    finish, scene, _ = fit.scene(export)
    fit.require(report["manifest_sha256"] == finish["manifest_sha256"] and
                report["program_sha256"] == core.sha(fit.__file__), "unrelated service results")
    colors = {fit.ROOT: METAL, fit.TIP: TIP, fit.SCREWS[1]: "#5e7685", fit.PAD: PAD}
    sections = {}
    for plane, names in ((3.0001, colors), (1.0001, (fit.TIP, fit.PAD))):
        # Avoid exactly coplanar triangles at the axis of the triangulated head.
        for name in names:
            contours = list(rings(scene[name], plane))
            fit.require(contours and all(np.allclose(c[0], c[-1]) for c in contours), f"incomplete section of {name}")
            sections[plane, name] = contours
    lines = ['<svg xmlns="http://www.w3.org/2000/svg" width="297mm" height="210mm" viewBox="0 0 1485 1050">',
             '<title>A2 little cup, unpowered service sections</title>',
             f'<desc>Hand20 R120 L8. Manifest SHA-256 {finish["manifest_sha256"]}. '
             f'Service data SHA-256 {core.sha(service)}.</desc>',
             '<rect width="1485" height="1050" fill="white"/>']
    emit = lines.append

    def label(x, y, text, size=19, bold=False, fill=TEXT):
        weight = 'bold' if bold else 'normal'
        emit(f'<text font-family="DejaVu Sans,sans-serif" font-size="{size}" font-weight="{weight}" '
             f'x="{x}" y="{y}" fill="{fill}">{escape(text)}</text>')

    def line(x1, y1, x2, y2, color=TEXT, width=1.5, dash="none"):
        emit(f'<path d="M{x1:g},{y1:g} L{x2:g},{y2:g}" fill="none" stroke="{color}" '
             f'stroke-width="{width}" stroke-dasharray="{dash}"/>')

    def panel(key, rect, plane, ref, scale, tick, captions, *, withdrawn=False):
        x, y, w, h = rect
        y0, z0 = ref
        label(x, y-18, captions, 21, True)
        emit(f'<clipPath id="{key}"><rect x="{x}" y="{y}" width="{w}" height="{h}"/></clipPath>')
        emit(f'<g clip-path="url(#{key})">')
        emit(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="#f5f8fa"/>')

        def xy(p):
            return (p - [y0, z0]) * [scale, -scale] + [x, y]

        def path(name, dy=0.):
            pieces = []
            for ring in sections[plane, name]:
                q = xy(ring + [dy, 0.])
                pieces.append("M" + " L".join(f"{a:.3f},{b:.3f}" for a,b in q) + " Z")
            return " ".join(pieces)

        for name, color in colors.items():
            if (plane, name) in sections:
                emit(f'<path d="{path(name)}" stroke="{TEXT}" stroke-width="1.5" fill="{color}" fill-rule="evenodd"/>')
        if withdrawn:
            emit(f'<path d="{path(fit.PAD, .70)}" fill="none" stroke="{WARN}" '
                 'stroke-width="3" stroke-dasharray="8 5"/>')
        if key == "screw":
            shaft = report["tool_envelopes"][fit.SCREWS[1]]
            axis, top = shaft["axis_mm"][1], shaft["head_top_z_mm"]
            x1, z = xy(np.array([axis-1.25, top]))
            x2 = x1 + 2.50*scale
            emit(f'<rect x="{x1}" y="{y}" width="{x2-x1}" height="{z-y}" fill="{WARN}" fill-opacity=".09" '
                 f'stroke="{WARN}" stroke-width="2.5" stroke-dasharray="8 5"/>')
            line(x2, y+28, x2+31, y+28, WARN)
            label(x2+40, y+34, "Ø2.50 driver envelope", 17, True, WARN)
        emit('</g>')
        emit(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="none" stroke="#748793"/>')
        a, b = x+14, y+h-16
        emit(f'<rect x="{a-8}" y="{b-22}" width="{tick*scale+92}" height="31" fill="{PAPER}" fill-opacity=".94"/>')
        line(a, b, a+tick*scale, b, width=3.)
        for pos in (a, a+tick*scale):
            line(pos, b-8, pos, b, width=2.)
        label(a+tick*scale+10, b+1, f"{tick:g} mm", 15, True)

    label(45, 57, "Little-finger cup    /    A2 service sections", 34, True)
    label(46, 92, "R120 L8    ·    Neutral 416-part trial    ·    Sections from the exported meshes    ·    +Y to the right and +Z up", 20, False, GREY)
    line(45, 115, 1440, 115, GREY)
    panel("screw", (45, 177, 755, 641), 3.0001, (4., 10.55), 31., 5.,
          "Screw access    /    X = 3.0001 mm")
    panel("bead", (844, 177, 596, 249), 1.0001, (12.05, 5.66), 200., .5,
          "Bead and groove    /    X = 1.0001 mm", withdrawn=True)
    label(844, 457, "Dashed red shows a rigid pull of 0.70 mm.", 18, True, WARN)
    step = report["step_core_and_cup"]
    inter = step["overlap_mm3_by_y_offset_mm"]["0.7"]
    label(844, 485, f"The two STEP solids overlap by {inter:.3f} mm³ in that pose.", 18)
    panel("nose", (844, 569, 596, 249), 1.0001, (23.218, 2.285), 1900., .05,
          "Closest seat near the nose    /    X = 1.0001 mm")
    dist = step["occt_distance_mm"]
    label(844, 854, f"The 3D STEP distance at the seat is {dist:.4f} mm.", 19, True)
    label(844, 885, "Casting and print variation can consume that gap.", 18)
    for x, name, color in ((46, "Metal link", METAL), (203, "Printed tip", TIP), (370, "Cast cup", PAD), (517, "Screw", "#5e7685")):
        emit(f'<rect x="{x}" y="843" width="23" height="16" fill="{color}" stroke="{TEXT}"/>')
        label(x+32, 858, name, 17)
    label(45, 901, "Seat the printed core and fit both screws before the cup.", 20, True)
    label(45, 931, "The installed cup obstructs the driver. Its retention bead must flex for removal.", 17)
    line(45, 966, 1440, 966, GREY)
    label(45, 1006, "Unloaded nominal geometry only. No tool engagement, casting validation, retention force or production approval.", 18, False, GREY)
    emit("</svg>")
    file.write_text("\n".join(lines)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path)
    parser.add_argument("service", type=Path)
    parser.add_argument("sheet", type=Path)
    args = parser.parse_args()
    draw(args.export, args.service, args.sheet)
