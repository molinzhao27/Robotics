"""Vector drafting kernel for the HAND20 sheets: project, cut, dimension, publish.

Model points are world millimetres, paper points are millimetres from the lower
left corner. A dimension takes two model points and prints the distance it
measured, so a sheet cannot carry a number the geometry does not have.
"""
from __future__ import annotations

import hashlib
import pickle
from html import escape
from math import atan2, cos, hypot, pi, sin
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools_WireExplorer
from OCP.GCPnts import GCPnts_TangentialDeflection
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape, HLRBRep_PolyAlgo, HLRBRep_PolyHLRToShape
from OCP.TopAbs import TopAbs_REVERSED
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from reportlab.pdfbase.pdfmetrics import stringWidth
from reportlab.pdfgen.canvas import Canvas
from shapely.geometry import LineString, MultiLineString, Polygon

A3 = (420.0, 297.0)
INK, TEAL, RUST, GREY, PALE = "#1F2629", "#1D5F63", "#A24A1C", "#727B7E", "#E9ECEB"
BRONZE, STEEL = "#94692F", "#56646A"
CENTRE = (5.0, 1.2, 1.0, 1.2)
DASH = (1.8, 1.0)
MM = 72 / 25.4
FONT = {False: "Helvetica", True: "Helvetica-Bold"}


def fmt(value: float, places: int = 2) -> str:
    """Model precision, no trailing zeros, en dash as the minus sign."""
    text = f"{value:.{places}f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text.replace("-", "\u2013")


def text_width(text, size, bold=False):
    return stringWidth(text, FONT[bold], size * MM) / MM


# --- geometry -----------------------------------------------------------------

def _polyline(edge, deflection):
    curve = BRepAdaptor_Curve(edge.wrapped)
    points = GCPnts_TangentialDeflection(curve, 0.12, deflection)
    return np.array([(p.X(), p.Y(), p.Z()) for p in
                     (points.Value(i) for i in range(1, points.NbPoints() + 1))])


class View:
    """Orthographic view. `right` and `up` are the paper axes in world terms."""

    def __init__(self, right, up, scale, at, origin=(0, 0, 0)):
        self.right = np.asarray(right, float) / np.linalg.norm(right)
        up = np.asarray(up, float)
        up = up - self.right * (up @ self.right)
        self.up = up / np.linalg.norm(up)
        self.scale, self.at = float(scale), np.asarray(at, float)
        self.origin = np.asarray(origin, float)

    @classmethod
    def looking(cls, toward_viewer, up, scale, at, origin=(0, 0, 0)):
        n = np.asarray(toward_viewer, float) / np.linalg.norm(toward_viewer)
        up = np.asarray(up, float) - n * (n @ up)
        return cls(np.cross(up, n), up, scale, at, origin)

    @property
    def normal(self):
        return np.cross(self.right, self.up)

    def flat(self, p):
        d = np.asarray(p, float) - self.origin
        return np.stack([d @ self.right, d @ self.up], axis=-1)

    def __call__(self, p):
        return self.flat(p) * self.scale + self.at

    def fit(self, lines, box):
        """Centre projected lines in a paper box. The scale never changes."""
        pts = np.vstack([l for ls in lines.values() for l in ls]) * self.scale
        x0, y0, x1, y1 = box
        size = np.ptp(pts, axis=0)
        if size[0] > x1 - x0 + 1e-6 or size[1] > y1 - y0 + 1e-6:
            raise ValueError(f"view is {size.round(1)} mm, box {x1-x0:.0f} x {y1-y0:.0f}")
        self.at = np.array([x0 + x1, y0 + y1]) / 2 - (pts.min(0) + pts.max(0)) / 2
        return self


class Projector:
    """Hidden line removal per part, cached by source digest and view."""

    def __init__(self, digest: str, cache: Path | None):
        self.digest, self.cache = digest, cache

    def __call__(self, key, shapes: dict, view: View, deflection=0.02):
        stamp = repr((key, self.digest, sorted(shapes), view.right.round(9).tolist(),
                      view.up.round(9).tolist(), view.origin.round(9).tolist(), deflection))
        path = self.cache and self.cache / (hashlib.sha256(stamp.encode()).hexdigest()[:24] + ".pkl")
        if path and path.exists():
            return pickle.loads(path.read_bytes())
        bspline_looms = {n: s for n, s in shapes.items()
                         if n.startswith("loom_") and any(f.geomType() == "BSPLINE" for f in s.Faces())}
        exact_shapes = {n: s for n, s in shapes.items() if n not in bspline_looms}
        axes = gp_Ax2(gp_Pnt(*view.origin), gp_Dir(*view.normal), gp_Dir(*view.right))
        proj = HLRAlgo_Projector(axes)
        result = {}
        if exact_shapes:
            algo = HLRBRep_Algo()
            for shape in exact_shapes.values():
                algo.Add(shape.wrapped)
            algo.Projector(proj)
            algo.Update()
            algo.Hide()
            found = HLRBRep_HLRToShape(algo)
            for name, shape in exact_shapes.items():
                lines = []
                for compound in (found.VCompound(shape.wrapped), found.OutLineVCompound(shape.wrapped)):
                    if compound is None or compound.IsNull():
                        continue
                    BRepLib.BuildCurves3d_s(compound)
                    lines += [_polyline(e, deflection)[:, :2] for e in cq.Shape.cast(compound).Edges()]
                if lines:
                    result[name] = lines
        if bspline_looms:
            # NURBS-swept wire pipes stall exact HLRBRep_Algo; use poly HLR on copies
            # so triangulation never mutates CAD solids or their exact bounding boxes.
            poly = HLRBRep_PolyAlgo()
            copies = {}
            for name, shape in shapes.items():
                dup = BRepBuilderAPI_Copy(shape.wrapped).Shape()
                BRepMesh_IncrementalMesh(dup, 0.08, False, 0.3, False)
                poly.Load(dup)
                if name in bspline_looms:
                    copies[name] = dup
            poly.Projector(proj)
            poly.Update()
            pfound = HLRBRep_PolyHLRToShape()
            pfound.Update(poly)
            for name, dup in copies.items():
                lines = []
                for compound in (pfound.VCompound(dup), pfound.OutLineVCompound(dup)):
                    if compound is None or compound.IsNull():
                        continue
                    BRepLib.BuildCurves3d_s(compound)
                    lines += [_polyline(e, deflection)[:, :2] for e in cq.Shape.cast(compound).Edges()]
                if lines:
                    result[name] = lines
        if path:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(pickle.dumps(result))
        return result


def section(shape, view: View, window) -> list[Polygon]:
    """Cut a solid with the view plane. `window` is x0, y0, x1, y1 in view mm."""
    x0, y0, x1, y1 = window
    corners = [view.origin + view.right * x + view.up * y
               for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    plane = cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*p) for p in corners], close=True))
    polygons = []
    for face in plane.intersect(shape).Faces():
        rings = []
        for wire in (face.outerWire(), *face.innerWires()):
            ring, walk = [], BRepTools_WireExplorer(wire.wrapped)
            while walk.More():
                edge = walk.Current()
                pts = view.flat(_polyline(cq.Edge(edge), 0.01))
                ring.extend(pts[::-1] if edge.Orientation() == TopAbs_REVERSED else pts)
                walk.Next()
            rings.append(ring)
        polygon = Polygon(rings[0], rings[1:])
        polygons.append(polygon if polygon.is_valid else polygon.buffer(0))
    return [p for p in polygons if p.area > 1e-4]


def bores(shape, axis, tol=1e-3):
    """Measured cylinders parallel to `axis`: (diameter, centre) pairs."""
    axis, found = np.asarray(axis, float), []
    for face in shape.Faces():
        if face.geomType() != "CYLINDER":
            continue
        c = BRepAdaptor_Surface(face.wrapped).Cylinder()
        d, p = c.Axis().Direction(), c.Axis().Location()
        if abs(abs(np.dot((d.X(), d.Y(), d.Z()), axis)) - 1) < tol:
            found.append((2 * c.Radius(), np.array([p.X(), p.Y(), p.Z()])))
    return found


def bounds(shapes) -> np.ndarray:
    boxes = [s.BoundingBox(tolerance=1e-4) for s in shapes]
    return np.array([[min(getattr(b, k + "min") for b in boxes) for k in "xyz"],
                     [max(getattr(b, k + "max") for b in boxes) for k in "xyz"]])


# --- paper --------------------------------------------------------------------

class Sheet:
    def __init__(self, number, title, scale, status, page, pages, rev, notes=""):
        self.number, self.ops, self.texts, self.measured = number, [], [], []
        self.title, self.status = title, status
        w, h = A3
        self.text(12, h - 16.5, "HAND20", 6.2)
        self.text(12 + text_width("HAND20", 6.2) + 5, h - 16.5, "/", 6.2, GREY)
        self.text(12 + text_width("HAND20", 6.2) + 11, h - 16.5, title, 6.2)
        self.text(w - 12, h - 16.5, f"{number}   /   {status}", 3.2, RUST, "end")
        self.line([(12, h - 21), (w - 12, h - 21)], 0.35)
        self.line([(12, 15), (w - 12, 15)], 0.18, GREY)
        self.text(12, 9.5, f"A3   /   {scale}   /   mm   /   THIRD ANGLE", 2.5)
        self._third_angle(104, 10.4)
        self.text(w / 2 + 22, 9.5, notes, 2.5, GREY, "middle")
        self.text(w - 12, 9.5, f"REV {rev}   /   {page} OF {pages}", 2.5, INK, "end")

    # primitives
    def line(self, pts, width=0.18, color=INK, dash=None, closed=False, fill=None):
        self.ops.append(("path", np.asarray(pts, float), width, color, dash, closed, fill))

    def circle(self, c, r, width=0.18, color=INK, dash=None, fill=None):
        a = np.linspace(0, 2 * pi, 73)[:-1]
        self.line(np.c_[c[0] + r * np.cos(a), c[1] + r * np.sin(a)], width, color, dash, True, fill)

    def text(self, x, y, text, size=2.5, color=INK, anchor="start", bold=False,
             rotate=False, mask=False):
        if not text:
            return
        w = text_width(text, size, bold)
        shift = {"start": 0, "middle": -w / 2, "end": -w}[anchor]
        box = ((x - size * .74, y + shift, x + size * .22, y + shift + w) if rotate
               else (x + shift, y - size * .22, x + shift + w, y + size * .74))
        if mask:
            a, b, c, d = box[0] - .5, box[1] - .35, box[2] + .5, box[3] + .35
            self.line([(a, b), (c, b), (c, d), (a, d)], 0, "#FFFFFF", closed=True, fill="#FFFFFF")
        self.ops.append(("text", (x, y), text, size, color, anchor, bold, rotate))
        self.texts.append((box, text))

    def paragraph(self, x, y, lines, size=2.5, color=INK, lead=1.55):
        for i, row in enumerate(lines):
            self.text(x, y - i * size * lead, row, size, color)
        return y - len(lines) * size * lead

    def heading(self, x, y, number, title, detail=""):
        self.text(x, y, number, 2.7, TEAL, bold=True)
        self.text(x + 8, y, title.upper(), 2.7, TEAL)
        if detail:
            self.text(x + 8 + text_width(title.upper(), 2.7) + 4, y, detail, 2.5, GREY)

    def arrow(self, tip, toward, color=TEAL, size=1.9):
        a = atan2(toward[1] - tip[1], toward[0] - tip[0])
        wings = [(tip[0] + size * cos(a + s), tip[1] + size * sin(a + s)) for s in (.17, -.17)]
        self.line([tip, *wings], 0, color, closed=True, fill=color)

    # drafting
    def geometry(self, view, lines, style):
        for name, items in lines.items():
            width, color = style(name)
            for pts in items:
                self.line(pts * view.scale + view.at, width, color)

    def cut(self, view, polygons, hatch=1.6, angle=45, fill=None, width=.3, color=INK):
        for poly in polygons:
            rings = [np.asarray(r.coords) * view.scale + view.at
                     for r in (poly.exterior, *poly.interiors)]
            if fill:
                self.ops.append(("rings", rings, fill))
            if hatch:
                paper = Polygon(rings[0], rings[1:]).buffer(0)
                d = np.array([cos(angle * pi / 180), sin(angle * pi / 180)])
                n = np.array([-d[1], d[0]])
                x0, y0, x1, y1 = paper.bounds
                reach = np.array([(x, y) for x in (x0, x1) for y in (y0, y1)])
                lo, hi = (reach @ n).min(), (reach @ n).max()
                far = np.abs(reach).max() * 3
                for k in np.arange(np.ceil(lo / hatch), hi / hatch):
                    hit = paper.intersection(LineString([n * k * hatch - d * far, n * k * hatch + d * far]))
                    for g in (hit.geoms if isinstance(hit, MultiLineString) else [hit]):
                        if g.geom_type == "LineString" and not g.is_empty:
                            self.line(np.asarray(g.coords), .09, color)
            for ring in rings:
                self.line(ring, width, color, closed=True)

    def dim(self, view, a, b, axis, at, mark="", ref=False, prefix="", suffix="",
            places=2, shift=0.0, source=""):
        """Linear dimension of model points a, b along paper axis x or y.

        `at` is the paper coordinate of the dimension line. ref adds brackets,
        mark a dagger for a value that still needs a physical check.
        """
        i = "xy".index(axis)
        fa, fb = view.flat(a), view.flat(b)
        value = abs(fb[i] - fa[i])
        pa, pb = view(a), view(b)
        if pa[i] > pb[i]:
            pa, pb = pb, pa
        make = (lambda u, v: (u, v)) if axis == "x" else (lambda u, v: (v, u))
        for p in (pa, pb):
            side = np.sign(at - p[1 - i]) or 1
            if abs(at - p[1 - i]) > 1.2:
                self.line([make(p[i], p[1 - i] + side * .9), make(p[i], at + side * 1.4)], .1, TEAL)
        label = prefix + fmt(value, places) + suffix + mark
        label = f"({label})" if ref else label
        width, gap = text_width(label, 2.6), pb[i] - pa[i]
        s, e = make(pa[i], at), make(pb[i], at)
        middle = (pa[i] + pb[i]) / 2 + shift
        inside = gap > width + 5 and not shift
        if gap > 5:
            self.line([s, e], .13, TEAL)
            self.arrow(s, e)
            self.arrow(e, s)
        else:
            for tip, d in ((pa[i], -1), (pb[i], 1)):
                self.line([make(tip, at), make(tip + d * 4.5, at)], .13, TEAL)
                self.arrow(make(tip, at), make(tip + d * 4, at))
            self.line([s, e], .13, TEAL)
        if shift:
            edge = middle - np.sign(shift) * (width / 2 + .4)
            self.line([make(pb[i] if shift > 0 else pa[i], at), make(edge, at)], .13, TEAL)
        if axis == "x":
            self.text(middle, at - .9 if inside or shift else at + 1.2, label, 2.6, TEAL, "middle",
                      mask=bool(inside or shift))
        else:
            self.text(at + .9 if inside or shift else at - 1.2, middle, label, 2.6, TEAL, "middle",
                      rotate=True, mask=bool(inside or shift))
        self.measured.append({"label": label, "value_mm": round(float(value), 4), "source": source})
        return value

    def leader(self, tip, elbow, rows, side=1, dot=False, color=TEAL, size=2.5):
        rows = [rows] if isinstance(rows, str) else rows
        width = max(text_width(r, size) for r in rows)
        self.line([tip, elbow, (elbow[0] + side * (width + 1.5), elbow[1])], .13, color)
        if dot:
            self.circle(tip, .45, 0, color, fill=color)
        else:
            self.arrow(tip, elbow, color)
        for i, row in enumerate(rows):
            y = elbow[1] + 1.0 if i == 0 else elbow[1] - i * size * 1.3 - .1
            self.text(elbow[0] + side * .8, y, row, size, color, "start" if side > 0 else "end")

    def balloon(self, item, tip, at, r=3.1):
        d = np.asarray(tip, float) - at
        self.line([np.asarray(at) + d / hypot(*d) * r, tip], .14, INK)
        self.circle(tip, .5, 0, INK, fill=INK)
        self.circle(at, r, .25, INK, fill="#FFFFFF")
        self.text(at[0], at[1] - 1.05, str(item), 2.9, INK, "middle", bold=True)

    def centre(self, a, b, over=3.0, color=GREY):
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = (b - a) / hypot(*(b - a)) * over
        self.line([a - d, b + d], .12, color, CENTRE)

    def cross(self, p, r=1.6, color=RUST, width=.16):
        self.line([(p[0] - r, p[1]), (p[0] + r, p[1])], width, color)
        self.line([(p[0], p[1] - r), (p[0], p[1] + r)], width, color)

    def table(self, x, y, columns, rows, lead=4.3, size=2.4, head=2.2):
        """columns: (title, right edge or left edge offset, 'l' or 'r')."""
        right = max(c[1] for c in columns if c[2] == "r") if any(c[2] == "r" for c in columns) else 0
        for title, dx, side in columns:
            self.text(x + dx, y, title, head, GREY, "end" if side == "r" else "start")
        self.line([(x, y - 1.6), (x + max(right, columns[-1][1]), y - 1.6)], .18, INK)
        y -= 1.6 + lead * .82
        for row in rows:
            if row is None:
                self.line([(x, y + lead * .62), (x + max(right, columns[-1][1]), y + lead * .62)], .08, GREY)
                continue
            for (_, dx, side), cell in zip(columns, row, strict=True):
                self.text(x + dx, y, cell, size, INK, "end" if side == "r" else "start")
            y -= lead
        return y

    def scale_bar(self, x, y, length=100):
        """Printed check. Only a full-size sheet earns this."""
        self.line([(x, y), (x + length, y)], .25)
        for k in range(0, length + 1, 10):
            self.line([(x + k, y), (x + k, y + (2.4 if k % 50 == 0 else 1.4))], .18)
        self.text(x, y - 3.4, f"{length} mm print check. Measure before scaling from paper.", 2.3, GREY)

    def _third_angle(self, x, y):
        self.circle((x, y), 2.2, .18)
        self.circle((x, y), 1.1, .18)
        self.line([(x + 4.5, y - 1.1), (x + 10, y - 2.2), (x + 10, y + 2.2), (x + 4.5, y + 1.1)],
                  .18, closed=True)
        self.line([(x - 3, y), (x + 11.2, y)], .09, GREY, (2, .6, .6, .6))

    # checks and output
    def faults(self):
        """Text leaving the frame or running into other text."""
        found = []
        for i, (a, s) in enumerate(self.texts):
            if a[0] < 9 or a[1] < 6 or a[2] > A3[0] - 9 or a[3] > A3[1] - 6:
                found.append(f"outside frame: {s!r}")
            for b, t in self.texts[i + 1:]:
                if min(a[2], b[2]) - max(a[0], b[0]) > .05 and min(a[3], b[3]) - max(a[1], b[1]) > .05:
                    found.append(f"text overlap: {s!r} / {t!r}")
        for op in self.ops:
            if op[0] == "path" and (op[1].min() < 8 or op[1][:, 0].max() > A3[0] - 8
                                    or op[1][:, 1].max() > A3[1] - 8):
                found.append(f"line outside frame near {op[1][0].round(1).tolist()}")
        return found

    def paint(self, c):
        """Draw this sheet on the current reportlab page."""
        c.scale(MM, MM)
        c.setLineCap(1)
        c.setLineJoin(1)
        for op in self.ops:
            if op[0] == "text":
                _, (x, y), text, size, color, anchor, bold, rotate = op
                c.saveState()
                c.setFillColor(color)
                c.setFont(FONT[bold], size)
                c.translate(x, y)
                if rotate:
                    c.rotate(90)
                {"start": c.drawString, "middle": c.drawCentredString,
                 "end": c.drawRightString}[anchor](0, 0, text)
                c.restoreState()
                continue
            rings = op[1] if op[0] == "rings" else [op[1]]
            p = c.beginPath()
            for ring in rings:
                p.moveTo(*ring[0])
                for q in ring[1:]:
                    p.lineTo(*q)
                if op[0] == "rings" or op[5]:
                    p.close()
            if op[0] == "rings":
                c.setFillColor(op[2])
                c.drawPath(p, stroke=0, fill=1, fillMode=0)
                continue
            _, _, width, color, dash, _, fill = op
            c.setStrokeColor(color)
            c.setLineWidth(width)
            c.setDash(*([list(dash)] if dash else []))
            if fill:
                c.setFillColor(fill)
            c.drawPath(p, stroke=int(width > 0), fill=int(bool(fill)))

    def svg(self, path):
        w, h = A3
        out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:g}mm" height="{h:g}mm" '
               f'viewBox="0 0 {w:g} {h:g}" font-family="Helvetica,Arial,sans-serif" '
               'stroke-linecap="round" stroke-linejoin="round">',
               f"<title>{escape(self.number + ' ' + self.title)}</title>",
               '<rect width="100%" height="100%" fill="#fff"/>']

        def d(ring, close):
            return "M" + "L".join(f"{x:.2f} {h - y:.2f}" for x, y in ring) + ("Z" if close else "")

        for op in self.ops:
            if op[0] == "text":
                _, (x, y), text, size, color, anchor, bold, rotate = op
                turn = f' transform="rotate(-90 {x:.3f} {h - y:.3f})"' if rotate else ""
                weight = ' font-weight="bold"' if bold else ""
                out.append(f'<text x="{x:.3f}" y="{h - y:.3f}" font-size="{size:g}" fill="{color}" '
                           f'text-anchor="{anchor}"{weight}{turn}>{escape(text)}</text>')
            elif op[0] == "rings":
                out.append(f'<path d="{"".join(d(r, True) for r in op[1])}" fill="{op[2]}" '
                           'fill-rule="evenodd"/>')
            else:
                _, pts, width, color, dash, closed, fill = op
                stroke = f'stroke="{color}" stroke-width="{width:g}"' if width else ""
                dashes = f' stroke-dasharray="{",".join(map(str, dash))}"' if dash else ""
                out.append(f'<path d="{d(pts, closed)}" fill="{fill or "none"}" {stroke}{dashes}/>')
        Path(path).write_text("\n".join([*out, "</svg>\n"]))


def write_pdf(path, sheets):
    """One A3 page per sheet. Viewers are asked not to scale on print."""
    c = Canvas(str(path), pagesize=(A3[0] * MM, A3[1] * MM), invariant=1, pageCompression=1)
    c.setTitle(" / ".join(s.number for s in sheets))
    c.setAuthor("HAND20")
    c.setViewerPreference("PrintScaling", "None")
    for sheet in sheets:
        sheet.paint(c)
        c.showPage()
    c.save()
