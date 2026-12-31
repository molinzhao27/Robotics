"""Draw guide.png from the exported files. Software renderer, CPU only.

    python guide.py --export DIR --hand HAND20
    # DIR is a neutral baseline export (manifest.json), HAND20 holds slim/palm.py
"""
import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
D = json.loads((HERE/"dimensions.json").read_text())
INK, STAND, METAL, CABLE, CLAMP = "#20262B", "#E08A3C", "#6E7F8D", "#1F7A80", "#8F969C"
RNG = np.random.default_rng(1)


def rgb(c):
    return np.array(matplotlib.colors.to_rgb(c))


class View:
    """Orthographic camera. Dense surface samples fill a depth buffer."""

    def __init__(self, eye, centre, width, px=(900, 900), up=(0, 1, 0)):
        f = np.array(eye, float)
        f /= np.linalg.norm(f)
        r = np.cross(up, f)
        r /= np.linalg.norm(r)
        self.R = np.array([r, np.cross(f, r), f])
        self.c, self.px = np.array(centre, float), px
        self.k = px[0]/width

    def project(self, p):
        q = (np.atleast_2d(p)-self.c) @ self.R.T
        return np.c_[self.px[0]/2+self.k*q[:, 0], self.px[1]/2-self.k*q[:, 1], q[:, 2]]

    def draw(self, items, ss=2):
        w, h = self.px[0]*ss, self.px[1]*ss
        light = np.array([-.35, .55, .75])/np.linalg.norm([-.35, .55, .75])
        idx, depth, col = [], [], []
        for mesh, colour in items:
            tri = mesh.triangles
            n = mesh.face_normals @ self.R.T
            seen = n[:, 2] > 1e-3
            tri, n = tri[seen], n[seen]
            if len(tri) == 0:
                continue
            q = self.project(tri.reshape(-1, 3)).reshape(-1, 3, 3)
            q[..., :2] *= ss
            a, b = q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]
            area = abs(a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0])/2
            count = np.floor(area*3.5+RNG.random(len(area))).astype(int)
            which = np.repeat(np.arange(len(tri)), count)
            u, v = RNG.random((2, len(which)))
            flip = u+v > 1
            u[flip], v[flip] = 1-u[flip], 1-v[flip]
            p = q[which, 0]+u[:, None]*a[which]+v[:, None]*b[which]
            x, y = p[:, 0].astype(int), p[:, 1].astype(int)
            ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
            shade = .42+.58*np.clip(n @ light, 0, 1)
            idx.append((y*w+x)[ok])
            depth.append(p[ok, 2])
            col.append((shade[:, None]*rgb(colour))[which][ok])
        idx, depth, col = map(np.concatenate, (idx, depth, col))
        order = np.lexsort((depth, idx))
        idx, depth, col = idx[order], depth[order], col[order]
        last = np.r_[idx[1:] != idx[:-1], True]
        img, z = np.ones((w*h, 3)), np.full(w*h, -1e3)
        img[idx[last]], z[idx[last]] = col[last], depth[last]
        img, z = img.reshape(h, w, 3), z.reshape(h, w)
        # Sampling pinholes take the nearest neighbour, then depth steps get ink.
        near = np.max([np.roll(z, s, a) for s, a in ((1, 0), (-1, 0), (1, 1), (-1, 1))], 0)
        for s, a in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            nz = np.roll(z, s, a)
            hole = (near-z > 3) & (nz == near)
            count = sum((near-np.roll(z, t, b) < 3).astype(int)
                        for t, b in ((1, 0), (-1, 0), (1, 1), (-1, 1)))
            hole &= count >= 3
            img[hole], z[hole] = np.roll(img, s, a)[hole], nz[hole]
        edge = np.zeros_like(z, bool)
        for s, a in ((1, 0), (1, 1)):
            edge |= abs(z-np.roll(z, s, a)) > 2.2
        img[edge] *= .35
        return img.reshape(h//ss, ss, w//ss, ss, 3).mean((1, 3))


def solid(kind, **kw):
    at, along = kw.pop("at"), kw.pop("along", None)
    m = getattr(trimesh.creation, kind)(**kw)
    if along is not None:
        m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], along))
    return m.apply_translation(at)


def rod(d, a, b):
    a, b = np.array(a, float), np.array(b, float)
    return solid("cylinder", radius=d/2, height=np.linalg.norm(b-a), sections=40,
                 at=(a+b)/2, along=b-a)


def stand():
    m = trimesh.load(HERE/"stl/WF1_stand.stl")
    return m.apply_translation([0, D["bench_y"]+D["height"]/2, D["depth_z"][0]])


def hand(folder, only=None):
    out = []
    for p in json.loads((folder/"manifest.json").read_text())["parts"]:
        if (only and not only(p["name"])) or p["name"].startswith(("interposer_j", "loom_j")):
            continue
        m = trimesh.load(folder/p["stl"], process=False)
        m.apply_transform(np.array(p["world_from_stl"]))
        out.append((m, p["color"] if p["color"].lower() != "#23282b" else "#59636B"))
    return out


def slim_wrist(root):
    """Palm frame and arm inserts straight from the Slim source."""
    sys.path.insert(0, str(root.resolve()))
    from slim import palm
    out = []
    for p in palm.build():
        if p.name == "palm_frame" or p.name.startswith("palm_arm_"):
            v, f = p.shape.tessellate(.05, .2)
            mesh = trimesh.Trimesh([q.toTuple() for q in v], f, process=False)
            out.append((mesh, "#59636B" if p.name == "palm_frame" else "#C79A4B"))
    return out


def screws(drop=0.):
    y, out = D["arm_face_y"]-D["deck_thickness"]-drop, []
    for x, z in D["arm_xz"]:
        out += [(rod(7, (x, y-.5, z), (x, y, z)), "#B8C2CA"),
                (rod(5.5, (x, y-3.5, z), (x, y-.5, z)), METAL),
                (rod(3, (x, y-.5, z), (x, y+15.5, z)), METAL)]
    return out


def loom():
    y, bend = D["strap_bar"]["y"][1]+4.6, 22
    pts = [(0, 0, 0), (0, y+bend, 0)]
    pts += [(0, y+bend-bend*np.sin(t), -bend+bend*np.cos(t)) for t in np.linspace(0, np.pi/2, 14)]
    pts += [(0, y, -85)]
    out = [(rod(9, a, b), CABLE) for a, b in zip(pts, pts[1:])]
    out += [(solid("icosphere", radius=4.5, at=p), CABLE) for p in pts[1:-1]]
    z = np.mean([-26.5, -19.5])
    strap = [(5, y+4.8), (5, y-14.6), (-5, y-14.6), (-5, y+4.8), (5, y+4.8)]
    for a, b in zip(strap, strap[1:]):
        lo, hi = np.minimum(a, b)-.8, np.maximum(a, b)+.8
        out.append((solid("box", extents=(hi[0]-lo[0], hi[1]-lo[1], 4.8),
                          at=((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, z)), INK))
    return out


def clamps():
    out, top, z = [], D["bench_y"]+D["foot"]["thickness"], D["bench_bolt"]["z"]
    for x in D["bench_bolt"]["x"]:
        out += [(rod(30, (x, top, z), (x, top+7, z)), CLAMP),
                (solid("box", extents=(14, 14, 62), at=(x, top+14, z+22)), CLAMP),
                (solid("box", extents=(14, 74, 9), at=(x, top-16, 48)), CLAMP)]
    return out


def bench(size=(230, 18, 150), z=None):
    z = D["depth_z"][1]-size[2]/2 if z is None else z
    return [(solid("box", extents=size, at=(0, D["bench_y"]-size[1]/2, z)), "#E9E2D6")]


def note(ax, view, text, target, at, ha="left"):
    x, y, _ = view.project(target)[0]
    ax.annotate(text, (x, y), at, ha=ha, va="center", fontsize=10.5, color=INK, linespacing=1.25,
                arrowprops=dict(arrowstyle="-", color=INK, lw=.9, shrinkA=2, shrinkB=0),
                bbox=dict(boxstyle="round,pad=.25", fc="white", ec="none", alpha=.9))
    ax.plot(x, y, "o", ms=4, color=INK)


def panel(ax, view, items, title):
    ax.imshow(view.draw(items))
    ax.set_xlim(0, view.px[0])
    ax.set_ylim(view.px[1], 0)
    ax.set_title(title, loc="left", fontsize=14, weight="bold", color=INK)
    ax.axis("off")


def dim(ax, a, b, text, off, axis):
    """Dimension line between two points, offset along the other axis."""
    a, b = np.array(a, float), np.array(b, float)
    i = 1-axis
    p, q = a.copy(), b.copy()
    p[i] = q[i] = off
    for s, e in ((a, p), (b, q)):
        ax.plot(*zip(s, e), color=METAL, lw=.6)
    ax.annotate("", p, q, arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=.8,
                                          shrinkA=0, shrinkB=0, mutation_scale=9))
    ax.text(*((p+q)/2), text, ha="center", va="center", fontsize=9.5, color=INK,
            rotation=90 if axis else 0, bbox=dict(fc="white", ec="none", pad=1))


def section(ax, mesh, normal, level, keep, flip=1):
    path = mesh.section(plane_origin=np.array(normal)*level, plane_normal=normal)
    planar, to3d = path.to_2D()
    for poly in planar.polygons_full:
        for ring, fill in ((poly.exterior, STAND), *((r, "white") for r in poly.interiors)):
            p = trimesh.transform_points(np.c_[ring.coords, np.zeros(len(ring.coords))], to3d)
            ax.fill(p[:, keep[0]], flip*p[:, keep[1]], fc=fill, ec=INK, lw=1.1,
                    alpha=1 if fill == "white" else .55)
    ax.set_aspect("equal")
    ax.axis("off")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path, required=True)
    parser.add_argument("--hand", type=Path, default=HERE.parents[1])
    parser.add_argument("--out", type=Path, default=HERE/"guide.png")
    args = parser.parse_args()
    body, whole = stand(), hand(args.export)
    wrist = slim_wrist(args.hand)
    fig = plt.figure(figsize=(16, 20.5), facecolor="white")
    grid = fig.add_gridspec(3, 2, height_ratios=(1, 1, .8), hspace=.07, wspace=.03,
                            left=.02, right=.98, top=.93, bottom=.02)
    fig.text(.025, .972, "HAND20 wrist bench fixture WF1", fontsize=22, weight="bold", color=INK)
    fig.text(.025, .955, "Assembly only. No motor power. Clamp it before you let go of the hand.",
             fontsize=13, color="#A33A1C")

    v = View((.55, .28, .8), (-8, 45, 0), 330)
    ax = fig.add_subplot(grid[0, 0])
    panel(ax, v, bench()+[(body, STAND)]+whole+loom()+clamps(), "1  In use, fingers up (baseline hand shown)")
    note(ax, v, "back of the hand\nfaces you and the\nbench edge", (0, 60, 19), (640, 240))
    note(ax, v, "clamp on each foot", (63, -70, 8), (690, 625))
    note(ax, v, "WF1 stand", (-37, -55, 15), (30, 640))

    v = View((.6, -.42, .7), (0, -50, 0), 190)
    ax = fig.add_subplot(grid[0, 1])
    low = body.copy().apply_translation([0, -34, 0])
    panel(ax, v, wrist+[(low, STAND)]+screws(66), "2  Bolt on, stand off the bench (Slim palm)")
    note(ax, v, "palm frame, 4 x M3 inserts\nalready set flush", (18, -25, 8), (560, 60))
    note(ax, v, "slot opens to the\nback of the hand", (0, -62, 15), (30, 330))
    note(ax, v, "4 x M3x16 + washer\nfrom below, 2.5 mm hex", (18, -101, 8), (620, 800))

    v = View((.5, .42, -.8), (4, -58, -20), 205)
    ax = fig.add_subplot(grid[1, 0])
    near = [(m, c) for m, c in wrist]
    panel(ax, v, bench(z=-60)+[(body, STAND)]+near+loom()+screws(), "3  Cable, seen from the palm side (Slim palm)")
    note(ax, v, "loom hangs straight,\nthen one easy bend", (0, -50, -4.5), (40, 130))
    note(ax, v, "strap round loom and bar\ntakes the pull", (0, -73.5, -24), (560, 800))
    note(ax, v, "hole for M6 or 1/4 in\nif your bench has them", (-63, -85, -7), (600, 330))

    ax = fig.add_subplot(grid[1, 1])
    m = trimesh.load(HERE/"stl/WF1_stand.stl")
    g = trimesh.load(HERE/"stl/WF1_gauge.stl").apply_translation([0, -70, 0])
    v = View((-.45, -.75, .6), (0, -10, 10), 215, up=(0, 0, 1))
    bed = solid("box", extents=(200, 145, 2), at=(0, -20, -1.02))
    panel(ax, v, [(bed, "#D5D9DC"), (m, STAND), (g, "#6FA8A0")], "4  On the Kobra X bed, as exported")
    note(ax, v, "stand lies on its palm side,\n45.5 tall, no supports", (-41, 0, 45.5), (30, 130))
    note(ax, v, "gauge, 2.0 thick\nprint this first", (20, -70, 2), (620, 840))

    lower = grid[2, :].subgridspec(1, 2, width_ratios=(1.35, 1), wspace=.04)
    ax = fig.add_subplot(lower[0, 0])
    section(ax, body, (0, 0, 1), 0., (0, 1))
    ax.set_title("5  Section through the middle, mm", loc="left", fontsize=14, weight="bold",
                 color=INK)
    dim(ax, (-84, -95), (84, -95), "168", -112, 0)
    dim(ax, (-63, -95), (63, -95), "126 holes, Ø9", -104, 0)
    dim(ax, (84, -95), (84, -25), "70", 94, 1)
    dim(ax, (84, -95), (84, -85), "10", 88.5, 1)
    dim(ax, (-34, -33.5), (-34, -25), "8.5", -47, 1)
    dim(ax, (0, -95), (0, -33.5), "61.5 clear", 0, 1)
    dim(ax, (-34, -25), (34, -25), "68", -17, 0)
    ax.text(-97, -91.5, "bench", ha="center", va="center", fontsize=9, color=METAL)
    ax.plot((-100, 100), (-95, -95), color=METAL, lw=.8, zorder=0)
    ax.set_xlim(-104, 104)
    ax.set_ylim(-118, -10)

    ax = fig.add_subplot(lower[0, 1])
    section(ax, body, (0, 1, 0), -29., (0, 2))
    ax.set_title("6  Deck from above, mm", loc="left", fontsize=14, weight="bold", color=INK)
    dim(ax, (-18, 8), (18, 8), "36", 24, 0)
    dim(ax, (18, -8), (18, 8), "16", 26, 1)
    dim(ax, (-10, 15.5), (10, 15.5), "20 slot", 19.5, 0)
    dim(ax, (-34, -30), (-34, 15.5), "45.5", -42, 1)
    dim(ax, (-10, -30), (-10, -9), "21", 0, 1)
    ax.text(18, -17, "4 x Ø3.6", ha="center", fontsize=9.5, color=INK)
    ax.text(0, 28.5, "back of the hand", ha="center", fontsize=10, color=INK)
    ax.text(0, -34.5, "palm side, cable leaves here", ha="center", fontsize=10, color=INK)
    ax.set_xlim(-50, 50)
    ax.set_ylim(-37, 31)
    fig.savefig(args.out, dpi=100)


if __name__ == "__main__":
    main()
