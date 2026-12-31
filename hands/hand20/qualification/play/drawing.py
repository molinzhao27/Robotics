"""Generate multi-view engineering fixture drawing (guide.png) from actual exported STLs.

Usage:
    python qualification/play/drawing.py --staging <staging_dir> --out qualification/play/guide.png

Uses a deterministic CPU-only orthographic depth-buffer renderer on the actual
exported meshes (plus the nominal J1506 envelope and 6 x 6 x 150 mm steel bars).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20_ROOT = HERE.parents[1]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

from qualification import gauges  # noqa: E402
from qualification.play import fixture as fx  # noqa: E402

RNG = np.random.default_rng(7)
COLORS = {
    "base_arch": "#495663",
    "seat_plate": "#D9822B",
    "case_collar": "#1F8A8C",
    "output_hub": "#D14F35",
    "output_bar_steel": "#9BA6B0",
    "case_bar_steel": "#7C8B96",
    "j1506": "#C5C9CC",
    "plate": "#D9822B",
}


def _rgb(hex_col: str) -> np.ndarray:
    return np.array(matplotlib.colors.to_rgb(hex_col))


class OrthoView:
    """Deterministic orthographic mesh renderer with silhouette edge shading."""

    def __init__(self, eye, centre, width, px=(720, 540), up=(1, 0, 0)):
        f = np.array(eye, float)
        f /= np.linalg.norm(f)
        u = np.array(up, float)
        r = np.cross(u, f)
        r /= np.linalg.norm(r)
        self.R = np.array([r, np.cross(f, r), f])
        self.c = np.array(centre, float)
        self.px = px
        self.k = px[0] / width

    def project(self, p: np.ndarray) -> np.ndarray:
        q = (np.atleast_2d(p) - self.c) @ self.R.T
        return np.c_[self.px[0] / 2 + self.k * q[:, 0], self.px[1] / 2 - self.k * q[:, 1], q[:, 2]]

    def render(self, items: list[tuple[trimesh.Trimesh, str]], ss: int = 2) -> np.ndarray:
        w, h = self.px[0] * ss, self.px[1] * ss
        light = np.array([-0.35, 0.55, 0.75])
        light /= np.linalg.norm(light)
        idx_l, dep_l, col_l = [], [], []
        for mesh, color in items:
            tri = mesh.triangles
            n = mesh.face_normals @ self.R.T
            seen = n[:, 2] > 1e-4
            tri, n = tri[seen], n[seen]
            if len(tri) == 0:
                continue
            q = self.project(tri.reshape(-1, 3)).reshape(-1, 3, 3)
            q[..., :2] *= ss
            a, b = q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]
            area = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / 2.0
            count = np.floor(area * 3.0 + RNG.random(len(area))).astype(int)
            which = np.repeat(np.arange(len(tri)), count)
            if len(which) == 0:
                continue
            u, v = RNG.random((2, len(which)))
            flip = (u + v) > 1.0
            u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
            p = q[which, 0] + u[:, None] * a[which] + v[:, None] * b[which]
            x, y = p[:, 0].astype(int), p[:, 1].astype(int)
            ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
            shade = 0.44 + 0.56 * np.clip(n @ light, 0.0, 1.0)
            idx_l.append((y * w + x)[ok])
            dep_l.append(p[ok, 2])
            col_l.append((shade[:, None] * _rgb(color))[which][ok])

        idx = np.concatenate(idx_l)
        dep = np.concatenate(dep_l)
        col = np.concatenate(col_l)
        order = np.lexsort((dep, idx))
        idx, dep, col = idx[order], dep[order], col[order]
        last = np.r_[idx[1:] != idx[:-1], True]
        img = np.ones((w * h, 3))
        z = np.full(w * h, -1e4)
        img[idx[last]] = col[last]
        z[idx[last]] = dep[last]
        img = img.reshape(h, w, 3)
        z = z.reshape(h, w)

        # Fill isolated sampling pinholes
        near = np.max([np.roll(z, s, ax) for s, ax in ((1, 0), (-1, 0), (1, 1), (-1, 1))], axis=0)
        for s, ax in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            nz = np.roll(z, s, ax)
            hole = (near - z > 3.0) & (nz == near)
            cnt = sum((near - np.roll(z, t, b) < 3.0).astype(int) for t, b in ((1, 0), (-1, 0), (1, 1), (-1, 1)))
            hole &= cnt >= 3
            img[hole] = np.roll(img, s, ax)[hole]
            z[hole] = nz[hole]

        edge = np.zeros_like(z, dtype=bool)
        for s, ax in ((1, 0), (1, 1)):
            edge |= np.abs(z - np.roll(z, s, ax)) > 1.8
        img[edge] *= 0.35
        return img.reshape(h // ss, ss, w // ss, ss, 3).mean((1, 3))


def _solid_to_trimesh(solid) -> trimesh.Trimesh:
    verts, faces = solid.tessellate(0.05)
    v = np.array([[p.x, p.y, p.z] for p in verts], dtype=float)
    f = np.array(faces, dtype=int)
    return trimesh.Trimesh(vertices=v, faces=f, process=True)


def load_assembly_meshes(staging: Path) -> tuple[list[tuple[trimesh.Trimesh, str]], trimesh.Trimesh, dict]:
    manifest = json.loads((staging / "manifest.json").read_text())
    items: list[tuple[trimesh.Trimesh, str]] = []
    for row in manifest["parts"]:
        if row["name"] in ("rigid_dummy", "station_jig"):
            continue
        m = trimesh.load_mesh(staging / row["stl"], process=False)
        m.apply_transform(np.array(row["stl_to_drive"], dtype=float))
        items.append((m, COLORS[row["name"]]))

    p = fx.Params(**manifest["params"])
    for name, solid in fx.build_steel_bars(p).items():
        items.append((_solid_to_trimesh(solid), COLORS[name]))
    items.append((_solid_to_trimesh(gauges.form(gauges.HOLES["master"])), COLORS["j1506"]))

    plate = trimesh.load_mesh(staging / manifest["plate"]["stl"], process=False)
    return items, plate, manifest


def render_guide(staging: Path, out_png: Path) -> None:
    items, plate, manifest = load_assembly_meshes(staging)
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.6), dpi=150)
    fig.patch.set_facecolor("white")

    # 1. Front elevation (looking from -Z toward +Z, +X UP, +Y right)
    v_front = OrthoView(eye=(0, 0, -1), centre=(-4.0, 0.0, 0.0), width=175.0, px=(760, 540), up=(1, 0, 0))
    ax = axes[0, 0]
    ax.imshow(v_front.render(items))
    ax.set_title("1. Front Elevation (Drive X up, Y right) — Indicator & Load Stations", fontsize=10, fontweight="bold")
    # Annotate key datums directly from projected 3D coordinates!
    def _pt(v, p3):
        q = v.project(np.array(p3, float))[0]
        return q[0], q[1]

    p_ind_out = _pt(v_front, (26.4, 60.0, 0.0))
    p_ind_case = _pt(v_front, (12.25, 60.0, 16.0))
    p_load_p = _pt(v_front, (26.4, 45.0, 0.0))
    p_load_n = _pt(v_front, (26.4, -45.0, 0.0))
    p_seat = _pt(v_front, (0.75, -24.0, 0.0))
    p_bench = _pt(v_front, (-32.0, -56.0, 0.0))

    ax.annotate("DTI 1 (I_out)\nY = +60 mm", xy=p_ind_out, xytext=(p_ind_out[0] - 10, p_ind_out[1] - 85),
                ha="center", fontsize=8, color="#A82414", fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#A82414", lw=1.5))
    ax.annotate("DTI 2 (I_case)\nY = +60 mm\n(Z = +16 mm)", xy=p_ind_case, xytext=(p_ind_case[0] + 62, p_ind_case[1] - 42),
                ha="center", fontsize=8, color="#0E6366", fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#0E6366", lw=1.5))
    ax.annotate("Touch +\nY=+45", xy=p_load_p, xytext=(p_load_p[0] - 48, p_load_p[1] - 60),
                ha="center", fontsize=7.5, color="#333333",
                arrowprops=dict(arrowstyle="->", color="#333333", lw=1.1))
    ax.annotate("Touch -\nY=-45", xy=p_load_n, xytext=(p_load_n[0] - 25, p_load_n[1] - 60),
                ha="center", fontsize=7.5, color="#333333",
                arrowprops=dict(arrowstyle="->", color="#333333", lw=1.1))
    ax.annotate("Ear datum X=+0.75", xy=p_seat, xytext=(p_seat[0] - 135, p_seat[1] + 55),
                ha="center", fontsize=7.5, color="#9C5610",
                arrowprops=dict(arrowstyle="->", color="#9C5610", lw=1.1))
    ax.annotate("Bench X=-32.0\n(22.45 mm rear headroom)", xy=p_bench, xytext=(p_bench[0] + 100, p_bench[1] + 55),
                ha="center", fontsize=7.5, color="#222222",
                arrowprops=dict(arrowstyle="->", color="#222222", lw=1.0))
    ax.axis("off")

    # 2. Side elevation (looking from +Y toward -Y, +X UP, +Z right)
    v_side = OrthoView(eye=(0, 1, 0), centre=(-5.0, 0.0, 2.0), width=108.0, px=(760, 540), up=(1, 0, 0))
    ax = axes[0, 1]
    ax.imshow(v_side.render(items))
    ax.set_title("2. Side View (X up, +Z right) — Bar Offset & Cable Bay", fontsize=10, fontweight="bold")
    p_ob = _pt(v_side, (26.4, 0.0, 0.0))
    p_cb = _pt(v_side, (12.25, 0.0, 16.0))
    p_tun = _pt(v_side, (-19.0, 0.0, -18.0))
    ax.annotate("Output steel bar\nZ = 0, X = 20.4..26.4", xy=p_ob, xytext=(p_ob[0] - 175, p_ob[1] + 10),
                ha="center", fontsize=8, color="#A82414", fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#A82414", lw=1.4))
    ax.annotate("Stator ref steel bar\nZ = +16.0, X = 6.25..12.25", xy=p_cb, xytext=(p_cb[0] + 125, p_cb[1] - 58),
                ha="center", fontsize=8, color="#0E6366", fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#0E6366", lw=1.4))
    ax.annotate("Shielded -Z cable exit\n(no pinch on bench)", xy=p_tun, xytext=(p_tun[0] - 120, p_tun[1] + 45),
                ha="center", fontsize=8, color="#222222",
                arrowprops=dict(arrowstyle="->", color="#222222", lw=1.2))
    ax.axis("off")

    # 3. Isometric 3/4 view
    v_iso = OrthoView(eye=(0.45, 0.65, -0.75), centre=(-3.0, 0.0, 3.0), width=180.0, px=(760, 540), up=(1, 0, 0))
    ax = axes[1, 0]
    ax.imshow(v_iso.render(items))
    ax.set_title("3. Isometric Assembly (PETG + 2x 6x6x150 Steel Bars + J1506 Ref)", fontsize=10, fontweight="bold")
    ax.text(16, 515,
            "Grey: base_arch | Orange: seat_plate | Teal: case_collar | Red: output_hub | Silver: 6x6 steel bars & J1506 ref",
            fontsize=7.5, color="#222222", bbox=dict(facecolor="white", alpha=0.85, edgecolor="#CCCCCC"))
    ax.axis("off")

    # 4. Top-down view of actual Kobra X printable plate.stl
    pb = plate.bounds
    pc = (pb[0] + pb[1]) / 2.0
    v_plate = OrthoView(eye=(0, 0, 1), centre=pc, width=max(plate.extents[0], plate.extents[1]) * 1.50,
                        px=(760, 540), up=(0, 1, 0))
    ax = axes[1, 1]
    ax.imshow(v_plate.render([(plate, COLORS["plate"])]))
    sz = manifest["plate"]["size_mm"]
    ax.set_title(
        f"4. Printable Plate ({manifest['plate']['body_count']} parts, "
        f"{sz[0]:.1f} x {sz[1]:.1f} x {sz[2]:.1f} mm)",
        fontsize=10, fontweight="bold",
    )
    ax.text(16, 515,
            "Bottom row: base_arch, station_jig | Top row: seat_plate, case_collar, output_hub, rigid_dummy (0 supports)",
            fontsize=7.5, color="#222222", bbox=dict(facecolor="white", alpha=0.85, edgecolor="#CCCCCC"))
    ax.axis("off")

    fig.suptitle(
        "HAND20 J1506 Passive Axial-Tilt & Free-Play Metrology Fixture (Generated from Actual CAD STLs — Unverified Hardware)",
        fontsize=11.5, fontweight="bold", y=0.985,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.96])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    print(f"Wrote fixture drawing to {out_png}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--staging", type=Path, required=True, help="Staging directory containing manifest.json & STLs")
    parser.add_argument("--out", type=Path, default=HERE / "guide.png", help="Output PNG path")
    args = parser.parse_args()
    render_guide(args.staging, args.out)


if __name__ == "__main__":
    main()
