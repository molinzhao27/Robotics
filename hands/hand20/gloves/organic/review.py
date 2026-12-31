"""Lightweight CPU software renderer for Pearl organic skin review sheets.

Renders the exact NURBS-evaluated outer skin (and optional wrist cuff / bare
mechanism) with Z-buffered Phong + rim shading using NumPy and Pillow only.
Runs on 1 CPU in a few seconds with no GPU or Blender dependency.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from handcad import organic
from handcad.organic_shape import _labels


def skin_mesh(hand, pose="open", m=4):
    """Exact Bezier-patch triangle mesh of the Pearl skin (outer + hem + inner)."""
    cage, C, s = organic.control(hand, pose)
    b = (cage.bezier @ C).reshape(-1, 4, 4, 3)
    u = np.linspace(0.0, 1.0, m + 1)
    B = np.stack([(1 - u) ** 3, 3 * u * (1 - u) ** 2, 3 * u * u * (1 - u), u ** 3], 1)
    P = np.einsum("ai,bj,fijk->fabk", B, B, b)
    p, q, r, t = P[:, :-1, :-1], P[:, 1:, :-1], P[:, 1:, 1:], P[:, :-1, 1:]
    tri1 = np.stack((p, q, r), -2).reshape(-1, 3, 3)
    tri2 = np.stack((p, r, t), -2).reshape(-1, 3, 3)
    return np.concatenate([tri1, tri2], axis=0), s


def shape_mesh(shape, tol=0.25, ang=0.5):
    """Tessellate a CadQuery shape to (N, 3, 3) triangles."""
    v, f = shape.tessellate(tol, ang)
    verts = np.array([p.toTuple() for p in v], float)
    return verts[np.array(f, int)]


def _look_at(eye, target, up=(0.0, 1.0, 0.0)):
    eye, target, up = map(lambda x: np.asarray(x, float), (eye, target, up))
    z = eye - target
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.stack([x, y, z], axis=0)
    return R, eye


def render_view(meshes, eye, target, size=480, fov_deg=26.0, bg=(18, 21, 24), up=(0.0, 1.0, 0.0)):
    """Software Z-buffer rasterizer with studio key, fill, and cool rim lighting.

    ``meshes`` is a list of ``(tri, rgb_0_to_1, spec_strength)``.
    """
    ss = 2
    W = H = size * ss
    R, eye_v = _look_at(eye, target, up)
    f = 0.5 * W / np.tan(np.radians(fov_deg) * 0.5)

    # Studio lights in camera space: warm raking key from thumb/left, soft fill, cool rim.
    lights = [
        (np.array([-0.68, 0.45, 0.58]), np.array([1.00, 0.97, 0.93]), 0.85),
        (np.array([0.70, 0.25, 0.66]), np.array([0.82, 0.87, 0.95]), 0.30),
        (np.array([0.10, 0.72, -0.68]), np.array([0.78, 0.88, 1.00]), 0.45),
    ]
    lights = [(d / np.linalg.norm(d), c, w) for d, c, w in lights]

    zbuf = np.full((H, W), np.inf, dtype=np.float32)
    img = np.empty((H, W, 3), dtype=np.float32)
    img[:] = np.asarray(bg, np.float32) / 255.0

    for tri, color, spec in meshes:
        # Transform to camera coordinates (camera looks down -Z).
        V = (tri - eye_v) @ R.T
        n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
        nl = np.linalg.norm(n, axis=1)
        keep = (nl > 1e-9) & (V[:, :, 2].max(1) < -1.0)
        V, n, nl = V[keep], n[keep], nl[keep]
        n /= nl[:, None]
        # Backface cull in camera space (view vector from surface to eye is -V_center).
        vc = V.mean(1)
        facing = np.einsum("ij,ij->i", n, -vc) > 0
        V, n, vc = V[facing], n[facing], vc[facing]

        # Flat per-triangle studio lighting (smooth enough at dense Bezier m=4).
        vdir = -vc / np.linalg.norm(vc, axis=1)[:, None]
        col = np.asarray(color, float)
        lit = np.full((len(V), 3), 0.14) * col
        for ldir, lcol, lw in lights:
            ndotl = np.clip(n @ ldir, 0.0, 1.0)
            lit += (lw * ndotl)[:, None] * col * lcol
            h = ldir + vdir
            h /= np.maximum(np.linalg.norm(h, axis=1)[:, None], 1e-9)
            sp = (np.clip(np.einsum("ij,ij->i", n, h), 0.0, 1.0) ** 28) * spec * lw
            lit += sp[:, None] * lcol
        # Subtle Fresnel rim for silhouette clarity on dark studio background.
        rim = (1.0 - np.clip(np.einsum("ij,ij->i", n, vdir), 0.0, 1.0)) ** 2.6
        lit += (0.18 * rim)[:, None] * np.array([0.85, 0.91, 1.0])
        lit = np.clip(lit, 0.0, 1.0) ** (1.0 / 2.2)

        # Perspective projection
        invz = -1.0 / V[:, :, 2]
        sx = W * 0.5 + f * V[:, :, 0] * invz
        sy = H * 0.5 - f * V[:, :, 1] * invz
        depth = -V[:, :, 2]

        # Bounding boxes in pixel space
        x0 = np.maximum(np.floor(sx.min(1)).astype(int), 0)
        x1 = np.minimum(np.ceil(sx.max(1)).astype(int), W - 1)
        y0 = np.maximum(np.floor(sy.min(1)).astype(int), 0)
        y1 = np.minimum(np.ceil(sy.max(1)).astype(int), H - 1)
        vis = (x1 >= x0) & (y1 >= y0)
        for idx in np.flatnonzero(vis):
            ax, bx, cx = sx[idx]
            ay, by, cy = sy[idx]
            area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
            if abs(area) < 1e-6:
                continue
            xs = np.arange(x0[idx], x1[idx] + 1, dtype=np.float32) + 0.5
            ys = np.arange(y0[idx], y1[idx] + 1, dtype=np.float32) + 0.5
            px, py = np.meshgrid(xs, ys)
            w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / area
            w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / area
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not inside.any():
                continue
            z = w0 * depth[idx, 0] + w1 * depth[idx, 1] + w2 * depth[idx, 2]
            sub_z = zbuf[y0[idx]:y1[idx] + 1, x0[idx]:x1[idx] + 1]
            closer = inside & (z < sub_z)
            if closer.any():
                sub_z[closer] = z[closer]
                img[y0[idx]:y1[idx] + 1, x0[idx]:x1[idx] + 1][closer] = lit[idx]

    out = Image.fromarray((np.clip(img, 0.0, 1.0) * 255).astype(np.uint8), "RGB")
    return out.resize((size, size), Image.Resampling.LANCZOS)


def sheet(hand, pose="open", out_path=None, size=480, with_cuff=True, with_nails=True):
    """Render a 2x2 studio review sheet: Dorsal Ortho, Dorsal 3/4, Palm, Tips Macro."""
    from handcad.organic_nails import build_nails
    from slim.profile import Part

    skin_tri, s = skin_mesh(hand, pose, m=4)
    # Fine matte white shell
    meshes = [(skin_tri, (0.90, 0.89, 0.87), 0.08)]
    nail_meta = []
    if with_nails:
        cage, C, s_fit = organic.control(hand, pose)
        for p in build_nails(hand, pose, cage, C, s_fit, Part):
            meshes.append((shape_mesh(p.shape, 0.08, 0.25), (0.96, 0.94, 0.90), 0.42))
            nail_meta.append(p.meta)
    if with_cuff:
        cuff_tri = shape_mesh(organic.cuff(hand, pose), 0.25, 0.5)
        meshes.append((cuff_tri, (0.17, 0.19, 0.21), 0.20))

    # Bounding center for framing
    pts = skin_tri.reshape(-1, 3)
    mid = 0.5 * (pts.min(0) + pts.max(0))
    views = [
        ("Straight Dorsal (Ortho-like)", (mid[0], mid[1] + 5, mid[2] + 950), (mid[0], mid[1] + 4, mid[2]), 14),
        ("Dorsal 3/4", (mid[0] - 250, mid[1] + 55, mid[2] + 430), (mid[0], mid[1] + 6, mid[2]), 27),
        ("Palm", (mid[0] + 15, mid[1] + 5, mid[2] - 500), (mid[0], mid[1] + 4, mid[2]), 26),
        ("Tips & Nails Macro", (mid[0] - 40, mid[1] + 75, mid[2] + 310), (mid[0] - 2, mid[1] + 55, mid[2]), 24),
    ]
    grid = Image.new("RGB", (size * 2, size * 2), (18, 21, 24))
    draw = ImageDraw.Draw(grid)
    for idx, (label, eye, target, fov) in enumerate(views):
        tile = render_view(meshes, eye, target, size=size, fov_deg=fov)
        ox, oy = (idx % 2) * size, (idx // 2) * size
        grid.paste(tile, (ox, oy))
        draw.text((ox + 14, oy + 12), f"{pose} - {label}", fill=(215, 220, 225))
    if out_path:
        Path(out_path).parent.mkdir(parents=True, exist_ok=True)
        grid.save(out_path)
    return grid, s, nail_meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", default="open")
    parser.add_argument("--out", required=True)
    parser.add_argument("--size", type=int, default=460)
    args = parser.parse_args()
    from slim import organic as slim_organic
    _, s, nails = sheet(slim_organic.hand(), args.pose, args.out, size=args.size)
    print(f"Saved {args.out} (shortfall={s.report['envelope_shortfall_mm']:.3f} mm, contacts={s.report['contacts']})")
    for nm in nails:
        print(f"  nail {nm['digit']:6s}: width={nm['nail_width_mm']:.2f}/{nm['dorsal_tip_width_mm']:.2f} mm "
              f"({nm['width_ratio']*100:.1f}%), len={nm['nail_length_mm']:.2f} mm (aspect={nm['aspect_ratio']:.2f})")


if __name__ == "__main__":
    main()
