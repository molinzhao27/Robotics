"""Measured watertight interference, inter-finger stack & proof renders for Slim Plate.

Run from the HAND20 directory (or a private overlay):
  python gloves/mechanical/check_slim.py --out output/slim-plate-check.json --renders output/slim-plate-renders

Exact B-reps are tessellated at 0.04 mm and intersected as watertight manifold3d
solids across:
  - same_link:   every cover part vs own link, cheek, tip, pad, screws, wiring
  - joint_sweep: every joint alone through its limits (10 deg steps)
  - named_poses: all named poses in slim.profile.POSES
Also computes exact inter-finger gaps (neutral & hero, including inside web)
and compares against 0.8 mm/side commercial coated liner stack (1.6 mm total).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import manifold3d as m3
import numpy as np

NOISE = 0.30   # mm3: nominal contact tolerance
NEAR = 0.80    # mm: report near clearances below this


def _solid(vertices: np.ndarray, faces: np.ndarray) -> m3.Manifold:
    pts = np.asarray(vertices, dtype=np.float64)
    keys, index = np.unique(np.round(pts, 5), axis=0, return_inverse=True)
    tris = index.reshape(-1)[np.asarray(faces, dtype=np.int64)]
    keep = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
    tris = tris[keep]
    out = m3.Manifold(m3.Mesh64(vert_properties=keys, tri_verts=tris.astype(np.uint64)))
    if out.status() != m3.Error.NoError or out.is_empty():
        raise ValueError(str(out.status()))
    return out


def _corners(box) -> np.ndarray:
    lo, hi = np.array(box[:3]), np.array(box[3:])
    return np.array(
        [[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2], 1.0] for i in (0, 1) for j in (0, 1) for k in (0, 1)]
    )


def _hex_to_rgb(h: str) -> np.ndarray:
    h = h.lstrip("#")
    return np.array([int(h[i : i + 2], 16) / 255.0 for i in (0, 2, 4)], dtype=np.float64)


def _render_view(
    meshes: list[tuple[str, str, np.ndarray, np.ndarray]],
    out_path: Path,
    elev: float,
    azim: float,
    title: str,
    xlim=None,
    ylim=None,
    zlim=None,
    size: int = 960,
):
    """Per-pixel z-buffer orthographic rasterizer directly from real posed meshes (no sorting glitches)."""
    from PIL import Image

    el, az = np.radians(elev), np.radians(azim)
    # Camera basis: view direction from origin toward camera
    cam = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    up_hint = np.array([0.0, 1.0, 0.0]) if abs(cam[2]) > 0.95 else np.array([0.0, 0.0, 1.0])
    right = np.cross(up_hint, cam)
    right /= np.linalg.norm(right)
    up = np.cross(cam, right)
    up /= np.linalg.norm(up)

    # Soft studio raking key light + cool rim fill in camera-anchored coordinates
    key = 0.55 * cam - 0.55 * right + 0.62 * up
    key /= np.linalg.norm(key)
    rim = 0.35 * cam + 0.72 * right + 0.60 * up
    rim /= np.linalg.norm(rim)
    half_v = key + cam
    half_v /= np.linalg.norm(half_v)

    # Collect world points for framing
    all_pts = np.vstack([v for _, _, v, t in meshes if len(t) > 0])
    if xlim and ylim and zlim:
        corners = np.array(
            [[x, y, z] for x in xlim for y in ylim for z in zlim], dtype=np.float64
        )
        u_all = corners @ right
        v_all = corners @ up
    else:
        u_all = all_pts @ right
        v_all = all_pts @ up
    umin, umax = float(u_all.min()), float(u_all.max())
    vmin, vmax = float(v_all.min()), float(v_all.max())
    uc, vc = 0.5 * (umin + umax), 0.5 * (vmin + vmax)
    span = max(umax - umin, vmax - vmin) * 0.56
    scale = (size - 1) / (2.0 * span)

    img = np.full((size, size, 3), np.array([20, 22, 24], dtype=np.uint8), dtype=np.uint8)
    zbuf = np.full((size, size), -1e30, dtype=np.float32)

    for name, color_hex, verts, tris in meshes:
        if len(tris) == 0:
            continue
        tv = verts[tris]
        v0, v1, v2 = tv[:, 0], tv[:, 1], tv[:, 2]
        normals = np.cross(v1 - v0, v2 - v0)
        nlen = np.linalg.norm(normals, axis=1, keepdims=True)
        normals = np.divide(normals, np.maximum(nlen, 1e-12))

        # Backface cull (or flip inward normals on double-sided thin parts)
        ndotc = normals @ cam
        keep = ndotc > -0.05
        if not np.any(keep):
            continue
        tv, normals = tv[keep], normals[keep]

        base = _hex_to_rgb(color_hex)
        is_nail = name.endswith("_nail")
        diff_k = np.clip(normals @ key, 0.0, 1.0)
        diff_r = np.clip(normals @ rim, 0.0, 1.0)
        spec = (np.clip(normals @ half_v, 0.0, 1.0) ** (22 if is_nail else 8)) * (0.24 if is_nail else 0.04)
        shade = 0.24 + 0.64 * diff_k + 0.16 * diff_r
        rgb_u8 = np.clip((base[None, :] * shade[:, None] + spec[:, None]) * 255.0, 0, 255).astype(np.uint8)

        # Project vertices to screen pixels (x right, y down)
        px = ((tv @ right) - (uc - span)) * scale
        py = (size - 1) - ((tv @ up) - (vc - span)) * scale
        pz = (tv @ cam).astype(np.float32)

        x0, x1, x2 = px[:, 0], px[:, 1], px[:, 2]
        y0, y1, y2 = py[:, 0], py[:, 1], py[:, 2]
        z0, z1, z2 = pz[:, 0], pz[:, 1], pz[:, 2]

        bx0 = np.maximum(0, np.floor(np.minimum(np.minimum(x0, x1), x2)).astype(np.int32))
        bx1 = np.minimum(size - 1, np.ceil(np.maximum(np.maximum(x0, x1), x2)).astype(np.int32))
        by0 = np.maximum(0, np.floor(np.minimum(np.minimum(y0, y1), y2)).astype(np.int32))
        by1 = np.minimum(size - 1, np.ceil(np.maximum(np.maximum(y0, y1), y2)).astype(np.int32))

        denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        valid = (np.abs(denom) > 1e-6) & (bx1 >= bx0) & (by1 >= by0)
        idxs = np.nonzero(valid)[0]
        for i in idxs:
            inv_d = 1.0 / denom[i]
            xs = np.arange(bx0[i], bx1[i] + 1, dtype=np.float64)
            ys = np.arange(by0[i], by1[i] + 1, dtype=np.float64)
            gx, gy = np.meshgrid(xs, ys)
            w0 = ((y1[i] - y2[i]) * (gx - x2[i]) + (x2[i] - x1[i]) * (gy - y2[i])) * inv_d
            w1 = ((y2[i] - y0[i]) * (gx - x2[i]) + (x0[i] - x2[i]) * (gy - y2[i])) * inv_d
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not np.any(inside):
                continue
            z_pix = (w0 * z0[i] + w1 * z1[i] + w2 * z2[i]).astype(np.float32)
            sub_z = zbuf[by0[i] : by1[i] + 1, bx0[i] : bx1[i] + 1]
            mask = inside & (z_pix > sub_z)
            if np.any(mask):
                sub_z[mask] = z_pix[mask]
                img[by0[i] : by1[i] + 1, bx0[i] : bx1[i] + 1][mask] = rgb_u8[i]

    out_path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img).save(out_path)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("output/slim-plate-check.json"))
    ap.add_argument("--renders", type=Path, default=None)
    ap.add_argument("--no-sweeps", action="store_true")
    args = ap.parse_args(argv)

    sys.path.insert(0, str(Path.cwd()))
    from slim import assembly, profile

    t0 = time.time()
    print("Building Slim mechanical assembly (neutral)...", flush=True)
    neutral_parts = assembly.build(variant="mechanical", pose="neutral")
    print(f"Built {len(neutral_parts)} parts in {time.time() - t0:.1f}s", flush=True)

    parts = {}
    mesh_data = {}
    bad = []
    for p in neutral_parts:
        if p.meta.get("keepout"):
            continue
        verts_raw, tris_raw = p.shape.tessellate(0.05, 0.25)
        verts = np.array([v.toTuple() for v in verts_raw], dtype=np.float64)
        tris = np.array(tris_raw, dtype=np.int64)
        mesh_data[p.name] = (p.link, p.color, p.group, verts, tris)
        try:
            body = _solid(verts, tris)
            parts[p.name] = (p, body, _corners(body.bounding_box()))
        except ValueError as exc:
            bad.append((p.name, str(exc)))

    skin = {n for n, (p, *_) in parts.items() if p.group == "mechanical"}
    links: dict[str, list[str]] = {}
    for n, (p, *_) in parts.items():
        links.setdefault(p.link, []).append(n)

    def compare(names_a, names_b, D, label, found, only_skin=True):
        placed = {}

        def at(n):
            if n not in placed:
                p, body, box_c = parts[n]
                T = D[p.link]
                pts = box_c @ T[:3].T
                placed[n] = (body.transform(T[:3]), pts.min(0), pts.max(0))
            return placed[n]

        for x in names_a:
            for y in names_b:
                if x >= y and y in names_a and x in names_b:
                    continue
                if only_skin and (x not in skin and y not in skin):
                    continue
                A, alo, ahi = at(x)
                B, blo, bhi = at(y)
                if np.any(alo - NEAR > bhi) or np.any(blo - NEAR > ahi):
                    continue
                volume = (A ^ B).volume()
                gap = 0.0 if volume > 1e-6 else A.min_gap(B, NEAR)
                if volume <= NOISE and gap >= NEAR - 1e-6:
                    continue
                key = tuple(sorted((x, y)))
                old = found.get(key)
                if old is None or volume > old["volume"] or (
                    volume <= NOISE and gap < old["gap"] and old["volume"] <= NOISE
                ):
                    found[key] = {"volume": round(volume, 2), "gap": round(gap, 3), "at": label}

    same, moving, crowd = {}, {}, {}
    neutral_D = profile.delta("neutral")
    print("Checking same-link clearances...", flush=True)
    for link, names in links.items():
        compare(names, names, neutral_D, "fixed", same)

    if not args.no_sweeps:
        print("Checking 20-joint sweeps (10 deg steps)...", flush=True)
        for j in profile.joints():
            lo, hi = j.limits
            angles = sorted({lo, *np.arange(np.ceil(lo / 10.0) * 10.0, hi, 10.0), hi})
            for angle in angles:
                compare(
                    links.get(j.parent, []),
                    links.get(j.child, []),
                    profile.delta({j.name: float(angle)}),
                    f"{j.name} {angle:g}",
                    moving,
                )

    print("Checking named poses...", flush=True)
    owner = {j.name: j.parent for j in profile.joints()}
    for pose_name in profile.POSES:
        D = profile.delta(pose_name)
        keys = list(links)
        for i, x in enumerate(keys):
            for y in keys[i + 1 :]:
                if owner.get(x) != y and owner.get(y) != x:
                    compare(links[x], links[y], D, pose_name, crowd)

    # Exact inter-finger clearance & compressed stack analysis at neutral and hero
    print("Measuring inter-finger gaps (neutral & hero, incl. inside web)...", flush=True)
    finger_pairs = [("index", "middle"), ("middle", "ring"), ("ring", "little")]
    inter_finger = {}
    for pose_name in ("neutral", "hero", "open"):
        if pose_name not in profile.POSES:
            continue
        D = profile.delta(pose_name)
        inter_finger[pose_name] = {}
        for f1, f2 in finger_pairs:
            n1_all = [n for n, (p, *_) in parts.items() if p.link.startswith(f1 + "_")]
            n2_all = [n for n, (p, *_) in parts.items() if p.link.startswith(f2 + "_")]
            n1_cov = [n for n in n1_all if n in skin]
            n2_cov = [n for n in n2_all if n in skin]

            def min_pair_gap(list_a, list_b):
                best_gap = 999.0
                best_pair = None
                for a in list_a:
                    pa, ba, ca = parts[a]
                    Ta = D[pa.link]
                    Aa = ba.transform(Ta[:3])
                    alo, ahi = (ca @ Ta[:3].T).min(0), (ca @ Ta[:3].T).max(0)
                    for b in list_b:
                        pb, bb, cb = parts[b]
                        Tb = D[pb.link]
                        blo, bhi = (cb @ Tb[:3].T).min(0), (cb @ Tb[:3].T).max(0)
                        if np.any(alo - best_gap > bhi) or np.any(blo - best_gap > ahi):
                            continue
                        Bb = bb.transform(Tb[:3])
                        vol = (Aa ^ Bb).volume()
                        g = 0.0 if vol > 1e-4 else Aa.min_gap(Bb, min(best_gap, 15.0))
                        if g < best_gap:
                            best_gap = g
                            best_pair = (a, b, round(vol, 3))
                return round(best_gap, 3), best_pair

            all_gap, all_pair = min_pair_gap(n1_all, n2_all)
            cov_gap, cov_pair = min_pair_gap(n1_cov, n2_cov)
            # Inside web = spread + mcp links (proximal inter-digital space)
            n1_web = [n for n in n1_all if parts[n][0].link in (f"{f1}_spread", f"{f1}_mcp")]
            n2_web = [n for n in n2_all if parts[n][0].link in (f"{f2}_spread", f"{f2}_mcp")]
            web_gap, web_pair = min_pair_gap(n1_web, n2_web)
            inter_finger[pose_name][f"{f1}-{f2}"] = {
                "overall_min_gap_mm": all_gap,
                "overall_pair": all_pair,
                "cover_to_cover_min_gap_mm": cov_gap,
                "cover_pair": cov_pair,
                "inside_web_min_gap_mm": web_gap,
                "web_pair": web_pair,
                "vs_commercial_0p8mm_liner_stack_1p6mm_margin_mm": round(all_gap - 1.60, 3),
            }

    def rows(found, touching):
        pick = [(k, v) for k, v in found.items() if (v["volume"] > NOISE) == touching]
        return sorted(pick, key=lambda kv: -kv[1]["volume"] if touching else kv[1]["gap"])

    report = {
        "open_meshes": bad,
        "parts": len(parts),
        "cover_parts": len(skin),
        "inter_finger_gaps": inter_finger,
    }
    for title, found in (("same_link", same), ("joint_sweep", moving), ("named_poses", crowd)):
        hits, near = rows(found, True), rows(found, False)
        report[title] = {"interference": [[*k, v] for k, v in hits], "near": [[*k, v] for k, v in near]}
        print(f"\n{title}: {len(hits)} interferences, {len(near)} pairs closer than {NEAR}", flush=True)
        for k, v in hits[:25]:
            print(f"  {v['volume']:8.2f} mm3  {k[0]:32s} {k[1]:32s} {v['at']}", flush=True)
        for k, v in near[:10]:
            print(f"  gap {v['gap']:5.3f}     {k[0]:32s} {k[1]:32s} {v['at']}", flush=True)

    print("\nInter-finger min gaps (mm):", flush=True)
    for pose_name, d in inter_finger.items():
        print(f"  [{pose_name}]", flush=True)
        for pair, info in d.items():
            print(
                f"    {pair:14s} all={info['overall_min_gap_mm']:.3f} ({info['overall_pair']}) "
                f"web={info['inside_web_min_gap_mm']:.3f} cov={info['cover_to_cover_min_gap_mm']:.3f} "
                f"vs_1.6mm_liner={info['vs_commercial_0p8mm_liner_stack_1p6mm_margin_mm']:+.3f}",
                flush=True,
            )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2))
    print(f"\nWrote {args.out}", flush=True)

    if args.renders:
        print(f"Rendering proof views to {args.renders}...", flush=True)

        def posed_meshes(pose_name: str):
            D = profile.delta(pose_name)
            out_m = []
            for name, (link, color, group, verts, tris) in mesh_data.items():
                # Skip tiny screws in visual overview to keep render crisp & fast
                if "screw" in name or "insert" in name:
                    continue
                T = D[link]
                v_pose = (verts @ T[:3, :3].T) + T[:3, 3]
                out_m.append((name, color, v_pose, tris))
            return out_m

        m_neut = posed_meshes("neutral")
        m_hero = posed_meshes("hero") if "hero" in profile.POSES else m_neut
        _render_view(m_neut, args.renders / "slim_plate_dorsal_straight.png", elev=90, azim=-90,
                     title="Slim Plate — Straight Dorsal (Neutral)")
        _render_view(m_neut, args.renders / "slim_plate_nail_macro.png", elev=72, azim=-108,
                     title="Slim Plate — Dorsal-Oblique Fingertip & Nail Macro",
                     xlim=(-68, 56), ylim=(85, 206), zlim=(-40, 35))
        _render_view(m_hero, args.renders / "slim_plate_hero_34.png", elev=16, azim=-32,
                     title="Slim Plate — 3/4 Curled Hero")
        _render_view(m_neut, args.renders / "slim_plate_side.png", elev=0, azim=0,
                     title="Slim Plate — Side Profile (Neutral)")
        print("Proof renders complete.", flush=True)


if __name__ == "__main__":
    main()
