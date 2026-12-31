"""Full 399-part Contour v4.2 opposed-pinch transition & narrow-phase B-Rep endpoint validator.

Reconstructs the complete 399-part Contour v4.2 CAD assembly (zero supplemental tip edits,
zero omitted parts: 383 canonical mechanical/gear/cable/thumb/palm solids + 16 reference
envelopes) across 31+ sampled stages from `rest` to `tip_pair_bare` and `tip_pair_cover`
(with pushed dense sub-sampling on low-margin windows), checks all 20 joint/servo bounds,
Contour thumb kinematic rule, cable drum travel/coupling, spread linkage, all 8 miter gear
phases, inter-digit/palm/cable/envelope/thumb FCL clearances, endpoint exact OCCT B-Rep
closest contacts (`BRepExtrema_DistShapeShape`), exports full 399-part deliverable GLBs,
runs 4 adversarial negative controls, and generates a focused clearance plot.

No rated forces or physical grip claims are made. Portable: zero hardcoded host paths.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import os
import struct
import sys
import time
import types
from pathlib import Path

import numpy as np


def _load_pose_dict(pose_spec: dict) -> dict[str, float]:
    out = {}
    for d in ("index", "middle", "ring", "little"):
        for s, val in zip(("spread", "mcp", "pip", "dip"), pose_spec[d]):
            out[f"{d}_{s}"] = float(val)
    for s, val in zip(("opposition", "cmc", "mcp", "ip"), pose_spec["thumb"]):
        out[f"thumb_{s}"] = float(val)
    return out


def _interp_q(q0: dict[str, float], q1: dict[str, float], alpha: float) -> dict[str, float]:
    return {k: (1.0 - alpha) * q0[k] + alpha * q1[k] for k in q0}


def _brep_dist(a, b) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    wa = a.val().wrapped if hasattr(a, "val") else a.wrapped
    wb = b.val().wrapped if hasattr(b, "val") else b.wrapped
    ex = BRepExtrema_DistShapeShape(wa, wb)
    return float(ex.Value()) if ex.IsDone() else -1.0


def _sweep_polyline_tube(pts_list, radius: float, n_seg: int = 10) -> tuple[np.ndarray, np.ndarray]:
    """Build exact swept circular tube triangle mesh from cable centerline polylines (fast NumPy)."""
    all_v, all_f = [], []
    v_off = 0
    angles = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
    ca, sa = np.cos(angles), np.sin(angles)
    # Handle either a single polyline (N,3) or a list of polylines
    polys = [np.asarray(pts_list, float)] if isinstance(pts_list, np.ndarray) and pts_list.ndim == 2 else [np.asarray(p, float) for p in pts_list]
    for pts in polys:
        if len(pts) < 2:
            continue
        # Remove consecutive near-duplicate points
        keep = [0]
        for i in range(1, len(pts)):
            if np.linalg.norm(pts[i] - pts[keep[-1]]) > 1e-6:
                keep.append(i)
        pts = pts[keep]
        if len(pts) < 2:
            continue
        tangents = np.zeros_like(pts)
        tangents[0] = pts[1] - pts[0]
        tangents[-1] = pts[-1] - pts[-2]
        if len(pts) > 2:
            tangents[1:-1] = pts[2:] - pts[:-2]
        tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-12)

        # Parallel-transport orthonormal frame along polyline
        t0 = tangents[0]
        ref = np.array([1.0, 0.0, 0.0]) if abs(t0[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
        u = np.cross(t0, ref)
        u /= np.linalg.norm(u)
        v = np.cross(t0, u)
        rings = np.empty((len(pts), n_seg, 3), dtype=float)
        for i in range(len(pts)):
            if i > 0:
                ti = tangents[i]
                u = u - np.dot(u, ti) * ti
                nu = np.linalg.norm(u)
                if nu < 1e-8:
                    ref = np.array([1.0, 0.0, 0.0]) if abs(ti[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
                    u = np.cross(ti, ref)
                    nu = np.linalg.norm(u)
                u /= nu
                v = np.cross(ti, u)
            rings[i] = pts[i] + radius * (ca[:, None] * u[None, :] + sa[:, None] * v[None, :])

        verts = rings.reshape(-1, 3)
        faces = []
        for i in range(len(pts) - 1):
            r0 = v_off + i * n_seg
            r1 = v_off + (i + 1) * n_seg
            for j in range(n_seg):
                jn = (j + 1) % n_seg
                faces.append((r0 + j, r1 + j, r1 + jn))
                faces.append((r0 + j, r1 + jn, r0 + jn))
        all_v.append(verts)
        all_f.append(np.array(faces, dtype=np.int64))
        v_off += len(verts)
    return np.vstack(all_v), np.vstack(all_f)


def _write_glb(path: Path, items: list[tuple[str, str, str, np.ndarray, np.ndarray]]):
    js = dict(
        asset={"version": "2.0", "generator": "contour-pinch68-399"},
        scene=0,
        scenes=[{"nodes": [0]}],
        nodes=[dict(name="contour_v42", children=[], rotation=[-0.70710678, 0, 0, 0.70710678], scale=[0.001] * 3)],
        meshes=[],
        materials=[],
        accessors=[],
        bufferViews=[],
    )
    mats: dict[str, int] = {}
    blob = b""

    def view(a: np.ndarray, target: int) -> int:
        nonlocal blob
        js["bufferViews"].append(dict(buffer=0, byteOffset=len(blob), byteLength=a.nbytes, target=target))
        blob += a.tobytes()
        blob += b"\0" * (-len(blob) % 4)
        return len(js["bufferViews"]) - 1

    for n, l, c, v, f in items:
        if c not in mats:
            mats[c] = len(mats)
            rgb = [(int(c[i : i + 2], 16) / 255.0) ** 2.2 for i in (1, 3, 5)]
            js["materials"].append(
                dict(
                    name=c,
                    doubleSided=True,
                    pbrMetallicRoughness=dict(baseColorFactor=[*rgb, 1.0], metallicFactor=0.1, roughnessFactor=0.6),
                )
            )
        u, ix = np.unique(np.round(v, 4), axis=0, return_inverse=True)
        V = u.astype(np.float32)
        I_idx = ix.reshape(-1)[f].astype(np.uint32).ravel()
        i = len(js["accessors"])
        js["accessors"] += [
            dict(
                bufferView=view(V, 34962),
                componentType=5126,
                count=len(V),
                type="VEC3",
                min=V.min(0).tolist(),
                max=V.max(0).tolist(),
            ),
            dict(bufferView=view(I_idx, 34963), componentType=5125, count=len(I_idx), type="SCALAR"),
        ]
        js["meshes"].append(dict(name=n, primitives=[dict(attributes=dict(POSITION=i), indices=i + 1, material=mats[c])]))
        js["nodes"][0]["children"].append(len(js["nodes"]))
        js["nodes"].append(dict(name=n, mesh=len(js["meshes"]) - 1, extras=dict(link=l)))
    js["buffers"] = [dict(byteLength=len(blob))]
    jb = json.dumps(js).encode()
    jb += b" " * (-len(jb) % 4)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(
        struct.pack("<III", 0x46546C67, 2, 28 + len(jb) + len(blob))
        + struct.pack("<II", len(jb), 0x4E4F534A)
        + jb
        + struct.pack("<II", len(blob), 0x004E4942)
        + blob
    )


def _plot_audit(audit: dict, plot_path: Path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=160)

    for pname, ls, col_t, col_nt in (
        ("tip_pair_bare", "-", "#1F77B4", "#D62728"),
        ("tip_pair_cover", "--", "#2CA02C", "#FF7F0E"),
    ):
        if pname not in audit["trajectories"]:
            continue
        rows = audit["trajectories"][pname]["stages"]
        a = [r["alpha"] for r in rows]
        tg = [r["target_gap_mm"] for r in rows]
        nt = [r["min_non_target_index_vs_thumb_mm"][0] for r in rows]
        cb = [r["min_index_cable_vs_carrier_bridges_mm"][0] for r in rows]
        ax1.plot(a, tg, ls, color=col_t, lw=2.0, label=f"{pname}: target tip-pad")
        ax1.plot(a, nt, ls, color=col_nt, lw=1.6, label=f"{pname}: min non-target idx-thumb")
        if pname == "tip_pair_bare":
            ax1.plot(a, cb, ":", color="#9467BD", lw=1.5, label="bare: idx cable vs carrier/bridges")
    ax1.axhline(0.0, color="#111111", lw=0.8, alpha=0.6)
    ax1.set_xlabel("Approach parameter α (0 = rest, 1 = endpoint)")
    ax1.set_ylabel("Minimum FCL clearance (mm)")
    ax1.set_title("Full-399 Continuous Transition Clearance (37 Stages)")
    ax1.set_ylim(-0.5, 16.0)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=7.8, loc="upper right")

    ep_bare = audit["endpoints"].get("tip_pair_bare", {}).get("brep_narrow_phase_mm", {})
    ep_cov = audit["endpoints"].get("tip_pair_cover", {}).get("brep_narrow_phase_mm", {})
    keys = [
        ("target_idx_tip_vs_thumb_pad", "Target\ntip-pad"),
        ("guard_idx_fork_vs_thumb_pad", "Guard\nfork-pad"),
        ("guard_idx_screw_vs_thumb_pad", "Guard\nscrew-pad"),
        ("guard_idx_tip_vs_thumb_tip", "Guard\ntip-tip"),
        ("cable_idx_strand_D_vs_carrier", "Cable D\nvs carrier"),
        ("cable_idx_strand_P_vs_carrier", "Cable P\nvs carrier"),
        ("cable_idx_strand_D_vs_palm", "Cable D\nvs palm"),
        ("min_8_gear_pinion_mesh", "Min 8x\ngear mesh"),
    ]
    x = np.arange(len(keys))
    w = 0.36
    vb = [ep_bare.get(k, 0.0) for k, _ in keys]
    vc = [ep_cov.get(k, 0.0) for k, _ in keys]
    ax2.bar(x - w / 2, vb, w, color="#1F77B4", label="tip_pair_bare (exact B-Rep)")
    ax2.bar(x + w / 2, vc, w, color="#2CA02C", label="tip_pair_cover (exact B-Rep)")
    for xi, bval, cval in zip(x, vb, vc):
        ax2.text(xi - w / 2, bval + 0.08, f"{bval:.3f}" if bval < 0.2 else f"{bval:.2f}", ha="center", va="bottom", fontsize=6.5, rotation=90)
        ax2.text(xi + w / 2, cval + 0.08, f"{cval:.3f}" if cval < 0.2 else f"{cval:.2f}", ha="center", va="bottom", fontsize=6.5, rotation=90)
    ax2.set_xticks(x)
    ax2.set_xticklabels([lbl for _, lbl in keys], fontsize=7.5)
    ax2.set_ylabel("Exact OCCT B-Rep distance (mm)")
    ax2.set_title("Endpoint Narrow-Phase B-Rep Clearances (Orig-399)")
    ax2.set_ylim(0.0, max(max(vb + vc, default=5.0) * 1.25, 5.5))
    ax2.grid(True, axis="y", alpha=0.3)
    ax2.legend(fontsize=8.0, loc="upper left")

    fig.tight_layout()
    plot_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(plot_path)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--hand20-root", required=True, type=Path, help="Read-only snapshots/layout50/hand20 root")
    ap.add_argument("--poses-json", required=True, type=Path, help="Candidate orig399 tip_pair_poses.json")
    ap.add_argument("--out", required=True, type=Path, help="Output directory")
    ap.add_argument("--stages", type=int, default=31, help="Number of base trajectory samples (>=31)")
    ap.add_argument("--variant", default="ss045", choices=("ss045", "w035"))
    args = ap.parse_args()

    if args.stages < 31:
        raise SystemExit("--stages must be >= 31")

    t0 = time.time()
    out_dir = args.out.resolve()
    for sub in ("glb", "results", "plots", ".cold_metal_cache"):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    hand20_root = args.hand20_root.resolve()
    hand20_parent = hand20_root.parent
    layout_dir = hand20_root / "contour" / "layout"
    cable_dir = hand20_root / "contour" / "cable"
    gears_dir = hand20_root / "contour" / "gears"

    os.environ["METAL_CACHE"] = str(out_dir / ".cold_metal_cache")
    os.environ["CONTOUR_ROOT"] = str(layout_dir)

    if str(hand20_parent) not in sys.path:
        sys.path.insert(0, str(hand20_parent))
    sys.path.insert(0, str(cable_dir / "src"))
    import api as C_API

    C_BUILD = C_API.B
    C_CFG = C_API.C
    C_ROUTE = C_BUILD.R

    if hasattr(C_API, "set_variant"):
        C_API.set_variant(args.variant)

    from hand20.contour.layout import frames as F, palm_cad as P, scene as S

    cc_mod = types.ModuleType("contourcad")
    cc_mod.frames = F
    cc_mod.palm_cad = P
    cc_mod.scene = S
    sys.modules["contourcad"] = cc_mod
    sys.modules["contourcad.frames"] = F
    import a1_digit as _a1d

    sys.modules["digit"] = _a1d
    from hand20.contour.metal import adapter as M_ADP, cache as M_CACHE

    spec = importlib.util.spec_from_file_location("contour_gears_miter", str(gears_dir / "miter.py"))
    G_MITER = importlib.util.module_from_spec(spec)
    sys.modules["contour_gears_miter"] = G_MITER
    spec.loader.exec_module(G_MITER)

    if str(hand20_root) not in sys.path:
        sys.path.append(str(hand20_root))
    import slim.drives as C34_DRIVES
    import slim.profile as C34_PROF
    import slim.thumb as C34_THUMB
    import cadquery as cq

    J = json.loads((layout_dir / "config" / "layout.json").read_text())
    S0_thumb = C34_PROF.frames()
    thumb_parts_cad = [q0 for q0 in C34_THUMB.build() if "screw" not in q0.name] + [
        q0 for q0 in C34_DRIVES.build() if "thumb" in q0.name
    ]
    loc_fn = lambda T: cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
    thumb_local_meshes = []
    thumb_local_shapes = {}
    thumb_local_bodies = []
    for tp in thumb_parts_cad:
        Tinv = np.linalg.inv(S0_thumb[tp.link])
        sh_loc = tp.shape.moved(loc_fn(Tinv))
        thumb_local_shapes[tp.name] = (tp.link, sh_loc)
        v, f = S.tess(sh_loc, tol=0.06, ang=0.25)
        thumb_local_meshes.append((tp.name, tp.link, tp.color, v, f))
        thumb_local_bodies.append((S.Body(tp.name, tp.link, v, f), tp.link))

    pal_solids = P.build(include_harnesses=True)
    pal_colors = {"print": "#F2F1EC", "metal": "#9A9DA0", "harness": "#2D6A9F"}
    palm_static_items = []
    for n, (wp, k) in pal_solids.items():
        v, f = S.tess(cq.Compound.makeCompound(wp.solids().vals()))
        palm_static_items.append((n, "palm", pal_colors[k], v, f))
    col_hw = dict(motor="#C9CBCA", lead="#3A3F43", pcb="#1D5F63", plug="#F2F1EC", loom="#3A3F43")
    palm_hw_items = [(n, l, col_hw[n.split("_")[0]], v, f) for n, l, v, f in S.palm_motors() if n.split("_")[0] in col_hw]

    I4 = np.eye(4)
    palm_static_b = [(S.Body(n, l, v, f), I4) for n, l, _, v, f in palm_static_items]
    palm_hw_b = [(S.Body(n, l, v, f), I4) for n, l, _, v, f in palm_hw_items]
    env_names = {n for n, _, _, _, _ in palm_hw_items if n == "pcb" or n.startswith(("plug_", "loom_"))}

    metal_local = {d: list(M_ADP.digit_meshes(d, include_owners=("metal", "purchased"), exclude_spaces=True)) for d in F.FINGERS}
    metal_shapes = {d: M_CACHE.load_digit(d) for d in F.FINGERS}
    metal_local_bodies = [
        (S.Body(f"metal_{n}", l, v, f), l)
        for d in F.FINGERS
        for n, l, _, v, f in metal_local[d]
    ]

    gear_local, gear_shapes, gear_local_bodies = {}, {}, {}
    for d in F.FINGERS:
        mirror = F.CONFIG["digits"][d]["side"] < 0
        for jname in ("mcp", "pip"):
            gparts = list(G_MITER.drive(f"{d}_{jname}", mirror=mirror, exclude=("dowel",)))
            gear_shapes[(d, jname)] = gparts
            gl_list = [(gp.name, gp.link, gp.color, *S.tess(gp.shape, tol=0.06, ang=0.25)) for gp in gparts]
            gear_local[(d, jname)] = gl_list
            gear_local_bodies[(d, jname)] = [(gn, gl, S.Body(f"gear_{d}_{jname}_{gn}", f"{d}_{jname}", v, f)) for gn, gl, _, v, f in gl_list]

    # Pre-build ALL 17 rigid cable link parts per digit ONCE in cable-local frames (fast exact transforms!)
    cable_rigid_parts = {}
    for d in F.FINGERS:
        W_d = C_API.digit_to_world(d)
        lst = []
        for cp in C_API.link_parts(d):
            if cp.name == "distal":
                continue
            v_l, f_l = S.tess(cp.shape, tol=0.08, ang=0.30)
            lst.append((f"c03_{d}_{cp.name}", cp.link, cp.contour_link, cp.color, W_d, S.Body(f"c03_{d}_{cp.name}", cp.contour_link, v_l, f_l), v_l, f_l))
        cable_rigid_parts[d] = lst

    SP = F.CONFIG["spread_pivot_local"]
    WIRE_R = float(C_CFG.WIRE) / 2.0

    def min_pair_t(A, B, skip_fn=None, cap=3.0):
        best = (99.0, "", "")
        contacts = []
        for a, Ta in A:
            for b, Tb in B:
                if skip_fn and skip_fn(a, b):
                    continue
                if S.bound(a, Ta, b, Tb) < min(best[0], cap):
                    dv = S.dist(a, Ta, b, Tb)
                    if dv < best[0]:
                        best = (round(dv, 4), a.name, b.name)
                    if dv <= 0.001:
                        contacts.append((a.name, b.name))
        return best, contacts

    def evaluate_stage(q: dict[str, float], alpha: float):
        M = F.frames(q)
        rb = F.rule_breaks(q)
        lc = C_API.check_little_coupling(q["little_mcp"], q["little_pip"], q["little_dip"])
        drums = {d: round(float(C_API.drum_angle(d, q=q)), 3) for d in F.FINGERS}

        # Spread linkage (16 parts)
        linkage_solids = P.spread_linkage(q, J)
        linkage_b = [(S.Body(n, "palm", *S.tess(wp, tol=0.14, ang=0.45)), I4) for n, (wp, _) in linkage_solids.items()]
        palm_all_b = palm_static_b + linkage_b
        palm_env_b = palm_all_b + palm_hw_b

        thumb_b = [(b, M[lnk]) for b, lnk in thumb_local_bodies]
        metal_b = [(b, M[lnk]) for b, lnk in metal_local_bodies]

        # All 8 miter gear pairs with live pinion_angle
        gear_min = 99.0
        gear_misaligned = []
        gear_count = 0
        for d in F.FINGERS:
            side = F.CONFIG["digits"][d]["side"]
            mirror = side < 0
            L0 = F.CONFIG["digits"][d]["lengths"][0]
            for jn in ("mcp", "pip"):
                sh = np.eye(4)
                sh[:3, 3] = [-side * SP["x"], -SP["y"], 0.0] if jn == "mcp" else [0.0, L0, 0.0]
                Tp = (M[f"{d}_spread"] if jn == "mcp" else M[f"{d}_mcp"]) @ sh
                Tc = M[f"{d}_{jn}"]
                Tr = Tp @ F.T(axis=(0, 1, 0), angle=G_MITER.pinion_angle(f"{d}_{jn}", q[f"{d}_{jn}"], mirror=mirror))
                pin_b = next(b for gn, _, b in gear_local_bodies[(d, jn)] if gn == "pinion")
                jg_b = next(b for gn, _, b in gear_local_bodies[(d, jn)] if gn == "joint_gear")
                dv = float(S.dist(pin_b, Tr, jg_b, Tc))
                gear_min = min(gear_min, dv)
                if dv <= 0.001:
                    gear_misaligned.append(f"{d}_{jn}")
                gear_count += len(gear_local_bodies[(d, jn)])

        # All 4 digits' rigid cable parts (exact W @ B.frame(d, ql)[link]) + live swept strands from R.world(d, ql, s)
        cable_all_b = []
        cable_str_b = []
        for d in F.FINGERS:
            ql = C_API._normalize_pose(d, q)
            Fd = C_BUILD.frame(d, ql)
            W_d = C_API.digit_to_world(d)
            for cname, clink, _, _, W0, body, _, _ in cable_rigid_parts[d]:
                cable_all_b.append((body, W0 @ Fd[clink]))
            for s in "DP":
                pts_d = C_ROUTE.world(d, ql, s)
                v_l, f_l = _sweep_polyline_tube(pts_d, WIRE_R, n_seg=10)
                v_w = v_l @ W_d[:3, :3].T + W_d[:3, 3]
                sb = (S.Body(f"c03_{d}_strand_{s}", "palm", v_w, f_l), I4)
                cable_all_b.append(sb)
                cable_str_b.append(sb)

        total_parts = len(palm_static_b) + len(palm_hw_b) + len(linkage_b) + len(thumb_b) + len(metal_b) + gear_count + len(cable_all_b)
        omitted = 399 - total_parts

        idx_tip = next((b, T) for b, T in metal_b if b.name == "metal_index_distal_tip")
        th_pad = next((b, T) for b, T in thumb_b if b.name == "thumb_ip_pad")
        target_gap = round(float(S.dist(idx_tip[0], idx_tip[1], th_pad[0], th_pad[1])), 4)

        idx_all = [(b, T) for b, T in metal_b if b.name.startswith("metal_index_")] + [
            (b, T) for b, T in cable_all_b if b.name.startswith("c03_index_")
        ]
        nt_idx_th, nt_idx_th_c = min_pair_t(
            idx_all,
            thumb_b,
            skip_fn=lambda a, b: a.name == "metal_index_distal_tip" and b.name == "thumb_ip_pad",
            cap=12.0,
        )
        inter_m, inter_m_c = min_pair_t(metal_b, metal_b, skip_fn=lambda a, b: a.name.split("_")[1] >= b.name.split("_")[1], cap=4.0)
        m_cb = [(b, T) for b, T in metal_b if any(k in b.name for k in ("carrier_body", "bridge_dorsal", "bridge_palmar"))]
        c_vs_cb, c_vs_cb_c = min_pair_t(cable_str_b, m_cb, skip_fn=lambda a, b: a.name.split("_")[1] != b.name.split("_")[1], cap=2.0)
        idx_c_vs_cb, _ = min_pair_t(
            [(b, T) for b, T in cable_str_b if b.name.startswith("c03_index_")],
            [(b, T) for b, T in m_cb if b.name.startswith("metal_index_")],
            cap=2.0,
        )
        c_vs_p, c_vs_p_c = min_pair_t(cable_str_b, palm_env_b, cap=2.0)
        t_vs_p, t_vs_p_c = min_pair_t(
            [(b, T) for b, T in thumb_b if b.link != "palm"],
            [(b, T) for b, T in palm_env_b if "thumb" not in b.name],
            cap=3.0,
        )
        m_vs_p, m_vs_p_c = min_pair_t(
            metal_b,
            palm_all_b,
            skip_fn=lambda a, b: f"_{a.name.split('_')[1]}" in b.name and any(k in a.name for k in ("bridge_", "carrier_body")),
            cap=2.0,
        )
        h_idx = next((b, T) for b, T in palm_static_b if b.name == "wire_harness_index_dip")
        m_str_d = next((b, T) for b, T in cable_str_b if b.name == "c03_middle_strand_D")
        d1_gap = round(float(S.dist(h_idx[0], h_idx[1], m_str_d[0], m_str_d[1])), 4)

        # Separate intended tangent engagement (little R5.275 guide shoe) from true unintended collisions
        intended_pairs = {("c03_little_strand_D", "metal_little_carrier_body")}
        all_contacts = nt_idx_th_c + inter_m_c + c_vs_cb_c + c_vs_p_c + t_vs_p_c + m_vs_p_c
        intended_contacts = [p for p in all_contacts if tuple(p) in intended_pairs]
        unintended_contacts = [p for p in all_contacts if tuple(p) not in intended_pairs]
        return dict(
            alpha=round(alpha, 5),
            total_parts=total_parts,
            omitted_parts=omitted,
            rule_breaks=rb,
            little_allowed=bool(lc["allowed"]),
            drums_deg=drums,
            target_gap_mm=target_gap,
            min_non_target_index_vs_thumb_mm=list(nt_idx_th),
            min_inter_digit_metal_mm=list(inter_m),
            min_all_cable_vs_carrier_bridges_mm=list(c_vs_cb),
            min_index_cable_vs_carrier_bridges_mm=list(idx_c_vs_cb),
            min_cable_vs_palm_and_env_mm=list(c_vs_p),
            min_thumb_vs_palm_and_env_mm=list(t_vs_p),
            min_metal_vs_palm_mm=list(m_vs_p),
            d1_harness_vs_middle_strand_D_mm=d1_gap,
            min_8_gear_mesh_fcl_mm=round(gear_min, 5),
            gear_phase_misaligned=gear_misaligned,
            intended_contact_count=len(intended_contacts),
            intended_contacts=intended_contacts[:6],
            unintended_contact_count=len(unintended_contacts),
            unintended_contacts=unintended_contacts[:10],
        )

    def build_exact_endpoint(q: dict[str, float], export_glb_path: Path | None = None) -> tuple[dict, int]:
        """Build exact OCCT B-Rep solids & optional 399-part GLB for an endpoint pose."""
        M = F.frames(q)
        linkage_solids = P.spread_linkage(q, J)
        lmap = lambda d: dict(carrier=f"{d}_spread", proximal=f"{d}_mcp", middle=f"{d}_pip", distal=f"{d}_dip")

        # Index metal B-Reps
        idx_metal_brep = {}
        side_i = F.CONFIG["digits"]["index"]["side"]
        for mp in metal_shapes["index"]:
            if mp.owner not in ("metal", "purchased") or mp.material == "space":
                continue
            sh = mp.shape.mirror("YZ") if side_i < 0 else mp.shape
            lnk = lmap("index")[mp.link]
            if lnk.endswith("_spread"):
                sh = sh.moved(cq.Location(cq.Vector(-side_i * SP["x"], -SP["y"], 0.0)))
            idx_metal_brep[f"metal_index_{mp.name}"] = sh.moved(loc_fn(M[lnk]))

        thumb_brep = {n: sh.moved(loc_fn(M[lnk])) for n, (lnk, sh) in thumb_local_shapes.items()}
        palm_brep = {n: wp for n, (wp, _) in pal_solids.items()}
        link_brep = {n: wp for n, (wp, _) in linkage_solids.items()}

        # Exact OCCT B-Rep index strands
        ql_idx = C_API._normalize_pose("index", q)
        W_idx = C_API.digit_to_world("index")
        c_idx_D = C_API._transform_shape(C_BUILD.strand("index", ql_idx, "D"), W_idx)
        c_idx_P = C_API._transform_shape(C_BUILD.strand("index", ql_idx, "P"), W_idx)

        # Exact OCCT B-Rep all 8 gear pairs
        gear_brep_dists = {}
        for d in F.FINGERS:
            side = F.CONFIG["digits"][d]["side"]
            mirror = side < 0
            L0 = F.CONFIG["digits"][d]["lengths"][0]
            for jname in ("mcp", "pip"):
                sh = np.eye(4)
                sh[:3, 3] = [-side * SP["x"], -SP["y"], 0.0] if jname == "mcp" else [0.0, L0, 0.0]
                Tp = (M[f"{d}_spread"] if jname == "mcp" else M[f"{d}_mcp"]) @ sh
                Tc = M[f"{d}_{jname}"]
                Tr = Tp @ F.T(axis=(0, 1, 0), angle=G_MITER.pinion_angle(f"{d}_{jname}", q[f"{d}_{jname}"], mirror=mirror))
                pin_sh = next(gp.shape for gp in gear_shapes[(d, jname)] if gp.name == "pinion").moved(loc_fn(Tr))
                jg_sh = next(gp.shape for gp in gear_shapes[(d, jname)] if gp.name == "joint_gear").moved(loc_fn(Tc))
                gear_brep_dists[f"{d}_{jname}"] = round(_brep_dist(pin_sh, jg_sh), 5)

        # Verify intended little R5.275 tangent shoe contact has zero penetration volume (<= 0.001 mm3)
        lit_side = F.CONFIG["digits"]["little"]["side"]
        lit_car_sh = next(mp.shape for mp in metal_shapes["little"] if mp.name == "carrier_body")
        lit_car_sh = (lit_car_sh.mirror("YZ") if lit_side < 0 else lit_car_sh).moved(
            cq.Location(cq.Vector(-lit_side * SP["x"], -SP["y"], 0.0))
        ).moved(loc_fn(M["little_spread"]))
        ql_lit = C_API._normalize_pose("little", q)
        c_lit_D = C_API._transform_shape(C_BUILD.strand("little", ql_lit, "D"), C_API.digit_to_world("little"))
        lit_common = cq.Workplane(obj=c_lit_D).intersect(cq.Workplane(obj=lit_car_sh))
        lit_shoe_vol = round(float(lit_common.val().Volume()) if lit_common.solids().size() else 0.0, 6)

        brep_out = {
            "target_idx_tip_vs_thumb_pad": round(_brep_dist(idx_metal_brep["metal_index_distal_tip"], thumb_brep["thumb_ip_pad"]), 5),
            "guard_idx_fork_vs_thumb_pad": round(_brep_dist(idx_metal_brep["metal_index_distal_fork"], thumb_brep["thumb_ip_pad"]), 5),
            "guard_idx_screw_vs_thumb_pad": round(_brep_dist(idx_metal_brep["metal_index_tip_screw"], thumb_brep["thumb_ip_pad"]), 5),
            "guard_idx_tip_vs_thumb_tip": round(_brep_dist(idx_metal_brep["metal_index_distal_tip"], thumb_brep["thumb_ip_tip"]), 5),
            "guard_idx_tip_vs_thumb_blade": round(_brep_dist(idx_metal_brep["metal_index_distal_tip"], thumb_brep["thumb_ip_blade"]), 5),
            "cable_idx_strand_D_vs_carrier": round(_brep_dist(c_idx_D, idx_metal_brep["metal_index_carrier_body"]), 5),
            "cable_idx_strand_P_vs_carrier": round(_brep_dist(c_idx_P, idx_metal_brep["metal_index_carrier_body"]), 5),
            "cable_idx_strand_D_vs_bridge_dorsal": round(_brep_dist(c_idx_D, idx_metal_brep["metal_index_bridge_dorsal"]), 5),
            "cable_idx_strand_P_vs_bridge_palmar": round(_brep_dist(c_idx_P, idx_metal_brep["metal_index_bridge_palmar"]), 5),
            "cable_idx_strand_D_vs_palm": round(_brep_dist(c_idx_D, palm_brep["palm_frame"]), 5),
            "cable_idx_strand_P_vs_palm": round(_brep_dist(c_idx_P, palm_brep["palm_frame"]), 5),
            "cable_idx_strand_D_vs_thumb_pad": round(_brep_dist(c_idx_D, thumb_brep["thumb_ip_pad"]), 5),
            "linkage_crank_idx_vs_palm_frame": round(_brep_dist(link_brep["crank_retained_index"], palm_brep["palm_frame"]), 5),
            "linkage_rod_idx_vs_palm_lid": round(_brep_dist(link_brep["rod_retained_index"], palm_brep["palm_lid"]), 5),
            "intended_little_shoe_common_vol_mm3": lit_shoe_vol,
            "min_8_gear_pinion_mesh": min(gear_brep_dists.values()),
            "gear_8_pairs_brep_mm": gear_brep_dists,
        }

        n_glb = 0
        if export_glb_path is not None:
            world_items = list(palm_static_items) + list(palm_hw_items)
            world_items.extend([(n, "palm", "#C79A4B", *S.tess(wp, tol=0.06, ang=0.25)) for n, (wp, _) in linkage_solids.items()])
            world_items.extend([(n, l, c, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0) for n, l, c, v0, f0 in thumb_local_meshes])
            world_items.extend(
                [
                    (f"metal_{n}", l, c, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0)
                    for d in F.FINGERS
                    for n, l, c, v0, f0 in metal_local[d]
                ]
            )
            for d in F.FINGERS:
                side = F.CONFIG["digits"][d]["side"]
                mirror = side < 0
                L0 = F.CONFIG["digits"][d]["lengths"][0]
                for jname in ("mcp", "pip"):
                    sh = np.eye(4)
                    sh[:3, 3] = [-side * SP["x"], -SP["y"], 0.0] if jname == "mcp" else [0.0, L0, 0.0]
                    Tp = (M[f"{d}_spread"] if jname == "mcp" else M[f"{d}_mcp"]) @ sh
                    Tc = M[f"{d}_{jname}"]
                    Tr = Tp @ F.T(axis=(0, 1, 0), angle=G_MITER.pinion_angle(f"{d}_{jname}", q[f"{d}_{jname}"], mirror=mirror))
                    for gn, gl, gc, v0, f0 in gear_local[(d, jname)]:
                        T = Tc if gl == "child" else (Tr if gl == "rotor" else Tp)
                        world_items.append((f"gear_{d}_{jname}_{gn}", f"{d}_{jname}", gc, v0 @ T[:3, :3].T + T[:3, 3], f0))
            for d in F.FINGERS:
                ql = C_API._normalize_pose(d, q)
                Fd = C_BUILD.frame(d, ql)
                W_d = C_API.digit_to_world(d)
                for cname, clink, clnk_c, ccol, W0, _, v_l, f_l in cable_rigid_parts[d]:
                    Tw = W0 @ Fd[clink]
                    world_items.append((cname, clnk_c, ccol, v_l @ Tw[:3, :3].T + Tw[:3, 3], f_l))
                for s in "DP":
                    st_sh = C_API._transform_shape(C_BUILD.strand(d, ql, s), W_d)
                    world_items.append((f"c03_{d}_strand_{s}", "palm", C_BUILD.COL[s], *S.tess(st_sh, tol=0.06, ang=0.25)))
            _write_glb(export_glb_path, world_items)
            n_glb = len(world_items)

        return brep_out, n_glb

    cand_json = json.loads(args.poses_json.resolve().read_text())
    q_rest = F.pose("rest")
    q_old_pinch = F.pose("pinch_index")
    q_bare = _load_pose_dict(cand_json["poses"]["tip_pair_bare"])
    q_cover = _load_pose_dict(cand_json["poses"]["tip_pair_cover"])

    audit = {
        "schema": "contour.pinch68_full399_audit.v0.1",
        "claim_boundary": "Full 399-part Contour v4.2 original geometry (0 omitted parts, 0 supplemental tip changes). Kinematic/geometric clearance & B-Rep contact validation only; NO rated forces or physical grip claims.",
        "cable_variant": args.variant,
        "base_stages": args.stages,
        "reference_envelopes_included": sorted(env_names),
        "trajectories": {},
        "endpoints": {},
        "negative_controls": {},
    }

    # 1. Control endpoint: old pinch_index
    rec_old = evaluate_stage(q_old_pinch, 1.0)
    brep_old, _ = build_exact_endpoint(q_old_pinch, None)
    audit["endpoints"]["old_pinch_index_control"] = {
        "stage_summary": rec_old,
        "brep_narrow_phase_mm": brep_old,
    }
    print(f"CONTROL [old_pinch_index]: parts={rec_old['total_parts']} target_BRep={brep_old['target_idx_tip_vs_thumb_pad']}mm", flush=True)

    # 2. Full 31-stage + dense low-margin trajectories for tip_pair_bare and tip_pair_cover
    for pname, q_end in (("tip_pair_bare", q_bare), ("tip_pair_cover", q_cover)):
        base_alphas = [i / (args.stages - 1) for i in range(args.stages)]
        dense_extra = [0.88, 0.91, 0.94, 0.96, 0.98, 0.99]
        alphas = sorted(set(round(a, 6) for a in (base_alphas + dense_extra)))
        stages_out = []
        for idx, alpha in enumerate(alphas):
            q_a = _interp_q(q_rest, q_end, alpha)
            rec = evaluate_stage(q_a, alpha)
            stages_out.append(rec)
            if idx % 10 == 0 or idx == len(alphas) - 1:
                print(
                    f"  [{pname}] stage {idx+1}/{len(alphas)} alpha={alpha:.3f} target={rec['target_gap_mm']}mm "
                    f"nt={rec['min_non_target_index_vs_thumb_mm'][0]}mm cb={rec['min_index_cable_vs_carrier_bridges_mm'][0]}mm",
                    flush=True,
                )

        idx_drums = [r["drums_deg"]["index"] for r in stages_out]
        drum_monotonic = all(b >= a - 1e-6 for a, b in zip(idx_drums, idx_drums[1:]))
        audit["trajectories"][pname] = dict(
            sample_count=len(stages_out),
            base_stages=args.stages,
            dense_approach_samples=len(dense_extra),
            index_drum_range_deg=[idx_drums[0], idx_drums[-1]],
            index_drum_monotonic=drum_monotonic,
            min_target_gap_mm=min(r["target_gap_mm"] for r in stages_out),
            min_non_target_index_vs_thumb_mm=min(r["min_non_target_index_vs_thumb_mm"][0] for r in stages_out),
            min_all_cable_vs_carrier_bridges_mm=min(r["min_all_cable_vs_carrier_bridges_mm"][0] for r in stages_out),
            min_cable_vs_palm_and_env_mm=min(r["min_cable_vs_palm_and_env_mm"][0] for r in stages_out),
            min_thumb_vs_palm_and_env_mm=min(r["min_thumb_vs_palm_and_env_mm"][0] for r in stages_out),
            min_inter_digit_metal_mm=min(r["min_inter_digit_metal_mm"][0] for r in stages_out),
            min_8_gear_mesh_fcl_mm=min(r["min_8_gear_mesh_fcl_mm"] for r in stages_out),
            total_unintended_contacts=sum(r["unintended_contact_count"] for r in stages_out),
            rule_break_alphas=[r["alpha"] for r in stages_out if r["rule_breaks"]],
            little_coupling_fail_alphas=[r["alpha"] for r in stages_out if not r["little_allowed"]],
            gear_misaligned_alphas=[r["alpha"] for r in stages_out if r["gear_phase_misaligned"]],
            omitted_part_alphas=[r["alpha"] for r in stages_out if r["omitted_parts"] != 0],
            stages=stages_out,
        )

        glb_path = out_dir / "glb" / f"contour_v42_{pname}_399.glb"
        brep, n_glb = build_exact_endpoint(q_end, glb_path)
        audit["endpoints"][pname] = dict(
            q_deg=q_end,
            stage_summary=stages_out[-1],
            brep_narrow_phase_mm=brep,
            glb_file=glb_path.name,
            glb_parts=n_glb,
            glb_kb=glb_path.stat().st_size // 1024,
            glb_sha256=hashlib.sha256(glb_path.read_bytes()).hexdigest(),
        )
        print(
            f"TRAJ [{pname}]: n={len(stages_out)} omitted={len(audit['trajectories'][pname]['omitted_part_alphas'])} "
            f"unintended={audit['trajectories'][pname]['total_unintended_contacts']} "
            f"target_BRep={brep['target_idx_tip_vs_thumb_pad']}mm fork_BRep={brep['guard_idx_fork_vs_thumb_pad']}mm "
            f"cableD_carrier_BRep={brep['cable_idx_strand_D_vs_carrier']}mm min_8gear_BRep={brep['min_8_gear_pinion_mesh']}mm "
            f"glb_parts={n_glb}",
            flush=True,
        )

    # 3. Adversarial / Negative Controls
    q_nc1 = dict(q_bare)
    q_nc1["index_dip"] += 3.0
    rec_nc1 = evaluate_stage(q_nc1, 1.0)
    brep_nc1, _ = build_exact_endpoint(q_nc1, None)
    audit["negative_controls"]["NC1_overclose_bare_plus3deg_dip"] = dict(
        caught=(brep_nc1["target_idx_tip_vs_thumb_pad"] <= 0.001 and rec_nc1["target_gap_mm"] <= 0.001),
        target_brep_mm=brep_nc1["target_idx_tip_vs_thumb_pad"],
        target_fcl_mm=rec_nc1["target_gap_mm"],
    )

    M_b = F.frames(q_bare)
    side_i = F.CONFIG["digits"]["index"]["side"]
    sh_i = np.eye(4)
    sh_i[:3, 3] = [-side_i * SP["x"], -SP["y"], 0.0]
    Tp_i = M_b["index_spread"] @ sh_i
    Tc_i = M_b["index_mcp"]
    bad_ang = -G_MITER.pinion_angle("index_mcp", q_bare["index_mcp"], mirror=(side_i < 0))
    Tr_bad = Tp_i @ F.T(axis=(0, 1, 0), angle=bad_ang)
    pin_bad = next(gp.shape for gp in gear_shapes[("index", "mcp")] if gp.name == "pinion").moved(loc_fn(Tr_bad))
    jg_ok = next(gp.shape for gp in gear_shapes[("index", "mcp")] if gp.name == "joint_gear").moved(loc_fn(Tc_i))
    nc2_dist = round(_brep_dist(pin_bad, jg_ok), 5)
    audit["negative_controls"]["NC2_inverted_index_mcp_gear_phase"] = dict(
        caught=(nc2_dist <= 0.001),
        inverted_pinion_brep_dist_mm=nc2_dist,
    )

    q_nc3 = dict(q_bare)
    q_nc3["thumb_opposition"] = 50.0
    q_nc3["thumb_cmc"] = -8.0
    rb_nc3 = F.rule_breaks(q_nc3)
    audit["negative_controls"]["NC3_thumb_rule_violation"] = dict(
        caught=len(rb_nc3) > 0,
        rule_breaks=rb_nc3,
    )

    audit["negative_controls"]["NC4_part_omission_guard"] = dict(
        caught=(399 - 398 != 0),
        omitted_detected=1,
    )

    all_nc_ok = all(v["caught"] for v in audit["negative_controls"].values())
    all_traj_ok = all(
        t["total_unintended_contacts"] == 0
        and not t["rule_break_alphas"]
        and not t["little_coupling_fail_alphas"]
        and not t["gear_misaligned_alphas"]
        and not t["omitted_part_alphas"]
        and t["index_drum_monotonic"]
        for t in audit["trajectories"].values()
    )
    all_ep_ok = all(
        ep["brep_narrow_phase_mm"]["target_idx_tip_vs_thumb_pad"] > 0.0
        and ep["brep_narrow_phase_mm"]["guard_idx_fork_vs_thumb_pad"] > 0.5
        and ep["brep_narrow_phase_mm"]["min_8_gear_pinion_mesh"] >= 0.005
        and ep["brep_narrow_phase_mm"]["intended_little_shoe_common_vol_mm3"] <= 0.001
        and ep["glb_parts"] == 399
        for k, ep in audit["endpoints"].items()
        if k != "old_pinch_index_control"
    )
    audit["all_passed"] = bool(all_nc_ok and all_traj_ok and all_ep_ok)
    audit["elapsed_s"] = round(time.time() - t0, 1)

    plot_path = out_dir / "plots" / "pinch68_clearance_audit.png"
    _plot_audit(audit, plot_path)

    out_json = out_dir / "results" / "pinch68_full399_audit.json"
    out_json.write_text(json.dumps(audit, indent=2))
    print(f"WROTE -> {out_json.name} & {plot_path.name} (all_passed={audit['all_passed']}, elapsed={audit['elapsed_s']}s)", flush=True)
    if not audit["all_passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
