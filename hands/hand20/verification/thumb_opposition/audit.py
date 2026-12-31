"""Reusable verification suite for HAND20 Slim thumb_opposition routing (oppfit165).

Read-only against base158 / rod158-free, frozen core mechanism (final-core93),
frozen Plate covers (final-plate110, all 34 plate_* parts), frozen Pearl covers
(final-pearl141, slim + hero), frozen Seam covers (final-seam137, slim + hero),
and converged free thumb_cmc wires (rod158/free).

Never uses phantom OUTER_X walls or artificial palm_brace solver boxes.
All distances are minimum outer wire-jacket gaps (signed_dist_to_STL - OD/2,
OD = 0.63 mm) or jacket-to-jacket gaps (dist - OD) relative to actual solids.
Zero host paths are written into output JSON.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from slim import profile as P
from slim.wiring import feeds, rod, routes, simulate

NAME = "thumb_opposition"
R_NOM = routes.route(NAME)
OD = routes.OD
RAD = OD / 2.0
T_D0 = P.drive_frame(NAME, {})


def real_obstacles(q: float):
    """Actual motor cans and seats only (NO phantom OUTER_X, NO artificial brace box)."""
    T, E = routes._relative(NAME, float(q)), np.eye(4)
    out = [rod.Can(F, -(routes.REAR + routes.TERM), 9.45, 8.0) for F in (E, T)]
    out += [rod.Can(F, -1.75, 0.75, routes.I["seat_radius"]) for F in (E, T)]
    return out


def make_route(slack: float, enter: float | None = None, exit_: float | None = None, skew: float | None = None) -> routes.Route:
    return routes.Route(
        exit=(R_NOM.exit if exit_ is None else exit_),
        back=R_NOM.back,
        side=R_NOM.side,
        y=R_NOM.y,
        z=R_NOM.z,
        enter=(R_NOM.enter if enter is None else enter),
        slack=slack,
        skew=(R_NOM.skew if skew is None else skew),
    )


def solve_sweep(
    r: routes.Route,
    nodes: int = 44,
    step: float = 10.5,
    iters: int = 4000,
    tol: float = 1e-6,
    trim: float | np.ndarray = 0.0,
):
    mid, up, down = routes.sweep_angles(NAME, step)
    L_mid = routes.wire_length(NAME, r, 0.0)
    h_mid = np.array([L_mid / (nodes - 1)])
    s_mid = routes.start_strip(r, [0.0])
    e_mid = routes.ends(NAME, float(mid), r, [0.0])
    x_s = rod.seed(s_mid[0], e_mid[0], L_mid, nodes)[None]
    x_s = rod.pin(x_s, s_mid, e_mid, h_mid)
    x_s, _ = rod.relax(x_s, h_mid, OD, real_obstacles(float(mid)), iters=1500, tol=1e-6)

    s, e = routes.start_strip(r), routes.ends(NAME, float(mid), r)
    x0, twist = routes.nest(x_s[0], s, e)
    L = np.array([routes.wire_length(NAME, r, o) for o in routes.OFFSETS], dtype=float) + np.asarray(trim, dtype=float)
    for w_i in range(routes.WIRES):
        u = np.r_[0.0, np.linalg.norm(np.diff(x0[w_i], axis=0), axis=1).cumsum()]
        g = np.linspace(0.0, u[-1], nodes)
        x0[w_i] = np.stack([np.interp(g, u, x0[w_i][:, k]) for k in range(3)], 1)
    h = L / (nodes - 1)

    out, first = {}, None
    for branch in (up, down):
        x, last = (x0 if first is None else first), float(mid)
        for q in branch:
            qf = float(q)
            x = rod.pin(routes.carry(x, NAME, last, qf), s, routes.ends(NAME, qf, r), h)
            x, info = rod.relax(x, h, OD, real_obstacles(qf), iters=iters, tol=tol)
            if first is None:
                first = x.copy()
            out[qf] = (x, info)
            last = qf
    return dict(route=r, lengths=L, twist=twist, shapes=dict(sorted(out.items())))


def load_meshes(export_dir: Path, name_filter=None, link_filter=None, radius_mm: float = 60.0):
    man = json.loads((export_dir / "manifest.json").read_text())
    opp_origin = T_D0[:3, 3]
    out = []
    for p in man["parts"]:
        if p.get("process") == "reference":
            continue
        pname, link = p["name"], p.get("link")
        if name_filter is not None and not name_filter(pname):
            continue
        if link_filter is not None and link not in link_filter:
            continue
        rel_stl = p.get("stl")
        if not rel_stl:
            continue
        stl_path = export_dir / rel_stl
        if not stl_path.is_file():
            continue
        mesh = trimesh.load(stl_path, force="mesh")
        wfs = p.get("world_from_stl")
        if wfs is not None:
            M = np.asarray(wfs, dtype=float)
            if M.shape == (4, 4) and not np.allclose(M, np.eye(4)):
                mesh.apply_transform(M)
        bmin, bmax = mesh.bounds
        d_box = np.maximum(0.0, np.maximum(bmin - opp_origin, opp_origin - bmax))
        if float(np.linalg.norm(d_box)) > radius_mm:
            continue
        out.append((pname, link, mesh))
    return out


def sample_wire_pts(x: np.ndarray) -> np.ndarray:
    interior = x[:, 2:-2, :]
    mids = 0.5 * (interior[:, :-1, :] + interior[:, 1:, :])
    return np.vstack([interior.reshape(-1, 3), mids.reshape(-1, 3)])


def drive_to_link_neutral(link: str, q_opp: float) -> np.ndarray:
    if link == "palm":
        return T_D0
    F0 = P.frames({})[link]
    Fq = P.frames({NAME: float(q_opp)})[link]
    return F0 @ np.linalg.inv(Fq) @ T_D0


def signed_gap_mesh(mesh, pts: np.ndarray) -> float:
    _, dist, _ = trimesh.proximity.closest_point(mesh, pts)
    ins = mesh.contains(pts) if mesh.is_watertight else np.zeros(len(pts), dtype=bool)
    return float(np.where(ins, -dist, dist).min() - RAD)


def min_gap_to_group(pts_drive: np.ndarray, q_opp: float, meshes: list) -> tuple[float, str, str]:
    pts_by_link = {}
    best = (1e9, "", "")
    for pname, link, mesh in meshes:
        if link not in pts_by_link:
            T = drive_to_link_neutral(link, q_opp)
            pts_by_link[link] = pts_drive @ T[:3, :3].T + T[:3, 3]
        pts = pts_by_link[link]
        bmin, bmax = mesh.bounds
        pmin, pmax = pts.min(0), pts.max(0)
        if float(np.linalg.norm(np.maximum(0.0, np.maximum(bmin - pmax, pmin - bmax)))) > 12.0:
            continue
        g = signed_gap_mesh(mesh, pts)
        if g < best[0]:
            best = (g, pname, link)
    return best


def outer_x_protrusion(x: np.ndarray, q: float) -> tuple[float, float]:
    T = routes._relative(NAME, float(q))
    pts = x[:, 2:-2].reshape(-1, 3)
    w_p = rod.Wall((1.0, 0.0, 0.0), routes.OUTER_X)
    n = tuple(T[:3, :3] @ np.array([1.0, 0.0, 0.0]))
    w_c = rod.Wall(n, float(np.dot(n, T[:3, 3])) + routes.OUTER_X)
    return max(0.0, -(float(w_p.gap(pts)[0].min()) - RAD)), max(0.0, -(float(w_c.gap(pts)[0].min()) - RAD))


def eval_full(
    label: str,
    res: dict,
    core_meshes: list,
    palm_mesh,
    plate_meshes: list,
    cover_bundles: dict,
    cmc_tree_child: cKDTree,
    palm_wire_tree_world: cKDTree,
    run_reverse: bool = False,
):
    qs = sorted(res["shapes"].keys())
    r = res["route"]
    L = res["lengths"]
    nodes = res["shapes"][qs[0]][0].shape[1]
    h = L / (nodes - 1)
    s_strip = routes.start_strip(r)

    max_res = max(res["shapes"][q][1]["residual"] for q in qs)
    min_R, min_R_at = 1e9, 0.0
    min_wgap = 1e9
    max_strain = 0.0
    min_can = 1e9
    max_pp = max_pc = 0.0
    min_x_parent = min_x_child = 1e9
    x_parent_0 = x_parent_85 = 1e9

    X_all = np.stack([res["shapes"][q][0] for q in qs])
    k_mag = np.linalg.norm(np.stack([rod.curvature(x) for x in X_all]), axis=3)
    curv_swing = float((k_mag.max(0) - k_mag.min(0)).max())

    min_palm, min_palm_at = 1e9, 0.0
    worst_plate = (1e9, "", 0.0)
    min_cmc_wire = 1e9
    min_palm_wire = 1e9

    for q in qs:
        x = res["shapes"][q][0]
        R = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
        if R < min_R:
            min_R, min_R_at = R, q
        min_wgap = min(min_wgap, float(rod.spacing(x) - OD))
        max_strain = max(max_strain, float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / L - 1.0).max()))
        pts_raw = x[:, 2:-2].reshape(-1, 3)
        min_can = min(min_can, min(float(w.gap(pts_raw)[0].min() - RAD) for w in real_obstacles(q)))
        pp, pc = outer_x_protrusion(x, q)
        max_pp, max_pc = max(max_pp, pp), max(max_pc, pc)
        min_x_parent = min(min_x_parent, float(pts_raw[:, 0].min() - RAD))
        T = routes._relative(NAME, float(q))
        pts_c = (pts_raw - T[:3, 3]) @ T[:3, :3]
        min_x_child = min(min_x_child, float(pts_c[:, 0].min() - RAD))
        if abs(q - 85.0) < 0.5:
            x_parent_85 = float(pts_raw[:, 0].min() - RAD)

        pts_sub = sample_wire_pts(x)
        pts_w = pts_sub @ T_D0[:3, :3].T + T_D0[:3, 3]
        pg = signed_gap_mesh(palm_mesh, pts_w)
        if pg < min_palm:
            min_palm, min_palm_at = pg, q

        # All nearby Plate covers (transformed per link at q)
        pl_g, pl_n, _ = min_gap_to_group(pts_sub, q, plate_meshes)
        if pl_g < worst_plate[0]:
            worst_plate = (pl_g, pl_n, q)

        # Bundle-to-bundle: free thumb_cmc (in thumb_cmc drive frame) & palm fixed wires (world)
        pts_sub_c = (pts_sub - T[:3, 3]) @ T[:3, :3]
        min_cmc_wire = min(min_cmc_wire, float(cmc_tree_child.query(pts_sub_c)[0].min() - OD))
        min_palm_wire = min(min_palm_wire, float(palm_wire_tree_world.query(pts_w)[0].min() - OD))

    # Full 80-part core rigid solid check at key angles
    core_nonpalm = [m for m in core_meshes if m[0] != "palm_frame"]
    worst_core_np = (1e9, "", 0.0)
    for qt in (-20.0, 0.0, 25.0, 45.0, 65.0, 75.0, 85.0):
        q = min(qs, key=lambda a: abs(a - qt))
        pts_sub = sample_wire_pts(res["shapes"][q][0])
        g, pn, _ = min_gap_to_group(pts_sub, q, core_nonpalm)
        if g < worst_core_np[0]:
            worst_core_np = (g, pn, q)

    # Pose-matched Pearl & Seam covers at exact q=0.0 (slim) and q=hero (23.33)
    cover_gaps = {}
    for pname, qtarget in (("slim", 0.0), ("hero", float(P.POSES["hero"][NAME]))):
        qnear = min(qs, key=lambda a: abs(a - qtarget))
        x0 = rod.pin(
            routes.carry(res["shapes"][qnear][0], NAME, qnear, qtarget),
            s_strip, routes.ends(NAME, qtarget, r), h,
        )
        xq, _ = rod.relax(x0, h, OD, real_obstacles(qtarget), iters=2500, tol=1e-6)
        if pname == "slim":
            x_parent_0 = float(xq[:, 2:-2, 0].min() - RAD)
        pts_w = sample_wire_pts(xq) @ T_D0[:3, :3].T + T_D0[:3, 3]
        cover_gaps[pname] = {cname: round(signed_gap_mesh(mesh, pts_w), 3) for cname, mesh in cover_bundles[pname]}

    # Motor-back strip geometry on child (thumb_cmc) AND parent (thumb_opposition)
    r_cmc = routes.route("thumb_cmc")
    in_strip_opp = routes.in_strip(r)
    out_strip_opp = routes.out_strip(r)
    child_strip_gap = float(routes.box_gap(in_strip_opp, routes.out_strip(r_cmc)))
    child_strip_rmax = float(np.linalg.norm(routes.corners(in_strip_opp), axis=1).max())
    parent_strip_rmax = float(np.linalg.norm(routes.corners(out_strip_opp), axis=1).max())
    # Parent feed arriving strip on thumb_opposition motor back (from slim.wiring.feeds.ENTER['thumb'])
    fy, fz, fdeg = feeds.ENTER["thumb"]
    parent_feed_strip = routes.strip_box((fy, fz), fdeg, 1)
    parent_strip_gap = float(routes.box_gap(out_strip_opp, parent_feed_strip))

    # Optional reverse-path hysteresis sweep (85 -> -20 -> 85)
    rev_drift = rev_at = None
    if run_reverse:
        x_walk = res["shapes"][qs[-1]][0].copy()
        last_q = qs[-1]
        max_d, max_d_at = 0.0, qs[-1]
        for q in qs[-2::-1] + qs[1:]:
            x_walk = rod.pin(routes.carry(x_walk, NAME, last_q, q), s_strip, routes.ends(NAME, q, r), h)
            x_walk, _ = rod.relax(x_walk, h, OD, real_obstacles(q), iters=3000, tol=1e-6)
            d = float(np.linalg.norm(x_walk - res["shapes"][q][0], axis=2).max())
            if d > max_d:
                max_d, max_d_at = d, q
            last_q = q
        rev_drift, rev_at = round(max_d, 4), round(max_d_at, 1)

    return dict(
        label=label,
        route=dict(exit=r.exit, back=r.back, side=r.side, y=r.y, z=r.z, enter=r.enter, slack=r.slack, skew=r.skew),
        lengths_mm=[round(float(v), 3) for v in L],
        max_residual=float(f"{max_res:.2e}"),
        converged_le_1e5=bool(max_res <= 1e-5),
        min_bend_radius_mm=round(min_R, 3),
        min_bend_radius_at_deg=round(min_R_at, 1),
        curvature_swing_inv_mm=round(curv_swing, 4),
        min_wire_to_wire_gap_mm=round(min_wgap, 4),
        max_length_strain=float(f"{max_strain:.2e}"),
        min_motor_can_gap_mm=round(min_can, 4),
        min_palm_frame_gap_mm=round(min_palm, 3),
        min_palm_frame_gap_at_deg=round(min_palm_at, 1),
        worst_core_nonpalm=[round(worst_core_np[0], 3), worst_core_np[1], round(worst_core_np[2], 1)],
        worst_plate_cover=[round(worst_plate[0], 3), worst_plate[1], round(worst_plate[2], 1)],
        min_bundle_gap_to_free_thumb_cmc_mm=round(min_cmc_wire, 3),
        min_bundle_gap_to_palm_wires_mm=round(min_palm_wire, 3),
        cover_gaps_mm=cover_gaps,
        motor_back_checks=dict(
            child_strip_gap_to_cmc_out_mm=round(child_strip_gap, 3),
            child_strip_max_radius_mm=round(child_strip_rmax, 3),
            parent_strip_gap_to_thumb_feed_mm=round(parent_strip_gap, 3),
            parent_strip_max_radius_mm=round(parent_strip_rmax, 3),
            motor_can_radius_mm=8.0,
        ),
        max_protrusion_past_outer_x_parent_mm=round(max_pp, 3),
        max_protrusion_past_outer_x_child_mm=round(max_pc, 3),
        outermost_x_parent_mm=round(min_x_parent, 3),
        outermost_x_child_mm=round(min_x_child, 3),
        outermost_x_parent_at_0deg_mm=round(x_parent_0, 3),
        outermost_x_parent_at_85deg_mm=round(x_parent_85, 3),
        reversal_hysteresis_mm=rev_drift,
        reversal_hysteresis_at_deg=rev_at,
    )


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data-root", type=Path, required=True, help="Root containing frozen host exports & rod158/free")
    p.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = p.parse_args(argv)

    t0 = time.monotonic()
    D = args.data_root
    core_dir = D / "final-core93/out/slim/mechanism"
    plate_dir = D / "final-plate110/out/slim/mechanical"

    core_meshes = load_meshes(core_dir, link_filter={"palm", "thumb_opposition", "thumb_cmc", "thumb_mcp"}, radius_mm=55.0)
    palm_mesh = next(m for n, _, m in core_meshes if n == "palm_frame")
    plate_meshes = load_meshes(plate_dir, name_filter=lambda n: n.startswith("plate_"), radius_mm=80.0)

    cover_bundles = {}
    for pname in ("slim", "hero"):
        lst = []
        for tag, ed, names in [
            ("pearl", D / f"final-pearl141/out/{pname}/organic", ("organic_cuff", "organic_skin")),
            ("seam", D / f"final-seam137/out/{pname}/balanced", ("balanced_cuff", "balanced_glove")),
        ]:
            man = json.loads((ed / "manifest.json").read_text())
            for part in man["parts"]:
                if part["name"] in names:
                    mesh = trimesh.load(ed / part["stl"], force="mesh")
                    wfs = part.get("world_from_stl")
                    if wfs is not None:
                        M = np.asarray(wfs, float)
                        if not np.allclose(M, np.eye(4)):
                            mesh.apply_transform(M)
                    lst.append((f"{tag}:{part['name']}", mesh))
        cover_bundles[pname] = lst

    # Converged free thumb_cmc bundle from rod158/free (all 11 angles in thumb_cmc drive frame)
    sh_free = np.load(D / "rod158/free/hand20/slim/wiring/shapes.npz")
    cmc_tree_child = cKDTree(np.asarray(sh_free["thumb_cmc.nodes"], float)[:, :, 2:-2, :].reshape(-1, 3))
    sh_base = np.load(simulate.SHAPES)
    palm_wire_tree_world = cKDTree(np.vstack([sh_base["thumb.feed"].reshape(-1, 3), sh_base["thumb.wrist"].reshape(-1, 3)]))

    print(f"Loaded: core={len(core_meshes)}, plate={len(plate_meshes)} ({[n for n,_,_ in plate_meshes]})")

    report = {
        "schema": "hand20.oppfit165.v1",
        "crossing": NAME,
        "joint_limits_deg": list(routes.following(NAME)[0].limits),
        "wire_od_mm": OD,
        "wire_pitch_mm": routes.PITCH,
        "nominal_wire_x_mm": routes.WIRE_X,
        "rear_zone_witness_outer_x_mm": routes.OUTER_X,
        "solver_uses_outer_x": False,
        "solver_uses_artificial_brace_box": False,
        "plate_parts_checked": [n for n, _, _ in plate_meshes],
        "nodes": 44,
        "tol": 1e-6,
        "candidates": {},
        "sensitivity_primary": {},
    }

    cand_defs = [
        ("Base158_nom_sl8.97_en_m97.77", make_route(8.97, enter=-97.77), True),
        ("OptB2_sl4.50_en_m67.77", make_route(4.50, enter=-67.77), True),
        ("Cand1_sl4.00_en_m67.77", make_route(4.00, enter=-67.77), True),
        ("Cand2_sl4.00_ex_p5.85_en_m67.77", make_route(4.00, enter=-67.77, exit_=R_NOM.exit + 10.0), True),
    ]

    for lbl, rc, do_rev in cand_defs:
        res = solve_sweep(rc, nodes=44, step=10.5, iters=4000, tol=1e-6)
        ev = eval_full(lbl, res, core_meshes, palm_mesh, plate_meshes, cover_bundles, cmc_tree_child, palm_wire_tree_world, run_reverse=do_rev)
        report["candidates"][lbl] = ev
        args.out.write_text(json.dumps(report, indent=2) + "\n")
        print(
            f"{lbl:31s} res={ev['max_residual']:.1e} R={ev['min_bend_radius_mm']:4.2f} "
            f"palm={ev['min_palm_frame_gap_mm']:+5.3f} plt={ev['worst_plate_cover'][0]:+5.2f}({ev['worst_plate_cover'][1]}) "
            f"cmc={ev['min_bundle_gap_to_free_thumb_cmc_mm']:+4.2f} p0={ev['cover_gaps_mm']['slim']['pearl:organic_skin']:+5.3f} "
            f"protr={ev['max_protrusion_past_outer_x_parent_mm']:.2f}/{ev['max_protrusion_past_outer_x_child_mm']:.2f} "
            f"rev={ev['reversal_hysteresis_mm']}",
            flush=True,
        )

    # Full sensitivity suite on primary Cand2 (sl=4.00, exit=+5.85, enter=-67.77)
    primary_label = "Cand2_sl4.00_ex_p5.85_en_m67.77"
    r_prim = make_route(4.00, enter=-67.77, exit_=R_NOM.exit + 10.0)
    # If Cand1's slim pearl:organic_skin is < +0.08 at nominal, also test Cand2; otherwise Cand1 is cleanly clear at +0.20 too.
    print(f"\n=== Sensitivity suite on {primary_label} (44 nodes, tol=1e-6) ===")
    sens_cases = [
        ("cut_uniform_+0.20", np.array([0.20, 0.20, 0.20, 0.20]), 0.0),
        ("cut_uniform_-0.20", np.array([-0.20, -0.20, -0.20, -0.20]), 0.0),
        ("cut_alt_+-0.10", np.array([0.10, -0.10, 0.10, -0.10]), 0.0),
        ("cut_alt_+-0.20", np.array([0.20, -0.20, 0.20, -0.20]), 0.0),
        ("tap_TERM_+0.15mm", np.zeros(4), +0.15),
        ("tap_TERM_-0.15mm", np.zeros(4), -0.15),
    ]
    orig_wire_x, orig_term = routes.WIRE_X, routes.TERM
    for slbl, trim, dterm in sens_cases:
        try:
            routes.TERM = orig_term + dterm
            routes.WIRE_X = -(routes.REAR + routes.TERM + routes.OD / 2.0)
            res = solve_sweep(r_prim, nodes=44, step=15.0, iters=4000, tol=1e-6, trim=trim)
            ev = eval_full(slbl, res, core_meshes, palm_mesh, plate_meshes, cover_bundles, cmc_tree_child, palm_wire_tree_world, run_reverse=False)
            report["sensitivity_primary"][slbl] = ev
            args.out.write_text(json.dumps(report, indent=2) + "\n")
            print(
                f"  {slbl:18s} res={ev['max_residual']:.1e} R={ev['min_bend_radius_mm']:4.2f} "
                f"w={ev['min_wire_to_wire_gap_mm']:+.3f} palm={ev['min_palm_frame_gap_mm']:+5.3f} "
                f"core={ev['worst_core_nonpalm'][0]:+.3f} plt={ev['worst_plate_cover'][0]:+.2f} "
                f"p0={ev['cover_gaps_mm']['slim']['pearl:organic_skin']:+5.3f} "
                f"protr={ev['max_protrusion_past_outer_x_parent_mm']:.2f}/{ev['max_protrusion_past_outer_x_child_mm']:.2f}",
                flush=True,
            )
        finally:
            routes.TERM = orig_term
            routes.WIRE_X = orig_wire_x

    report["primary_candidate"] = primary_label
    report["elapsed_s"] = round(time.monotonic() - t0, 1)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    print(f"Done in {report['elapsed_s']}s")


if __name__ == "__main__":
    main()
