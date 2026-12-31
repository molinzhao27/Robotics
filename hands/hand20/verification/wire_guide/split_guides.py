"""Evaluate split/open seamless low-profile sliding guides (0.63 mm OD) vs bare wire and lap sleeve.

Compares:
- unrestrained_bare: original 4 loose 0.63 mm wires
- lap_sleeve_0.87mm: previous full-width 0.06 mm lap sleeve (sleeve103 reference)
- dual_2wire_seamless_0.05mm: two independent seamless 0.05 mm PTFE 2-wire tubes (0-1 and 2-3),
  total_X = 0.77 mm, allowing free Y-Z fan-out between pairs
- three_zone_seamless_0.05mm: three short (~5-6 mm) seamless 0.05 mm PTFE 4-wire capture bands
  at s in [0.18..0.30], [0.44..0.56], [0.70..0.82], total_X = 0.77 mm, with open windows for twist/fan-out

Enforces ONLY physical cheek (-9.500 mm) and OUTER_X (-10.850 mm). Bare mechanism and fastener-head
access are evaluated first; superseded base100 Plate clearances are reported separately with exact
file digests so the recipe can be re-run cleanly on the upcoming adopted Plate.

Run from HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.split_guides --out out/split_guides_report.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import fcl
import numpy as np

from slim import electronics, mechanical, profile as sp
from slim.wiring import check as wcheck, rod, routes
from . import envelope as env, guide_study as gs

CHEEK_X = gs.CHEEK_X
OUTER_X = gs.OUTER_X
OD = gs.OD
FINGERS = gs.FINGERS

SPEC_SEAMLESS_005 = env.SleeveSpec(
    "ptfe_seamless_0.05mm", wall_mm=0.05, ease_x_mm=0.02, ease_yz_mm=0.06,
    edge_seam_mm=0.0, lap_seam_x_mm=0.0,
)
# 3 short capture zones along s in [0, 1] (node indices for nodes=32)
ZONES_3 = ((0.18, 0.30), (0.44, 0.56), (0.70, 0.82))
DUAL_SPAN = (0.15, 0.85)


def relax_grouped_guides(x, step, diameter, walls, groups_and_nodes, wall_mm=0.07,
                         k_link=200.0, iters=250, tol=1e-5):
    """Relax 4 wires with arbitrary strand-group X-coplanarity coupling and real 3D wall intrusion.

    groups_and_nodes: list of (wire_indices_tuple, node_indices_tuple).
    """
    x = np.array(x, float)
    W, N, _ = x.shape
    h = np.asarray(step, float)
    eff_r = diameter / 2.0 + wall_mm

    def assemble(xk):
        E, g_flat, A = rod._assemble(xk[None], h[None], diameter, walls)
        E_val = float(E[0])
        g = g_flat[0].reshape(W, N - 4, 3).copy()
        H = A[0].reshape(W, N - 4, 3, W, N - 4, 3).copy()
        for w_grp, n_list in groups_and_nodes:
            wg = list(w_grp)
            nw = len(wg)
            for idx in n_list:
                ii = idx - 2
                if not (0 <= ii < N - 4):
                    continue
                xs = xk[wg, idx, 0]
                dx = xs - xs.mean()
                E_val += 0.5 * k_link * float((dx * dx).sum())
                for k_i, a in enumerate(wg):
                    g[a, ii, 0] += k_link * dx[k_i]
                    for b in wg:
                        H[a, ii, 0, b, ii, 0] += k_link * ((1.0 if a == b else 0.0) - 1.0 / nw)
                if wall_mm > 0.0:
                    for wall in walls:
                        if not isinstance(wall, rod.Wall):
                            continue
                        gap, nn = wall.gap(xk[wg, idx, :])
                        r_extra = np.minimum(gap - eff_r, 0.0)
                        active = r_extra < 0.0
                        if active.any():
                            E_val += 0.5 * rod.CONTACT * float((r_extra * r_extra).sum())
                            for k_i in np.flatnonzero(active):
                                a = wg[k_i]
                                g[a, ii, :] += rod.CONTACT * r_extra[k_i] * nn[k_i]
                                H[a, ii, :, a, ii, :] += rod.CONTACT * np.outer(nn[k_i], nn[k_i])
        m = W * (N - 4) * 3
        return E_val, g.reshape(m), H.reshape(m, m)

    mu = 1e-2
    E, g, A = assemble(x)
    one = np.eye(len(g))
    for _ in range(iters):
        if np.abs(g).max() <= tol:
            break
        dx = np.linalg.solve(A + mu * one, -g)
        dx *= min(1.0, 0.4 / max(float(np.abs(dx).max()), 1e-12))
        y = x.copy()
        y[:, 2:-2] += dx.reshape(W, N - 4, 3)
        E1, g1, A1 = assemble(y)
        if E1 <= E + 1e-12:
            x, E, g, A = y, E1, g1, A1
            mu = max(mu / 3.0, 1e-6)
        else:
            mu *= 5.0
            if mu > 1e9:
                break
    return x, {"energy": E, "residual": float(np.abs(g).max())}


def _guide_def(concept: str, nodes: int):
    if concept == "unrestrained_bare":
        return [], 0.0
    if concept == "dual_2wire_seamless_0.05mm":
        i0, i1 = int(round(DUAL_SPAN[0] * (nodes - 1))), int(round(DUAL_SPAN[1] * (nodes - 1)))
        nlist = tuple(range(i0, i1 + 1))
        return [((0, 1), nlist), ((2, 3), nlist)], 0.07  # 0.05 wall + 0.02 ease
    if concept == "three_zone_seamless_0.05mm":
        nlist = tuple(sorted({i for a, b in ZONES_3 for i in range(int(round(a * (nodes - 1))), int(round(b * (nodes - 1))) + 1)}))
        return [((0, 1, 2, 3), nlist)], 0.07
    raise ValueError(f"Unknown concept: {concept}")


def _eff_cheek_gap(x: np.ndarray, groups_and_nodes, wall_mm: float):
    w_gap = CHEEK_X - float(x[:, 2:-2, 0].max() + OD / 2.0)
    g_gap = w_gap
    for w_grp, n_list in groups_and_nodes:
        for idx in n_list:
            g_gap = min(g_gap, CHEEK_X - float(x[list(w_grp), idx, 0].max() + OD / 2.0 + wall_mm))
    return min(w_gap, g_gap), w_gap


def eval_concept_sweep_and_kick(joint: str, concept: str, trim, nodes: int = 32):
    """Run neutral->95 forward, 95->neutral reverse, and +0.20 mm perturbation kick at 80 and 95."""
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    gdef, wmm = _guide_def(concept, nodes)
    try:
        fwd_q = np.linspace(0.0, 95.0, 20)
        bwd_q = np.linspace(95.0, 0.0, 20)
        out = {}
        for tag, qs in (("fwd_0_95", fwd_q), ("bwd_95_0", bwd_q)):
            r, s, L, x = gs._seed_at(joint, float(qs[0]), trim, nodes)
            h = L / (nodes - 1)
            last = float(qs[0])
            min_gap_80, min_gap_95, min_r = np.inf, np.inf, np.inf
            saved = {}
            for q in qs:
                qf = float(q)
                x = rod.pin(routes.carry(x, joint, last, qf), s, routes.ends(joint, qf, r), h)
                x, _ = relax_grouped_guides(x, h, OD, routes.obstacles(joint, qf), gdef, wall_mm=wmm)
                eg, _ = _eff_cheek_gap(x, gdef, wmm)
                rmin = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
                min_gap_95 = min(min_gap_95, eg)
                if qf <= 80.5:
                    min_gap_80 = min(min_gap_80, eg)
                min_r = min(min_r, rmin)
                if any(abs(qf - t) < 0.1 for t in (0.0, 45.0, 80.0, 95.0)):
                    saved[int(round(qf))] = x.copy()
                last = qf
            out[tag] = {
                "min_gap_0_80_mm": round(float(min_gap_80), 4),
                "min_gap_0_95_mm": round(float(min_gap_95), 4),
                "min_R_mm": round(float(min_r), 2),
                "saved_x": saved,
            }

        # Perturbation kicks at 80 and 95 (whole-ribbon +0.20 mm AND pair-split +-0.20 mm)
        kicks = {}
        for qv in (80.0, 95.0):
            r, s, L, x0 = gs._seed_at(joint, qv, trim, nodes)
            h = L / (nodes - 1)
            bump = np.sin(np.linspace(0.0, np.pi, nodes))
            for kname, vec in (("whole_+0.20", np.ones(4)), ("pair_split_+-0.20", np.array([1.0, 1.0, -1.0, -1.0]))):
                xk = x0.copy()
                xk[:, 2:-2, 0] += 0.20 * vec[:, None] * bump[None, 2:-2]
                xk = rod.pin(xk, s, routes.ends(joint, qv, r), h)
                xk, info = relax_grouped_guides(xk, h, OD, routes.obstacles(joint, qv), gdef, wall_mm=wmm, iters=300)
                eg, _ = _eff_cheek_gap(xk, gdef, wmm)
                kicks[f"q{int(qv)}_{kname}"] = {
                    "eff_gap_mm": round(float(eg), 4),
                    "passes_040": bool(eg >= routes.GAP - 1e-4),
                    "residual": round(info["residual"], 5),
                }
        out["kicks"] = kicks
        return out
    finally:
        routes.BONE_X = orig_bx


def build_concept_3d_meshes(x_world: np.ndarray, concept: str, nodes: int = 32):
    """Build list of (V, F, meta) 3D meshes for the concept's actual sleeves/bands."""
    meshes = []
    if concept == "dual_2wire_seamless_0.05mm":
        i0, i1 = int(round(DUAL_SPAN[0] * (nodes - 1))), int(round(DUAL_SPAN[1] * (nodes - 1)))
        for label, sl in (("pair_01", slice(0, 2)), ("pair_23", slice(2, 4))):
            V, F, meta = env.build_sleeve_mesh(x_world[sl], SPEC_SEAMLESS_005, i0, i1)
            meshes.append((label, V, F, meta))
    elif concept == "three_zone_seamless_0.05mm":
        for zi, (a, b) in enumerate(ZONES_3, 1):
            i0, i1 = int(round(a * (nodes - 1))), int(round(b * (nodes - 1)))
            V, F, meta = env.build_sleeve_mesh(x_world, SPEC_SEAMLESS_005, i0, i1)
            meshes.append((f"zone_{zi}", V, F, meta))
    return meshes


def check_3d_concept_clearances(digit: str, q_deg: float, x_local: np.ndarray, concept: str,
                                part_bvhs: list, cover_bvhs: list, nodes: int = 32):
    """Check 3D FCL clearances of all sleeves/bands against bare mechanism, fasteners, and superseded Plate."""
    q = {f"{digit}_mcp": float(q_deg)}
    D_map = sp.delta(q)
    F_mcp = D_map[f"{digit}_spread"] @ sp.drive_frame(f"{digit}_mcp")
    x_world = x_local @ F_mcp[:3, :3].T + F_mcp[:3, 3]
    meshes = build_concept_3d_meshes(x_world, concept, nodes)
    req = fcl.DistanceRequest()

    worst_cheek = (99.0, "none")
    worst_fastener = (99.0, "none")
    worst_rigid = (99.0, "none")
    worst_superseded_plate = (99.0, "none")
    max_w_yz = 0.0

    for label, V, F, meta in meshes:
        max_w_yz = max(max_w_yz, meta["max_width_yz_mm"])
        sobj = env._to_fcl_obj(V, F)
        for p, m in part_bvhs + cover_bvhs:
            T = D_map[p.link]
            pobj = fcl.CollisionObject(m, fcl.Transform(T[:3, :3], T[:3, 3]))
            res = fcl.DistanceResult()
            d = float(fcl.distance(sobj, pobj, req, res))
            if d >= 2.0:
                continue
            if p.name.endswith("_cheek"):
                worst_cheek = min(worst_cheek, (round(d, 4), p.name))
            elif "_screw_" in p.name or p.name.endswith("_screw"):
                worst_fastener = min(worst_fastener, (round(d, 4), p.name))
            elif p.name.startswith("plate_"):
                worst_superseded_plate = min(worst_superseded_plate, (round(d, 4), p.name))
            elif not (p.name.startswith(f"drive_{digit}_mcp_") or p.name.startswith(f"drive_{digit}_pip_")
                      or p.name.startswith(f"tap_{digit}_")):
                worst_rigid = min(worst_rigid, (round(d, 4), p.name))

    return {
        "max_width_yz_mm": round(max_w_yz, 3),
        "worst_cheek_mm": list(worst_cheek),
        "worst_fastener_mm": list(worst_fastener),
        "worst_adjacent_rigid_mm": list(worst_rigid),
        "worst_superseded_base100_plate_mm": list(worst_superseded_plate),
    }


def run_split_guide_study(out_json: Path | None = None):
    mech_parts = wcheck.solids(["fingers", "drives", "palm"])
    tap_parts = [p for p in electronics.build("neutral") if p.name.startswith("tap_")]
    cover_parts = [p for p in mechanical.build() if p.name.startswith("plate_") and any(d in p.name for d in FINGERS)]
    part_bvhs = env._part_bvh_map(mech_parts + tap_parts, tol=0.05)
    cover_bvhs = env._part_bvh_map(cover_parts, tol=0.05)

    # Record superseded base100 Plate digests
    slim_dir = Path(mechanical.__file__).resolve().parent
    plate_hashes = {
        fn: hashlib.sha256((slim_dir / fn).read_bytes()).hexdigest()[:16]
        for fn in ("mechanical.py", "mechanical_digits.py", "mechanical_palm.py", "mechanical_shell.py")
    }

    summary = {}
    for concept in ("unrestrained_bare", "dual_2wire_seamless_0.05mm", "three_zone_seamless_0.05mm"):
        summary[concept] = {}
        for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1.0, -1.0, 1.0, -1.0]))):
            ev = eval_concept_sweep_and_kick("middle_mcp", concept, trim, nodes=32)
            saved_f = ev["fwd_0_95"].pop("saved_x")
            ev["bwd_95_0"].pop("saved_x")
            clr = {}
            if concept != "unrestrained_bare":
                for qv in (0, 45, 80, 95):
                    clr[str(qv)] = check_3d_concept_clearances("middle", qv, saved_f[qv], concept, part_bvhs, cover_bvhs)
            summary[concept][tname] = {"motion_and_kicks": ev, "clearances_3d": clr}

    # Actionable 3D band locations in middle_mcp drive frame at 45 deg for three_zone_seamless_0.05mm
    r45 = eval_concept_sweep_and_kick("middle_mcp", "three_zone_seamless_0.05mm", np.zeros(4), nodes=32)
    x45 = r45["fwd_0_95"]["saved_x"][45]
    zone_coords = []
    for zi, (a, b) in enumerate(ZONES_3, 1):
        i0, i1 = int(round(a * 31)), int(round(b * 31))
        c0 = 0.5 * (x45[0, i0] + x45[3, i0])
        c1 = 0.5 * (x45[0, i1] + x45[3, i1])
        arc_len = float(np.linalg.norm(np.diff(0.5 * (x45[0, i0:i1+1] + x45[3, i0:i1+1]), axis=0), axis=1).sum())
        zone_coords.append({
            "zone": f"zone_{zi}",
            "s_range": [a, b],
            "band_length_mm": round(arc_len, 2),
            "start_drive_frame_mm": [round(float(v), 2) for v in c0],
            "end_drive_frame_mm": [round(float(v), 2) for v in c1],
        })

    report = {
        "schema": "hand20.split_guides.v1",
        "source_commit": "924bbbea",
        "superseded_plate_notice": "Clearances labeled worst_superseded_base100_plate_mm use the pre-updated base100 Plate (superseded; not the upcoming new Plate). Re-run this module when the adopted Plate lands.",
        "superseded_base100_plate_sha256_prefix": plate_hashes,
        "seamless_spec": {"wall_mm": SPEC_SEAMLESS_005.wall_mm, "ease_x_mm": SPEC_SEAMLESS_005.ease_x_mm,
                          "ease_yz_mm": SPEC_SEAMLESS_005.ease_yz_mm, "total_x_mm": SPEC_SEAMLESS_005.total_x_mm},
        "middle_mcp_comparison": summary,
        "three_zone_actionable_locations_middle_mcp_45deg": zone_coords,
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    rep = run_split_guide_study(args.out)
    for c, td in rep["middle_mcp_comparison"].items():
        for t, v in td.items():
            mk = v["motion_and_kicks"]
            k = mk["kicks"]
            c95 = v["clearances_3d"].get("95", {})
            print(f"{c:28} {t:10}: fwd(80/95)={mk['fwd_0_95']['min_gap_0_80_mm']:+.3f}/{mk['fwd_0_95']['min_gap_0_95_mm']:+.3f} "
                  f"bwd(80/95)={mk['bwd_95_0']['min_gap_0_80_mm']:+.3f}/{mk['bwd_95_0']['min_gap_0_95_mm']:+.3f} "
                  f"kick95(w/p)={k['q95_whole_+0.20']['eff_gap_mm']:+.3f}/{k['q95_pair_split_+-0.20']['eff_gap_mm']:+.3f} "
                  f"| 3D@95 cheek={c95.get('worst_cheek_mm')} plate(old)={c95.get('worst_superseded_base100_plate_mm')} wYZ={c95.get('max_width_yz_mm')}")
