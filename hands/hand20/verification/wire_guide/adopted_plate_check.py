"""Standalone verification of 4-wire guide proposals against the NEW adopted Plate (base110).

Evaluates the full MCP-to-PIP family (index, middle, ring, little; thumb MCP-to-PIP absent)
comparing:
- continuous_seamless_50um: 0.05 mm seamless PTFE sleeve (total_X = 0.77 mm, s in [0.15, 0.85])
- three_zone_seamless_50um: 3 short (~5.1 mm) seamless 0.05 mm PTFE bands (total_X = 0.77 mm)
- prior_lap_sleeve_870um:   prior 0.06 mm + lap sleeve (total_X = 0.87 mm) for comparison

Guides are treated strictly as proposals and NOT part of the current 446-part assembly.
Measures exact 3D FCL clearances against the NEW adopted Plate (including TPU95A
plate_thumb_ip_shell as a clearance body), discrete cheek 0.40 mm target, fasteners, rigid
metal, and computes exact local -X cover relief needed where contact or < 0.20 mm occurs.

Run from HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.adopted_plate_check --out out/adopted_plate_guide_report.json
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
from . import envelope as env, guide_study as gs, split_guides as sg

CHEEK_X = gs.CHEEK_X
OD = gs.OD
FINGERS = gs.FINGERS
SCREEN_ANGLES_ALL4 = (0.0, 80.0, 95.0)
SCREEN_ANGLES_MID = (0.0, 45.0, 76.0, 80.0, 95.0)


def _solve_kicked(joint: str, q_deg: float, trim, concept: str, nodes: int = 32):
    orig_bx = routes.BONE_X
    routes.BONE_X = CHEEK_X
    try:
        r, s, L, x0 = gs._seed_at(joint, float(q_deg), trim, nodes)
        h = L / (nodes - 1)
        bump = np.sin(np.linspace(0.0, np.pi, nodes))
        x0[:, 2:-2, 0] += 0.20 * bump[None, 2:-2]
        x0 = rod.pin(x0, s, routes.ends(joint, float(q_deg), r), h)
        if concept == "continuous_seamless_50um":
            i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
            gnodes, wmm = tuple(range(i0, i1 + 1)), 0.07
        elif concept == "three_zone_seamless_50um":
            gnodes = tuple(sorted({i for a, b in sg.ZONES_3 for i in range(int(round(a * (nodes - 1))), int(round(b * (nodes - 1))) + 1)}))
            wmm = 0.07
        elif concept == "prior_lap_sleeve_870um":
            i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
            gnodes, wmm = tuple(range(i0, i1 + 1)), 0.09
        else:
            raise ValueError(concept)
        x_sol, info = gs.relax_with_guide(x0, h, OD, routes.obstacles(joint, float(q_deg)), gnodes, wall_mm=wmm, iters=300, tol=1e-5)
        return x_sol, info
    finally:
        routes.BONE_X = orig_bx


def _concept_meshes(x_world: np.ndarray, concept: str, nodes: int = 32):
    if concept == "continuous_seamless_50um":
        i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
        V, F, meta = env.build_sleeve_mesh(x_world, sg.SPEC_SEAMLESS_005, i0, i1)
        return [("continuous", V, F, meta)]
    if concept == "three_zone_seamless_50um":
        return sg.build_concept_3d_meshes(x_world, "three_zone_seamless_0.05mm", nodes)
    if concept == "prior_lap_sleeve_870um":
        i0, i1 = int(round(0.15 * (nodes - 1))), int(round(0.85 * (nodes - 1)))
        V, F, meta = env.build_sleeve_mesh(x_world, env.SPEC_TUBE_LAP, i0, i1)
        return [("lap_sleeve", V, F, meta)]
    raise ValueError(concept)


def _measure_relief_neg_x(digit: str, q_deg: float, sleeve_objs: list, cover_part, cover_bvh):
    """Find exact -X shift (in MCP drive frame) of cover_part needed to reach >0 and >=0.20 mm."""
    q = {f"{digit}_mcp": float(q_deg)}
    D_map = sp.delta(q)
    F_mcp = D_map[f"{digit}_spread"] @ sp.drive_frame(f"{digit}_mcp")
    neg_x_world = -F_mcp[:3, 0]
    T0 = D_map[cover_part.link]
    req = fcl.DistanceRequest()
    clear_shift, margin_020_shift = None, None
    for shift in np.round(np.arange(0.0, 1.05, 0.05), 3):
        T = T0.copy()
        T[:3, 3] = T0[:3, 3] + shift * neg_x_world
        pobj = fcl.CollisionObject(cover_bvh, fcl.Transform(T[:3, :3], T[:3, 3]))
        dmin = min(float(fcl.distance(sobj, pobj, req, fcl.DistanceResult())) for sobj in sleeve_objs)
        if clear_shift is None and dmin > 0.005:
            clear_shift = float(shift)
        if margin_020_shift is None and dmin >= 0.20:
            margin_020_shift = float(shift)
            break
    return {"shift_to_clear_mm": clear_shift, "shift_to_020_margin_mm": margin_020_shift}


def run_adopted_plate_check(out_json: Path | None = None):
    mech_parts = wcheck.solids(["fingers", "drives"])
    all_plate_parts = mechanical.build()
    thumb_shell = next((p for p in all_plate_parts if p.name == "plate_thumb_ip_shell"), None)
    plate_meta = {
        "total_plate_parts": len(all_plate_parts),
        "plate_thumb_ip_shell_material": thumb_shell.material if thumb_shell else None,
        "plate_thumb_ip_shell_present_as_clearance_body": thumb_shell is not None,
    }
    slim_dir = Path(mechanical.__file__).resolve().parent
    plate_hashes = {
        fn: hashlib.sha256((slim_dir / fn).read_bytes()).hexdigest()[:16]
        for fn in ("mechanical.py", "mechanical_digits.py", "mechanical_palm.py", "mechanical_shell.py")
    }

    part_bvhs = env._part_bvh_map(mech_parts, tol=0.05)
    cover_bvhs = env._part_bvh_map(all_plate_parts, tol=0.05)
    cover_lookup = {p.name: (p, m) for p, m in cover_bvhs}

    # Pre-filter relevant parts per digit (own digit + neighbors + palm/thumb covers)
    def _relevant(digit: str):
        idx = FINGERS.index(digit)
        keep_digits = {digit}
        if idx > 0:
            keep_digits.add(FINGERS[idx - 1])
        if idx + 1 < len(FINGERS):
            keep_digits.add(FINGERS[idx + 1])
        rel_mech = [(p, m) for p, m in part_bvhs if any(k in p.name for k in keep_digits)]
        rel_cov = [(p, m) for p, m in cover_bvhs if any(k in p.name for k in keep_digits) or "palm" in p.name or "shield" in p.name or "thumb" in p.name]
        return rel_mech + rel_cov

    # Longitudinal slip across all 4 MCPs (0 -> 95 deg)
    slip_all4 = {}
    for d in FINGERS:
        jname = f"{d}_mcp"
        r = routes.route(jname)
        s_pts = [p for p, _ in routes.start_strip(r)]
        e0 = [p for p, _ in routes.ends(jname, 0.0, r)]
        e95 = [p for p, _ in routes.ends(jname, 95.0, r)]
        dc = [float(np.linalg.norm(e95[w] - s_pts[w]) - np.linalg.norm(e0[w] - s_pts[w])) for w in range(4)]
        slip_all4[jname] = round(abs(dc[3] - dc[0]), 3)

    concepts = ("continuous_seamless_50um", "three_zone_seamless_50um", "prior_lap_sleeve_870um")
    nodes = 32
    req = fcl.DistanceRequest()
    results = {}

    for concept in concepts:
        results[concept] = {}
        for d in FINGERS:
            jname = f"{d}_mcp"
            results[concept][jname] = {}
            rel_objs = _relevant(d)
            angles = SCREEN_ANGLES_MID if d == "middle" else SCREEN_ANGLES_ALL4
            for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1.0, -1.0, 1.0, -1.0]))):
                worst_cheek = (99.0, "none", -1)
                worst_plate = (99.0, "none", -1)
                worst_fastener = (99.0, "none", -1)
                worst_rigid = (99.0, "none", -1)
                max_w_yz = 0.0
                worst_plate_objs = None
                for qv in angles:
                    x_sol, _ = _solve_kicked(jname, qv, trim, concept, nodes=nodes)
                    q = {jname: float(qv)}
                    D_map = sp.delta(q)
                    F_mcp = D_map[f"{d}_spread"] @ sp.drive_frame(jname)
                    x_world = x_sol @ F_mcp[:3, :3].T + F_mcp[:3, 3]
                    meshes = _concept_meshes(x_world, concept, nodes=nodes)
                    sobjs = [env._to_fcl_obj(V, F) for _, V, F, _ in meshes]
                    max_w_yz = max(max_w_yz, max(meta["max_width_yz_mm"] for _, _, _, meta in meshes))
                    for sobj in sobjs:
                        for p, m in rel_objs:
                            T = D_map[p.link]
                            pobj = fcl.CollisionObject(m, fcl.Transform(T[:3, :3], T[:3, 3]))
                            dist = float(fcl.distance(sobj, pobj, req, fcl.DistanceResult()))
                            if dist >= 2.0:
                                continue
                            if p.name.endswith("_cheek"):
                                if dist < worst_cheek[0]:
                                    worst_cheek = (round(dist, 4), p.name, int(qv))
                            elif "_screw_" in p.name or p.name.endswith("_screw"):
                                if dist < worst_fastener[0]:
                                    worst_fastener = (round(dist, 4), p.name, int(qv))
                            elif p.name.startswith("plate_"):
                                if dist < worst_plate[0]:
                                    worst_plate = (round(dist, 4), p.name, int(qv))
                                    worst_plate_objs = (int(qv), p.name, sobjs)
                            elif not (p.name.startswith(f"drive_{d}_mcp_") or p.name.startswith(f"drive_{d}_pip_")
                                      or p.name.startswith(f"tap_{d}_")):
                                if dist < worst_rigid[0]:
                                    worst_rigid = (round(dist, 4), p.name, int(qv))
                relief = None
                if worst_plate_objs is not None and worst_plate[0] < 0.20:
                    rq, rname, robjs = worst_plate_objs
                    cp, cm = cover_lookup[rname]
                    relief = _measure_relief_neg_x(d, rq, robjs, cp, cm)
                results[concept][jname][tname] = {
                    "max_width_yz_mm": round(max_w_yz, 3),
                    "worst_cheek_mm": list(worst_cheek),
                    "worst_adopted_plate_mm": list(worst_plate),
                    "worst_fastener_mm": list(worst_fastener),
                    "worst_adjacent_rigid_mm": list(worst_rigid),
                    "neg_x_cover_relief_needed": relief,
                }

    report = {
        "schema": "hand20.adopted_plate_wire_guide.v1",
        "source_commit": "3762478c",
        "adopted_plate_commit": "209bc2f556ba641aa6f8a35221a7833afdde3462",
        "status": "PROPOSAL_ONLY_NOT_PART_OF_CURRENT_446",
        "thumb_mcp_to_pip_status": "ABSENT_NA (thumb chain is opposition->cmc->mcp->ip; no thumb_pip)",
        "adopted_plate_sha256_prefix": plate_hashes,
        "adopted_plate_meta": plate_meta,
        "inter_strand_slip_0_95_mm": slip_all4,
        "all4_mcp_kicked_3d_results": results,
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    rep = run_adopted_plate_check(args.out)
    print("Adopted Plate meta:", rep["adopted_plate_meta"], "hashes:", rep["adopted_plate_sha256_prefix"])
    print("Slip 0->95 mm:", rep["inter_strand_slip_0_95_mm"])
    for c, fdict in rep["all4_mcp_kicked_3d_results"].items():
        print(f"=== {c} ===")
        for j, tdict in fdict.items():
            for t, v in tdict.items():
                print(f"  {j:10} {t:10}: cheek={v['worst_cheek_mm']} plate={v['worst_adopted_plate_mm']} "
                      f"relief={v['neg_x_cover_relief_needed']} wYZ={v['max_width_yz_mm']}")
