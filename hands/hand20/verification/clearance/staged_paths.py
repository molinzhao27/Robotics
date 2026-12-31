"""Portable HAND20 Slim staged-path & 412-part wired clearance runner.

Run from `hand20/` (with single-thread OCCT cap, e.g. `one_thread.py`):

    python -m verification.clearance.staged_paths --mode quick --out <dir> --cache <sqlite>
    python -m verification.clearance.staged_paths --mode final --out <dir> --cache <sqlite> --jobs 2

Design principles:
- Zero host/workstation paths in code or JSON outputs.
- Explicitly separates:
    1. Kinematic surrogate checks (`slim.profile.motion_warnings`, `feasible_pose`).
    2. FCL mesh + continuous wire-segment BVH broad/narrow screening
       (`rigid_non_adjacent`, `wire_on_wire`, `wire_vs_solid`).
    3. Exact 412-part OCCT B-rep narrowphase (`verification.clearance` on all
       412 parts including 57 electronics with verified single-transform world pose).
- Never hides failures or silences real clashes. Terminal pairs excluded from
  non-terminal `wire_vs_solid` FCL screening (`tap_*`, `interposer_j*`) are
  enumerated explicitly in the report and remain checked in full OCCT B-rep.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
from hashlib import sha256
from itertools import combinations
import json
import os
from pathlib import Path
import sys
import time

for _var in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
    "VTK_SMP_MAX_THREADS", "TBB_NUM_THREADS",
):
    os.environ[_var] = "1"

import cadquery as cq
import fcl
import numpy as np
import OCP

from slim import assembly, electronics, profile as P
from slim.reach import get_path, list_paths, load_table, sample as sample_path
from slim.wiring import routes, shapes as wire_shapes
from .__main__ import main as clearance_main
from .geometry import bounds, limit_occt
from .model import channel, design_for

SCHEMA = "hand20.clearance.staged_paths.v1"
FCL_CHORD_MM = 0.02
R_WIRE_MM = routes.OD / 2.0  # 0.315 mm for 0.63 mm OD modelled wire
FIXED_LOOMS = frozenset({
    "loom_j1", "loom_j2", "loom_j3", "loom_j4", "loom_j5",
    "loom_index_spread", "loom_middle_spread", "loom_ring_spread",
    "loom_little_spread", "loom_thumb_opposition",
})
QUICK_PATH_IDS = (
    "open>fist",
    "rest>fist",
    "open>contact_little",
    "rest>contact_little",
    "contact_index>fist",
)
QUICK_BREP_POSES = ("via1_open_fist", "via1_ci_fist", "hook")


def _save_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def source_manifest(waypoints_path: Path | None = None) -> dict:
    """Portable SHA256 manifest of loaded CAD, profile, path, and checker sources."""
    files = {}
    for mod_name, mod in sorted(sys.modules.items()):
        if not mod_name.startswith(("handcad.", "slim.", "verification.clearance")):
            continue
        p = getattr(mod, "__file__", None)
        if p and Path(p).is_file():
            files[mod_name] = sha256(Path(p).read_bytes()).hexdigest()
    prof_json = Path(P.__file__).resolve().parent / "architecture" / "profile.json"
    if prof_json.is_file():
        files["slim/architecture/profile.json"] = sha256(prof_json.read_bytes()).hexdigest()
    wp_file = waypoints_path or (Path(P.__file__).resolve().parent / "reach" / "results" / "waypoints.json")
    if wp_file.is_file():
        files["slim/reach/results/waypoints.json"] = sha256(wp_file.read_bytes()).hexdigest()
    files["slim.profile.CONFIG"] = sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    return {
        "versions": {
            "python": sys.version.split()[0],
            "cadquery": cq.__version__,
            "ocp": OCP.__version__,
            "numpy": np.__version__,
            "fcl": getattr(fcl, "__version__", "unknown"),
        },
        "profile_schema": P.CONFIG.get("schema"),
        "sha256": files,
    }


def _fcl_tf(M: np.ndarray) -> fcl.Transform:
    return fcl.Transform(M[:3, :3], M[:3, 3])


def _dense_points(bundle: np.ndarray, step: float = 0.8) -> np.ndarray:
    out = []
    for w in bundle:
        u = np.r_[0.0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()]
        n = max(2, int(u[-1] / step) + 2)
        g = np.linspace(0.0, u[-1], n)
        out.append(np.stack([np.interp(g, u, w[:, k]) for k in range(3)], axis=1))
    return np.concatenate(out, axis=0)


def _build_fcl_models(tris_map: dict) -> tuple[dict, dict]:
    models, boxes = {}, {}
    for lnk, (lv, lf) in tris_map.items():
        if not lv:
            continue
        v = np.vstack(lv)
        f = np.vstack(lf)
        m = fcl.BVHModel()
        m.beginModel(len(v), len(f))
        m.addSubModel(v, f)
        m.endModel()
        models[lnk] = m
        lo, hi = v.min(0), v.max(0)
        boxes[lnk] = ((lo + hi) * 0.5, (hi - lo) * 0.5)
    return models, boxes


class StagedScreener:
    """Distinct kinematic-surrogate, FCL rigid, wire-on-wire, and wire-vs-solid screener."""

    def __init__(self, chord_mm: float = FCL_CHORD_MM):
        self.chord_mm = chord_mm
        sources = assembly.components("mechanism", "neutral", None)
        self.total_parts = len(sources)
        self.deformable_parts = sorted(s.part.name for s in sources if s.part.meta.get("deformable"))
        non_def = [s.part for s in sources if not s.part.meta.get("deformable")]
        self.rigid_part_names = sorted(p.name for p in non_def if channel(p) == "rigid")
        self.excluded_terminal_parts = sorted(
            p.name for p in non_def if p.name.startswith(("tap_", "interposer_j"))
        )
        self.wire_vs_solid_parts = sorted(
            p.name for p in non_def if not p.name.startswith(("tap_", "interposer_j"))
        )

        rigid_tris = {lnk: ([], []) for lnk in P.LINKS}
        wr_tris = {lnk: ([], []) for lnk in P.LINKS}
        for p in non_def:
            verts, tris = p.shape.tessellate(chord_mm)
            v = np.array([(pt.x, pt.y, pt.z) for pt in verts], dtype=np.float64)
            f = np.array(tris, dtype=np.int32)
            if channel(p) == "rigid":
                lv, lf = rigid_tris[p.link]
                off = sum(len(x) for x in lv)
                lv.append(v)
                lf.append(f + off)
            if not p.name.startswith(("tap_", "interposer_j")):
                wlv, wlf = wr_tris[p.link]
                woff = sum(len(x) for x in wlv)
                wlv.append(v)
                wlf.append(f + woff)

        self.rigid_models, _ = _build_fcl_models(rigid_tris)
        self.wr_models, self.wr_boxes = _build_fcl_models(wr_tris)
        parent_of = {j.child: j.parent for j in P.joints()}
        self.non_adj_links = [
            (a, b) for a, b in combinations(sorted(self.rigid_models), 2)
            if parent_of.get(a) != b and parent_of.get(b) != a
        ]
        self.dist_req = fcl.DistanceRequest(enable_nearest_points=False)
        self.pose_cache: dict[tuple[float, ...], dict] = {}

    def inventory_summary(self) -> dict:
        return {
            "total_mechanism_parts": self.total_parts,
            "rigid_parts_in_fcl": len(self.rigid_part_names),
            "deformable_wire_looms": len(self.deformable_parts),
            "wire_vs_solid_target_parts": len(self.wire_vs_solid_parts),
            "excluded_from_nonterminal_wire_vs_solid": {
                "count": len(self.excluded_terminal_parts),
                "reason": (
                    "Expected route_terminal endpoints (20 rear motor taps and 10 interposer "
                    "connector keepout boxes); explicitly excluded ONLY from non-terminal FCL "
                    "wire_vs_solid screening and verified separately in full 412-part OCCT B-rep."
                ),
                "parts": self.excluded_terminal_parts,
            },
            "non_adjacent_rigid_link_pairs": len(self.non_adj_links),
            "fcl_chord_mm": self.chord_mm,
            "wire_od_mm": routes.OD,
        }

    def eval_pose(self, q: dict[str, float]) -> dict:
        key = tuple(round(float(q[j]), 4) for j in P.JOINTS)
        if key in self.pose_cache:
            return self.pose_cache[key]

        # 1. Kinematic surrogate checks (strictly separate from solid/wire geometry)
        warns = list(P.motion_warnings(q))
        try:
            feasible = P.feasible_pose(q)
            surrogate_changed = any(abs(feasible[j] - q[j]) > 1e-6 for j in P.JOINTS)
            surrogate_rejected = False
        except ValueError:
            surrogate_changed = True
            surrogate_rejected = True

        # 2. FCL non-adjacent rigid-to-rigid link clearance
        D = P.delta(q)
        r_objs = {lnk: fcl.CollisionObject(m, _fcl_tf(D[lnk])) for lnk, m in self.rigid_models.items()}
        min_rigid = (1e9, None, None)
        for a, b in self.non_adj_links:
            res = fcl.DistanceResult()
            d = float(fcl.distance(r_objs[a], r_objs[b], self.dist_req, res))
            if d < min_rigid[0]:
                min_rigid = (d, a, b)

        # 3. Wire-on-wire (all 25 looms: separate moving-involving vs fixed-only)
        X = wire_shapes.world(q)
        dc = {n: _dense_points(x, 0.8) for n, x in X.items()}
        names = sorted(X)
        lo = {n: dc[n].min(0) - R_WIRE_MM for n in names}
        hi = {n: dc[n].max(0) + R_WIRE_MM for n in names}
        best_ww_all = (1e9, None, None)
        best_ww_mov = (1e9, None, None)
        for a, b in combinations(names, 2):
            d_box = np.maximum(0.0, np.maximum(lo[a] - hi[b], lo[b] - hi[a]))
            if float(np.linalg.norm(d_box)) > 1.0:
                continue
            pa, pb = dc[a], dc[b]
            d2 = (pa * pa).sum(1)[:, None] + (pb * pb).sum(1)[None] - 2.0 * (pa @ pb.T)
            g = float(np.sqrt(max(float(d2.min()), 0.0)) - 2.0 * R_WIRE_MM)
            if g < best_ww_all[0]:
                best_ww_all = (g, a, b)
            if (a not in FIXED_LOOMS or b not in FIXED_LOOMS) and g < best_ww_mov[0]:
                best_ww_mov = (g, a, b)

        # 4. Moving wiring-vs-solid (continuous polyline-segment BVH vs all non-terminal solids)
        wr_objs, wr_aabbs = {}, {}
        for lnk, m in self.wr_models.items():
            M = D[lnk]
            wr_objs[lnk] = fcl.CollisionObject(m, _fcl_tf(M))
            c0, r0 = self.wr_boxes[lnk]
            c = M[:3, :3] @ c0 + M[:3, 3]
            r = np.abs(M[:3, :3]) @ r0
            wr_aabbs[lnk] = (c - r, c + r)

        min_wr_mov = (1e9, None, None)
        sub04 = []
        id_tf = fcl.Transform()
        for lname in names:
            if lname in FIXED_LOOMS:
                continue
            plo, phi = lo[lname], hi[lname]
            w_verts, w_tris = [], []
            voff = 0
            for w in X[lname]:
                npts = len(w)
                w_verts.append(w)
                idx = np.arange(voff, voff + npts - 1, dtype=np.int32)
                w_tris.append(np.stack([idx, idx + 1, idx + 1], axis=1))
                voff += npts
            wm = fcl.BVHModel()
            wv = np.vstack(w_verts).astype(np.float64)
            wf = np.vstack(w_tris).astype(np.int32)
            wm.beginModel(len(wv), len(wf))
            wm.addSubModel(wv, wf)
            wm.endModel()
            wobj = fcl.CollisionObject(wm, id_tf)
            for lnk, (alo, ahi) in wr_aabbs.items():
                d_box = np.maximum(0.0, np.maximum(plo - ahi, alo - phi))
                if float(np.linalg.norm(d_box)) > 0.6:
                    continue
                res = fcl.DistanceResult()
                dist = float(fcl.distance(wobj, wr_objs[lnk], self.dist_req, res)) - R_WIRE_MM
                if dist < min_wr_mov[0]:
                    min_wr_mov = (dist, lname, lnk)
                if dist < 0.40:
                    sub04.append((round(dist, 4), lname, lnk))

        row = {
            "kinematic_surrogate": {
                "warnings": warns,
                "feasible_pose_altered": surrogate_changed,
                "feasible_pose_rejected": surrogate_rejected,
            },
            "fcl_rigid_non_adjacent": {
                "min_gap_mm": round(min_rigid[0], 4),
                "pair": [min_rigid[1], min_rigid[2]],
            },
            "wire_on_wire": {
                "moving_min_gap_mm": round(best_ww_mov[0], 4),
                "moving_pair": [best_ww_mov[1], best_ww_mov[2]],
                "all_min_gap_mm": round(best_ww_all[0], 4),
                "all_pair": [best_ww_all[1], best_ww_all[2]],
            },
            "wiring_vs_solid": {
                "moving_min_gap_mm": round(min_wr_mov[0], 4),
                "moving_pair": [min_wr_mov[1], min_wr_mov[2]],
                "sub_0_40mm_hits": sorted(sub04)[:5],
            },
        }
        self.pose_cache[key] = row
        return row

    def eval_path(self, pid: str, wps: list[dict], steps_per_leg: int = 5) -> dict:
        worst_rigid = (1e9, None, None)
        worst_ww_mov = (1e9, None, None)
        worst_wr_mov = (1e9, None, None)
        warn_samples = 0
        altered_samples = 0
        sub04_samples = 0
        n_samples = 0
        for leg_i, (w0, w1) in enumerate(zip(wps, wps[1:])):
            q0 = np.asarray(w0["q_deg"], float)
            q1 = np.asarray(w1["q_deg"], float)
            ts = np.linspace(0.0, 1.0, steps_per_leg)
            if leg_i > 0:
                ts = ts[1:]
            for t in ts:
                q = dict(zip(P.JOINTS, map(float, q0 + t * (q1 - q0))))
                r = self.eval_pose(q)
                n_samples += 1
                tag = f"{w0['name']}->{w1['name']}@{t:.2f}"
                if r["kinematic_surrogate"]["warnings"]:
                    warn_samples += 1
                if r["kinematic_surrogate"]["feasible_pose_altered"]:
                    altered_samples += 1
                rg = r["fcl_rigid_non_adjacent"]
                if rg["min_gap_mm"] < worst_rigid[0]:
                    worst_rigid = (rg["min_gap_mm"], tag, rg["pair"])
                ww = r["wire_on_wire"]
                if ww["moving_min_gap_mm"] < worst_ww_mov[0]:
                    worst_ww_mov = (ww["moving_min_gap_mm"], tag, ww["moving_pair"])
                wr = r["wiring_vs_solid"]
                if wr["moving_min_gap_mm"] < worst_wr_mov[0]:
                    worst_wr_mov = (wr["moving_min_gap_mm"], tag, wr["moving_pair"])
                if wr["sub_0_40mm_hits"]:
                    sub04_samples += 1
        return {
            "id": pid,
            "legs": len(wps) - 1,
            "samples": n_samples,
            "kinematic_surrogate": {
                "warning_samples": warn_samples,
                "altered_samples": altered_samples,
            },
            "fcl_rigid_non_adjacent": {
                "min_gap_mm": worst_rigid[0],
                "at": worst_rigid[1],
                "pair": worst_rigid[2],
            },
            "wire_on_wire": {
                "moving_min_gap_mm": worst_ww_mov[0],
                "at": worst_ww_mov[1],
                "pair": worst_ww_mov[2],
            },
            "wiring_vs_solid": {
                "moving_min_gap_mm": worst_wr_mov[0],
                "at": worst_wr_mov[1],
                "pair": worst_wr_mov[2],
                "sub_0_40mm_samples": sub04_samples,
            },
        }


def verify_electronics_single_transform(pose_names: tuple[str, ...] = ("fist", "pinch_little")) -> dict:
    """Confirm all 57 electronics parts never receive a double transform in assembly.build."""
    out = {}
    for pname in pose_names:
        direct = {p.name: p for p in electronics.build(pname)}
        via_asm = {p.name: p for p in assembly.build("mechanism", pname, modules="electronics")}
        if len(direct) != 57 or set(direct) != set(via_asm):
            raise RuntimeError(f"{pname}: expected 57 matching electronics parts, got {len(direct)}/{len(via_asm)}")
        max_b = max(float(np.max(np.abs(bounds(direct[n].shape) - bounds(via_asm[n].shape)))) for n in direct)
        max_v = max(abs(direct[n].shape.Volume() - via_asm[n].shape.Volume()) for n in direct)
        out[pname] = {"parts": len(direct), "max_box_diff_mm": max_b, "max_vol_diff_mm3": max_v}
        if max_b > 1e-9 or max_v > 1e-9:
            raise RuntimeError(f"{pname}: electronics transform mismatch box={max_b}, vol={max_v}")
    return out


def _priority_poses(table: dict) -> dict[str, dict[str, float]]:
    p_of = get_path("open", "fist", fan="slim", table=table)
    p_rf = get_path("rest", "fist", fan="slim", table=table)
    p_cf = get_path("contact_index", "fist", fan="slim", table=table)

    def qmap(q_deg):
        return {j: float(v) for j, v in zip(P.JOINTS, q_deg, strict=True)}

    hook_q = dict(P.POSES["neutral"])
    for f in P.FINGERS:
        hook_q[f"{f}_pip"] = 90.0
        hook_q[f"{f}_dip"] = 60.0
    return {
        "via1_open_fist": qmap(p_of["waypoints"][1]["q_deg"]),
        "via1_rest_fist": qmap(p_rf["waypoints"][1]["q_deg"]),
        "mid_rest_fist_leg2": sample_path(p_rf, 0.75),
        "via1_ci_fist": qmap(p_cf["waypoints"][2]["q_deg"]),
        "hook": hook_q,
    }


def _summarize_brep_report(report_path: Path) -> dict:
    r = json.loads(report_path.read_text())
    return {
        "status": r["status"],
        "parts": len(r.get("parts", [])),
        "poses": sorted(r.get("angles_deg", {}).keys()),
        "exact_jobs": r.get("exact_jobs", 0),
        "counts": r.get("counts", {}),
        "channels": r.get("channels", {}),
        "hardware_mismatches": len(r.get("hardware_mismatches", [])),
        "spread_warnings": len(r.get("spread_warnings", [])),
        "coupled_warnings": len(r.get("coupled_warnings", [])),
        "unsupported": r.get("unsupported", {}),
    }


def run_suite(args) -> int:
    t0 = time.monotonic()
    limit_occt()
    args.out.mkdir(parents=True, exist_ok=True)
    report_path = args.out / "report.json"

    report = {
        "schema": SCHEMA,
        "status": "running",
        "mode": args.mode,
        "units": {"length": "mm", "volume": "mm3", "angle": "degree"},
        "continuous_proof": False,
        "sources": source_manifest(),
    }
    _save_json(report_path, report)

    try:
        table = load_table(verify_endpoints=True)
        all_rows = [r for r in table["paths"] if "waypoints" in r]
        if args.mode == "quick":
            selected_rows = [r for r in all_rows if r["id"] in QUICK_PATH_IDS]
            steps_per_leg = args.steps_per_leg or 3
        else:
            selected_rows = all_rows
            steps_per_leg = args.steps_per_leg or 5

        priority = _priority_poses(table)

        # Exact 412-part OCCT B-rep narrowphase runs BEFORE FCL tessellation so
        # `shape.tessellate()` never attaches triangulations to cached B-reps
        # and invalidates `exportBin()` SQLite cache keys.
        brep_results = {}
        if not args.skip_brep:
            poses_json = args.out / "priority_poses.json"
            _save_json(poses_json, priority)
            cache_args = ["--cache", str(args.cache)] if args.cache else []

            if args.mode == "final":
                named_out = args.out / "brep_named_all"
                rc_named = clearance_main([
                    "--profile", "slim", "--variant", "mechanism", "--pose", "all",
                    "--jobs", str(args.jobs), *cache_args, "--out", str(named_out),
                ])
                brep_results["named_all_12"] = _summarize_brep_report(named_out / "report.json") | {"exit_code": rc_named}

            prio_out = args.out / "brep_staged_priority"
            prio_list = list(QUICK_BREP_POSES if args.mode == "quick" else priority.keys())
            pose_flags = [tok for p in prio_list for tok in ("--pose", p)]
            rc_prio = clearance_main([
                "--profile", "slim", "--variant", "mechanism",
                "--poses-json", str(poses_json), *pose_flags,
                "--jobs", str(args.jobs), *cache_args, "--out", str(prio_out),
            ])
            brep_results["staged_priority"] = _summarize_brep_report(prio_out / "report.json") | {"exit_code": rc_prio}

            ctrl_out = args.out / "brep_straight_control"
            rc_ctrl = clearance_main([
                "--profile", "slim", "--variant", "mechanism",
                "--motion", "open:fist", "--steps", "6",
                "--focus", "link:thumb_*", "--against", "link:middle_*",
                "--jobs", str(args.jobs), *cache_args, "--out", str(ctrl_out),
            ])
            brep_results["straight_negative_control"] = _summarize_brep_report(ctrl_out / "report.json") | {
                "exit_code": rc_ctrl,
                "expected_fail": True,
                "control_passed": rc_ctrl == 1,
            }

        elec_audit = verify_electronics_single_transform(
            ("fist", "pinch_little") if args.mode == "quick" else ("fist", "pinch_little", "pinch_middle", "pinch_ring")
        )

        screener = StagedScreener()
        staged_rows = []
        for row in selected_rows:
            pid, wps = row["id"], row["waypoints"]
            staged_rows.append(screener.eval_path(pid, wps, steps_per_leg=steps_per_leg))
            rev_id = ">".join(reversed(pid.split(">")))
            staged_rows.append(screener.eval_path(rev_id, list(reversed(wps)), steps_per_leg=steps_per_leg))

        straight_rows = []
        for row in selected_rows:
            pid, wps = row["id"], row["waypoints"]
            straight_rows.append(
                screener.eval_path(f"STRAIGHT:{pid}", [wps[0], wps[-1]], steps_per_leg=7 if args.mode == "quick" else 11)
            )

        hook_wps = [
            {"name": "neutral", "q_deg": [P.POSES["neutral"][j] for j in P.JOINTS]},
            {"name": "hook", "q_deg": [priority["hook"][j] for j in P.JOINTS]},
        ]
        hook_res = screener.eval_path("neutral>hook", hook_wps, steps_per_leg=5 if args.mode == "quick" else 7)

        staged_surrogate_warns = sum(r["kinematic_surrogate"]["warning_samples"] for r in staged_rows)
        staged_min_rigid = min(r["fcl_rigid_non_adjacent"]["min_gap_mm"] for r in staged_rows)
        staged_min_ww = min(r["wire_on_wire"]["moving_min_gap_mm"] for r in staged_rows)
        staged_min_wr = min(r["wiring_vs_solid"]["moving_min_gap_mm"] for r in staged_rows)
        staged_wr_sub04 = sum(r["wiring_vs_solid"]["sub_0_40mm_samples"] for r in staged_rows)

        brep_hard = sum(
            v["counts"].get("hard", 0)
            for k, v in brep_results.items() if k != "straight_negative_control"
        )
        brep_errors = sum(v["counts"].get("error", 0) for v in brep_results.values())
        ctrl_ok = brep_results.get("straight_negative_control", {}).get("control_passed", True)

        if brep_errors > 0 or not ctrl_ok:
            status, exit_code = "incomplete", 2
        elif staged_min_rigid < 0.40 or brep_hard > 0 or staged_surrogate_warns > 0:
            status, exit_code = "fail", 1
        elif staged_wr_sub04 > 0 or any(
            v["counts"].get("review", 0) > 0
            for k, v in brep_results.items() if k != "straight_negative_control"
        ):
            status, exit_code = "review", 0
        else:
            status, exit_code = "clear_sampled", 0

        report.update({
            "status": status,
            "elapsed_s": round(time.monotonic() - t0, 2),
            "inventory": screener.inventory_summary(),
            "electronics_single_transform_audit": elec_audit,
            "coverage": {
                "stored_paths_selected": len(selected_rows),
                "directed_staged_transitions": len(staged_rows),
                "straight_comparison_transitions": len(straight_rows),
                "steps_per_leg": steps_per_leg,
                "unique_poses_evaluated_fcl_wire": len(screener.pose_cache),
                "total_staged_samples": sum(r["samples"] for r in staged_rows),
                "brep_narrowphase_executed": not args.skip_brep,
            },
            "summary": {
                "staged_kinematic_surrogate_warnings": staged_surrogate_warns,
                "staged_fcl_rigid_non_adjacent_min_mm": staged_min_rigid,
                "staged_wire_on_wire_moving_min_mm": staged_min_ww,
                "staged_wiring_vs_solid_moving_min_mm": staged_min_wr,
                "staged_wiring_vs_solid_sub_0_40mm_samples": staged_wr_sub04,
                "straight_fcl_rigid_lt_0_40mm_paths": sum(
                    1 for r in straight_rows if r["fcl_rigid_non_adjacent"]["min_gap_mm"] < 0.40
                ),
                "straight_surrogate_warning_paths": sum(
                    1 for r in straight_rows if r["kinematic_surrogate"]["warning_samples"] > 0
                ),
                "brep_412_hard_findings": brep_hard,
                "brep_412_errors": brep_errors,
                "straight_negative_control_passed": ctrl_ok,
            },
            "staged_paths": staged_rows,
            "straight_comparison": straight_rows,
            "hook_motion": hook_res,
            "brep_412_narrowphase": brep_results,
        })
        _save_json(report_path, report)
        print(f"{status}  mode={args.mode}  staged={len(staged_rows)}  unique_poses={len(screener.pose_cache)}  "
              f"min_rigid={staged_min_rigid}mm  min_ww={staged_min_ww}mm  min_wr={staged_min_wr}mm  "
              f"brep_hard={brep_hard}  elapsed={report['elapsed_s']}s", flush=True)
        return exit_code
    except Exception as exc:
        report.update({"status": "incomplete", "error": f"{type(exc).__name__}: {exc}"})
        _save_json(report_path, report)
        print(report["error"], file=sys.stderr)
        return 2


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=("quick", "final"), default="quick",
                   help="quick: 5 priority staged paths (10 directed) + 3 B-rep poses + straight control; "
                        "final: all 44 staged paths (88 directed) + all 12 named poses + 5 priority B-rep + control.")
    p.add_argument("--out", type=Path, required=True, help="Output directory for portable JSON reports.")
    p.add_argument("--cache", type=Path, help="Optional persistent SQLite OCCT geometry cache.")
    p.add_argument("--jobs", type=int, default=1, help="OCCT worker processes (1 thread each).")
    p.add_argument("--steps-per-leg", type=int, help="Override samples per staged leg (default: 3 quick, 5 final).")
    p.add_argument("--skip-brep", action="store_true", help="Run FCL/wire/surrogate layers only (diagnostics).")
    return p.parse_args(argv)


def main(argv=None) -> int:
    return run_suite(parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
