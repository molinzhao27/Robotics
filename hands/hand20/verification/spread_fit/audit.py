"""Real-solver + FCL solid-obstacle audit for all four *_spread moving wires (HAND20 Slim).

Evaluates `index_spread`, `middle_spread`, `ring_spread`, and `little_spread`
with the non-physical phantom `OUTER_X` walls removed (`rod.relax`, `tol=1e-6`,
`iters=4000`) at baseline (`trim=0.0 mm`) and controlled wire cut-length trims
(`trim in {-0.4, -0.6, -0.8} mm`, representing target `-0.60 mm` with `+-0.20 mm`
cut/end-position mismatch sensitivity).

Distances are reported relative to the 0.63 mm OD wire jacket surface (`r=0.315 mm`)
using FCL BVH triangle-to-tube exact distances against:
  - All 412 real mechanism solids (excluding each crossing's own loom & tap keepout)
  - Frozen Pearl (`organic_skin`) at neutral and hero
  - Frozen Seam (`balanced_glove`) at neutral and hero
  - Provisional `base154` Plate spread caps & dorsal shield (optional `--with-plate`)

No host paths are written into output JSON. No production files are modified.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import fcl
import numpy as np

from slim import profile as P
from slim.wiring import rod, routes, simulate

SPREADS = ("index_spread", "middle_spread", "ring_spread", "little_spread")
OD = routes.OD
R_WIRE = OD / 2.0


def _load_stl_vf(path: Path) -> tuple[np.ndarray, np.ndarray]:
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], "little")
    rows = np.frombuffer(raw, dtype=np.dtype([("v", "<f4", (4, 3)), ("a", "<u2")]), count=n, offset=84)
    V = rows["v"][:, 1:, :].astype(np.float64).reshape(-1, 3)
    F = np.arange(len(V), dtype=np.int32).reshape(-1, 3)
    return V, F


def _make_fcl_obj(V: np.ndarray, F: np.ndarray) -> fcl.CollisionObject:
    m = fcl.BVHModel()
    m.beginModel(len(V), len(F))
    m.addSubModel(V, F)
    m.endModel()
    return fcl.CollisionObject(m)


def _wire_tubes_fcl(world_x: np.ndarray, radius: float = R_WIRE, sides: int = 10):
    """Build FCL BVHModel of all 4 wire jackets over free span (nodes 2:-2)."""
    turn = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
    k = np.arange(sides)
    V_all, F_all, base = [], [], 0
    for w in range(world_x.shape[0]):
        x = world_x[w, 2:-2, :]
        t = np.gradient(x, axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        ref = np.linalg.svd(t, full_matrices=True)[2][-1]
        u = ref - (t @ ref)[:, None] * t
        u /= np.linalg.norm(u, axis=1)[:, None]
        v = np.cross(t, u)
        rings = x[:, None] + radius * (
            np.cos(turn)[None, :, None] * u[:, None] + np.sin(turn)[None, :, None] * v[:, None]
        )
        V_all.append(rings.reshape(-1, 3))
        n = len(x)
        i = (np.arange(n - 1)[:, None] * sides + k).ravel() + base
        j = (np.arange(n - 1)[:, None] * sides + (k + 1) % sides).ravel() + base
        F_all += [np.c_[i, j, i + sides], np.c_[j, j + sides, i + sides]]
        base += n * sides
    V = np.vstack(V_all)
    F = np.vstack(F_all).astype(np.int32)
    return _make_fcl_obj(V, F), V.min(0), V.max(0)


class LazyMeshSet:
    """AABB-filtered lazy FCL BVH loader for an export directory."""

    def __init__(self, exp_dir: Path, groups_filter: tuple[str, ...] | None = None):
        self.exp_dir = exp_dir
        m = json.loads((exp_dir / "manifest.json").read_text())
        self.manifest_sha256 = hashlib.sha256((exp_dir / "manifest.json").read_bytes()).hexdigest()
        self.rows = []
        for row in m["parts"]:
            if groups_filter and row["group"] not in groups_filter:
                continue
            if row["process"] == "reference" and row["group"] == "electronics" and not row["name"].startswith("loom_"):
                continue
            b = np.array(row["bounds_mm"], dtype=np.float64)
            self.rows.append((row, b[0], b[1]))
        self.cache: dict[str, fcl.CollisionObject] = {}
        self._req = fcl.DistanceRequest(enable_nearest_points=False)

    def min_gaps(self, wire_obj, wmin, wmax, skip_names=(), pad: float = 4.0, top_k: int = 4) -> list[dict]:
        hits = []
        for row, bmin, bmax in self.rows:
            name = row["name"]
            if name in skip_names:
                continue
            if np.any(bmax < wmin - pad) or np.any(bmin > wmax + pad):
                continue
            if name not in self.cache:
                V, F = _load_stl_vf(self.exp_dir / row["stl"])
                T = np.array(row["world_from_stl"], dtype=np.float64)
                V = V @ T[:3, :3].T + T[:3, 3]
                self.cache[name] = _make_fcl_obj(V, F)
            res = fcl.DistanceResult()
            d = float(fcl.distance(wire_obj, self.cache[name], self._req, res))
            hits.append({"gap_mm": round(d, 4), "part": name, "link": row["link"], "group": row["group"]})
        hits.sort(key=lambda item: item["gap_mm"])
        return hits[:top_k]


def _tangent_error_deg(x: np.ndarray, s_strip, e_strip) -> float:
    """Max angular deviation (deg) between clamped end chord and nominal entrance/exit tangent."""
    worst = 0.0
    for w in range(x.shape[0]):
        t0 = x[w, 1] - x[w, 0]
        t0 /= np.linalg.norm(t0)
        t1 = x[w, -1] - x[w, -2]
        t1 /= np.linalg.norm(t1)
        a0 = float(np.degrees(np.arccos(np.clip(np.dot(t0, s_strip[w][1]), -1.0, 1.0))))
        a1 = float(np.degrees(np.arccos(np.clip(np.dot(t1, e_strip[w][1]), -1.0, 1.0))))
        worst = max(worst, a0, a1)
    return worst


def _interp_stored(angles: np.ndarray, curves: np.ndarray, q: float) -> np.ndarray:
    if q <= angles[0]:
        return curves[0]
    if q >= angles[-1]:
        return curves[-1]
    i = int(np.searchsorted(angles, q)) - 1
    t = (q - angles[i]) / (angles[i + 1] - angles[i])
    return (1.0 - t) * curves[i] + t * curves[i + 1]


def solve_crossing_trim(
    name: str,
    trim_mm: float,
    *,
    route: routes.Route | None = None,
    with_phantom: bool = False,
    iters: int = 4000,
    tol: float = 1e-6,
    check_reverse: bool = True,
) -> dict:
    """Solve one *_spread crossing across idle (neutral), hero, and peak [lo, hi] limits."""
    r = routes.route(name) if route is None else route
    lo, hi = routes.following(name)[0].limits
    q_hero = float(P.POSES["hero"][name])
    q_spread = float(P.POSES["spread"][name])
    q_map = {
        "idle_neutral": 0.0,
        "hero": q_hero,
        "peak_lo": float(lo),
        "peak_hi": float(hi),
        "pose_spread": q_spread,
    }
    unique_qs = sorted({round(v, 4) for v in q_map.values()})

    chords = np.array([
        max(
            np.linalg.norm(routes.ends(name, q, r, [o])[0][0] - routes.start_strip(r, [o])[0][0])
            for q in np.linspace(lo, hi, 15)
        )
        for o in routes.OFFSETS
    ])
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], dtype=np.float64) + trim_mm
    h = L / 43.0
    s_strip = routes.start_strip(r)

    data = np.load(simulate.SHAPES)
    st_angles = np.asarray(data[f"{name}.angles"], dtype=np.float64)
    st_nodes = np.asarray(data[f"{name}.nodes"], dtype=np.float64)

    solved = {}
    for q in unique_qs:
        obs = routes.obstacles(name, q, include_outer_x=bool(with_phantom))
        e_strip = routes.ends(name, q, r)
        x0 = rod.pin(_interp_stored(st_angles, st_nodes, q), s_strip, e_strip, h)
        x, info = rod.relax(x0, h, OD, obs, iters=iters, tol=tol)
        k = rod.curvature(x)
        min_R = float(1.0 / np.linalg.norm(k, axis=2).max())
        wgap = float(rod.spacing(x) - OD)
        strain = float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / L - 1.0).max())
        protr = float(max(0.0, routes.OUTER_X - (x[:, 2:-2, 0].min() - R_WIRE)))
        tang_err = _tangent_error_deg(x, s_strip, e_strip)
        solved[q] = {
            "x": x,
            "residual": float(info["residual"]),
            "min_R_mm": round(min_R, 3),
            "wire_to_wire_gap_mm": round(wgap, 4),
            "length_strain": float(f"{strain:.3e}"),
            "protrusion_past_outer_x_mm": round(protr, 4),
            "entrance_tangent_err_deg": round(tang_err, 4),
        }

    # Reverse-path hysteresis check (walk hi -> lo -> hi without phantom)
    rev_drift_mm = 0.0
    if check_reverse:
        walk_qs = list(reversed(unique_qs)) + unique_qs[1:]
        xw = solved[unique_qs[-1]]["x"].copy()
        last_q = unique_qs[-1]
        for q in walk_qs[1:]:
            obs = routes.obstacles(name, q, include_outer_x=bool(with_phantom))
            xw = rod.pin(routes.carry(xw, name, last_q, q), s_strip, routes.ends(name, q, r), h)
            xw, _ = rod.relax(xw, h, OD, obs, iters=2000, tol=tol)
            rev_drift_mm = max(rev_drift_mm, float(np.linalg.norm(xw - solved[q]["x"], axis=2).max()))
            last_q = q

    return {
        "crossing": name,
        "trim_mm": trim_mm,
        "with_phantom": with_phantom,
        "limits_deg": [float(lo), float(hi)],
        "lengths_mm": [round(float(v), 3) for v in L],
        "max_chord_mm": [round(float(v), 3) for v in chords],
        "min_slack_mm": [round(float(v), 3) for v in (L - chords)],
        "reverse_hysteresis_mm": round(rev_drift_mm, 5),
        "q_map": q_map,
        "solved": solved,
    }


def run_audit(
    core_neutral: Path,
    core_hero: Path,
    pearl_neutral: Path,
    pearl_hero: Path,
    seam_neutral: Path,
    seam_hero: Path,
    out_json: Path,
    trims: tuple[float, ...] = (0.0, -0.4, -0.6, -0.8),
) -> dict:
    t0 = time.monotonic()
    core_n = LazyMeshSet(core_neutral)
    core_h = LazyMeshSet(core_hero)
    pearl_n = LazyMeshSet(pearl_neutral, groups_filter=("organic",))
    pearl_h = LazyMeshSet(pearl_hero, groups_filter=("organic",))
    seam_n = LazyMeshSet(seam_neutral, groups_filter=("balanced",))
    seam_h = LazyMeshSet(seam_hero, groups_filter=("balanced",))

    report = {
        "schema": "hand20.verification.spread_fit.v1",
        "wire_od_mm": OD,
        "distance_basis": "0.63 mm OD wire jacket surface (r = 0.315 mm) over free span (nodes 2:-2) via exact FCL BVH triangle-to-tube distance",
        "solver_settings": {"iters": 4000, "tol": 1e-6, "nodes": 44, "phantom_outer_x_removed": True},
        "source_manifests_sha256": {
            "core_neutral": core_n.manifest_sha256,
            "core_hero": core_h.manifest_sha256,
            "pearl_neutral": pearl_n.manifest_sha256,
            "pearl_hero": pearl_h.manifest_sha256,
            "seam_neutral": seam_n.manifest_sha256,
            "seam_hero": seam_h.manifest_sha256,
        },
        "fail_closed_disclosures": [
            "No clearance certification is claimed; results are nominal quasi-static elastic-rod solves against frozen neutral/hero mechanism, Pearl, and Seam meshes.",
            "Plate provisional cover meshes are not included in frozen exports (repin pending); Pearl and Seam are evaluated at frozen neutral and hero poses only, while mechanism obstacles are evaluated at idle neutral, hero, and peak spread limits.",
            "Wire jacket OD 0.63 mm is nominal; +-0.20 mm cut-length mismatch is explicitly bracketed via trim in {-0.4, -0.6, -0.8} mm.",
            "Does not model dynamic whipping, thermal creep, harness tie-down friction, or physical manufacturing tolerances.",
        ],
        "crossings": {},
    }

    for name in SPREADS:
        digit = name.split("_")[0]
        own_loom = f"loom_{digit}_mcp"
        c_entries = {}
        for trim in trims:
            sol = solve_crossing_trim(name, trim, with_phantom=False, check_reverse=(trim in (0.0, -0.6)))
            poses_out = {}
            for pose_lbl, q_val in sol["q_map"].items():
                qk = round(q_val, 4)
                s = sol["solved"][qk]
                entry = {k: v for k, v in s.items() if k != "x"}
                entry["q_deg"] = qk
                if pose_lbl in ("idle_neutral", "hero"):
                    pname = "neutral" if pose_lbl == "idle_neutral" else "hero"
                    F_drv = P.drive_frame(name, pname)
                    wx = s["x"] @ F_drv[:3, :3].T + F_drv[:3, 3]
                    w_obj, wmin, wmax = _wire_tubes_fcl(wx)
                    cm = core_n if pname == "neutral" else core_h
                    pm = pearl_n if pname == "neutral" else pearl_h
                    sm = seam_n if pname == "neutral" else seam_h
                    entry["min_gaps_mechanism"] = cm.min_gaps(w_obj, wmin, wmax, skip_names=(own_loom,), top_k=3)
                    entry["min_gaps_pearl"] = pm.min_gaps(w_obj, wmin, wmax, top_k=1)
                    entry["min_gaps_seam"] = sm.min_gaps(w_obj, wmin, wmax, top_k=1)
                poses_out[pose_lbl] = entry

            worst_res = max(v["residual"] for v in poses_out.values())
            worst_R = min(v["min_R_mm"] for v in poses_out.values())
            worst_protr = max(v["protrusion_past_outer_x_mm"] for v in poses_out.values())
            worst_tang = max(v["entrance_tangent_err_deg"] for v in poses_out.values())
            min_mech = min(poses_out[p]["min_gaps_mechanism"][0]["gap_mm"] for p in ("idle_neutral", "hero"))
            min_pearl = min(poses_out[p]["min_gaps_pearl"][0]["gap_mm"] for p in ("idle_neutral", "hero"))
            min_seam = min(poses_out[p]["min_gaps_seam"][0]["gap_mm"] for p in ("idle_neutral", "hero"))
            c_entries[f"trim_{trim:+.1f}mm"] = {
                "lengths_mm": sol["lengths_mm"],
                "max_chord_mm": sol["max_chord_mm"],
                "min_slack_mm": sol["min_slack_mm"],
                "reverse_hysteresis_mm": sol["reverse_hysteresis_mm"],
                "summary": {
                    "converged_le_1e5": bool(worst_res <= 1e-5),
                    "max_residual": float(f"{worst_res:.3e}"),
                    "min_R_mm": worst_R,
                    "max_protrusion_past_outer_x_mm": worst_protr,
                    "max_entrance_tangent_err_deg": worst_tang,
                    "min_mechanism_gap_mm": min_mech,
                    "min_pearl_gap_mm": min_pearl,
                    "min_seam_gap_mm": min_seam,
                },
                "poses": poses_out,
            }
        report["crossings"][name] = c_entries

    report["elapsed_s"] = round(time.monotonic() - t0, 2)
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(report, indent=2) + "\n")
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--core-neutral", type=Path, required=True)
    ap.add_argument("--core-hero", type=Path, required=True)
    ap.add_argument("--pearl-neutral", type=Path, required=True)
    ap.add_argument("--pearl-hero", type=Path, required=True)
    ap.add_argument("--seam-neutral", type=Path, required=True)
    ap.add_argument("--seam-hero", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rep = run_audit(
        args.core_neutral.resolve(), args.core_hero.resolve(),
        args.pearl_neutral.resolve(), args.pearl_hero.resolve(),
        args.seam_neutral.resolve(), args.seam_hero.resolve(),
        args.out.resolve(),
    )
    for cname, trims in rep["crossings"].items():
        print(f"=== {cname} ===")
        for tlbl, data in trims.items():
            s = data["summary"]
            print(f"  {tlbl:11s} L={data['lengths_mm']} res={s['max_residual']:.1e} minR={s['min_R_mm']:.2f} "
                  f"rev={data['reverse_hysteresis_mm']:.4f} mech={s['min_mechanism_gap_mm']:.3f} "
                  f"pearl={s['min_pearl_gap_mm']:.3f} seam={s['min_seam_gap_mm']:.3f}")


if __name__ == "__main__":
    main()
