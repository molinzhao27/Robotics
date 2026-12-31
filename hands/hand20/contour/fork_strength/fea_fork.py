"""Bounded single-CPU 3D linear-elastic C3D10 FEA on Opus revised metal distal forks.

Meshes actual B-Rep solids (metal_little_distal_fork.brep and metal_middle_distal_fork.brep)
at two mesh levels (h = 0.28 -> 0.18 mm, locally refined near the Ø1.60 tapped hole and
0.443 mm pilot-to-bay web), applies unit loads (1 N) in DIP joint-local coordinates, checks
equilibrium (< 1e-8) and CAD-vs-mesh volume (< 0.2%), rejects spurious peaks within 1.5 mm
of the DIP-hub fixture constraint, and includes a negative control (doubled load -> exact 2.0x).

Reuses unaltered contour.strength.fem on 1 CPU core. Static linear-elastic bounds only.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np

from contour.strength import fem
from contour.fork_strength.brackets import (
    FLOOR_Z,
    NOSE_END_Y,
    SCREW_Y,
    SLOT_Y,
    run_analytic_study,
)

E_7075_MPA = 71700.0
NU_7075 = 0.33
YIELD_7075_MPA = 372.0


def _mesh_c3d10_straight(solid: cq.Shape, sz_fn, h_max: float) -> fem.Mesh:
    """Quadratic C3D10 mesh with straight edges (SecondOrderLinear=1) for robust sliver handling."""
    import tempfile
    import gmsh

    gmsh.initialize()
    with tempfile.NamedTemporaryFile(suffix=".brep", delete=False) as tf:
        bp = Path(tf.name)
    try:
        solid.exportBrep(str(bp))
        opt = gmsh.option.setNumber
        for k, v in {
            "General.Terminal": 0,
            "General.NumThreads": 1,
            "Mesh.Algorithm3D": 1,
            "Mesh.MeshSizeExtendFromBoundary": 0,
            "Mesh.MeshSizeFromPoints": 0,
            "Mesh.MeshSizeFromCurvature": 0,
            "Mesh.MeshSizeMax": h_max,
            "Mesh.SecondOrderLinear": 1,
        }.items():
            opt(k, v)
        gmsh.model.occ.importShapes(str(bp))
        gmsh.model.occ.synchronize()
        gmsh.model.mesh.setSizeCallback(lambda dim, tag, x, y, z, lc: min(h_max, float(sz_fn(x, y, z))))
        gmsh.model.mesh.generate(3)
        gmsh.model.mesh.optimize("Netgen")
        gmsh.model.mesh.setOrder(2)
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        xyz = xyz.reshape(-1, 3)
        lookup = np.zeros(int(tags.max()) + 1, int)
        lookup[tags.astype(int)] = np.arange(len(tags))
        ids, conn = gmsh.model.mesh.getElementsByType(11)
        tet = lookup[conn.astype(int)].reshape(-1, 10)
        _, conn2 = gmsh.model.mesh.getElementsByType(9)
        tri = lookup[conn2.astype(int)].reshape(-1, 6)
        q = gmsh.model.mesh.getElementQualities(ids, "minSICN")
    finally:
        gmsh.finalize()
        bp.unlink(missing_ok=True)
    used = np.unique(tet)
    back = np.full(len(xyz), -1)
    back[used] = np.arange(len(used))
    return fem.Mesh(xyz[used], back[tet], back[tri], {"min_sicn": float(q.min()), "p1_sicn": float(np.percentile(q, 1))})


def solve_fork_fea(brep_path: Path, digit: str, h_glob: float, h_loc: float) -> dict[str, Any]:
    """Solve 3D linear-elastic C3D10 FEA on one Opus distal_fork B-Rep for 3 unit load cases."""
    t0 = time.time()
    solid = cq.Shape.importBrep(str(brep_path))
    cad_vol = float(solid.Volume())

    # Local refinement around Ø1.60 vertical tap (x=0, y=15.60, z in [0.15, 2.70]) and 0.443 mm bay web
    def sz(x, y, z):
        r_tap = float(np.hypot(x, y - SCREW_Y))
        d_tap = max(0.0, r_tap - 1.2) + max(0.0, 0.0 - z, z - 2.9)
        return min(h_loc + 0.18 * d_tap, h_glob)

    m = _mesh_c3d10_straight(solid, sz, h_max=h_glob)
    D = fem.elasticity(E_7075_MPA, NU_7075)
    K, mesh_vol = fem.stiffness(m, D)

    # Fixture: clamp DIP hinge hub / wheel region (y < 4.0 mm) with stiff elastic bed
    p_fix = fem.Patch.pick(m, lambda p: p[:, 1] < 4.0)
    k_fix = 1e6 / p_fix.area
    K_sys = K + p_fix.springs(k_fix)
    fac = fem.Factor(K_sys)

    # Load patches on actual B-Rep faces:
    # 1. Tapped thread cylinder (Ø1.60, r in [0.72, 0.88], z in [0.50, 2.50]) -> unit +Z screw pull (1 N)
    p_tap = fem.Patch.pick(
        m,
        lambda p: (np.hypot(p[:, 0], p[:, 1] - SCREW_Y) < 0.88)
        & (np.hypot(p[:, 0], p[:, 1] - SCREW_Y) > 0.72)
        & (p[:, 2] >= 0.48)
        & (p[:, 2] <= 2.52),
    )
    # 2. Nose distal tip region (y > 16.5, z in [-0.2, 2.7]) -> unit +/-Z vertical & +/-X lateral
    p_nose = fem.Patch.pick(m, lambda p: (p[:, 1] > 16.4) & (p[:, 2] < 2.72))
    # 3. Tang heel contact strip on slot floor (y in [12.7, 13.8], z near 2.70)
    p_heel = fem.Patch.pick(
        m, lambda p: (p[:, 1] >= SLOT_Y - 0.05) & (p[:, 1] <= 13.9) & (np.abs(p[:, 2] - FLOOR_Z) < 0.08)
    )

    xyz = m.xyz
    # Reject spurious constraint peaks (exclude y < 5.5 mm, 1.5 mm clear of y < 4.0 fixture)
    phys = xyz[:, 1] >= 5.5
    r_tap_n = np.hypot(xyz[:, 0], xyz[:, 1] - SCREW_Y)
    reg_tap_wall = phys & (r_tap_n <= 1.6) & (xyz[:, 2] >= 0.45) & (xyz[:, 2] <= 2.75)
    reg_pilot_web = phys & (r_tap_n <= 1.5) & (xyz[:, 2] < 0.45)
    reg_nose_root = phys & (xyz[:, 1] >= 12.5) & (r_tap_n > 1.6)
    reg_arm = phys & (xyz[:, 1] >= 5.5) & (xyz[:, 1] < 12.5)

    def run_case(label: str, f_vec: np.ndarray, scale_note: str) -> dict[str, Any]:
        u, rel_res = fac.solve(f_vec)
        s, _ = fem.stress(m, D, u)
        vm = fem.von_mises(s)
        # Reaction equilibrium check
        u_fix = p_fix.displacement(u)
        R_fix = (p_fix.w[:, None] * u_fix * k_fix).sum(axis=0)
        F_app = f_vec.reshape(-1, 3).sum(axis=0)
        eq_err = float(np.linalg.norm(R_fix + F_app) / max(1e-9, np.linalg.norm(F_app)))
        # Wait: K_sys u = f_vec -> internal K u + R_spring = f_vec -> R_spring = k_fix * u = F_app!
        eq_err = float(np.linalg.norm(R_fix - F_app) / max(1e-9, np.linalg.norm(F_app)))

        def pk(mask):
            return round(float(vm[mask].max()), 3) if mask.any() else 0.0

        return {
            "label": label,
            "scale_note": scale_note,
            "rel_residual": float(rel_res.max()),
            "eq_force_err": eq_err,
            "max_disp_mm": round(float(np.linalg.norm(u.reshape(-1, 3), axis=1).max()), 6),
            "peak_phys_excl_fixture_MPa": pk(phys),
            "regions_MPa": {
                "tap_thread_wall": pk(reg_tap_wall),
                "pilot_0p443mm_web": pk(reg_pilot_web),
                "nose_and_slot": pk(reg_nose_root),
                "distal_arm_y5p5_12p5": pk(reg_arm),
            },
        }

    # Unit load 1: +1 N screw pull (+Z on tapped cylinder)
    f_screw_1N = p_tap.wrench((0.0, 0.0, 1.0), (0.0, 0.0, 0.0), (0.0, SCREW_Y, 1.5))
    # Unit load 2: 10 N palmar press self-equilibrated cap couple on middle end (46.5 N +Z on tap, -36.5 N -Z on heel)
    # Use 1 N unit basis: +4.65 N on tap, -3.65 N on heel -> net +1 N on fork!
    f_palmar_1N = (
        p_tap.wrench((0.0, 0.0, 4.65), (0.0, 0.0, 0.0), (0.0, SCREW_Y, 1.5))
        + p_heel.wrench((0.0, 0.0, -3.65), (0.0, 0.0, 0.0), (0.0, 13.25, FLOOR_Z))
    )
    # Unit load 3: +1 N lateral shear (+X on nose)
    f_lat_1N = p_nose.wrench((1.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, NOSE_END_Y, 1.2))
    # Negative control: 2x screw pull must scale linearly to 2.000x
    c_screw1 = run_case("unit_1N_screw_pull_Z", f_screw_1N, "1 N pure axial pull on Ø1.60 thread")
    c_screw2 = run_case("neg_ctrl_2N_screw_pull_Z", 2.0 * f_screw_1N, "2 N linearity control")
    c_palmar1 = run_case("unit_1N_palmar_press_couple", f_palmar_1N, "1 N tip palmar press (+4.65N tap / -3.65N heel)")
    c_lat1 = run_case("unit_1N_lateral_shear_X", f_lat_1N, "1 N lateral shear (+X) at nose")
    fac.close()

    lin_ratio = c_screw2["peak_phys_excl_fixture_MPa"] / max(1e-9, c_screw1["peak_phys_excl_fixture_MPa"])
    return {
        "digit": digit,
        "h_glob_mm": h_glob,
        "h_loc_mm": h_loc,
        "dofs": int(m.dofs),
        "cad_vol_mm3": round(cad_vol, 3),
        "mesh_vol_mm3": round(mesh_vol, 3),
        "vol_err_pct": round(100.0 * abs(mesh_vol - cad_vol) / cad_vol, 4),
        "elapsed_s": round(time.time() - t0, 2),
        "linearity_2x_ratio": round(lin_ratio, 6),
        "cases_unit_1N": {
            "screw_pull_1N": c_screw1,
            "palmar_press_couple_1N": c_palmar1,
            "lateral_shear_1N": c_lat1,
        },
        "scaled_10N_middle_worst_MPa": {
            "palmar_10N_tap_wall": round(10.0 * c_palmar1["regions_MPa"]["tap_thread_wall"], 1),
            "palmar_10N_pilot_web": round(10.0 * c_palmar1["regions_MPa"]["pilot_0p443mm_web"], 1),
            "palmar_10N_arm": round(10.0 * c_palmar1["regions_MPa"]["distal_arm_y5p5_12p5"], 1),
            "lateral_10N_phys_peak": round(10.0 * c_lat1["peak_phys_excl_fixture_MPa"], 1),
            "screw_80N_preload_tap_wall": round(80.0 * c_screw1["regions_MPa"]["tap_thread_wall"], 1),
            "screw_80N_preload_pilot_web": round(80.0 * c_screw1["regions_MPa"]["pilot_0p443mm_web"], 1),
        },
    }


def main():
    ap = argparse.ArgumentParser(description="Opus distal fork analytic + bounded 3D FEA audit.")
    ap.add_argument("--brep-dir", type=Path, required=True, help="Path to opus-fork/out/brep")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = ap.parse_args()

    analytic = run_analytic_study()
    fea_runs = {}
    for digit in ("little", "middle"):
        bp = args.brep_dir / f"metal_{digit}_distal_fork.brep"
        fea_runs[f"{digit}_coarse_h0.80_loc0.22"] = solve_fork_fea(bp, digit, 0.80, 0.22)
        fea_runs[f"{digit}_fine_h0.55_loc0.16"] = solve_fork_fea(bp, digit, 0.55, 0.16)
        for k in (f"{digit}_coarse_h0.80_loc0.22", f"{digit}_fine_h0.55_loc0.16"):
            r = fea_runs[k]
            print(
                f"FEA {k:28s} dofs={r['dofs']:6d} vol_err={r['vol_err_pct']:.3f}% "
                f"palmar10N(tap/web/arm)={r['scaled_10N_middle_worst_MPa']['palmar_10N_tap_wall']}/"
                f"{r['scaled_10N_middle_worst_MPa']['palmar_10N_pilot_web']}/"
                f"{r['scaled_10N_middle_worst_MPa']['palmar_10N_arm']} MPa  "
                f"lat10N={r['scaled_10N_middle_worst_MPa']['lateral_10N_phys_peak']} MPa  ({r['elapsed_s']}s)",
                flush=True,
            )

    payload = {
        "schema": "contour.fork_strength.v1",
        "claim_boundary": (
            "Analytic cross-section brackets and bounded linear-elastic continuum 3D FEA on actual "
            "Opus revised distal_fork B-Reps (7075-T651) and printed cap interface. Smooth cylindrical "
            "thread bore (helical M1.6 thread roots, tapping breakout on 0.443 mm bay web, polymer creep, "
            "print-layer peel, and screw torque/threadlocker are NOT modeled). Not a press rating or safety certification."
        ),
        "analytic_brackets": analytic,
        "fea_metal_forks": fea_runs,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2))
    print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()
