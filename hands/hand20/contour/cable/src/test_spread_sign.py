"""Independent executable regression for D_SPREAD_SIGN across all 4 Contour digits.

Independently derives physical slack/tight (D minus P) and drum spool winding directly from
world-frame 3D kinematics in hand20/contour/layout/frames.py (no reliance on route.py's tangent
or differential_audit.py), and tests:
  1. First-principles physical sign: positive drum rotation about world -X pays out D (+Y at top)
     and pulls in P (-Y at bottom).
  2. Live layout/frames.py::drum_angle and cable/src/route.py::drum_turn cancel spread-induced
     (D - P) differential to < 0.01 deg nominal geometric DIP drift across all 4 digits.
  3. Known-wrong baseline control (+0.3*sin(spread)) MUST FAIL by doubling spread-induced DIP
     drift (> 1.9x uncompensated drift) on every digit.
  4. Exact agreement (< 1e-6 deg) between layout/frames.py::drum_angle, cable/src/route.py::drum_turn,
     and cable/src/api.py::drum_angle across all 4 digits and spread/flexion corners.

Distinguishes nominal geometric compensation from unmeasured friction/stretch/load drift.
"""
from __future__ import annotations
import importlib.util
import json
import os
import sys
from math import asin, atan2, cos, degrees, hypot, radians, sin
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import params as C
import route as R
import api as API


def _load_layout_frames():
    candidates = []
    for var in ("CONTOUR_ROOT", "CONTOUR_DIR"):
        if os.environ.get(var):
            candidates.append(Path(os.environ[var]))
    candidates.append(ROOT.parent / "layout")
    for p in candidates:
        if (p / "frames.py").is_file():
            spec = importlib.util.spec_from_file_location("contour_layout_frames_reg", str(p / "frames.py"))
            mod = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = mod
            spec.loader.exec_module(mod)
            return mod, p.resolve()
    raise RuntimeError("Could not locate hand20/contour/layout/frames.py; set CONTOUR_ROOT")


def _world_palm_rail_len(F_mod, layout_cfg: dict, d: str, spread_world_deg: float, strand: str) -> tuple[float, float]:
    """Independent world-frame 3D distance from drum groove tangent to moving spread eyelet + drum tangent angle."""
    m = 1.0 if strand == "D" else -1.0
    s = F_mod.CONFIG["digits"][d]["side"]
    r_drum = F_mod.CONFIG["drum_radius"]
    drum_c = np.array(layout_cfg["drums"][d]["centre"], float)
    # World groove X from layout.json wires_palm (exact drum groove plane in world X)
    lname = "dorsal" if strand == "D" else "palmar"
    xg_world = float(layout_cfg["wires_palm"][d][lname][0][0])

    # Moving spread eyelet in world frame via layout/frames.py::frames(q)
    # In <digit>_spread frame, spread pivot is at origin (0,0,0), so eyelet is at (side*(X_lane - (-6.5)), 0, m*8.9)
    x_lane_local = C.X_D if strand == "D" else C.X_P1
    dx_from_pivot_world = s * (x_lane_local - (-6.5))
    T_spread = F_mod.frames({f"{d}_spread": spread_world_deg})[f"{d}_spread"]
    E_world = (T_spread @ np.array([dx_from_pivot_world, 0.0, m * 8.9, 1.0]))[:3]

    # Outer tangent in YZ plane from drum circle (drum_c[1], m*drum_c[2], r_drum) to (E_world[1], m*E_world[2])
    dy = E_world[1] - drum_c[1]
    dz = m * (E_world[2] - drum_c[2])
    dist_yz = hypot(dy, dz)
    f_rad = atan2(dz, dy) + asin(-r_drum / dist_yz)
    n = (-sin(f_rad), cos(f_rad))
    P_tan = np.array([xg_world, drum_c[1] + r_drum * n[0], m * (m * drum_c[2] + r_drum * n[1])])
    L_3d = float(np.linalg.norm(E_world - P_tan))
    return L_3d, float(f_rad)


def run_regression() -> dict:
    F_mod, layout_dir = _load_layout_frames()
    layout_cfg = json.loads((layout_dir / "config" / "layout.json").read_text())
    r_drum = F_mod.CONFIG["drum_radius"]
    r_dip = C.TIP_R

    # Step 1: Verify spool winding sign in world frame: rot(-X, +theta) moves top (+Z) toward +Y (pays out D)
    top_rot = F_mod.T(axis=(-1, 0, 0), angle=10.0) @ np.array([0.0, 0.0, r_drum, 1.0])
    bot_rot = F_mod.T(axis=(-1, 0, 0), angle=10.0) @ np.array([0.0, 0.0, -r_drum, 1.0])
    assert top_rot[1] > 0.0 and bot_rot[1] < 0.0, "Positive drum angle must pay out D (+Y) and wind in P (-Y)"

    results = {}
    for d in ("index", "middle", "ring", "little"):
        s = F_mod.CONFIG["digits"][d]["side"]
        sp_lo, sp_hi = F_mod.CONFIG["limits"]["spread"][d]
        L_D0, f_D0 = _world_palm_rail_len(F_mod, layout_cfg, d, 0.0, "D")
        L_P0, f_P0 = _world_palm_rail_len(F_mod, layout_cfg, d, 0.0, "P")

        digit_cases = {}
        for sp in (sp_lo, sp_hi):
            L_D, f_D = _world_palm_rail_len(F_mod, layout_cfg, d, sp, "D")
            L_P, f_P = _world_palm_rail_len(F_mod, layout_cfg, d, sp, "P")
            # Geometric rail + drum-tangent change at zero drum rotation (theta_drum = 0):
            dL_D_0 = (L_D - L_D0) + r_drum * (f_D0 - f_D)
            dL_P_0 = (L_P - L_P0) + r_drum * (f_P0 - f_P)

            # Live drum_angle (corrected -s*0.3*sin(sp)/r_drum)
            q_dict = F_mod.pose({f"{d}_spread": sp})
            theta_live = float(F_mod.drum_angle(d, q_dict))
            theta_route = float(R.drum_turn(d, (s * sp, 0.0, 0.0, 0.0)))
            theta_api = float(API.drum_angle(d, (sp, 0.0, 0.0, 0.0)))
            assert abs(theta_live - theta_route) < 1e-6, f"{d}: frames vs route mismatch"
            assert abs(theta_live - theta_api) < 1e-6, f"{d}: frames vs api mismatch"

            # Known-wrong baseline control (+s*0.3*sin(sp)/r_drum)
            theta_wrong = (s * 0.3 * degrees(sin(radians(sp)))) / r_drum

            # With drum rotation theta: D pays out (-r_drum*rad(theta)), P winds in (+r_drum*rad(theta))
            def _eval_theta(th_deg):
                d_D = dL_D_0 - r_drum * radians(th_deg)
                d_P = dL_P_0 + r_drum * radians(th_deg)
                diff = 0.5 * (d_D - d_P)
                return dict(
                    theta_deg=round(th_deg, 4),
                    delta_D_mm=round(d_D, 5),
                    delta_P_mm=round(d_P, 5),
                    D_minus_P_mm=round(d_D - d_P, 5),
                    nominal_geom_dip_drift_deg=round(degrees(diff / r_dip), 4),
                )

            c_zero = _eval_theta(0.0)
            c_live = _eval_theta(theta_live)
            c_wrong = _eval_theta(theta_wrong)

            # Regression assertions:
            # 1) Live corrected sign cancels nominal geometric spread DIP drift to < 0.01 deg
            assert abs(c_live["nominal_geom_dip_drift_deg"]) < 0.01, (
                f"{d} @ spread={sp}: live drift {c_live['nominal_geom_dip_drift_deg']} deg >= 0.01 deg"
            )
            # 2) Known-wrong baseline control MUST worsen drift by > 1.9x uncompensated drift
            assert abs(c_wrong["nominal_geom_dip_drift_deg"]) > 1.9 * abs(c_zero["nominal_geom_dip_drift_deg"]), (
                f"{d} @ spread={sp}: wrong-sign control did not double drift as expected"
            )
            digit_cases[f"spread_{sp:+.0f}deg"] = dict(
                uncompensated=c_zero,
                live_corrected=c_live,
                known_wrong_plus_control=c_wrong,
            )

        # Also verify cross-module agreement at a coupled flexed corner
        q_flex = (sp_hi, 70.0, 90.0, 60.0)
        q_flex_d = F_mod.pose({d: list(q_flex)})
        t1 = float(F_mod.drum_angle(d, q_flex_d))
        t2 = float(R.drum_turn(d, (s * q_flex[0], q_flex[1], q_flex[2], q_flex[3])))
        t3 = float(API.drum_angle(d, q_flex))
        assert abs(t1 - t2) < 1e-6 and abs(t1 - t3) < 1e-6
        results[d] = dict(cases=digit_cases, coupled_corner_agreement_deg=round(max(abs(t1 - t2), abs(t1 - t3)), 8))

    out = dict(
        schema="contour.spread_sign_regression.v0.1",
        status="PASS",
        note="Verifies nominal geometric spread compensation only; actual drift under friction, stretch, and load is unmeasured.",
        digits=results,
    )
    out_path = ROOT / "results" / "spread_sign_regression.json"
    out_path.write_text(json.dumps(out, indent=1))
    print("SPREAD_SIGN_REGRESSION=PASS (4/4 digits verified against known-wrong +0.3*sin control)")
    for d, r in results.items():
        for k, c in r["cases"].items():
            print(
                f"  {d:6s} {k:13s}: uncomp={c['uncompensated']['nominal_geom_dip_drift_deg']:+.4f} deg | "
                f"live={c['live_corrected']['nominal_geom_dip_drift_deg']:+.4f} deg | "
                f"wrong_ctrl={c['known_wrong_plus_control']['nominal_geom_dip_drift_deg']:+.4f} deg"
            )
    return out


if __name__ == "__main__":
    run_regression()
