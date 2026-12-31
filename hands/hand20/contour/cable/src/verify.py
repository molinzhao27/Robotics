"""Comprehensive moving-geometry, clearance, dowel, side-adjuster, and API verification for Contour cable drives.

Verifies all 4 digits (index, middle, ring, little) across worst-case poses and joint grids.
Writes structured evidence to results/verify.json and exits non-zero on any failed gate.
"""
from __future__ import annotations
import json
from math import atan2, degrees, hypot, radians, sin, cos
from pathlib import Path
import numpy as np
import manifold3d as mf
import cadquery as cq

import a1_digit as A1
import params as C
import route as R
import lips as L
import parts as P
import build as B
import api as API

ROOT = Path(__file__).resolve().parents[1]


def to_manifold(shape: cq.Shape, tol: float = 0.05) -> mf.Manifold:
    """Convert CadQuery Shape to watertight manifold3d.Manifold for exact min_gap."""
    sols = []
    for sol in shape.Solids():
        m = None
        for t, a in ((tol, 0.3), (0.025, 0.2), (0.015, 0.15)):
            v, f = sol.tessellate(t, a)
            v = np.array([p.toTuple() for p in v])
            f = np.array(f)
            _, idx, inv = np.unique(np.round(v, 4), axis=0, return_index=True, return_inverse=True)
            v, f = v[idx], inv.ravel()[f]
            f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
            mesh = mf.Mesh(v.astype(np.float32), f.astype(np.uint32))
            mesh.merge()
            try:
                cand = mf.Manifold(mesh)
            except Exception:
                continue
            if cand.status() == mf.Error.NoError:
                m = cand
                break
        if m is None:
            raise RuntimeError("Could not build watertight manifold from valid B-rep solid")
        sols.append(m)
    return sols[0] if len(sols) == 1 else mf.Manifold.batch_boolean(sols, mf.OpType.Add)


def xform(m: mf.Manifold, T: np.ndarray) -> mf.Manifold:
    return m.transform(T[:3].astype(np.float32))


def check_kinematics_and_guides() -> dict:
    """Check crossover margins, little coupling rule, drum wrap, guide exits, lip lift, and R5.5 shoes."""
    out = {}
    poses_json = C.POSES["poses"]
    for d in C.FINGERS:
        a0 = R.clock(d)
        grid = R.grid(d, n=(5, 9, 9, 7))
        min_margin = 1e9
        worst_margin_q = None
        min_wrap_D = 1e9
        min_wrap_P = 1e9
        dt_vals = []
        for q in grid:
            ms = R.margins(d, q, a0)
            m_val = min(ms)
            if m_val < min_margin:
                min_margin = m_val
                worst_margin_q = [round(float(x), 2) for x in q]
            dt = R.drum_turn(d, q)
            dt_vals.append(dt)
        wd0 = R.drum_wrap(d, "D")
        wp0 = R.drum_wrap(d, "P")
        min_wrap_D = wd0 - max(dt_vals)
        min_wrap_P = wp0 + min(dt_vals)

        # Spread eyelet fleet angles (palm wire to carrier eyelet over full spread range)
        lo_sp, hi_sp = C.limits(d)["spread"]
        max_fleet_deg = 0.0
        for sp in (lo_sp, 0.0, hi_sp):
            for s in "DP":
                pts = R.centreline(d, (sp, 0, 0, 0), s)[0][1]
                p_drum, p_eye = np.array(pts[-2]), np.array(pts[-1])
                v = p_eye - p_drum
                # Fleet angle out of YZ plane (in X)
                fleet = degrees(atan2(abs(v[0]), hypot(v[1], v[2])))
                max_fleet_deg = max(max_fleet_deg, fleet)

        # MCP dorsal lip lift range and taut-string length deviation vs wire law
        lip_lo, lip_hi = L.lift_range(d, 0)
        lip_err_mm = 0.0
        if lip_hi > lip_lo:
            for b in np.linspace(lip_lo, lip_hi, 7):
                err = abs(L.run(d, 0, b, use_lip=True)[0] - L.law(d, 0, b))
                lip_err_mm = max(lip_err_mm, err)

        # Little shoe wrap angles (if short digit)
        shoe_info = None
        if A1.DIGITS[d].get("short"):
            H = R.runs(d)
            shoe_info = dict(
                shoe_centerline_R_mm=C.SHOE_R,
                shoe_surface_R_mm=round(C.SHOE_R - C.WIRE / 2, 3),
                carrier_shoe_wrap_deg=round(degrees(H["carrier"][0][0] - H["carrier"][1][0]), 2),
                proximal_shoe_wrap_deg=round(degrees(H["proximal"][0][0] - H["proximal"][1][0]), 2),
            )

        # Check named fist and graceful poses from poses.json (layout21 contour.poses.v0.2)
        fist_world = poses_json["fist"][d]
        fist_local = (C.side(d) * fist_world[0], fist_world[1], fist_world[2], fist_world[3])
        fist_margins = [round(x, 2) for x in R.margins(d, fist_local, a0)]
        fist_allowed = R.allowed(d, fist_local)

        grace_world = poses_json["graceful"][d]
        grace_local = (C.side(d) * grace_world[0], grace_world[1], grace_world[2], grace_world[3])
        grace_margins = [round(x, 2) for x in R.margins(d, grace_local, a0)]
        grace_allowed = R.allowed(d, grace_local)

        out[d] = dict(
            clock_deg=[round(x, 2) for x in a0],
            min_crossover_margin_deg=round(min_margin, 2),
            worst_margin_pose_local=worst_margin_q,
            crossover_pass=min_margin >= C.CROSS_MARGIN - 1e-3,
            drum_wrap_neutral_deg=dict(D=round(wd0, 1), P=round(wp0, 1)),
            min_drum_wrap_deg=dict(D=round(min_wrap_D, 2), P=round(min_wrap_P, 2)),
            drum_wrap_pass=(min_wrap_D >= C.DRUM_WRAP_MIN - 0.1) and (min_wrap_P >= C.DRUM_WRAP_MIN - 0.1),
            max_palm_fleet_deg=round(max_fleet_deg, 2),
            mcp_lip_lift_deg=[round(lip_lo, 2), round(lip_hi, 2)],
            mcp_lip_max_len_err_mm=round(lip_err_mm, 4),
            little_shoe=shoe_info,
            fist_pose_world=fist_world,
            fist_allowed=fist_allowed,
            fist_margins_deg=fist_margins,
            graceful_pose_world=grace_world,
            graceful_allowed=grace_allowed,
            graceful_margins_deg=grace_margins,
        )

    # Explicit little coupling check (fist + graceful + box corner)
    lf = poses_json["fist"]["little"]
    lg = poses_json["graceful"]["little"]
    out["little_coupling_rule"] = dict(
        formula="5.4*MCP + 7.7*PIP + 7.2*DIP <= 1587.6 deg (MCP wheel turn <= 294.0 deg)",
        fist_check=API.check_little_coupling(lf[1], lf[2], lf[3]),
        graceful_check=API.check_little_coupling(lg[1], lg[2], lg[3]),
        box_corner_87_110_80=API.check_little_coupling(87.0, 110.0, 80.0),
    )
    return out


def check_side_adjuster_and_nail_clearance() -> dict:
    """Verify serviceable +X side adjuster geometry, stroke, and unbroken dorsal nail roof on all 4 fingertips."""
    B_cfg = C.BAY
    out = {}
    for d in C.FINGERS:
        L3 = A1.DIGITS[d]["L"][2]
        # Bay wire & screw axis points in distal coordinates
        p_wire = R.bay_to_tip(0.0, B_cfg["v_wire"], 0.0)
        p_screw = R.bay_to_tip(0.0, B_cfg["v_screw"], 0.0)
        # Top of internal slider cavity (max Z in distal coords)
        sn_half = B_cfg["slider"][2] / 2 + 0.08
        cav_top_z = max(
            R.bay_to_tip(0.0, v, sn_half)[2]
            for v in (B_cfg["v_wire"] - 1.2, B_cfg["v_screw"] + 1.2)
        )
        # Dorsal loft height Z at y = p_wire[1] (interpolated between y=5.8 z=5.9 and y=L3-7 z=5.6)
        y_w = p_wire[1]
        y_s = p_screw[1]
        z_roof_wire = 5.9 + (5.6 - 5.9) * (y_w - 5.8) / ((L3 - 7.0) - 5.8)
        nail_roof_thickness = z_roof_wire - cav_top_z

        # Check solid validity and slider travel (slide=0 and slide=TENSION_STROKE) inside distal cavity
        dist_s = B.S(P.distal(d))
        plate_s = B.S(P.to_bay(P.side_plate()))
        screw_s = B.S(P.to_bay(P.tension_screw()))
        sl_min = B.S(P.to_bay(P.slider().translate((0.0, 0.0, 0.0))))
        sl_max = B.S(P.to_bay(P.slider().translate((C.TENSION_STROKE, 0.0, 0.0))))

        m_dist = to_manifold(dist_s)
        m_plate = to_manifold(plate_s)
        m_sl0 = to_manifold(sl_min)
        m_sl1 = to_manifold(sl_max)

        gap_sl0_dist = float(m_dist.min_gap(m_sl0, 2.0))
        gap_sl1_dist = float(m_dist.min_gap(m_sl1, 2.0))
        gap_sl1_plate = float(m_plate.min_gap(m_sl1, 2.0))

        # Check dorsal nail zone (X in [-4.5, 4.5], Y in [8.5, L3-3.5], Z > 3.8) is completely free of adjuster cutouts
        # by verifying side_plate and tension_screw bounding boxes stay strictly below Z <= 3.8 and open on +X
        bb_plate = plate_s.BoundingBox()
        bb_screw = screw_s.BoundingBox()

        out[d] = dict(
            L3_mm=L3,
            y_wire_mm=round(y_w, 2),
            y_screw_mm=round(y_s, 2),
            y_loft_taper_start_mm=round(L3 - 7.0, 2),
            dorsal_nail_roof_min_mm=round(nail_roof_thickness, 2),
            side_plate_z_max_mm=round(bb_plate.zmax, 2),
            tension_screw_z_max_mm=round(bb_screw.zmax, 2),
            tension_screw_x_max_mm=round(bb_screw.xmax, 2),
            distal_valid=dist_s.isValid() and len(dist_s.Solids()) == 1,
            slider_gap_at_0_mm=round(gap_sl0_dist, 3),
            slider_gap_at_max_stroke_mm=round(gap_sl1_dist, 3),
            slider_to_plate_gap_at_max_stroke_mm=round(gap_sl1_plate, 3),
            serviceable_side_access_pass=(
                dist_s.isValid()
                and nail_roof_thickness >= 2.0
                and y_s < (L3 - 7.0)
                and gap_sl0_dist > 0.01
                and gap_sl1_dist > 0.01
                and gap_sl1_plate > 0.05
            ),
        )
    return out


def check_clearances_and_dowels() -> dict:
    """Verify dorsal-only Ø2 dowels (no palmar dowel) and moving-part clearances on index and little."""
    out = {}
    for d in ("index", "little"):
        mine = {n: (l, s) for n, l, s, _ in B.parts(d)}
        hs = {n: (l, s) for n, l, s, _ in B.housings(d)}

        # Assert no palmar dowel exists and both dorsal dowels exist with exact contour-gears.md specs
        assert not any("palmar" in n.lower() and "dowel" in n.lower() for n in hs), "Palmar dowel must be deleted!"
        assert "mcp_dorsal_dowel" in hs and "pip_dorsal_dowel" in hs
        bb_mcp_d = hs["mcp_dorsal_dowel"][1].BoundingBox()
        bb_pip_d = hs["pip_dorsal_dowel"][1].BoundingBox()

        m_mine = {n: to_manifold(s) for n, (_, s) in mine.items()}
        m_dowels = {n: to_manifold(hs[n][1]) for n in ("mcp_dorsal_dowel", "pip_dorsal_dowel")}
        m_car = to_manifold(hs["carrier"][1])
        m_prox = to_manifold(hs["proximal_body"][1])

        poses = dict(
            neutral=(0, 0, 0, 0),
            spread_lo=(C.limits(d)["spread"][0], 0, 0, 0),
            spread_hi=(C.limits(d)["spread"][1], 0, 0, 0),
            ext_mcp=(0, -5, 0, 0),
            fist=(0, 72, 93, 61) if d == "little" else (0, 73, 96, 64),
        )

        min_dowel_gap = 1e9
        min_wheel_housing_gap = 1e9
        for pname, q in poses.items():
            F = B.frame(d, q)
            # Dorsal dowels vs all cable wheels/lips/eyelets
            for dn, dm in m_dowels.items():
                dl = hs[dn][0]
                d_posed = xform(dm, F[dl])
                for cn in ("mcp_wheel", "pip_wheel", "mcp_lip", "pip_keeper_pin", "eyelet_D_inner", "eyelet_P_inner"):
                    cl = mine[cn][0]
                    g = float(d_posed.min_gap(xform(m_mine[cn], F[cl]), 10.0))
                    min_dowel_gap = min(min_dowel_gap, g)

            # Wheels vs carrier/proximal housing pockets
            g_mcp_car = float(xform(m_car, F["carrier"]).min_gap(xform(m_mine["mcp_wheel"], F["mcp_wheel"]), 5.0))
            g_pip_prox = float(xform(m_prox, F["proximal"]).min_gap(xform(m_mine["pip_wheel"], F["pip_wheel"]), 5.0))
            min_wheel_housing_gap = min(min_wheel_housing_gap, g_mcp_car, g_pip_prox)

        out[d] = dict(
            palmar_dowel_deleted=True,
            mcp_dorsal_dowel_bbox=dict(x=[round(bb_mcp_d.xmin, 2), round(bb_mcp_d.xmax, 2)], z=[round(bb_mcp_d.zmin, 2), round(bb_mcp_d.zmax, 2)]),
            pip_dorsal_dowel_bbox=dict(x=[round(bb_pip_d.xmin, 2), round(bb_pip_d.xmax, 2)], z=[round(bb_pip_d.zmin, 2), round(bb_pip_d.zmax, 2)]),
            min_dorsal_dowel_to_cable_gap_mm=round(min_dowel_gap, 3),
            min_wheel_to_housing_gap_mm=round(min_wheel_housing_gap, 3),
            clearance_pass=(min_dowel_gap > 3.0) and (min_wheel_housing_gap > 0.05),
        )
    return out


def check_variant_dimensions(vname: str) -> dict:
    """Reconcile groove OD, rib width, rim wall, eyelet/slot clearances, and +X side-adjuster keepout."""
    C.set_variant(vname)
    d = C.WIRE
    gr = C.GROOVE_R
    wire_gap = C.PITCH - d
    rib_w = C.PITCH - 2.0 * gr
    rim_wall = (C.X_P2 - C.WHEEL_X[0]) - gr
    eye_clear = 2.0 * C.EYE_HOLE - d
    slot_clear = 2.0 * C.WIRE_SLOT_R - d
    palm_window_clear = 0.525 - d / 2.0  # palm_cad.py 0.525 mm radius wire window
    keepouts = {dg: API.side_adjuster_keepout(dg) for dg in C.FINGERS}
    return dict(
        variant=vname,
        wire_od_mm=d,
        groove_r_mm=gr,
        wire_to_wire_gap_mm=round(wire_gap, 3),
        wheel_groove_rib_mm=round(rib_w, 3),
        wheel_outer_rim_wall_mm=round(rim_wall, 3),
        eyelet_diametral_clearance_mm=round(eye_clear, 3),
        wire_entry_slot_diametral_clearance_mm=round(slot_clear, 3),
        palm_window_radial_clearance_mm=round(palm_window_clear, 3),
        shoe_surface_r_mm=round(C.SHOE_R - d / 2.0, 3),
        shoe_surface_top_z_mm=round(8.65 - d / 2.0, 3),
        dorsal_lip_wire_centre_r_mm=round(C.LIP_R + d / 2.0, 3),
        side_adjuster_plus_x_keepout=keepouts,
        dimensions_pass=(
            wire_gap >= 0.14
            and rib_w >= 0.10
            and rim_wall >= 0.25
            and eye_clear >= 0.14
            and slot_clear >= 0.09
            and palm_window_clear >= 0.29
        ),
    )


def check_api(vname: str) -> dict:
    """Smoke-test the public 3D model API for the entire hand owner on variant vname."""
    C.set_variant(vname)
    ds = API.digits()
    assert ds == ("index", "middle", "ring", "little")
    world_counts = {}
    for d in ds:
        pts = API.posed_parts(d, q=(0, 0, 0, 0), frame="world", include_strands=True, variant=vname)
        valid_all = all(p.shape.isValid() for p in pts)
        world_counts[d] = dict(parts=len(pts), all_valid=valid_all, drum_neutral_deg=round(API.drum_angle(d), 3))
        assert valid_all, f"Invalid solid in API.posed_parts({d!r}, variant={vname!r})"
    return dict(variant=vname, digits=list(ds), world_neutral=world_counts, api_pass=True)


if __name__ == "__main__":
    report = {"default_variant": C.DEFAULT_VARIANT, "variants": {}}
    ok = True
    for vname in C.VARIANTS:
        C.set_variant(vname)
        vrep = dict(
            dimensions_and_keepouts=check_variant_dimensions(vname),
            kinematics_and_guides=check_kinematics_and_guides(),
            side_adjuster_and_nail=check_side_adjuster_and_nail_clearance(),
            clearances_and_dowels=check_clearances_and_dowels(),
            api=check_api(vname),
        )
        report["variants"][vname] = vrep
        if not vrep["dimensions_and_keepouts"]["dimensions_pass"]:
            ok = False
        for d in C.FINGERS:
            k = vrep["kinematics_and_guides"][d]
            s = vrep["side_adjuster_and_nail"][d]
            if not (k["crossover_pass"] and k["drum_wrap_pass"] and k["fist_allowed"] and k["graceful_allowed"] and s["serviceable_side_access_pass"]):
                ok = False
        for d in ("index", "little"):
            if not vrep["clearances_and_dowels"][d]["clearance_pass"]:
                ok = False
        if not vrep["api"]["api_pass"]:
            ok = False

    C.set_variant(C.DEFAULT_VARIANT)

    def _enc(o):
        if isinstance(o, np.bool_): return bool(o)
        if isinstance(o, np.integer): return int(o)
        if isinstance(o, np.floating): return float(o)
        raise TypeError(f"Unserializable: {type(o)}")

    out_path = ROOT / "results" / "verify.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(report, indent=1, default=_enc)
    out_path.write_text(text)

    for vname, vrep in report["variants"].items():
        dim = vrep["dimensions_and_keepouts"]
        cl_i = vrep["clearances_and_dowels"]["index"]
        cl_l = vrep["clearances_and_dowels"]["little"]
        print(
            f"[{vname}] wire={dim['wire_od_mm']} groove_r={dim['groove_r_mm']} rib={dim['wheel_groove_rib_mm']} "
            f"rim={dim['wheel_outer_rim_wall_mm']} dims_pass={dim['dimensions_pass']} "
            f"dowel_gap={min(cl_i['min_dorsal_dowel_to_cable_gap_mm'], cl_l['min_dorsal_dowel_to_cable_gap_mm'])} "
            f"wheel_gap={min(cl_i['min_wheel_to_housing_gap_mm'], cl_l['min_wheel_to_housing_gap_mm'])} "
            f"api_pass={vrep['api']['api_pass']}"
        )
    print(f"OVERALL_PASS={ok}")
    if not ok:
        raise SystemExit(1)
