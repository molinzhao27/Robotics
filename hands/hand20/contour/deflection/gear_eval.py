"""Evaluate actual CAD bevel-gear pairs under measured FEA 6-DOF relative transforms.

Reuses the exact exported index_mcp bevel-gear pair STEP geometry (no involute
approximation), tessellated to 0.5 um chord error via manifold3d, and evaluates:
  1. Unloaded nominal regression (exact B-rep centered clearance + manifold3d backlash).
  2. Mac independent tolerance threshold regression controls (pinion/gear axial,
     both axial, hypoid dz, closing shaft angle) and guaranteed bilateral-jam
     negative controls.
  3. Full 6-DOF measured FEA relative transforms (pinion seat relative to cheek
     bush bores) across all signed load cases, boundary conditions, mesh sizes,
     and materials (17-4PH H900 vs 7075-T651).
  4. Distinction between:
       - CLEAR: zero overlap at nominal phasing (e = 0), positive free rock.
       - SINGLE_FLANK_ENGAGEMENT: overlap at e = 0, but a shifted free window
         exists (normal elastic tooth windup / transmission-error shift, NOT a jam).
       - BILATERAL_JAM: no free gear-rock angle exists; simultaneous two-flank binding.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import cadquery as cq
import manifold3d as mf
import numpy as np

HEEL_R_MM = 5.0 * math.sqrt(2.0)  # 7.0710678 mm pitch cone heel distance
CONTACT_VOL_MM3 = 2.0e-7          # overlap volume threshold (mm^3)


def rot_xyz_deg(rx_deg: float = 0.0, ry_deg: float = 0.0, rz_deg: float = 0.0) -> np.ndarray:
    """Intrinsic small-angle / Euler XYZ rotation matrix (3x3)."""
    rx, ry, rz = map(math.radians, (rx_deg, ry_deg, rz_deg))
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def normal_heel_mm(play_deg: float, R: float = HEEL_R_MM) -> float:
    """Convert gear rotation (deg) to normal backlash along line of action at heel."""
    return math.radians(play_deg) * R * math.cos(math.radians(20.0)) * math.sin(math.pi / 4.0)


def shape_to_manifold(shape: cq.Shape, tol: float = 0.0005, ang: float = 0.25) -> mf.Manifold:
    v, f = shape.tessellate(tol, ang)
    v = np.array([p.toTuple() for p in v], dtype=np.float64)
    f = np.array(f, dtype=np.int64)
    _, idx, inv = np.unique(np.round(v, 7), axis=0, return_index=True, return_inverse=True)
    v = v[idx]
    f = inv.reshape(-1)[f]
    keep = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[keep]
    m = mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f.astype(np.uint64)))
    if m.status() != mf.Error.NoError:
        raise RuntimeError(f"Manifold error: {m.status()}")
    return m


def load_pair_shapes(pair_step: Path | None, gears_dir: Path | None) -> tuple[cq.Shape, cq.Shape, str]:
    if pair_step is not None:
        solids = cq.importers.importStep(str(pair_step)).solids().vals()
        if len(solids) != 2:
            raise ValueError(f"Expected 2 solids in {pair_step}, got {len(solids)}")
        pinion, gear = sorted(solids, key=lambda s: s.BoundingBox().xmax)
        return pinion, gear, pair_step.name
    if gears_dir is not None:
        import sys
        sys.path.insert(0, str(gears_dir))
        import miter  # type: ignore
        parts = {p.name: p.shape for p in miter.drive("index_mcp")}
        p_s = parts["pinion"].val() if hasattr(parts["pinion"], "val") else parts["pinion"]
        g_s = parts["joint_gear"].val() if hasattr(parts["joint_gear"], "val") else parts["joint_gear"]
        return p_s, g_s, "miter.drive('index_mcp')"
    raise ValueError("Provide either --pair-step or --gears-dir")


def brep_centered_min_dist(pinion: cq.Shape, gear: cq.Shape, q_deg: float) -> dict:
    """Exact OCCT B-rep minimum distance at nominal centered phasing q_deg."""
    O = cq.Vector(0, 0, 0)
    cut = (
        cq.Workplane()
        .box(20.0, 5.6, 20.0, centered=(True, False, True))
        .translate((0.0, -5.6, 0.0))
        .val()
    )
    p_trim = pinion.intersect(cut)
    a = p_trim.rotate(O, cq.Vector(0, 1, 0), -q_deg)
    b = gear.rotate(O, cq.Vector(1, 0, 0), -q_deg)
    d = float(a.distance(b))
    vol = float(a.intersect(b).Volume())
    return {"q_deg": q_deg, "brep_min_dist_mm": round(d, 6), "brep_overlap_mm3": round(vol, 9)}


class GearMeshEvaluator:
    def __init__(self, pair_step: Path | None = None, gears_dir: Path | None = None):
        t0 = time.time()
        self.pinion_shape, self.gear_shape, self.source_label = load_pair_shapes(pair_step, gears_dir)
        self.p_base = shape_to_manifold(self.pinion_shape).trim_by_plane((0.0, 1.0, 0.0), -5.6)
        self.g_base = shape_to_manifold(self.gear_shape).trim_by_plane((1.0, 0.0, 0.0), 3.2)
        self.init_s = time.time() - t0

    def _zone(self, q_deg: float, R_rel: np.ndarray, t_rel: np.ndarray) -> tuple[mf.Manifold, mf.Manifold]:
        # Roll gears to flexion angle q_deg first, then apply relative rigid-body
        # deflection (pinion frame relative to gear frame) about cone apex (0,0,0).
        M = np.zeros((3, 4), dtype=np.float64)
        M[:, :3] = R_rel
        M[:, 3] = t_rel
        P = self.p_base.rotate((0.0, -q_deg, 0.0)).transform(M)
        G = self.g_base.rotate((-q_deg, 0.0, 0.0))
        for n, h in (((1, 0, 0), 2.4), ((0, -1, 0), 2.4), ((0, 0, 1), -2.6), ((0, 0, -1), -2.6)):
            P = P.trim_by_plane(n, h)
        for n, h in (((1, 0, 0), 2.0), ((0, -1, 0), 1.6), ((0, 0, 1), -3.4), ((0, 0, -1), -3.4)):
            G = G.trim_by_plane(n, h)
        return P, G

    @staticmethod
    def _hit(P: mf.Manifold, G: mf.Manifold, e_deg: float) -> tuple[bool, mf.Manifold]:
        ov = P ^ G.rotate((-e_deg, 0.0, 0.0))
        return ov.volume() > CONTACT_VOL_MM3, ov

    def evaluate(
        self,
        q_deg: float,
        R_rel: np.ndarray,
        t_rel: np.ndarray,
        span_deg: float = 1.5,
        tol_deg: float = 4.0e-4,
    ) -> dict:
        P, G = self._zone(q_deg, R_rel, t_rel)
        hit0, ov0 = self._hit(P, G, 0.0)
        vol0 = float(ov0.volume())

        center = None
        if not hit0:
            center = 0.0
        else:
            # Search for any backlash-free window across [-span, +span]
            for e in np.linspace(-span_deg, span_deg, 121):
                if not self._hit(P, G, float(e))[0]:
                    center = float(e)
                    break

        if center is None:
            return {
                "q_deg": q_deg,
                "status": "BILATERAL_JAM",
                "overlap_at_e0_mm3": round(vol0, 9),
                "lo_deg": None,
                "hi_deg": None,
                "center_shift_deg": None,
                "total_play_deg": 0.0,
                "normal_heel_backlash_mm": 0.0,
                "min_gap_at_center_mm": 0.0,
                "contact_r_mm": None,
            }

        bounds = []
        r_ranges = []
        for sg in (-1.0, 1.0):
            a = center
            w = 0.24
            b = center + sg * w
            while not self._hit(P, G, b)[0]:
                a = b
                w *= 2.0
                b = center + sg * w
                if w > 4.0:
                    break
            while abs(b - a) > tol_deg:
                m = 0.5 * (a + b)
                if self._hit(P, G, m)[0]:
                    b = m
                else:
                    a = m
            e_edge = 0.5 * (a + b)
            bounds.append(e_edge)
            _, ov_edge = self._hit(P, G, b + sg * 0.02)
            verts = ov_edge.to_mesh64().vert_properties[:, :3]
            if len(verts) > 0:
                R = np.linalg.norm(verts, axis=1)
                r_ranges.append([round(float(R.min()), 3), round(float(R.max()), 3)])
            else:
                r_ranges.append(None)

        lo, hi = float(bounds[0]), float(bounds[1])
        play_deg = max(0.0, hi - lo)
        c_mid = 0.5 * (lo + hi)
        gap_mid = float(P.min_gap(G.rotate((-c_mid, 0.0, 0.0)), 0.05))
        status = "SINGLE_FLANK_ENGAGEMENT" if hit0 else "CLEAR"
        return {
            "q_deg": q_deg,
            "status": status,
            "overlap_at_e0_mm3": round(vol0, 9),
            "lo_deg": round(lo, 5),
            "hi_deg": round(hi, 5),
            "center_shift_deg": round(c_mid, 5),
            "total_play_deg": round(play_deg, 5),
            "normal_heel_backlash_mm": round(normal_heel_mm(play_deg), 5),
            "min_gap_at_center_mm": round(gap_mid, 5),
            "contact_r_mm": r_ranges,
        }


def run_controls(ev: GearMeshEvaluator, q_deg: float = 45.0) -> dict:
    """Regression against Mac independent tolerance check + negative jam controls."""
    I = np.eye(3)
    specs = {
        "nominal_unloaded": (I, np.array([0.0, 0.0, 0.0]), "Exact unloaded nominal"),
        "mac_pinion_toward_apex_0.0319": (I, np.array([0.0, 0.0319, 0.0]), "Mac first-flank: pinion +0.0319 mm"),
        "mac_gear_toward_apex_0.0385": (I, np.array([0.0385, 0.0, 0.0]), "Mac first-flank: gear -0.0385 mm"),
        "mac_both_toward_apex_0.0222": (I, np.array([0.0222, 0.0222, 0.0]), "Mac first-flank: both 0.0222 mm"),
        "mac_hypoid_dz_pos_0.0115": (I, np.array([0.0, 0.0, 0.0115]), "Mac first-flank: hypoid dz +0.0115 mm"),
        "mac_hypoid_dz_neg_0.0115": (I, np.array([0.0, 0.0, -0.0115]), "Mac first-flank: hypoid dz -0.0115 mm"),
        "mac_closing_angle_0.3662": (rot_xyz_deg(rz_deg=0.3662), np.zeros(3), "Mac first-flank: closing +0.3662 deg"),
        "mac_opening_angle_0.3662": (rot_xyz_deg(rz_deg=-0.3662), np.zeros(3), "Opening angle control: -0.3662 deg"),
        "neg_single_flank_hypoid_0.025": (I, np.array([0.0, 0.0, 0.025]), "Negative control: large hypoid single-flank windup"),
        "neg_bilateral_jam_both_0.035": (I, np.array([0.035, 0.035, 0.0]), "Negative control: guaranteed axial bilateral jam"),
        "neg_bilateral_jam_closing_0.60": (rot_xyz_deg(rz_deg=0.60), np.zeros(3), "Negative control: guaranteed angular bilateral jam"),
    }
    out = {}
    for name, (R, t, desc) in specs.items():
        res = ev.evaluate(q_deg, R, t)
        res["description"] = desc
        out[name] = res
    return out


def find_jam_multiplier(ev: GearMeshEvaluator, q_deg: float, R_1x: np.ndarray, t_1x: np.ndarray) -> dict:
    """Scale small-deflection (dtheta, t) to find first-flank and bilateral-jam multipliers."""
    # Extract small rotation vector from R_1x
    # For small rotations, skew(w) = 0.5 * (R - R^T)
    w = np.array([
        0.5 * (R_1x[2, 1] - R_1x[1, 2]),
        0.5 * (R_1x[0, 2] - R_1x[2, 0]),
        0.5 * (R_1x[1, 0] - R_1x[0, 1]),
    ])
    w_deg = np.degrees(w)

    def eval_scale(k: float) -> dict:
        R_k = rot_xyz_deg(k * w_deg[0], k * w_deg[1], k * w_deg[2])
        return ev.evaluate(q_deg, R_k, k * t_1x)

    # Scan up to 100x to locate first-flank engagement and bilateral jam
    first_flank_k = None
    jam_k = None
    for k in (1.0, 2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 20.0, 30.0, 50.0, 75.0, 100.0):
        r = eval_scale(k)
        if first_flank_k is None and r["status"] != "CLEAR":
            first_flank_k = k
        if jam_k is None and r["status"] == "BILATERAL_JAM":
            jam_k = k
            break

    # Refine first_flank_k by bisection if found
    if first_flank_k is not None and first_flank_k > 1.0:
        lo, hi = first_flank_k / 2.0 if first_flank_k > 2.0 else 1.0, first_flank_k
        # ensure lo is CLEAR
        while eval_scale(lo)["status"] != "CLEAR" and lo > 0.1:
            lo *= 0.5
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            if eval_scale(mid)["status"] == "CLEAR":
                lo = mid
            else:
                hi = mid
        first_flank_k = round(0.5 * (lo + hi), 2)

    if jam_k is not None and jam_k > 1.0:
        lo, hi = jam_k / 2.0 if jam_k > 2.0 else 1.0, jam_k
        while eval_scale(lo)["status"] == "BILATERAL_JAM" and lo > 0.1:
            lo *= 0.5
        for _ in range(8):
            mid = 0.5 * (lo + hi)
            if eval_scale(mid)["status"] == "BILATERAL_JAM":
                hi = mid
            else:
                lo = mid
        jam_k = round(0.5 * (lo + hi), 2)

    return {
        "first_flank_multiplier": first_flank_k,
        "bilateral_jam_multiplier": jam_k,
    }


def run_key_of(rv: dict) -> str:
    mat_short = rv["material"].split()[0]
    return f"h{rv['h_mm']:.2f}_{rv['fixture']}_{mat_short}"


def main():
    ap = argparse.ArgumentParser(description="Evaluate CAD bevel gears under FEA 6-DOF relative transforms.")
    ap.add_argument("--pair-step", type=Path, default=None, help="Optional path to index_mcp_pair.step")
    ap.add_argument("--gears-dir", type=Path, default=None, help="Path to hand20/contour/gears containing miter.py")
    ap.add_argument("--transforms", type=Path, required=True, help="Path to fea_transforms.json")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = ap.parse_args()

    t0 = time.time()
    ev = GearMeshEvaluator(pair_step=args.pair_step, gears_dir=args.gears_dir)
    print(f"Loaded and tessellated {ev.source_label} in {ev.init_s:.2f}s", flush=True)

    brep45 = brep_centered_min_dist(ev.pinion_shape, ev.gear_shape, 45.0)
    print(f"Exact B-rep @45deg: {brep45}", flush=True)

    controls_45 = run_controls(ev, 45.0)
    for k, v in controls_45.items():
        print(
            f"CTRL {k:34s} -> {v['status']:24s} play={v['total_play_deg']:.4f} deg "
            f"({v['normal_heel_backlash_mm']*1e3:.2f} um) ov0={v['overlap_at_e0_mm3']:.2e}",
            flush=True,
        )

    fea_data = json.loads(args.transforms.read_text())
    runs_by_key = {run_key_of(rv): rv for rv in fea_data["runs"]}
    fea_eval = {}
    for run_key, run_val in runs_by_key.items():
        fea_eval[run_key] = {
            "h_mm": run_val["h_mm"],
            "fixture": run_val["fixture"],
            "material": run_val["material"],
            "cases_q45": {},
            "cases_q0": {},
        }
        for case_name, cdata in run_val["cases"].items():
            rel = cdata["relative_at_apex"]
            dth = rel["dtheta_xyz_deg"]
            R_rel = rot_xyz_deg(dth[0], dth[1], dth[2])
            t_rel = np.array(rel["dt_xyz_mm"], dtype=np.float64)
            res45 = ev.evaluate(45.0, R_rel, t_rel)
            fea_eval[run_key]["cases_q45"][case_name] = res45
            if run_key in ("h0.13_bonded_legs_17-4PH", "h0.18_screws_only_17-4PH", "h0.18_bonded_legs_7075-T651"):
                fea_eval[run_key]["cases_q0"][case_name] = ev.evaluate(0.0, R_rel, t_rel)
            print(
                f"FEA  {run_key:28s} {case_name:22s} -> {res45['status']:24s} "
                f"play={res45['total_play_deg']:.4f} deg ({res45['normal_heel_backlash_mm']*1e3:.2f} um)",
                flush=True,
            )

    # Multiplier margins to first-flank contact and bilateral jam on governing runs
    margins = {}
    for run_key in (
        "h0.13_bonded_legs_17-4PH",
        "h0.18_screws_only_17-4PH",
        "h0.18_rigid_rear_17-4PH",
        "h0.18_bonded_legs_7075-T651",
    ):
        if run_key not in runs_by_key:
            continue
        margins[run_key] = {}
        for case_name, cdata in runs_by_key[run_key]["cases"].items():
            rel = cdata["relative_at_apex"]
            dth = rel["dtheta_xyz_deg"]
            R_rel = rot_xyz_deg(dth[0], dth[1], dth[2])
            t_rel = np.array(rel["dt_xyz_mm"], dtype=np.float64)
            margins[run_key][case_name] = find_jam_multiplier(ev, 45.0, R_rel, t_rel)
            print(f"MARGIN {run_key:28s} {case_name:22s}: {margins[run_key][case_name]}", flush=True)

    payload = {
        "gear_source": ev.source_label,
        "heel_cone_distance_mm": round(HEEL_R_MM, 5),
        "brep_nominal_q45": brep45,
        "controls_q45": controls_45,
        "fea_eval": fea_eval,
        "compliance_multipliers_q45": margins,
        "elapsed_s": round(time.time() - t0, 2),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2))
    print(f"Wrote {args.out} in {payload['elapsed_s']:.1f}s", flush=True)


if __name__ == "__main__":
    main()
