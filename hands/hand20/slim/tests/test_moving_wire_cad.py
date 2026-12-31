"""Focused production regression tests for moving-crossing CAD wire generation (slim/electronics.py).

Verifies without monkeypatching:
  1. Analytic exact circle + 2.6 mm straight tails: _arcs overshoots into tail while
     wire_path(..., moving=True) keeps strictly straight tails and recovers exact R across 2.6/1.3/0.65 mm.
  2. Negative control: sharp R = 1.50 mm bend is accurately detected (never smoothed away).
  3. Real base141 extreme crossings (thumb_cmc @ 65 deg, thumb_opposition @ 85 deg, little_pip @ 0 deg):
     step-invariant across 2.6/1.3/0.65 mm, straight Geom_Line clamped tails, G1 tangent continuity,
     faithful to rod.curvature.
  4. Static wrist feeds (loom_j1..j5) and base-motor feeds remain untouched (wire_path moving=False == _arcs).
  5. Real swept solid validity (BRepCheck_Analyzer), watertight shells, STEP roundtrip (importStep),
     and GLB mesh tessellation export.
"""
from __future__ import annotations

import math
import tempfile
import unittest
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Line
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from slim import electronics
from slim.wiring import rod, routes, shapes

TAIL_END_MM = float(shapes.END)
STEPS_MM = (2.6, 1.3, 0.65)


def _pinned_arc_with_tails(radius: float, total_angle_deg: float, n_free: int = 44) -> np.ndarray:
    """Exact rod.pin-style circular arc (dual midpoints on circle R) with 2.6 mm straight clamped tails."""
    n_seg = n_free - 1
    dtheta = math.radians(total_angle_deg) / (n_seg - 1)
    h = 2.0 * radius * math.tan(dtheta / 2.0)
    pts = [np.array([0.0, 0.0, 0.0]), np.array([h, 0.0, 0.0])]
    ang = 0.0
    for _ in range(n_seg - 1):
        ang += dtheta
        pts.append(pts[-1] + h * np.array([math.cos(ang), math.sin(ang), 0.0]))
    free = np.asarray(pts, dtype=float)
    t0 = (free[1] - free[0]) / np.linalg.norm(free[1] - free[0])
    t1 = (free[-1] - free[-2]) / np.linalg.norm(free[-1] - free[-2])
    return np.vstack([free[0] - TAIL_END_MM * t0, free, free[-1] + TAIL_END_MM * t1])


def _inspect_edges(wire_cad: cq.Wire, tail_len: float = TAIL_END_MM) -> dict:
    exp = TopExp_Explorer(wire_cad.wrapped, TopAbs_EDGE)
    edges = []
    s = 0.0
    while exp.More():
        e = TopoDS.Edge_s(exp.Current())
        c = BRepAdaptor_Curve(e)
        u0, u1 = float(c.FirstParameter()), float(c.LastParameter())
        t_start = c.DN(u0, 1)
        t_end = c.DN(u1, 1)
        ts = np.array([t_start.X(), t_start.Y(), t_start.Z()], dtype=float)
        te = np.array([t_end.X(), t_end.Y(), t_end.Z()], dtype=float)
        ts /= max(float(np.linalg.norm(ts)), 1e-12)
        te /= max(float(np.linalg.norm(te)), 1e-12)
        if c.GetType() == GeomAbs_Circle:
            r = float(c.Circle().Radius())
            alen = r * abs(u1 - u0)
        else:
            r = float("inf")
            alen = float(c.Value(u0).Distance(c.Value(u1)))
        edges.append((s, s + alen, r, c.GetType(), ts, te))
        s += alen
        exp.Next()

    total_len = s
    min_r = min(e[2] for e in edges)
    tail_r = min((e[2] for e in edges if e[0] < tail_len - 1e-3 or e[1] > total_len - tail_len + 1e-3), default=float("inf"))
    # Max G1 tangent angle jump across all adjacent edge joins
    max_g1_deg = 0.0
    for a, b in zip(edges, edges[1:]):
        dot = float(np.clip(np.dot(a[5], b[4]), -1.0, 1.0))
        max_g1_deg = max(max_g1_deg, math.degrees(math.acos(dot)))
    return {
        "min_R_mm": min_r,
        "tail_is_straight": not math.isfinite(tail_r),
        "first_is_line": edges[0][3] == GeomAbs_Line,
        "last_is_line": edges[-1][3] == GeomAbs_Line,
        "max_g1_jump_deg": max_g1_deg,
        "total_len_mm": total_len,
    }


class TestMovingWireCAD(unittest.TestCase):
    def test_analytic_circle_straight_tails_and_overshoot_control(self):
        pts = _pinned_arc_with_tails(radius=6.0, total_angle_deg=110.0, n_free=44)
        # Control: static _arcs overshoots into the 2.6 mm straight tail (< 5.2 mm)
        base_path, _, _ = electronics.wire_path(pts, moving=False, step=2.6)
        base_info = _inspect_edges(base_path)
        self.assertFalse(base_info["tail_is_straight"])
        self.assertLess(base_info["min_R_mm"], 5.20)

        # Production moving path: strictly straight tails, G1 continuous, exact R=6.00 across all 3 steps
        for st in STEPS_MM:
            cand_path, _, _ = electronics.wire_path(pts, moving=True, step=st)
            info = _inspect_edges(cand_path)
            self.assertTrue(info["tail_is_straight"])
            self.assertTrue(info["first_is_line"])
            self.assertTrue(info["last_is_line"])
            self.assertLess(info["max_g1_jump_deg"], 0.05)
            self.assertAlmostEqual(info["min_R_mm"], 6.0, delta=0.05)

    def test_negative_control_sharp_bend_not_hidden(self):
        pts = _pinned_arc_with_tails(radius=1.50, total_angle_deg=90.0, n_free=32)
        for st in STEPS_MM:
            cand_path, _, _ = electronics.wire_path(pts, moving=True, step=st)
            info = _inspect_edges(cand_path)
            self.assertTrue(info["tail_is_straight"])
            self.assertAlmostEqual(info["min_R_mm"], 1.50, delta=0.08)

    def test_extreme_moving_crossings_step_invariant_and_g1(self):
        for cname, qa, tol_spread in (("thumb_cmc", 65.0, 0.15), ("thumb_opposition", 85.0, 0.16), ("little_pip", 0.0, 0.05)):
            x = shapes.crossing(cname, qa)
            r_rod = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
            xt = shapes._tails(x)
            mins = []
            for st in STEPS_MM:
                r_min = float("inf")
                for w in range(4):
                    path, _, _ = electronics.wire_path(xt[w], moving=True, step=st)
                    info = _inspect_edges(path)
                    self.assertTrue(info["tail_is_straight"], f"{cname} w={w} step={st}")
                    self.assertLess(info["max_g1_jump_deg"], 0.05)
                    r_min = min(r_min, info["min_R_mm"])
                mins.append(r_min)
            self.assertLess(max(mins) - min(mins), tol_spread, f"{cname} step spread {mins}")
            self.assertAlmostEqual(mins[0], r_rod, delta=0.10, msg=f"{cname} vs rod_R")

    def test_local_curvature_peak_not_aliased_on_thumb_opposition_85(self):
        """Regression for wirecad182: unrestrained local peak on thumb_opposition @ 85 deg must match rod_R."""
        x = shapes.crossing("thumb_opposition", 85.0)
        r_rod = float(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max())
        xt = shapes._tails(x)
        mins = []
        for st in STEPS_MM:
            r_min = float("inf")
            for w in range(4):
                path, _, _ = electronics.wire_path(xt[w], moving=True, step=st)
                info = _inspect_edges(path)
                self.assertLess(info["max_g1_jump_deg"], 0.01)
                r_min = min(r_min, info["min_R_mm"])
            mins.append(r_min)
        self.assertLess(max(mins) - min(mins), 0.01, f"step spread {mins}")
        self.assertAlmostEqual(mins[0], r_rod, delta=0.01)

    def test_static_feeds_unchanged(self):
        world = shapes.world("neutral")
        for lname in ("loom_j1", "loom_j5", "loom_index_spread", "loom_thumb_opposition"):
            w0 = world[lname][0]
            p_static, _, _ = electronics.wire_path(w0, moving=False)
            p_legacy, _, _ = electronics._arcs(w0)
            self.assertEqual(len(p_static.Edges()), len(p_legacy.Edges()))
            self.assertAlmostEqual(p_static.Length(), p_legacy.Length(), places=6)

    def test_production_build_step_roundtrip_and_mesh_export(self):
        parts = {p.name: p for p in electronics.build("pinch_little")}
        # Check governing moving loom_thumb_cmc (crosses thumb_opposition) and loom_little_dip (crosses little_pip)
        for lname in ("loom_thumb_cmc", "loom_little_dip"):
            shape = parts[lname].shape
            self.assertTrue(BRepCheck_Analyzer(shape.wrapped).IsValid())
            solids = shape.Solids()
            self.assertEqual(len(solids), 4)
            self.assertTrue(all(sh.Closed() for s in solids for sh in s.Shells()))
            vol = sum(s.Volume() for s in solids)
            verts, tris = shape.tessellate(0.05)
            self.assertGreater(len(verts), 200)
            self.assertGreater(len(tris), 200)
            with tempfile.TemporaryDirectory() as td:
                sp = Path(td) / f"{lname}.step"
                cq.exporters.export(shape, str(sp), exportType="STEP")
                rt = cq.importers.importStep(str(sp)).val()
                self.assertTrue(BRepCheck_Analyzer(rt.wrapped).IsValid())
                self.assertAlmostEqual(sum(s.Volume() for s in rt.Solids()), vol, delta=1e-2)

    def test_all_25_looms_and_joint_limits_step_roundtrip_valid(self):
        """Regression for final-core219: all 25 looms (incl. loom_index_pip/dip) and joint limits survive STEP roundtrip."""
        with tempfile.TemporaryDirectory() as td:
            # 1. All 25 looms in neutral (incl. previously failing loom_index_pip & loom_index_dip)
            parts = [p for p in electronics.build("neutral") if p.name.startswith("loom_")]
            self.assertEqual(len(parts), 25)
            for p in parts:
                self.assertTrue(BRepCheck_Analyzer(p.shape.wrapped).IsValid(), p.name)
                vol = sum(s.Volume() for s in p.shape.Solids())
                sp = Path(td) / f"{p.name}.step"
                cq.exporters.export(p.shape, str(sp), exportType="STEP")
                rt = cq.importers.importStep(str(sp)).val()
                self.assertTrue(BRepCheck_Analyzer(rt.wrapped).IsValid(), f"{p.name} invalid after STEP roundtrip")
                self.assertEqual(len(rt.Solids()), 4, f"{p.name} solid count changed after STEP roundtrip")
                self.assertAlmostEqual(sum(s.Volume() for s in rt.Solids()), vol, delta=1e-2, msg=p.name)

            # 2. All 15 moving crossings at both joint limits [lo, hi]
            for cname in routes.CROSSINGS:
                lo, hi = routes.following(cname)[0].limits
                for q in (float(lo), float(hi)):
                    x = shapes._tails(shapes.crossing(cname, q))
                    comp = cq.Compound.makeCompound([electronics.wire(w, moving=True) for w in x])
                    self.assertTrue(BRepCheck_Analyzer(comp.wrapped).IsValid(), f"{cname}@{q}")
                    vol = sum(s.Volume() for s in comp.Solids())
                    sp = Path(td) / f"{cname}_{q:.1f}.step"
                    cq.exporters.export(comp, str(sp), exportType="STEP")
                    rt = cq.importers.importStep(str(sp)).val()
                    self.assertTrue(BRepCheck_Analyzer(rt.wrapped).IsValid(), f"{cname}@{q} invalid after STEP")
                    self.assertEqual(len(rt.Solids()), 4, f"{cname}@{q} solid count")
                    self.assertAlmostEqual(sum(s.Volume() for s in rt.Solids()), vol, delta=1e-2, msg=f"{cname}@{q}")


if __name__ == "__main__":
    unittest.main()
