"""Compare HAND20 harness solids with the generated KiCad study and drive frames."""
import csv
from itertools import combinations
import math
from pathlib import Path
import re
import unittest

import cadquery as cq
import numpy as np

from handcad import electronics as ec, palm, transmission
from handcad.core import place
from handcad.skeleton import CONFIG, POSES, delta, drive_frame, drive_stack, joints


ELECTRICAL = Path(__file__).resolve().parents[1] / "electronics"


def _bounds(shape):
    b = shape.BoundingBox()
    return (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax)


def _numbers(pattern, block):
    match = re.search(pattern, block)
    if match is None:
        raise AssertionError(f"Missing KiCad property {pattern}")
    return tuple(map(float, match.group(1).split()))


class HarnessTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parts = ec.build()
        cls.parts = {p.name: p for p in parts}
        cls.count = len(parts)

    def test_solids_and_ownership(self):
        self.assertEqual(self.count, len(self.parts))
        self.assertEqual(self.count, 1 + 10 + 1 + 20 + 25)
        for p in self.parts.values():
            self.assertEqual(p.group, "electronics")
            self.assertTrue(p.shape.isValid(), p.name)
            self.assertEqual(len(p.shape.Solids()), 1, p.name)
            self.assertGreater(p.shape.Volume(), 0, p.name)
        self.assertEqual({p.name for p in self.parts.values() if p.process != "reference"},
                         {"wrist_interposer", "wrist_loom_band"})

    def test_kicad_outline_holes_courtyards_and_exits(self):
        # Read the actual generated footprints, independently of design.py.
        pcb = (ELECTRICAL / "interposer.kicad_pcb").read_text()
        board = self.parts["wrist_interposer"].shape
        thickness, = _numbers(r"\(general\s+\(thickness ([^)]+)", pcb)
        edge, = re.findall(r'\(gr_rect .*?\(layer "Edge.Cuts"\)', pcb)
        start = r"\(start ([^)]+)"
        end = r"\(end ([^)]+)"
        x0, y0 = _numbers(start, edge)
        x1, y1 = _numbers(end, edge)
        np.testing.assert_allclose(_bounds(board),
                                   (x0-100, 100-y1, 10, x1-100, 100-y0, 10+thickness))
        holes = {}
        keepouts = {}
        for fp in pcb.split("(footprint ")[1:]:
            u, v, angle = _numbers(r"\(at ([^)]+)", fp)
            x, y = u - 100, 100 - v
            ref, = re.findall(r'\(fp_text reference "([^"]+)"', fp)
            if ref.startswith("H"):
                self.assertIn('np_thru_hole circle (at 0 0)', fp)
                diameter, = _numbers(r"\(drill ([^)]+)", fp)
                ring, = re.findall(r'\(fp_circle .*?\(layer "F.CrtYd"\)', fp)
                self.assertIn("(center 0 0)", ring)
                holes[x, y] = diameter, math.hypot(*_numbers(end, ring))
                continue
            rect, = re.findall(r'\(fp_rect .*?\(layer "F.CrtYd"\)', fp)
            a, b = _numbers(start, rect)
            c, d = _numbers(end, rect)
            self.assertEqual((a, b), (-c, -d))
            part = self.parts[f"interposer_{ref.lower()}"]
            self.assertTrue(part.meta["keepout"])
            keepouts[ref] = part.shape
            top = 10 + thickness
            np.testing.assert_allclose(_bounds(part.shape), (x+a, y+b, top, x+c, y+d, top+3))
            self.assertEqual(angle, 180 if part.meta["role"] == "digit" else 0)
            cable, = [p.shape for p in self.parts.values() if p.meta.get("role") == "loom"
                      and ref in (p.meta["source"], p.meta["destination"])]
            exit_point = (x, y + (d if angle else b), top + 1)
            self.assertTrue(any(np.allclose(f.Center().toTuple(), exit_point)
                                for f in cable.Faces() if f.geomType() == "PLANE"), ref)
        self.assertEqual(set(holes), set(ec.MOUNTS))
        self.assertEqual(set(holes), set(palm.BOARD_XY))
        self.assertEqual(len(keepouts), 10)
        for (x, y), (diameter, radius) in holes.items():
            self.assertEqual((diameter, radius), (2.4, 2.5))
            drill = cq.Solid.makeCylinder(diameter/2, thickness, (x, y, 10))
            self.assertAlmostEqual(board.intersect(drill).Volume(), 0, places=6)
            head = cq.Solid.makeCylinder(radius, 3, (x, y, 10+thickness))
            for conn in keepouts.values():
                self.assertGreater(conn.distance(head), .99)
        self.assertAlmostEqual(board.Volume(), ((x1-x0)*(y1-y0) -
                               sum(math.pi*(h[0]/2)**2 for h in holes.values())) * thickness)
        self.assertGreater(min(a.distance(b) for a, b in combinations(keepouts.values(), 2)), .59)

    def test_rear_contacts_and_axis_split(self):
        lo, _ = drive_stack(tail_depth=ec.FLAT["nominal_loop_projection"])
        self.assertGreater(lo, drive_stack()[0])
        self.assertAlmostEqual(ec.TAIL_DEPTH, 2)
        for j in joints():
            tap = self.parts[f"tap_{j.name}"]
            flex = self.parts[f"loom_{j.name}"]
            self.assertEqual((tap.link, flex.link), (j.parent, j.parent))
            self.assertTrue(flex.meta["deformable"])
            self.assertEqual(flex.meta["digit"], j.digit)
            self.assertEqual(flex.meta["destination"], j.name)
            local = place(tap.shape, np.linalg.inv(drive_frame(j.name)))
            np.testing.assert_allclose(_bounds(local), (-10.75, -4, -6.1, -9.55, 4, 6.1))
            self.assertLess(flex.shape.distance(tap.shape), 1e-6)
            if j.parent == "palm":
                self.assertEqual(flex.meta["source"], f"J{6 + ec.PORTS.index(j.digit)}")
                continue
            self.assertEqual(flex.meta["source"], j.parent)
            start = drive_frame(j.parent)
            self.assertGreaterEqual(place(flex.shape, np.linalg.inv(start)).BoundingBox().xmin, lo)
            # A cap edge contacts the rear shoe on the rotation axis in every pose.
            edges = [edge.Center().toTuple() for edge in flex.shape.Edges()
                     if abs(edge.Length() - ec.WIDTH) < 1e-6]
            anchor = (-ec.REAR - ec.SHOE, 0, 0, 1)
            self.assertTrue(any(np.allclose(p, (start @ anchor)[:3]) for p in edges))
            for pose in POSES:
                np.testing.assert_allclose(delta(pose)[j.parent] @ start @ anchor,
                                           drive_frame(j.parent, pose) @ anchor, atol=1e-7)

    def test_personal_neighbour_clearance(self):
        hardware = {p.name: p for p in transmission.build()}
        # Closest output screws on the two converging pairs in this snapshot.
        for screw, route in (
            ("index_dip_rotor_screw_5", "loom_middle_dip"),
            ("index_dip_rotor_screw_1", "tap_middle_dip"),
            ("ring_pip_rotor_screw_4", "loom_little_dip"),
            ("ring_pip_rotor_screw_3", "tap_little_dip"),
        ):
            body = hardware[screw].posed("personal").shape
            cable = self.parts[route].posed("personal").shape
            self.assertGreater(body.distance(cable), .4, (screw, route))

    def test_thumb_loop_clears_own_plug(self):
        cable = self.parts["loom_thumb_opposition"].shape
        connector = self.parts["interposer_j6"].shape
        self.assertAlmostEqual(cable.intersect(connector).Volume(), 0, places=5)

    def test_electrical_spans(self):
        # S0 ends at the arm face in CAD. The electrical allowance continues
        # to the bench box, so only the lower bound is meaningful here.
        runs = {p.meta["span"]: p.meta for p in self.parts.values() if "span" in p.meta}
        self.assertEqual(len(runs), 25)
        with (ELECTRICAL / "harness.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual({r["span"] for r in rows}, set(runs))

        def ref(name):
            if name.startswith("J"):
                return name
            return self.parts[f"tap_{name}"].meta["tap"]

        for row in rows:
            run = runs[row["span"]]
            self.assertLess(run["path_mm"], float(row["allowance_mm"]))
            self.assertGreater(run["sampled_min_radius_mm"], 0)
            self.assertGreater(run["excess_over_chord_mm"], 0)
            self.assertEqual(ref(run["destination"]), row["end"].split(".")[0])
            if run["source"] != "wrist":
                self.assertEqual(ref(run["source"]), row["origin"].split(".")[0])

    def test_wrist_band_and_feeds(self):
        band = self.parts["wrist_loom_band"].shape
        np.testing.assert_allclose(_bounds(band), (-11.4, 1.5, 7.7, 11.4, 3.5, 13.1))
        for i, digit in enumerate(ec.PORTS, 1):
            feed = self.parts[f"loom_j{i}"]
            self.assertEqual((feed.link, feed.meta["digit"]), ("palm", digit))
            self.assertLess(feed.shape.distance(band), 1e-6)
            self.assertAlmostEqual(feed.shape.BoundingBox().ymin,
                                   CONFIG["interface"]["wrist_y"][0], places=5)
