"""Focused regressions for internal wrist duct-exit flare + unconstrained wrist_feed (wrist223).

Runs directly against slim/palm.py and slim/wiring/wrist_feed.py with zero dependency
on slim/wiring/shapes.npz, verifying coexistence with the Option C Y=50 thumb brace.
"""
from __future__ import annotations

import cadquery as cq
import numpy as np
import pytest
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from slim import electronics, palm
from slim.wiring import rod, simulate, wrist_feed


def _bdist(a: cq.Shape, b: cq.Shape) -> float:
    ex = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    ex.Perform()
    return float(ex.Value())


def _vol_clash(a: cq.Shape, b: cq.Shape) -> float:
    inter = a.intersect(b)
    return float(inter.Volume()) if inter.Solids() else 0.0


def test_simulate_stamp_and_algorithm_hashes_bind_wrist_feed(monkeypatch):
    hashes = simulate.algorithm_hashes()
    assert 'wrist_feed_sha256' in hashes
    base = simulate.stamp()
    for attr, val in (
        ('TAPE_Z_SOLVE', wrist_feed.TAPE_Z_SOLVE + 0.1),
        ('GAP', wrist_feed.GAP + 0.05),
        ('SLOT_Z', wrist_feed.SLOT_Z + 0.1),
    ):
        monkeypatch.setattr(wrist_feed, attr, val)
        assert simulate.stamp() != base, f'wrist_feed.{attr} not bound to simulate.stamp()'
        monkeypatch.undo()


def test_wrist_feed_nominal_15_bends_and_exact_brep_clearances():
    """All 15 bend readings >= 4.0x OD and exact BRep gaps clear on flared palm_frame."""
    x_20, info = wrist_feed.solve_all(fail_closed=True)
    assert info['residual'] <= 0.02

    od = wrist_feed.OD
    r_wire = wrist_feed.WIRE_R
    floor = 4.0 * od + r_wire  # 2.835 mm centerline

    for i in range(5):
        w64 = x_20[4 * i : 4 * i + 4]
        w32 = np.round(w64, 4).astype('f4').astype('f8')
        r_sol = float(1.0 / np.linalg.norm(rod.curvature(w64), axis=2).max())
        r_sto = float(1.0 / np.linalg.norm(rod.curvature(w32), axis=2).max())
        arcs = [e.radius() for w in w32 for e in electronics._arcs(w)[0].Edges() if e.geomType() == 'CIRCLE']
        r_exp = float(min(arcs))
        assert min(r_sol, r_sto, r_exp) >= floor, (f'B{i+1}-S0', r_sol, r_sto, r_exp)

    parts = {p.name: p.shape for p in palm.build()}
    frame, guard = parts['palm_frame'], parts['palm_guard']
    assert frame.isValid() and len(frame.Solids()) == 1

    band_nom, _ = wrist_feed.lashing(width=wrist_feed.TAPE_W_NOM, thickness=wrist_feed.TAPE_T_NOM)
    band_max, _ = wrist_feed.lashing(width=wrist_feed.TAPE_W_MAX, thickness=wrist_feed.TAPE_T_MAX)
    # Wrist-flush strap seats against Y=1.00 tie-slot wall with zero clash and >0.30 mm centered clearance.
    assert _vol_clash(band_nom, frame) == 0.0
    assert _vol_clash(band_max, frame) == 0.0
    band_centered_max, _ = wrist_feed.lashing(width=wrist_feed.TAPE_W_MAX, thickness=wrist_feed.TAPE_T_MAX, y_center=2.5)
    assert _bdist(band_centered_max, frame) > 0.30

    row_solids = [
        cq.Compound.makeCompound([electronics.wire(x_20[4 * i + j], moving=False) for j in range(4)])
        for i in range(5)
    ]
    for i, rs in enumerate(row_solids):
        assert _bdist(rs, frame) >= 0.50, f'J{i+1} palm_frame gap'
        assert _bdist(rs, guard) >= 2.00, f'J{i+1} palm_guard gap'
        assert _bdist(rs, band_nom) > 0.01, f'J{i+1} band_nom gap'
        assert _vol_clash(rs, band_nom) == 0.0, f'J{i+1} band_nom clash'
        assert _vol_clash(rs, band_max) == 0.0, f'J{i+1} band_max clash'

    for i in range(4):
        assert _bdist(row_solids[i], row_solids[i + 1]) >= 0.35, f'J{i+1}-J{i+2} gap'
