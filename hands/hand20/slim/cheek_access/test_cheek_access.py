"""Cheek driver-access manufacturability tests and negative controls for HAND20 Slim."""
from __future__ import annotations

import cadquery as cq
import pytest
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

from slim import links
from slim.cheek_access import audit
from slim.profile import joints

BY = {j.name: j for j in joints()}


@pytest.mark.parametrize("joint,target", audit.CHEEK_PAIRS)
def test_revised_cheek_valid_subset_and_print_bed(joint, target):
    """Every revised cheek is one valid solid, strictly inside baseline, with unchanged bed & seat."""
    y, z = links._cheek_fixings(joint, target)
    baseline = audit.build_variant_cheek(joint, target, throat_r=1.40)
    revised = links._cheek(joint, target)

    assert BRepCheck_Analyzer(revised.wrapped).IsValid()
    assert len(revised.Solids()) == 1
    assert revised.cut(baseline).Volume() < 1e-6, "Must not add material outside baseline envelope"
    assert audit.bed_contact_area(revised) == pytest.approx(audit.bed_contact_area(baseline), abs=0.05)
    assert audit.screw_seat_coverage(revised, y, z) == [1.0, 1.0]

    # Print orientation lands flat on Z = 0 with height 7.75 mm
    po = audit.to_print_orientation(revised)
    bb = po.BoundingBox(1e-4)
    assert bb.zmin == pytest.approx(0.0, abs=1e-3)
    assert bb.zmax == pytest.approx(links.SPLIT - links.REAR, abs=0.02)


@pytest.mark.parametrize("joint,target", audit.CHEEK_PAIRS)
def test_revised_cheek_driver_lanes_and_walls(joint, target):
    """All 16 cheek screws clear Wiha T4 Ø2.50 with assembly reserve >=1.50 and no <0.50 thin walls."""
    span = float(BY[target].origin[1, 3])
    revised = links._cheek(joint, target)

    # Assembly driver-lane check (Wiha T4 Ø2.50, reserve r >= 1.50)
    lanes = audit.check_driver_lanes(joint, target, revised)
    for row in lanes:
        assert row["status"] == "ok", row
        assert row["free_radius_mm"] >= audit.ASSEMBLY_RESERVE_R_MM, row

    # Analytic wall check (floor & throat)
    walls = audit.analytic_hole_walls(
        joint, target, links.CHEEK_THROAT_R,
        relieved_outer=(span > 28.0),
        open_above_head=(span < 24.0),
    )
    for w in walls:
        assert w["floor_min_wall_mm"] >= 1.00, w
        assert w["throat_min_wall_mm"] >= 0.85, w
        assert w["effective_printed_d_mm"] >= audit.DRIVER_DIAMETER_MM + 0.30, w

    # BRep / manifold3d horizontal layer sliver check in FDM print orientation
    slivers = audit.slice_wall_slivers(revised, thresholds=(0.41, 0.50))
    assert slivers[0.41][0] < 0.10, (joint, slivers[0.41])
    assert slivers[0.50][0] < 0.10, (joint, slivers[0.50])


def test_ocp_and_fcl_neighbor_clearances():
    """All 8 cheeks have zero OCP penetration and positive FCL clearance to drives & ear screws."""
    report = audit.check_fcl_and_ocp_neighbors()
    assert len(report) == 8
    for joint, row in report.items():
        assert row["ocp_common_metal_mm3"] < 1e-4, (joint, row)
        assert row["ocp_common_screws_mm3"] < 1e-4, (joint, row)
        assert row["ocp_common_ears_mm3"] < 1e-4, (joint, row)
        assert row["ocp_common_drives_mm3"] < 1e-4, (joint, row)
        assert row["fcl_gap_own_stator_mm"] >= 0.35, (joint, row)
        assert row["fcl_gap_next_stator_mm"] >= 0.35, (joint, row)
        assert row["fcl_gap_ear_screws_mm"] >= 0.35, (joint, row)


def test_step_and_stl_roundtrip(tmp_path):
    """Print-oriented STEP reimports cleanly with exact volume and STL is watertight."""
    for joint, target in (("index_mcp", "index_pip"), ("little_mcp", "little_pip"), ("little_pip", "little_dip")):
        po = audit.to_print_orientation(links._cheek(joint, target))
        step_p = tmp_path / f"{joint}_cheek.step"
        stl_p = tmp_path / f"{joint}_cheek.stl"
        cq.exporters.export(po, str(step_p), exportType="STEP")
        cq.exporters.export(po, str(stl_p), exportType="STL", tolerance=0.01, angularTolerance=0.1)

        reimp = cq.importers.importStep(str(step_p)).val()
        assert BRepCheck_Analyzer(reimp.wrapped).IsValid()
        assert len(reimp.Solids()) == 1
        assert abs(reimp.Volume() - po.Volume()) < 1e-3

        mesh = trimesh.load_mesh(str(stl_p))
        assert mesh.is_watertight
        assert abs(float(mesh.volume) - po.Volume()) / po.Volume() < 0.005


def test_negative_controls():
    """Verify the audit catches baseline snug bores, naive Ø3.0 thin walls, blocked bores and cut seats."""
    # 1. Baseline Ø2.80 (r=1.40) MUST fail assembly reserve (status == 'tight', free_r < 1.50).
    base_lp = audit.build_variant_cheek("little_pip", "little_dip", throat_r=1.40)
    lanes_base = audit.check_driver_lanes("little_pip", "little_dip", base_lp)
    assert all(r["status"] == "tight" and r["free_radius_mm"] < 1.50 for r in lanes_base)

    # 2. Naive closed Ø3.00 (r=1.50) MUST fail thin-wall check (<0.50 mm) on the 6 audited holes.
    thin_holes = []
    for joint, target in audit.CHEEK_PAIRS:
        for w in audit.analytic_hole_walls(joint, target, 1.50, relieved_outer=False, open_above_head=False):
            if w["throat_min_wall_mm"] <= 0.50:
                thin_holes.append(w["screw"])
    assert set(thin_holes) == {
        "index_mcp_cheek_screw_2",
        "middle_mcp_cheek_screw_2",
        "ring_mcp_cheek_screw_2",
        "little_mcp_cheek_screw_1",
        "little_pip_cheek_screw_1",
        "little_pip_cheek_screw_2",
    }
    # And naive closed Ø3.00 on little_pip fails the actual 3D BRep/slice 0.50 mm wall check!
    naive_lp = audit.build_variant_cheek("little_pip", "little_dip", throat_r=1.50)
    assert audit.slice_wall_slivers(naive_lp, thresholds=(0.50,))[0.50][0] >= 0.10

    # 3. Undersized Ø2.40 (r=1.20) throat MUST fail as 'blocked' for Wiha T4 Ø2.50.
    blocked_cheek = audit.build_variant_cheek("index_pip", "index_dip", throat_r=1.20)
    lanes_blocked = audit.check_driver_lanes("index_pip", "index_dip", blocked_cheek)
    assert all(r["status"] == "blocked" for r in lanes_blocked)

    # 4. Over-cut floor MUST fail screw seating land coverage (< 1.0).
    y, z = links._cheek_fixings("index_mcp", "index_pip")
    overcut = audit.build_variant_cheek("index_mcp", "index_pip", throat_r=1.52, mode="overcut_floor")
    assert all(cov < 0.05 for cov in audit.screw_seat_coverage(overcut, y, z))


def test_stage_a4_assembly_study():
    """Full verification.assembly Stage A4 on Slim drives+fingers: 8/8 inserts ok, 16/16 cheek drives ok."""
    from collections import Counter
    from pathlib import Path
    from verification.assembly.model import Hand
    from verification.assembly.plan import Study

    root = Path(links.__file__).resolve().parents[1]
    hand = Hand(root, design="slim", modules=("drives", "fingers"))
    study = Study(hand)
    study.bench_units()
    a4 = [r for r in study.rows if r["stage"] == "A4"]
    counts = Counter((r["kind"], r["status"]) for r in a4)
    assert counts == {("insert", "ok"): 8, ("drive", "ok"): 16}, counts
    min_r = min(r["free_radius"] for r in a4 if r["kind"] == "drive")
    assert min_r >= audit.ASSEMBLY_RESERVE_R_MM, min_r


def test_fcl_tessellation_does_not_corrupt_shared_stator_manifold():
    """Positive & negative regression for OCCT shared-TShape triangulation mutation (suite53).

    In slim/drives.py, local_shapes()['stator'] is cut by 'contacts', sharing pad sub-shapes.
    Tessellating a cached stator in place at (0.02, 0.2) before an uncopied downstream mesh of
    [contacts, stator] at (0.03, 0.35) drops 648 triangles and raises ManifoldError.
    audit.fcl_mesh_object() must mesh an isolated copy so the shared stator stays triangulation-free
    and manifold for any downstream consumer (independent of verification/assembly's own copy).
    """
    import manifold3d as m3
    import numpy as np
    from types import SimpleNamespace
    from OCP.BRep import BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
    from OCP.TopLoc import TopLoc_Location
    from slim import drives
    from verification.assembly import model

    def has_triangulation(shape: cq.Shape) -> bool:
        loc = TopLoc_Location()
        return any(BRep_Tool.Triangulation_s(f.wrapped, loc) is not None for f in shape.Faces())

    def raw_uncopied_mesh(shape: cq.Shape) -> list[tuple[np.ndarray, np.ndarray]]:
        """Uncopied OCCT tessellation matching pre-defensive downstream consumers."""
        out = []
        for solid in shape.Solids():
            pts, faces = solid.tessellate(model.TOL, model.ANGLE)
            mesh = trimesh.Trimesh([p.toTuple() for p in pts], faces, process=True)
            mesh.merge_vertices(digits_vertex=6)
            out.append((np.asarray(mesh.vertices), np.asarray(mesh.faces, np.uint32)))
        return out

    # Isolated copy of (contacts, stator) preserving their shared sub-shapes without touching cache
    shapes = drives.local_shapes()
    pair = cq.Compound.makeCompound([shapes["contacts"], shapes["stator"]])
    isolated = cq.Shape.cast(BRepBuilderAPI_Copy(pair.wrapped, True, False).Shape())
    iso_contacts, iso_stator = list(isolated)
    assert not has_triangulation(iso_stator)

    # Positive control: audit.fcl_mesh_object() leaves iso_stator unmutated & manifold
    audit.fcl_mesh_object(iso_stator)
    assert not has_triangulation(iso_stator), "fcl_mesh_object must not attach triangulation to caller shape"
    # Verify both the integrated assembly tessellator and an uncopied downstream consumer stay manifold
    parts_ok = [
        SimpleNamespace(shape=iso_contacts),
        SimpleNamespace(shape=iso_stator),
    ]
    v_asm, f_asm = model._tessellate(parts_ok)[1][0]
    assert model._solidify(v_asm, f_asm).volume() > 3000.0
    raw_uncopied_mesh(iso_contacts)
    v_raw, f_raw = raw_uncopied_mesh(iso_stator)[0]
    assert model._solidify(v_raw, f_raw).volume() > 3000.0

    # Negative control (independent of model._mesh()'s defensive copy):
    # direct in-place tessellate(0.02, 0.2) mutates bad_stator and breaks uncopied downstream meshing
    isolated_bad = cq.Shape.cast(BRepBuilderAPI_Copy(pair.wrapped, True, False).Shape())
    bad_contacts, bad_stator = list(isolated_bad)
    bad_stator.tessellate(0.02, 0.2)
    assert has_triangulation(bad_stator)
    raw_uncopied_mesh(bad_contacts)
    v_bad, f_bad = raw_uncopied_mesh(bad_stator)[0]
    with pytest.raises(m3.ManifoldError):
        model._solidify(v_bad, f_bad)


