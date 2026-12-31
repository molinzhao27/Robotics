"""Unit tests and controls for HAND20 surface integrity & self-intersection audit.

Covers:
1. Clean positive manifold solid (including float32 STL quantization roundtrip)
2. Topologically manifold, watertight, positive-volume, consistent-winding SELF-CROSSED negative specimen
3. Valid nearly-touching control (0.08 mm positive gap, zero false positives)
4. Flipped winding, open rim, degenerate triangle, and disconnected islands controls
"""
from __future__ import annotations

from pathlib import Path
import struct

import numpy as np
import pytest

from .audit import AuditConfig, audit_mesh
from .loader import LoadedMesh, load_stl


def _make_box_mesh(
    lo: tuple[float, float, float],
    hi: tuple[float, float, float],
    *,
    dtype: str = "float64",
    identifier: str = "box",
) -> LoadedMesh:
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = np.array(
        [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ],
        dtype=np.float32 if dtype == "float32" else np.float64,
    ).astype(np.float64)
    # Outward CCW winding
    f = np.array(
        [
            [0, 2, 1], [0, 3, 2],  # -Z
            [4, 5, 6], [4, 6, 7],  # +Z
            [0, 1, 5], [0, 5, 4],  # -Y
            [2, 3, 7], [2, 7, 6],  # +Y
            [0, 4, 7], [0, 7, 3],  # -X
            [1, 2, 6], [1, 6, 5],  # +X
        ],
        dtype=np.int32,
    )
    return LoadedMesh(identifier, identifier, "0" * 64, v, f, dtype, {"kind": "synthetic"})


def _make_swept_closed_tube(
    centers: np.ndarray,
    radii: np.ndarray,
    n_seg: int = 16,
    *,
    identifier: str = "tube",
) -> LoadedMesh:
    """Build a watertight, 2-manifold, outward-wound closed swept tube along 3D polyline `centers`."""
    n_rings = len(centers)
    angles = np.linspace(0.0, 2.0 * np.pi, n_seg, endpoint=False)
    rings = []
    # Compute smooth Frenet-like frames along polyline in XY plane (z-normal = (0,0,1))
    z_ax = np.array([0.0, 0.0, 1.0])
    for i in range(n_rings):
        if i == 0:
            t = centers[1] - centers[0]
        elif i == n_rings - 1:
            t = centers[-1] - centers[-2]
        else:
            t = centers[i + 1] - centers[i - 1]
        t = t / np.linalg.norm(t)
        side = np.cross(z_ax, t)
        side = side / np.linalg.norm(side)
        up = np.cross(t, side)
        r = radii[i]
        ring = centers[i] + r * (np.outer(np.cos(angles), side) + np.outer(np.sin(angles), up))
        rings.append(ring)

    # Cap centers at start and end
    v = np.vstack([*rings, centers[0:1], centers[-1:]])
    i_start = n_rings * n_seg
    i_end = i_start + 1

    faces = []
    for r_idx in range(n_rings - 1):
        b0 = r_idx * n_seg
        b1 = (r_idx + 1) * n_seg
        for j in range(n_seg):
            jn = (j + 1) % n_seg
            faces.append((b0 + j, b1 + jn, b0 + jn))
            faces.append((b0 + j, b1 + j, b1 + jn))
    # End caps (outward CCW)
    last_b = (n_rings - 1) * n_seg
    for j in range(n_seg):
        jn = (j + 1) % n_seg
        faces.append((0 + j, 0 + jn, i_start))
        faces.append((last_b + j, i_end, last_b + jn))

    f_arr = np.asarray(faces, dtype=np.int32)
    # Ensure positive outward signed volume
    vol = float(np.einsum("ij,ij->i", v[f_arr[:, 0]], np.cross(v[f_arr[:, 1]], v[f_arr[:, 2]])).sum() / 6.0)
    if vol < 0.0:
        f_arr = f_arr[:, [0, 2, 1]]
    return LoadedMesh(identifier, identifier, "0" * 64, v, f_arr, "float64", {"kind": "synthetic_tube"})


def _write_binary_stl(path: Path, mesh: LoadedMesh) -> None:
    v, f = mesh.vertices, mesh.faces
    header = b"synthetic test stl".ljust(80, b"\x00")
    out = [header, struct.pack("<I", len(f))]
    for tri in f:
        p0, p1, p2 = v[tri[0]], v[tri[1]], v[tri[2]]
        n = np.cross(p1 - p0, p2 - p0)
        ln = np.linalg.norm(n)
        if ln > 0:
            n = n / ln
        out.append(struct.pack("<12fH", *n.astype(np.float32), *p0.astype(np.float32), *p1.astype(np.float32), *p2.astype(np.float32), 0))
    path.write_bytes(b"".join(out))


def test_clean_positive_solid_and_float32_stl_roundtrip(tmp_path: Path) -> None:
    """Clean watertight solid at realistic hand world coords (~200 mm) passes with 0 crossings."""
    mesh = _make_box_mesh((180.0, 190.0, -10.0), (200.0, 215.0, 12.0), dtype="float32", identifier="clean_box")
    stl_path = tmp_path / "clean_box.stl"
    _write_binary_stl(stl_path, mesh)

    loaded = load_stl(stl_path)
    res = audit_mesh(loaded)

    assert res.status == "PASS", f"Expected PASS, got failures={res.failures}, warnings={res.warnings}"
    assert res.summary["watertight"] is True
    assert res.summary["winding_consistent"] is True
    assert res.summary["disconnected_islands"] == 1
    assert res.summary["exact_transverse_crossings"] == 0
    assert res.summary["gross_self_intersections"] == 0
    assert res.summary["near_contact_grazing_pairs"] == 0
    assert res.summary["signed_volume_mm3"] == pytest.approx(20.0 * 25.0 * 22.0, rel=1e-4)


def test_manifold_watertight_self_crossed_negative_specimen() -> None:
    """Negative control: a 100% watertight, 2-manifold, consistent-winding, positive-volume closed
    tube that loops back and transversely pierces itself (fools --final STL volume check!) MUST FAIL."""
    # Loop in XY plane that crosses itself cleanly at t = +-pi/2 (~+-1.5708) -> x=0, y=40.4
    t = np.linspace(-1.9, 1.9, 44)
    x = 12.0 * np.sin(2.0 * t)
    y = 18.0 * (t ** 2) - 4.0
    z = np.zeros_like(t)
    centers = np.column_stack([x, y, z])
    radii = np.full(len(t), 2.2)

    crossed = _make_swept_closed_tube(centers, radii, n_seg=14, identifier="manifold_crossed_tube")
    res = audit_mesh(crossed)

    # Topologically valid (would fool watertight + positive-volume --final check!)
    assert res.summary["watertight"] is True
    assert res.summary["winding_consistent"] is True
    assert res.summary["disconnected_islands"] == 1
    assert res.summary["signed_volume_mm3"] > 100.0
    assert res.topology["boundary_edges_open_rim"] == 0
    assert res.topology["non_manifold_edges"] == 0

    # Independent surface integrity audit MUST catch the gross transverse crossing!
    assert res.status == "FAIL"
    assert res.summary["gross_self_intersections"] > 20
    assert res.crossings["max_gross_depth_mm"] > 0.5
    assert len(res.crossings["hotspots"]) >= 1
    assert len(res.crossings["top_witnesses"]) >= 1


def test_valid_nearly_touching_control_zero_false_positives() -> None:
    """Control: two clean walls separated by a 0.08 mm positive gap (zero crossing) must NOT trigger crossings."""
    b1 = _make_box_mesh((0.0, 0.0, 0.0), (10.0, 10.0, 5.0), dtype="float32")
    b2 = _make_box_mesh((10.08, 0.0, 0.0), (20.08, 10.0, 5.0), dtype="float32")
    v = np.vstack([b1.vertices, b2.vertices])
    f = np.vstack([b1.faces, b2.faces + len(b1.vertices)])
    near_mesh = LoadedMesh("near_touch_0p08mm", "near_touch", "0" * 64, v, f, "float32", {})

    res = audit_mesh(near_mesh)
    assert res.summary["watertight"] is True
    assert res.summary["winding_consistent"] is True
    assert res.summary["disconnected_islands"] == 2
    assert res.summary["exact_transverse_crossings"] == 0
    assert res.summary["gross_self_intersections"] == 0
    assert res.summary["near_contact_grazing_pairs"] == 0
    assert res.failures == []


def test_tiny_crossing_fails_with_no_depth_cutoff() -> None:
    """Negative control: a tiny 0.0005 mm transverse piercing MUST FAIL strict run (no 0.02 mm cut-off)."""
    # Triangle A in Z=0 plane, Triangle B pierces it by only 0.0005 mm on one side and 1.0 mm on the other
    v = np.array(
        [
            [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 10.0, 0.0],  # T0
            [5.0, 4.0, -0.0005], [5.0, 4.0, 1.0], [8.0, 4.0, 1.0],  # T1 pierces T0 by 0.0005 mm!
        ],
        dtype=np.float64,
    )
    f = np.array([[0, 1, 2], [3, 4, 5]], dtype=np.int32)
    res = audit_mesh(LoadedMesh("tiny_0p0005mm", "tiny", "0" * 64, v, f, "float64", {}))
    assert res.status == "FAIL"
    assert res.summary["exact_transverse_crossings"] == 1
    assert res.summary["nonadjacent_crossings"] == 1
    assert res.summary["gross_self_intersections"] == 0
    assert res.summary["fine_self_intersections"] == 1
    assert res.crossings["max_depth_mm"] == pytest.approx(0.0005, abs=1e-5)


def test_shared_vertex_fold_detected_vs_valid_vertex_fan() -> None:
    """Shared-vertex opposite-edge piercing MUST FAIL, while a valid manifold vertex fan MUST PASS."""
    # 1. Shared-vertex fold: T0=(v0,v1,v2) in Z=0; T1=(v0,v3,v4) shares v0=(0,0,0),
    #    and opposite edge (v3->v4) stabs right through T0's interior at (4, 3, 0)!
    v_fold = np.array(
        [
            [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 10.0, 0.0],
            [4.0, 3.0, -0.5], [4.0, 3.0, +0.5],
        ],
        dtype=np.float64,
    )
    f_fold = np.array([[0, 1, 2], [0, 3, 4]], dtype=np.int32)
    res_fold = audit_mesh(LoadedMesh("shared_v_fold", "fold", "0" * 64, v_fold, f_fold, "float64", {}))
    assert res_fold.status == "FAIL"
    assert res_fold.summary["exact_transverse_crossings"] == 1
    assert res_fold.summary["shared_vertex_crossings"] == 1

    # 2. Valid 6-triangle vertex fan around center (0,0,0) -> zero crossings!
    ang = np.linspace(0.0, 2.0 * np.pi, 6, endpoint=False)
    v_fan = np.vstack([[[0.0, 0.0, 0.0]], np.column_stack([5.0 * np.cos(ang), 5.0 * np.sin(ang), np.zeros(6)])])
    f_fan = np.array([[0, i + 1, (i + 1) % 6 + 1] for i in range(6)], dtype=np.int32)
    res_fan = audit_mesh(LoadedMesh("valid_fan", "fan", "0" * 64, v_fan, f_fan, "float64", {}))
    assert res_fan.summary["exact_transverse_crossings"] == 0
    assert res_fan.summary["shared_vertex_crossings"] == 0


def test_cell_boundary_crossing_and_near_contact_no_false_negative() -> None:
    """Boundary control: triangles straddling an exact spatial-hash cell boundary must NEVER
    be missed (guards against unpadded cell insertion before AABB widening)."""
    # Anchor mesh at X=0 with median extent 1.0 -> cell_size=2.0, origin_x=-2.0.
    # Exact cell boundaries sit at X = 0.0, 2.0, 4.0, ...
    # Pair 1: two tiny triangles separated by 0.0005 mm right across X = 2.0 (T1 max_x=1.99975, T2 min_x=2.00025)
    # Pair 2: two triangles crossing by 0.0002 mm right across X = 4.0 (T3 in X=4.0 plane, T4 pierces X=4.0)
    v = np.array(
        [
            # Anchor triangle at X=0..1 to pin origin & cell_size=2.0
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0],
            # Near-contact pair straddling exact cell boundary X = 2.0 (gap = 0.0005 mm < near_tol=0.002 mm)
            [1.99975, 0.0, 0.0], [1.99975, 1.0, 0.0], [1.99975, 0.5, 1.0],
            [2.00025, 0.0, 0.0], [2.00025, 1.0, 0.0], [2.00025, 0.5, 1.0],
            # Crossing pair straddling exact cell boundary X = 4.0 (depth = 0.0002 mm)
            [4.0, 0.0, 0.0], [4.0, 1.0, 0.0], [4.0, 0.5, 1.0],
            [3.9998, 0.5, 0.3], [4.0002, 0.5, 0.3], [4.0002, 0.8, 0.3],
        ],
        dtype=np.float64,
    )
    f = np.array([[0, 1, 2], [3, 4, 5], [6, 7, 8], [9, 10, 11], [12, 13, 14]], dtype=np.int32)
    res = audit_mesh(LoadedMesh("cell_boundary_ctrl", "ctrl", "0" * 64, v, f, "float64", {}))
    assert res.status == "FAIL"
    assert res.summary["exact_transverse_crossings"] == 1
    assert res.crossings["max_depth_mm"] == pytest.approx(0.0002, abs=1e-5)
    # Near-contact pair across X=2.0 must ALSO be co-indexed and classified as coplanar/near-contact!
    assert res.summary["coplanar_touching_pairs"] >= 1


def test_topology_defects_flipped_open_degenerate() -> None:
    """Verify flipped winding, open rims, and degenerate triangles are each caught accurately."""
    # 1. Flipped face
    box = _make_box_mesh((0, 0, 0), (5, 5, 5))
    f_flip = box.faces.copy()
    f_flip[0] = f_flip[0, [0, 2, 1]]
    res_flip = audit_mesh(LoadedMesh("flipped", "flipped", "0" * 64, box.vertices, f_flip, "float64", {}))
    assert res_flip.status == "FAIL"
    assert res_flip.topology["winding_inconsistent_edges"] == 3

    # 2. Open rim (drop one face)
    f_open = box.faces[1:]
    res_open = audit_mesh(LoadedMesh("open_rim", "open_rim", "0" * 64, box.vertices, f_open, "float64", {}))
    assert res_open.status == "FAIL"
    assert res_open.summary["watertight"] is False
    assert res_open.topology["boundary_edges_open_rim"] == 3
    assert res_open.topology["open_rim_loops"] == 1

    # 3. Degenerate triangle appended
    f_deg = np.vstack([box.faces, np.array([[0, 0, 1]], dtype=np.int32)])
    res_deg = audit_mesh(LoadedMesh("degen", "degen", "0" * 64, box.vertices, f_deg, "float64", {}))
    assert res_deg.summary["degenerate_triangles"] >= 1


def test_discover_export_meshes_fallback_includes_only_four_reference_cast_cups_without_duplicates(tmp_path: Path) -> None:
    """When manifest.json is absent, fallback loader picks up stl/*.stl plus ONLY the 4 cast dip cups in reference/."""
    from .loader import discover_export_meshes

    stl_dir = tmp_path / "stl"
    ref_dir = tmp_path / "reference"
    stl_dir.mkdir()
    ref_dir.mkdir()

    box = _make_box_mesh((0, 0, 0), (5, 5, 5))
    buf = bytearray(b"\x00" * 80 + struct.pack("<I", len(box.faces)))
    for tri in box.faces:
        buf.extend(struct.pack("<fff", 0.0, 0.0, 0.0))
        for vi in tri:
            buf.extend(struct.pack("<fff", *box.vertices[vi].astype(np.float32)))
        buf.extend(struct.pack("<H", 0))
    stl_bytes = bytes(buf)

    # Printed nail + duplicate cup in stl/
    (stl_dir / "plate_middle_dip_nail.stl").write_bytes(stl_bytes)
    (stl_dir / "plate_index_dip_cup.stl").write_bytes(stl_bytes)
    # All 4 cast cups + excluded non-cup reference bodies in reference/
    for name in (
        "plate_index_dip_cup.stl",
        "plate_middle_dip_cup.stl",
        "plate_ring_dip_cup.stl",
        "plate_little_dip_cup.stl",
        "wrist_loom_band.stl",
        "thumb_ip_pad.stl",
    ):
        (ref_dir / name).write_bytes(stl_bytes)

    meshes = discover_export_meshes(tmp_path)
    ids = [m.identifier for m in meshes]
    assert sorted(ids) == [
        "plate_index_dip_cup.stl",
        "plate_little_dip_cup.stl",
        "plate_middle_dip_cup.stl",
        "plate_middle_dip_nail.stl",
        "plate_ring_dip_cup.stl",
    ]
    # No duplicate for plate_index_dip_cup (present in both stl/ and reference/)
    assert len(ids) == 5
    assert "wrist_loom_band.stl" not in ids
    assert "thumb_ip_pad.stl" not in ids
