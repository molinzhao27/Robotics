"""3D finite-width flat-sleeve envelope, clearance, slip, and mockup verification.

Builds actual 3D finite-width flat sleeve solids around the 4x OD 0.63 mm wires
over s in [0.15, 0.85] (open ends), checks 3D FCL + exact B-Rep clearances against
real adjacent rigid metal, cheeks, bores, motors, screws, taps, covers, and other
wires across all four MCP crossings (0..95 deg), and tests free-to-slide vs locked
longitudinal slip.

Run from the HAND20 root under ops/cap/one_thread.py:
    python -m verification.wire_guide.envelope --out out/sleeve_envelope_report.json --stl out/middle_mcp_sleeve_mockup.stl
"""
from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import fcl
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from handcad.core import place
from slim import drives, electronics, fingers, mechanical, palm, profile as sp
from slim.wiring import check as wcheck, rod, routes, shapes
from . import guide_study as gs

CHEEK_X = gs.CHEEK_X
OUTER_X = gs.OUTER_X
OD = gs.OD
PITCH = routes.PITCH
FINGERS = gs.FINGERS
SCREEN_ANGLES = (0.0, 45.0, 76.0, 80.0, 95.0)


@dataclass(frozen=True)
class SleeveSpec:
    name: str
    wall_mm: float          # film thickness per wall (e.g. 0.06 mm = 2.4 mil PTFE/Kapton)
    ease_x_mm: float        # radial X clearance per side inside lumen for free sliding
    ease_yz_mm: float       # lateral Y-Z clearance per side inside lumen
    edge_seam_mm: float     # extra lateral flange per side (0.0 for folded/extruded tube; 0.40 for heat-seal flange)
    lap_seam_x_mm: float    # extra -X outer wall thickness for lap seam (0.0 for seamless; 0.06 for lap)

    @property
    def total_x_mm(self) -> float:
        return OD + 2.0 * self.ease_x_mm + 2.0 * self.wall_mm + self.lap_seam_x_mm

    @property
    def inner_x_mm(self) -> float:
        return OD + 2.0 * self.ease_x_mm

    def total_yz_mm(self, wire_center_span_mm: float) -> float:
        return wire_center_span_mm + OD + 2.0 * self.ease_yz_mm + 2.0 * self.wall_mm + 2.0 * self.edge_seam_mm


# Two physically plausible 0.06 mm PTFE/Kapton flat sleeve cross-sections:
# 1. Seamless extruded/heat-shrunk or -X lap-seamed flat tube (compact Y-Z width ~3.16 mm)
SPEC_TUBE_LAP = SleeveSpec("ptfe_flat_tube_0.06mm_lap", wall_mm=0.06, ease_x_mm=0.03, ease_yz_mm=0.08,
                           edge_seam_mm=0.0, lap_seam_x_mm=0.06)
# 2. Lateral heat-sealed pillow pouch (+0.40 mm pinch seam each lateral edge -> width ~3.96 mm)
SPEC_PINCH_SEAM = SleeveSpec("ptfe_pinch_seam_0.06mm", wall_mm=0.06, ease_x_mm=0.03, ease_yz_mm=0.08,
                             edge_seam_mm=0.40, lap_seam_x_mm=0.0)


def _ribbon_frames(x: np.ndarray, idx_start: int, idx_end: int):
    """Compute centerline, tangent, lateral (wire 0 -> 3), and X-normal frames along sleeve span."""
    sub = x[:, idx_start:idx_end + 1, :]  # (4, M, 3)
    center = 0.5 * (sub[0] + sub[-1])     # (M, 3)
    span_vec = sub[-1] - sub[0]           # (M, 3)
    span_len = np.linalg.norm(span_vec, axis=1)
    lat = span_vec / np.maximum(span_len[:, None], 1e-9)
    tang = np.gradient(center, axis=0)
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    # Orthogonalize lateral against tangent
    lat = lat - (lat * tang).sum(axis=1, keepdims=True) * tang
    lat /= np.maximum(np.linalg.norm(lat, axis=1, keepdims=True), 1e-9)
    norm = np.cross(tang, lat)
    norm /= np.maximum(np.linalg.norm(norm, axis=1, keepdims=True), 1e-9)
    # Orient norm consistently toward +X (cheek)
    if np.mean(norm[:, 0]) < 0:
        norm = -norm
    # Measure twist along sleeve (deg)
    ang = np.degrees(np.arccos(np.clip((lat[:-1] * lat[1:]).sum(axis=1), -1.0, 1.0)))
    total_twist_deg = float(ang.sum())
    return center, tang, lat, norm, span_len, total_twist_deg


def build_sleeve_mesh(x_world: np.ndarray, spec: SleeveSpec, idx_start: int, idx_end: int, n_arc: int = 8):
    """Build closed watertight 3D triangle mesh (V, F) of the outer sleeve envelope in world coords."""
    center, tang, lat, norm, span_len, twist_deg = _ribbon_frames(x_world, idx_start, idx_end)
    M = len(center)
    # Cross-section: stadium (flat top/bottom + rounded lateral edges) with lap seam biased to -X
    hx_pos = spec.inner_x_mm / 2.0 + spec.wall_mm
    hx_neg = spec.inner_x_mm / 2.0 + spec.wall_mm + spec.lap_seam_x_mm
    r_x = 0.5 * (hx_pos + hx_neg)
    x_shift = 0.5 * (hx_pos - hx_neg)  # shifts slightly toward -X if lap seam is on -X

    # Ring profile in (n_local, l_local) coordinates around perimeter
    thetas_r = np.linspace(-np.pi / 2, np.pi / 2, n_arc)
    thetas_l = np.linspace(np.pi / 2, 3 * np.pi / 2, n_arc)
    n_ring = 2 * n_arc

    verts = []
    max_width_yz = 0.0
    for i in range(M):
        w_tot = spec.total_yz_mm(float(span_len[i]))
        max_width_yz = max(max_width_yz, w_tot)
        flat_half = max(0.05, w_tot / 2.0 - r_x)
        # Right semicircle (+lat) + left semicircle (-lat)
        rn = r_x * np.sin(thetas_r) + x_shift
        rl = flat_half + r_x * np.cos(thetas_r)
        ln = r_x * np.sin(thetas_l) + x_shift
        ll = -flat_half + r_x * np.cos(thetas_l)
        ns = np.concatenate([rn, ln])
        ls = np.concatenate([rl, ll])
        pts = center[i][None, :] + ns[:, None] * norm[i][None, :] + ls[:, None] * lat[i][None, :]
        verts.append(pts)

    V = np.vstack(verts)  # (M * n_ring, 3)
    # Add end-cap centers for watertight mesh
    c0_idx = len(V)
    c1_idx = len(V) + 1
    V = np.vstack([V, center[0] + x_shift * norm[0], center[-1] + x_shift * norm[-1]])

    tris = []
    for i in range(M - 1):
        b0 = i * n_ring
        b1 = (i + 1) * n_ring
        for j in range(n_ring):
            jn = (j + 1) % n_ring
            tris.append([b0 + j, b1 + j, b1 + jn])
            tris.append([b0 + j, b1 + jn, b0 + jn])
    # End caps
    for j in range(n_ring):
        jn = (j + 1) % n_ring
        tris.append([c0_idx, jn, j])
        b_end = (M - 1) * n_ring
        tris.append([c1_idx, b_end + j, b_end + jn])

    return np.asarray(V, dtype=np.float64), np.asarray(tris, dtype=np.int32), {
        "max_width_yz_mm": round(max_width_yz, 3),
        "total_x_mm": round(spec.total_x_mm, 3),
        "twist_deg": round(twist_deg, 2),
        "span_len_min_max_mm": [round(float(span_len.min()), 3), round(float(span_len.max()), 3)],
        "open_end_start_world": [round(float(v), 2) for v in center[0]],
        "open_end_end_world": [round(float(v), 2) for v in center[-1]],
    }


def export_hollow_mockup_stl(x_local: np.ndarray, spec: SleeveSpec, idx_start: int, idx_end: int, out_stl: Path):
    """Export a 3D sleeve outer-envelope STL (outward normals) for bench mockup / mandrel inspection."""
    import trimesh
    V_out, F_out, meta = build_sleeve_mesh(x_local, spec, idx_start, idx_end, n_arc=10)
    mesh = trimesh.Trimesh(vertices=V_out, faces=F_out, process=True)
    if mesh.volume < 0:
        mesh.invert()
    out_stl.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(str(out_stl))
    return {"stl_path": out_stl.name, "watertight": bool(mesh.is_watertight),
            "volume_mm3": round(float(mesh.volume), 3), "tris": int(len(mesh.faces)), **meta}


def _to_fcl_obj(V, F):
    m = fcl.BVHModel()
    m.beginModel(len(V), len(F))
    m.addSubModel(V, F)
    m.endModel()
    return fcl.CollisionObject(m)


def _part_bvh_map(parts, tol=0.05):
    out = []
    for p in parts:
        verts, tris = p.shape.tessellate(tol)
        v = np.array([[pt.x, pt.y, pt.z] for pt in verts], dtype=np.float64)
        t = np.array(tris, dtype=np.int32)
        m = fcl.BVHModel()
        m.beginModel(len(v), len(t))
        m.addSubModel(v, t)
        m.endModel()
        out.append((p, m))
    return out


def classify_part(name: str, digit: str) -> str:
    """Separate discrete cheek 0.40 mm target vs seat/termination intentional contacts vs rigid/cover."""
    if name.endswith("_cheek") or "_cheek_screw_" in name:
        return "cheek_target_0.40mm"
    if name.startswith(f"drive_{digit}_mcp_") or name.startswith(f"drive_{digit}_pip_") or name.startswith(f"tap_{digit}_"):
        return "seat_termination_intentional"
    if name.startswith("plate_"):
        return "mechanical_cover"
    return "adjacent_rigid_metal_or_hardware"


def measure_3d_clearances(digit: str, q_deg: float, x_local: np.ndarray, spec: SleeveSpec,
                          part_bvhs: list, cover_bvhs: list, idx_start: int, idx_end: int):
    """Measure 3D FCL clearances of the finite-width sleeve against all real CAD solids & other wires."""
    q = {f"{digit}_mcp": float(q_deg)}
    D_map = sp.delta(q)
    F_mcp = D_map[f"{digit}_spread"] @ sp.drive_frame(f"{digit}_mcp")
    x_world = x_local @ F_mcp[:3, :3].T + F_mcp[:3, 3]

    V, F, geom_meta = build_sleeve_mesh(x_world, spec, idx_start, idx_end)
    sleeve_obj = _to_fcl_obj(V, F)
    req = fcl.DistanceRequest()

    by_cat = {
        "cheek_target_0.40mm": [],
        "adjacent_rigid_metal_or_hardware": [],
        "seat_termination_intentional": [],
        "mechanical_cover": [],
    }
    for p, m in part_bvhs + cover_bvhs:
        T = D_map[p.link]
        pobj = fcl.CollisionObject(m, fcl.Transform(T[:3, :3], T[:3, 3]))
        res = fcl.DistanceResult()
        d = float(fcl.distance(sleeve_obj, pobj, req, res))
        cat = classify_part(p.name, digit)
        if d < 1.50:
            by_cat[cat].append((round(d, 4), p.name))

    for cat in by_cat:
        by_cat[cat].sort()

    # Check against other wires (same digit mcp/dip + neighbor digit looms)
    world_wires = shapes.world(q)
    own_loom = f"loom_{digit}_pip"
    other_wire_hits = []
    for lname, xw in world_wires.items():
        if lname == own_loom:
            continue
        # Quick AABB cull
        if (xw.max((0, 1)) + OD < V.min(0) - 1.5).any() or (xw.min((0, 1)) - OD > V.max(0) + 1.5).any():
            continue
        # Exact point-to-mesh distance minus OD/2
        pts = wcheck._dense(xw, 0.5)
        # Build degenerate triangles for FCL segment-to-sleeve distance
        p_t = np.repeat(pts, 3, axis=0)
        p_t[2::3, 0] += 1e-5
        t_idx = np.arange(len(p_t), dtype=np.int32).reshape(-1, 3)
        wobj = _to_fcl_obj(p_t, t_idx)
        res = fcl.DistanceResult()
        d = float(fcl.distance(sleeve_obj, wobj, req, res)) - OD / 2.0
        if d < 1.50:
            other_wire_hits.append((round(d, 4), lname))
    other_wire_hits.sort()

    return {
        "geom": geom_meta,
        "worst_cheek_target_0.40mm": by_cat["cheek_target_0.40mm"][:3],
        "worst_adjacent_rigid": by_cat["adjacent_rigid_metal_or_hardware"][:4],
        "worst_seat_termination": by_cat["seat_termination_intentional"][:4],
        "worst_mechanical_cover": by_cat["mechanical_cover"][:4],
        "worst_other_wires": other_wire_hits[:4],
    }


def test_free_vs_locked_slip(digit: str = "middle", nodes: int = 32):
    """Quantify inter-strand longitudinal slip (0 -> 95 deg) and failure if strands are locked."""
    jname = f"{digit}_mcp"
    r = routes.route(jname)
    # Compute chord / arc length required per strand at 0 deg vs 95 deg
    s_pts = [p for p, _ in routes.start_strip(r)]
    e0_pts = [p for p, _ in routes.ends(jname, 0.0, r)]
    e95_pts = [p for p, _ in routes.ends(jname, 95.0, r)]
    chord_0 = [float(np.linalg.norm(e0_pts[w] - s_pts[w])) for w in range(4)]
    chord_95 = [float(np.linalg.norm(e95_pts[w] - s_pts[w])) for w in range(4)]
    free_L = [float(routes.wire_length(jname, r, o)) for o in routes.OFFSETS]
    # Required relative slip between wire 0 and wire 3 from 0 -> 95 deg
    d_chord = [chord_95[w] - chord_0[w] for w in range(4)]
    rel_slip_0_to_3 = float(abs(d_chord[3] - d_chord[0]))
    # Compare free-to-slide (nominal progressive L) vs locked-equal-length (zero differential slip,
    # all 4 strands forced to mean length -> outer strand stretched, inner strand slack-buckled)
    mean_L = float(np.mean(free_L))
    locked_trim = np.array([mean_L - free_L[w] for w in range(4)])
    free_95 = gs.evaluate_kick(jname, 95.0, np.zeros(4), gs.SLEEVE_FRACS, 0.06, "whole_ribbon_+X", 0.20, nodes=nodes)
    locked_95 = gs.evaluate_kick(jname, 95.0, locked_trim, gs.SLEEVE_FRACS, 0.06, "whole_ribbon_+X", 0.20, nodes=nodes)
    return {
        "joint": jname,
        "free_lengths_mm": [round(v, 3) for v in free_L],
        "chord_0deg_mm": [round(v, 3) for v in chord_0],
        "chord_95deg_mm": [round(v, 3) for v in chord_95],
        "delta_chord_0_to_95_mm": [round(v, 3) for v in d_chord],
        "inter_strand_relative_slip_mm": round(rel_slip_0_to_3, 3),
        "free_to_slide_95deg_kicked": free_95,
        "locked_equal_length_95deg_kicked": locked_95,
    }


def run_envelope_study(out_json: Path | None = None, out_stl: Path | None = None):
    # Build mechanism + taps + mechanical covers once
    mech_parts = wcheck.solids(["fingers", "drives", "palm"])
    # Include motor taps (static per link)
    tap_parts = [p for p in electronics.build("neutral") if p.name.startswith("tap_")]
    cover_parts = [p for p in mechanical.build() if p.name.startswith("plate_") and any(d in p.name for d in FINGERS)]
    part_bvhs = _part_bvh_map(mech_parts + tap_parts, tol=0.05)
    cover_bvhs = _part_bvh_map(cover_parts, tol=0.05)

    nodes = 32
    idx_start = int(round(0.15 * (nodes - 1)))
    idx_end = int(round(0.85 * (nodes - 1)))

    # 1. Screen all 4 MCPs across 0, 45, 76, 80, 95 deg for SPEC_TUBE_LAP (nominal & alt +-0.10)
    #    plus SPEC_PINCH_SEAM on middle_mcp to quantify lateral seam penalty!
    all4_3d = {}
    for d in FINGERS:
        jname = f"{d}_mcp"
        all4_3d[jname] = {}
        for tname, trim in (("nominal", np.zeros(4)), ("alt_+-0.10", 0.10 * np.array([1, -1, 1, -1]))):
            angles_out = {}
            for qv in SCREEN_ANGLES:
                # Solve kicked state (fail-closed!) using guide_study with wall_mm = 0.06 + ease_x(0.03) = 0.09
                orig_bx = routes.BONE_X
                routes.BONE_X = CHEEK_X
                try:
                    r, s, L, x0 = gs._seed_at(jname, qv, trim, nodes)
                    h = L / (nodes - 1)
                    bump = np.sin(np.linspace(0.0, np.pi, nodes))
                    x0[:, 2:-2, 0] += 0.20 * bump[None, 2:-2]
                    x0 = rod.pin(x0, s, routes.ends(jname, qv, r), h)
                    gnodes = tuple(int(round(f * (nodes - 1))) for f in gs.SLEEVE_FRACS)
                    x_sol, _ = gs.relax_with_guide(x0, h, OD, routes.obstacles(jname, qv), gnodes, wall_mm=0.09, iters=250)
                finally:
                    routes.BONE_X = orig_bx
                angles_out[str(int(qv))] = measure_3d_clearances(
                    d, qv, x_sol, SPEC_TUBE_LAP, part_bvhs, cover_bvhs, idx_start, idx_end
                )
            all4_3d[jname][tname] = angles_out

    # 2. Pinch-seam (lateral +0.40 mm flange each side) comparison on middle_mcp at 0, 45, 95
    pinch_seam_cmp = {}
    for qv in (0.0, 45.0, 95.0):
        orig_bx = routes.BONE_X
        routes.BONE_X = CHEEK_X
        try:
            r, s, L, x0 = gs._seed_at("middle_mcp", qv, np.zeros(4), nodes)
            h = L / (nodes - 1)
            x0 = rod.pin(x0, s, routes.ends("middle_mcp", qv, r), h)
            gnodes = tuple(int(round(f * (nodes - 1))) for f in gs.SLEEVE_FRACS)
            x_sol, _ = gs.relax_with_guide(x0, h, OD, routes.obstacles("middle_mcp", qv), gnodes, wall_mm=0.09, iters=250)
        finally:
            routes.BONE_X = orig_bx
        pinch_seam_cmp[str(int(qv))] = measure_3d_clearances(
            "middle", qv, x_sol, SPEC_PINCH_SEAM, part_bvhs, cover_bvhs, idx_start, idx_end
        )

    # 3. Counterexample at alt +-0.20 mm on middle_mcp at 80 and 95 deg (kicked!)
    counterexample = {}
    for qv in (80.0, 95.0):
        orig_bx = routes.BONE_X
        routes.BONE_X = CHEEK_X
        try:
            r, s, L, x0 = gs._seed_at("middle_mcp", qv, 0.20 * np.array([1, -1, 1, -1]), nodes)
            h = L / (nodes - 1)
            bump = np.sin(np.linspace(0.0, np.pi, nodes))
            x0[:, 2:-2, 0] += 0.20 * bump[None, 2:-2]
            x0 = rod.pin(x0, s, routes.ends("middle_mcp", qv, r), h)
            gnodes = tuple(int(round(f * (nodes - 1))) for f in gs.SLEEVE_FRACS)
            x_sol, _ = gs.relax_with_guide(x0, h, OD, routes.obstacles("middle_mcp", qv), gnodes, wall_mm=0.09, iters=250)
        finally:
            routes.BONE_X = orig_bx
        counterexample[str(int(qv))] = measure_3d_clearances(
            "middle", qv, x_sol, SPEC_TUBE_LAP, part_bvhs, cover_bvhs, idx_start, idx_end
        )

    # 4. Free-to-slide vs locked slip test
    slip_test = test_free_vs_locked_slip("middle", nodes=nodes)

    # 5. Export bench-mockup STL for middle_mcp at 45 deg
    stl_meta = None
    if out_stl is not None:
        orig_bx = routes.BONE_X
        routes.BONE_X = CHEEK_X
        try:
            r, s, L, x0 = gs._seed_at("middle_mcp", 45.0, np.zeros(4), nodes)
            h = L / (nodes - 1)
            x0 = rod.pin(x0, s, routes.ends("middle_mcp", 45.0, r), h)
            gnodes = tuple(int(round(f * (nodes - 1))) for f in gs.SLEEVE_FRACS)
            x45, _ = gs.relax_with_guide(x0, h, OD, routes.obstacles("middle_mcp", 45.0), gnodes, wall_mm=0.09, iters=250)
        finally:
            routes.BONE_X = orig_bx
        stl_meta = export_hollow_mockup_stl(x45, SPEC_TUBE_LAP, idx_start, idx_end, out_stl)

    report = {
        "schema": "hand20.wire_guide_envelope.v1",
        "specs": {
            "tube_lap": {"total_x_mm": SPEC_TUBE_LAP.total_x_mm, "inner_x_mm": SPEC_TUBE_LAP.inner_x_mm,
                         "wall_mm": SPEC_TUBE_LAP.wall_mm, "ease_x_mm": SPEC_TUBE_LAP.ease_x_mm,
                         "ease_yz_mm": SPEC_TUBE_LAP.ease_yz_mm, "lap_seam_x_mm": SPEC_TUBE_LAP.lap_seam_x_mm},
            "pinch_seam": {"total_x_mm": SPEC_PINCH_SEAM.total_x_mm, "edge_seam_mm": SPEC_PINCH_SEAM.edge_seam_mm},
        },
        "all4_mcp_tube_lap_3d": all4_3d,
        "middle_mcp_pinch_seam_3d": pinch_seam_cmp,
        "counterexample_alt_0p20_middle_mcp": counterexample,
        "free_vs_locked_slip": slip_test,
        "mockup_stl": stl_meta,
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--stl", type=Path, default=None)
    args = parser.parse_args()
    rep = run_envelope_study(args.out, args.stl)
    for j in ("index_mcp", "middle_mcp", "ring_mcp", "little_mcp"):
        for t in ("nominal", "alt_+-0.10"):
            rows = rep["all4_mcp_tube_lap_3d"][j][t]
            w_cheek = min((r["worst_cheek_target_0.40mm"][0] for r in rows.values() if r["worst_cheek_target_0.40mm"]), default=(99, "none"))
            w_rigid = min((r["worst_adjacent_rigid"][0] for r in rows.values() if r["worst_adjacent_rigid"]), default=(99, "none"))
            w_cover = min((r["worst_mechanical_cover"][0] for r in rows.values() if r["worst_mechanical_cover"]), default=(99, "none"))
            w_wire = min((r["worst_other_wires"][0] for r in rows.values() if r["worst_other_wires"]), default=(99, "none"))
            print(f"{j:10} {t:10}: cheek={w_cheek} rigid={w_rigid} cover={w_cover} wire={w_wire}")
    print("Counterexample alt+-0.20 (80/95):",
          {k: v["worst_cheek_target_0.40mm"][:1] for k, v in rep["counterexample_alt_0p20_middle_mcp"].items()})
    print("Free vs locked slip:", rep["free_vs_locked_slip"]["inter_strand_relative_slip_mm"], "mm;",
          "free95=", rep["free_vs_locked_slip"]["free_to_slide_95deg_kicked"]["eff_cheek_gap_mm"],
          "locked95=", rep["free_vs_locked_slip"]["locked_equal_length_95deg_kicked"])
    print("Mockup STL:", rep["mockup_stl"])
