"""Minimal strict reusable free-wire envelope & frozen-export contact gate.

Read-only against `slim.wiring.{routes,simulate,shapes,rod}` and optional frozen
STL/GLB cover/hardware meshes (plus optional OCCT BRep `slim.drives.local_shapes()`
stator solid check, excluding `contacts` pads intentionally). Separates four
independent condition axes:
  1. Cover / rear-zone budget (`OUTER_X`, `rear_keepout_x[0]`, Seam/Pearl planes)
  2. Retention / termination (`TAP_R = 7.80 mm` motor-back strip containment)
  3. Bend radius (`6.9 / 5.3 / 5.2 mm` kinematic floor, `R_inner / d`)
  4. Physical motor shell, foil edge, conservative 0.50 mm termination-protection
     cylinder, and `BONE_X` cheek clearance (distinctly measured, never conflated)

Fails closed on stale provenance, synthetic solver walls, or unmet gates.
No host paths are written into JSON outputs.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

from slim.profile import CONFIG
from slim.wiring import rod, routes, shapes
from slim.wiring.simulate import SHAPES, SUMMARY, solver_meta, sources, stamp

SCHEMA = "hand20.wire_envelope.v1"
WIRE_R = routes.OD / 2.0
TAP_R = 7.80
MOTOR_SHELL_R = 8.0
MOTOR_BACK_X = -routes.REAR                           # -9.55 mm (physical J1506 stator rear face)
MOTOR_FRONT_X = 9.45                                  # +9.45 mm (physical J1506 stator front face)
TERM_PLANE_X = -(routes.REAR + routes.TERM)           # -10.05 mm (0.50 mm termination-protection plane)
SEAM_REAR_X = -10.80                                  # slim/balanced.py REAR
PEARL_LEADS_X = -10.90                                # slim/organic.py LEADS
REAR_ZONE_OUTER_X = float(CONFIG["interface"]["rear_keepout_x"][0])  # -11.25 mm
REAR_ZONE_WIDTH_MM = round(float(CONFIG["interface"]["rear_keepout_x"][1] - REAR_ZONE_OUTER_X), 4)
BEND_FLOORS = {"thumb_opposition": 5.3, "thumb_cmc": 5.2}
DEFAULT_BEND_FLOOR = 6.9
MIN_TAP_MARGIN_MM = 0.15
MIN_PHYSICAL_MOTOR_GAP_MM = 0.25                      # conservative analytic sharp-corner motor shell floor
MIN_TERMINATION_PROTECTION_GAP_MM = -0.01             # no intrusion into 0.50 mm termination protection cylinder
MIN_FOIL_DISC_GAP_MM = -0.01                          # seating on -10.05 mm foil plane allowed, no intrusion
MIN_CHEEK_CLEARANCE_MM = -0.01                        # BONE_X penalty contact tolerance


class ProvenanceError(RuntimeError):
    """Raised when stored wiring arrays or summary metadata are stale or inconsistent."""


def crossing_family(name: str) -> str:
    if name.startswith("thumb_"):
        return name
    return f"finger_{name.split('_', 1)[1]}"


def _load_wiring_files(wiring_dir: Path | None) -> tuple[dict[str, np.ndarray], dict[str, Any]]:
    npz_path = (wiring_dir / "shapes.npz") if wiring_dir else SHAPES
    sum_path = (wiring_dir / "summary.json") if wiring_dir else SUMMARY
    if not npz_path.is_file() or not sum_path.is_file():
        raise ProvenanceError(f"Missing shapes.npz or summary.json in {npz_path.parent}")
    raw = dict(np.load(npz_path))
    summary = json.loads(sum_path.read_text(encoding="utf-8"))
    return raw, summary


def verify_provenance(
    raw: dict[str, np.ndarray],
    summary: dict[str, Any],
    *,
    expected_stamp: str | None = None,
    expected_sources: dict[str, str] | None = None,
    expected_solver: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Fail closed on stale stamp, sources, solver mode, dtype, or unconverged residuals."""
    want_stamp = stamp() if expected_stamp is None else expected_stamp
    want_sources = sources() if expected_sources is None else expected_sources
    want_solver = solver_meta() if expected_solver is None else expected_solver

    npz_stamp = str(raw.get("stamp", ""))
    sum_stamp = str(summary.get("stamp", ""))
    if not (npz_stamp == sum_stamp == want_stamp):
        raise ProvenanceError(
            f"Stale wiring stamp: npz={npz_stamp!r}, summary={sum_stamp!r}, expected={want_stamp!r}"
        )
    if summary.get("sources") != want_sources:
        raise ProvenanceError("Stale wiring sources SHA-256 mismatch vs current profile/skeleton/palm")
    if summary.get("solver") != want_solver:
        raise ProvenanceError("Stale wiring solver metadata mismatch vs current simulate.solver_meta()")
    if summary["solver"].get("obstacle_mode") != "free" or summary["solver"].get("include_outer_x") is not False:
        raise ProvenanceError("Non-free or phantom OUTER_X solver mode is refused")
    if summary["solver"].get("moving_dtype") != "f8":
        raise ProvenanceError(f"Expected unrounded float64 moving arrays, got {summary['solver'].get('moving_dtype')!r}")
    for name in routes.CROSSINGS:
        if raw[f"{name}.nodes"].dtype != np.float64 or raw[f"{name}.angles"].dtype != np.float64:
            raise ProvenanceError(f"{name} arrays are not float64")
        res = float(summary["crossings"][name]["residual"])
        if res > routes.MAX_RESIDUAL:
            raise ProvenanceError(f"{name} residual {res:.3e} exceeds MAX_RESIDUAL {routes.MAX_RESIDUAL:.3e}")
    return {
        "stamp": want_stamp,
        "sources": want_sources,
        "solver": want_solver,
        "verified": True,
    }


def _finite_cyl_gap(pts_local: np.ndarray, x0: float, x1: float, radius: float) -> float:
    """Exact outer-jacket signed distance from free wire points to finite cylinder X in [x0, x1], rho <= radius."""
    rho = np.hypot(pts_local[:, 1], pts_local[:, 2])
    dr = rho - radius
    dx = np.maximum(x0 - pts_local[:, 0], pts_local[:, 0] - x1)
    outside = np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0))
    inside = np.minimum(np.maximum(dr, dx), 0.0)
    return float((outside + inside).min() - WIRE_R)


def _corner_circle_gap(pts_local: np.ndarray, x_c: float, r_c: float) -> float:
    """Outer-jacket distance from free wire points to sharp circle (X=x_c, rho=r_c)."""
    rho = np.hypot(pts_local[:, 1], pts_local[:, 2])
    return float(np.hypot(pts_local[:, 0] - x_c, rho - r_c).min() - WIRE_R)


def _brep_stator_gap(stator_shape, pts_local: np.ndarray) -> float:
    """Exact OCCT BRep distance from closest free wire points to physical J1506 stator (excluding contacts pads)."""
    import cadquery as cq

    rho = np.hypot(pts_local[:, 1], pts_local[:, 2])
    dr = rho - MOTOR_SHELL_R
    dx = np.maximum(MOTOR_BACK_X - pts_local[:, 0], pts_local[:, 0] - MOTOR_FRONT_X)
    approx = np.hypot(np.maximum(dr, 0.0), np.maximum(dx, 0.0)) + np.minimum(np.maximum(dr, dx), 0.0)
    idx = np.argsort(approx)[:12]
    return float(min(stator_shape.distance(cq.Vertex.makeVertex(*pts_local[i])) for i in idx) - WIRE_R)


def audit_wiring(
    wiring_dir: Path | None = None,
    *,
    include_brep: bool = False,
    expected_stamp: str | None = None,
    expected_sources: dict[str, str] | None = None,
    expected_solver: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Audit all 15 moving crossings across cover, retention, bend, and motor/termination axes."""
    raw, summary = _load_wiring_files(wiring_dir)
    prov = verify_provenance(
        raw,
        summary,
        expected_stamp=expected_stamp,
        expected_sources=expected_sources,
        expected_solver=expected_solver,
    )
    outer_x = float(routes.OUTER_X)

    stator_shape = None
    if include_brep:
        from slim import drives

        stator_shape = drives.local_shapes()["stator"]

    crossings: dict[str, Any] = {}
    families: dict[str, dict[str, Any]] = {}

    for name in routes.CROSSINGS:
        angles = np.asarray(raw[f"{name}.angles"], dtype=np.float64)
        nodes = np.asarray(raw[f"{name}.nodes"], dtype=np.float64)
        r = routes.route(name)

        worst_outer = (float("inf"), 0.0, float("inf"), float("inf"))
        worst_min_x = float("inf")
        worst_phys = (float("inf"), 0.0, "parent", None)
        worst_phys_corner = float("inf")
        worst_foil = float("inf")
        worst_foil_corner = float("inf")
        worst_term_prot = float("inf")
        worst_cheek = (float("inf"), 0.0)
        coplanar = False

        for q_val, x in zip(angles, nodes):
            qf = float(q_val)
            T = routes._relative(name, qf)
            parent_min_x = float(x[..., 0].min() - WIRE_R)
            child_pts = (x - T[:3, 3]) @ T[:3, :3]
            child_min_x = float(child_pts[..., 0].min() - WIRE_R)
            gp = parent_min_x - outer_x
            gc = child_min_x - outer_x
            m = min(gp, gc)
            if m < worst_outer[0]:
                worst_outer = (m, qf, gp, gc)
            worst_min_x = min(worst_min_x, parent_min_x, child_min_x)

            free_p = x[:, 2:-2].reshape(-1, 3)
            free_c = child_pts[:, 2:-2].reshape(-1, 3)
            for side_label, pts in (("parent", free_p), ("child", free_c)):
                pm = _finite_cyl_gap(pts, MOTOR_BACK_X, MOTOR_FRONT_X, MOTOR_SHELL_R)
                if pm < worst_phys[0]:
                    worst_phys = (pm, qf, side_label, pts)
                worst_phys_corner = min(worst_phys_corner, _corner_circle_gap(pts, MOTOR_BACK_X, MOTOR_SHELL_R))
                worst_foil = min(worst_foil, _finite_cyl_gap(pts, TERM_PLANE_X, MOTOR_BACK_X, TAP_R))
                worst_foil_corner = min(worst_foil_corner, _corner_circle_gap(pts, TERM_PLANE_X, TAP_R))
                worst_term_prot = min(worst_term_prot, _finite_cyl_gap(pts, TERM_PLANE_X, MOTOR_FRONT_X, MOTOR_SHELL_R))

            if np.allclose(T[:3, 0], [1.0, 0.0, 0.0]):
                coplanar = True
                cheek_g = float(routes.BONE_X - (free_p[:, 0].max() + WIRE_R))
                if cheek_g < worst_cheek[0]:
                    worst_cheek = (cheek_g, qf)

        brep_gap = _brep_stator_gap(stator_shape, worst_phys[3]) if stator_shape is not None else None

        out_r = float(np.linalg.norm(routes.corners(routes.out_strip(r)), axis=1).max())
        in_r = float(np.linalg.norm(routes.corners(routes.in_strip(r)), axis=1).max())
        tap_margin = TAP_R - max(out_r, in_r)

        min_r = float(1.0 / np.linalg.norm(np.stack([rod.curvature(x) for x in nodes]), axis=3).max())
        floor_r = BEND_FLOORS.get(name, DEFAULT_BEND_FLOOR)
        r_inner_over_d = (min_r - WIRE_R) / routes.OD

        rec = {
            "family": crossing_family(name),
            "cover_rear_zone": {
                "jacket_min_x_mm": round(worst_min_x, 4),
                "gap_to_outer_x_mm": round(worst_outer[0], 4),
                "parent_gap_to_outer_x_mm": round(worst_outer[2], 4),
                "child_gap_to_outer_x_mm": round(worst_outer[3], 4),
                "worst_at_deg": round(worst_outer[1], 2),
                "gap_to_rear_keepout_11p25_mm": round(worst_min_x - REAR_ZONE_OUTER_X, 4),
                "gap_to_seam_plane_10p80_mm": round(worst_min_x - SEAM_REAR_X, 4),
                "gap_to_pearl_leads_10p90_mm": round(worst_min_x - PEARL_LEADS_X, 4),
            },
            "retention": {
                "out_strip_max_r_mm": round(out_r, 4),
                "in_strip_max_r_mm": round(in_r, 4),
                "tap_margin_to_7p80_mm": round(tap_margin, 4),
            },
            "bend": {
                "min_radius_mm": round(min_r, 4),
                "floor_mm": floor_r,
                "margin_mm": round(min_r - floor_r, 4),
                "r_inner_over_d": round(r_inner_over_d, 2),
            },
            "motor_and_termination": {
                "physical_motor_analytic_gap_mm": round(worst_phys[0], 4),
                "physical_motor_corner_gap_mm": round(worst_phys_corner, 4),
                "physical_motor_at_deg": round(worst_phys[1], 2),
                "physical_motor_side": worst_phys[2],
                "physical_motor_brep_gap_mm": round(brep_gap, 4) if brep_gap is not None else None,
                "brep_minus_analytic_mm": round(brep_gap - worst_phys[0], 4) if brep_gap is not None else None,
                "foil_disc_7p80_gap_mm": round(worst_foil, 4),
                "foil_corner_7p80_gap_mm": round(worst_foil_corner, 4),
                "termination_protection_0p5_gap_mm": round(worst_term_prot, 4),
                "bone_cheek_gap_mm": round(worst_cheek[0], 4) if coplanar else None,
            },
        }
        crossings[name] = rec

        fam = rec["family"]
        if fam not in families:
            families[fam] = {
                "crossings": [],
                "min_gap_to_outer_x_mm": float("inf"),
                "min_gap_to_rear_keepout_11p25_mm": float("inf"),
                "min_tap_margin_mm": float("inf"),
                "min_bend_margin_mm": float("inf"),
                "min_physical_motor_analytic_gap_mm": float("inf"),
                "min_physical_motor_brep_gap_mm": float("inf") if include_brep else None,
                "min_termination_protection_0p5_gap_mm": float("inf"),
            }
        frec = families[fam]
        frec["crossings"].append(name)
        frec["min_gap_to_outer_x_mm"] = round(min(frec["min_gap_to_outer_x_mm"], rec["cover_rear_zone"]["gap_to_outer_x_mm"]), 4)
        frec["min_gap_to_rear_keepout_11p25_mm"] = round(min(frec["min_gap_to_rear_keepout_11p25_mm"], rec["cover_rear_zone"]["gap_to_rear_keepout_11p25_mm"]), 4)
        frec["min_tap_margin_mm"] = round(min(frec["min_tap_margin_mm"], rec["retention"]["tap_margin_to_7p80_mm"]), 4)
        frec["min_bend_margin_mm"] = round(min(frec["min_bend_margin_mm"], rec["bend"]["margin_mm"]), 4)
        frec["min_physical_motor_analytic_gap_mm"] = round(min(frec["min_physical_motor_analytic_gap_mm"], rec["motor_and_termination"]["physical_motor_analytic_gap_mm"]), 4)
        if include_brep and brep_gap is not None:
            frec["min_physical_motor_brep_gap_mm"] = round(min(frec["min_physical_motor_brep_gap_mm"], brep_gap), 4)
        frec["min_termination_protection_0p5_gap_mm"] = round(min(frec["min_termination_protection_0p5_gap_mm"], rec["motor_and_termination"]["termination_protection_0p5_gap_mm"]), 4)

    report = {
        "schema": SCHEMA,
        "status": "Nominal free elastic-rod geometry audit only; not a physical or flex-life qualification.",
        "rear_zone_budget_mm": {
            "motor_back_x": float(CONFIG["interface"]["rear_keepout_x"][1]),
            "termination": float(CONFIG["interface"]["tail"]["termination"]),
            "wire_od_max": float(CONFIG["interface"]["tail"]["wire_od_max"]),
            "running_gap": float(CONFIG["interface"]["tail"]["running_gap"]),
            "outer_x": outer_x,
            "rear_keepout_x_min": REAR_ZONE_OUTER_X,
            "total_width": REAR_ZONE_WIDTH_MM,
            "seam_rear_plane_x": SEAM_REAR_X,
            "pearl_leads_plane_x": PEARL_LEADS_X,
        },
        "provenance": prov,
        "families": families,
        "crossings": crossings,
    }
    report["gates"] = evaluate_gates(report)
    return report


def evaluate_gates(report: dict[str, Any]) -> dict[str, Any]:
    """Evaluate strict fail-closed gates across all four separated axes (no waivers)."""
    rear_fails = []
    retention_fails = []
    bend_fails = []
    motor_term_fails = []

    for name, rec in report["crossings"].items():
        if rec["cover_rear_zone"]["gap_to_outer_x_mm"] <= -0.01:
            rear_fails.append(f"{name} ({rec['cover_rear_zone']['gap_to_outer_x_mm']:+.4f} mm vs OUTER_X)")
        if rec["retention"]["tap_margin_to_7p80_mm"] < MIN_TAP_MARGIN_MM:
            retention_fails.append(f"{name} (tap_margin={rec['retention']['tap_margin_to_7p80_mm']:+.4f} mm)")
        if rec["bend"]["margin_mm"] <= 0.0:
            bend_fails.append(
                f"{name} (R={rec['bend']['min_radius_mm']:.4f} <= {rec['bend']['floor_mm']:.2f} mm)"
            )
        mt = rec["motor_and_termination"]
        if mt["physical_motor_analytic_gap_mm"] < MIN_PHYSICAL_MOTOR_GAP_MM:
            motor_term_fails.append(
                f"{name} (physical_motor_analytic={mt['physical_motor_analytic_gap_mm']:+.4f} < {MIN_PHYSICAL_MOTOR_GAP_MM:.2f} mm)"
            )
        if mt["termination_protection_0p5_gap_mm"] < MIN_TERMINATION_PROTECTION_GAP_MM:
            motor_term_fails.append(
                f"{name} (term_protection_0p5={mt['termination_protection_0p5_gap_mm']:+.4f} mm)"
            )
        if mt["foil_disc_7p80_gap_mm"] < MIN_FOIL_DISC_GAP_MM:
            motor_term_fails.append(
                f"{name} (foil_disc_7p80={mt['foil_disc_7p80_gap_mm']:+.4f} mm)"
            )
        cheek = mt["bone_cheek_gap_mm"]
        if cheek is not None and cheek < MIN_CHEEK_CLEARANCE_MM:
            motor_term_fails.append(f"{name} (cheek_gap={cheek:+.4f} mm)")

    mesh_fails = []
    if "mesh_clearance" in report and report["mesh_clearance"] is not None:
        mc = report["mesh_clearance"]
        if mc["worst_jacket_gap_mm"] <= 0.0:
            mesh_fails.append(
                f"{mc['worst_loom']} ({mc['worst_jacket_gap_mm']:+.4f} mm in pose {mc['pose']})"
            )

    all_passed = not (rear_fails or retention_fails or bend_fails or motor_term_fails or mesh_fails)
    return {
        "passed": all_passed,
        "rear_zone_outer_x": {"passed": not rear_fails, "failures": rear_fails},
        "retention_tap_radius": {"passed": not retention_fails, "failures": retention_fails},
        "bend_radius_floor": {"passed": not bend_fails, "failures": bend_fails},
        "motor_shell_and_termination": {"passed": not motor_term_fails, "failures": motor_term_fails},
        "frozen_mesh_clearance": {"passed": not mesh_fails, "failures": mesh_fails},
    }


def _wire_bvh(wire_pts: np.ndarray):
    """Build an FCL BVHModel of thin triangular ribbons along a (4, N, 3) wire bundle."""
    import fcl

    verts = []
    tris = []
    eps = np.array([1e-5, 0.0, 0.0])
    idx = 0
    for w in range(wire_pts.shape[0]):
        p = wire_pts[w]
        for i in range(p.shape[0] - 1):
            a, b = p[i], p[i + 1]
            c = 0.5 * (a + b) + eps
            verts.extend((a, b, c))
            tris.append((idx, idx + 1, idx + 2))
            idx += 3
    m = fcl.BVHModel()
    m.beginModel(len(verts), len(tris))
    m.addSubModel(np.asarray(verts, dtype=np.float64), np.asarray(tris, dtype=np.int64))
    m.endModel()
    return fcl.CollisionObject(m, fcl.Transform())


def measure_mesh_clearance(
    mesh_or_path: Path | Any,
    pose: str = "neutral",
    *,
    moving_only: bool = True,
    world_wires: dict[str, np.ndarray] | None = None,
) -> dict[str, Any]:
    """Measure exact FCL outer-jacket gap and nearest contact point against a frozen mesh."""
    import fcl
    import trimesh

    if isinstance(mesh_or_path, (str, Path)):
        loaded = trimesh.load(str(mesh_or_path), force="mesh")
        label = Path(mesh_or_path).name
    else:
        loaded = mesh_or_path
        label = "in_memory_mesh"

    if isinstance(loaded, trimesh.Scene):
        loaded = loaded.dump(concatenate=True)
    if not hasattr(loaded, "vertices") or len(loaded.faces) == 0:
        raise ValueError(f"Empty or unreadable mesh: {label}")

    mesh_bvh = fcl.BVHModel()
    mesh_bvh.beginModel(len(loaded.vertices), len(loaded.faces))
    mesh_bvh.addSubModel(
        np.asarray(loaded.vertices, dtype=np.float64),
        np.asarray(loaded.faces, dtype=np.int64),
    )
    mesh_bvh.endModel()
    mesh_obj = fcl.CollisionObject(mesh_bvh, fcl.Transform())

    world_wires = shapes.world(pose) if world_wires is None else world_wires
    per_loom: dict[str, Any] = {}
    worst = (float("inf"), None, None)

    req = fcl.DistanceRequest(enable_nearest_points=True)
    for loom_name, pts in sorted(world_wires.items()):
        if moving_only and (loom_name.startswith("loom_j") or loom_name.endswith("_spread") or loom_name == "loom_thumb_opposition"):
            continue
        wire_obj = _wire_bvh(pts)
        res = fcl.DistanceResult()
        d = float(fcl.distance(wire_obj, mesh_obj, req, res))
        gap = d - WIRE_R
        np_wire = [round(float(v), 3) for v in res.nearest_points[0]]
        np_mesh = [round(float(v), 3) for v in res.nearest_points[1]]
        per_loom[loom_name] = {
            "centerline_dist_mm": round(d, 4),
            "jacket_gap_mm": round(gap, 4),
            "nearest_wire_xyz_mm": np_wire,
            "nearest_mesh_xyz_mm": np_mesh,
        }
        if gap < worst[0]:
            worst = (gap, loom_name, np_mesh)

    return {
        "mesh_name": label,
        "pose": pose,
        "moving_only": moving_only,
        "worst_loom": worst[1],
        "worst_jacket_gap_mm": round(worst[0], 4),
        "worst_contact_xyz_mm": worst[2],
        "per_loom": per_loom,
    }


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--wiring-dir", type=Path, default=None, help="Optional directory with shapes.npz & summary.json")
    p.add_argument("--brep", action="store_true", help="Also measure exact OCCT BRep stator clearance (excludes contacts pads)")
    p.add_argument("--mesh", type=Path, default=None, help="Optional frozen STL/GLB mesh for FCL nearest-contact check")
    p.add_argument("--pose", default="neutral", help="Named pose for --mesh check (default: neutral)")
    p.add_argument("--out", type=Path, default=None, help="Optional path to write JSON report")
    p.add_argument("--strict", action="store_true", help="Exit non-zero if any gate fails")
    args = p.parse_args(argv)

    rep = audit_wiring(args.wiring_dir, include_brep=args.brep)
    if args.mesh is not None:
        rep["mesh_clearance"] = measure_mesh_clearance(args.mesh, pose=args.pose)
        rep["gates"] = evaluate_gates(rep)

    text = json.dumps(rep, indent=2) + "\n"
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8")
    else:
        print(text)

    if args.strict and not rep["gates"]["passed"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
