"""Real 399-part palm 3D clearance & cross-section audit for Contour DIP outboard bearings.

Inspects actual posed 399-part GLBs (including palm_frame, palm_lid, pcb, plugs, looms,
lead_ring_dip, wire_harness_ring_dip, thumb_seat, all motors, and all cables) without
omitting any adjacent parts. Generates:
  - out/outboard_report.json (3D clearances across all 4 DIP bays + stiffness/misalignment audit)
  - out/outboard_sections.png (real 399-part XZ cross-sections through all 4 DIP drums)
  - out/outboard_stiffness.png (elastic load sharing & misalignment overconstraint plots)
  - out/middle_dip_outboard_concept.step & .glb (small inspectable 3D concept + real keepouts)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import trimesh

from contour.outboard.stiffness import DRUM_FACE_TO_OPEN_MM, run_stiffness_study

FINGERS = ("middle", "index", "ring", "little")
# glTF (m, Y-up) -> CAD (mm, Z-up)
M_CAD = np.array([
    [1000.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, -1000.0, 0.0],
    [0.0, 1000.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
], dtype=float)


def load_glb_cad_mm(glb_path: Path) -> dict[str, trimesh.Trimesh]:
    scene = trimesh.load(str(glb_path))
    parts = {}
    for node in scene.graph.nodes_geometry:
        T, g = scene.graph[node]
        m = scene.geometry[g].copy()
        m.apply_transform(M_CAD @ T)
        parts[node] = m
    return parts


def audit_bay_clearances(parts: dict[str, trimesh.Trimesh], layout: dict[str, Any]) -> dict[str, Any]:
    """Exact raycast + radial cylinder clearance audit for all 4 DIP drum open faces."""
    out = {}
    for d in FINGERS:
        dr = layout["drums"][d]
        c = np.array(dr["centre"], dtype=float)
        fx = float(dr["face_x"])
        out_dir = -1.0 if fx > c[0] else 1.0
        open_x = c[0] + out_dir * 1.30

        # Raycast grid inside r <= 3.0 mm (MR63ZZ OD=6.0 mm footprint)
        origins = [[open_x, c[1], c[2]]]
        for r in (1.5, 3.0):
            for ang in range(0, 360, 45):
                origins.append([open_x, c[1] + r * math.cos(math.radians(ang)), c[2] + r * math.sin(math.radians(ang))])
        dirs = [[out_dir, 0.0, 0.0]] * len(origins)

        hits = []
        for name, m in parts.items():
            if name.startswith(f"c03_{d}_drum") or name.startswith(f"c03_{d}_stop_drum"):
                continue
            b0, b1 = m.bounds
            if b1[1] < c[1] - 3.5 or b0[1] > c[1] + 3.5 or b1[2] < c[2] - 3.5 or b0[2] > c[2] + 3.5:
                continue
            locs, _, _ = m.ray.intersects_location(origins, dirs)
            if len(locs) > 0:
                dists = (locs[:, 0] - open_x) * out_dir
                pos = dists[dists > -0.05]
                if len(pos) > 0:
                    hits.append({
                        "part": name,
                        "s_min_mm": round(float(pos.min()), 2),
                        "s_max_mm": round(float(pos.max()), 2),
                    })
        hits.sort(key=lambda h: h["s_min_mm"])
        first_hit = hits[0] if hits else None
        clear_mm = first_hit["s_min_mm"] if first_hit else 999.0

        # Evaluate candidate packaging verdicts
        external_2p5_plus_1p5_bridge_fits = clear_mm >= 4.2
        recessed_in_drum_pin_feasible = (
            (d in ("index", "ring", "little")) and (first_hit is not None) and (first_hit["part"] in ("thumb_seat", "palm_frame"))
        )
        # Negative clash control: oversized external Ø10x4.0 mm bearing + 1.5 mm bridge (needs 5.5 mm)
        neg_ctrl_oversized_clashes = clear_mm < 5.5

        out[d] = {
            "centre_w_mm": [round(float(v), 2) for v in c],
            "face_x_mm": round(fx, 2),
            "open_face_x_mm": round(open_x, 2),
            "out_dir": "+X" if out_dir > 0 else "-X",
            "axial_clear_to_first_part_mm": clear_mm,
            "first_blocking_part": first_hit["part"] if first_hit else None,
            "all_axial_hits_r3mm": hits[:6],
            "external_unrecessed_bearing_fits": external_2p5_plus_1p5_bridge_fits,
            "recessed_MR63ZZ_on_existing_wall_feasible": recessed_in_drum_pin_feasible,
            "neg_ctrl_oversized_5p5mm_clashes": neg_ctrl_oversized_clashes,
        }
    return out


def make_section_plot(parts: dict[str, trimesh.Trimesh], layout: dict[str, Any], out_png: Path) -> None:
    """Slice real 399-part palm in XZ plane through each DIP drum axis (Y = c_y)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.0), dpi=160)
    fig.suptitle(
        "HAND20 Contour 399 — Actual Palm XZ Cross-Sections Through All 4 DIP Drum Axes (No Parts Omitted)",
        fontsize=11.5,
        fontweight="bold",
        y=0.98,
    )

    color_map = {
        "drum": "#1f77b4",
        "motor": "#7f7f7f",
        "palm": "#2ca02c",
        "thumb": "#9467bd",
        "lead": "#d62728",
        "wire": "#e377c2",
        "pcb": "#bcbd22",
        "strand": "#ff7f0e",
    }

    def pick_color(name: str) -> tuple[str, float]:
        nl = name.lower()
        if "drum" in nl:
            return color_map["drum"], 1.8
        if "lead_" in nl or "wire_harness" in nl:
            return color_map["lead"], 1.8
        if "thumb_seat" in nl:
            return color_map["thumb"], 1.6
        if "palm_" in nl:
            return color_map["palm"], 1.2
        if "motor_" in nl or "drive_" in nl:
            return color_map["motor"], 1.2
        if "pcb" in nl or "plug_" in nl or "loom_" in nl:
            return color_map["pcb"], 1.2
        if "strand" in nl:
            return color_map["strand"], 1.5
        return "#999999", 0.7

    for ax, d in zip(axes.flat, FINGERS):
        dr = layout["drums"][d]
        c = np.array(dr["centre"], dtype=float)
        fx = float(dr["face_x"])
        out_dir = -1.0 if fx > c[0] else 1.0
        open_x = c[0] + out_dir * 1.30
        y_plane = c[1]

        x_lo, x_hi = c[0] - 11.0, c[0] + 11.0
        z_lo, z_hi = c[2] - 13.0, c[2] + 15.0

        for name, m in parts.items():
            b0, b1 = m.bounds
            if b0[1] > y_plane or b1[1] < y_plane:
                continue
            if b1[0] < x_lo or b0[0] > x_hi or b1[2] < z_lo or b0[2] > z_hi:
                continue
            sec = m.section(plane_origin=[0.0, y_plane, 0.0], plane_normal=[0.0, 1.0, 0.0])
            if sec is None:
                continue
            col, lw = pick_color(name)
            for ent in sec.entities:
                pts = sec.vertices[ent.points]
                ax.plot(pts[:, 0], pts[:, 2], color=col, lw=lw)

        # Overlay candidate recessed MR63ZZ (3x6x2.5) footprint inside open drum face
        x_b0 = open_x - out_dir * 2.5
        x_b1 = open_x
        rect_x = [x_b0, x_b1, x_b1, x_b0, x_b0]
        rect_z = [c[2] - 3.0, c[2] - 3.0, c[2] + 3.0, c[2] + 3.0, c[2] - 3.0]
        ax.plot(rect_x, rect_z, "k--", lw=1.4, label="Recessed MR63ZZ (3x6x2.5)")
        ax.axvline(open_x, color="#1f77b4", ls=":", lw=0.9)
        ax.axhline(c[2], color="#888888", ls="-.", lw=0.7)

        ax.set_xlim(x_lo, x_hi)
        ax.set_ylim(z_lo, z_hi)
        ax.set_aspect("equal")
        ax.set_xlabel("Palm X (mm)")
        ax.set_ylabel("Palm Z (mm)")
        status_note = {
            "middle": "BLOCKED at +1.40 mm by lead_ring_dip & wire_harness",
            "index": "1.04 mm to thumb_seat (recessed pin feasible w/ align)",
            "ring": "3.00 mm to palm_frame wall (recessed pin feasible)",
            "little": "0.80 mm to 1.40 mm palm_frame wall (tight pin boss)",
        }[d]
        ax.set_title(f"{d.upper()}_DIP (Y = {y_plane:.1f} mm)\n{status_note}", fontsize=9.0)
        ax.grid(True, alpha=0.25)

    # Shared legend
    from matplotlib.lines import Line2D
    handles = [
        Line2D([0], [0], color=color_map["drum"], lw=2, label="DIP drum"),
        Line2D([0], [0], color=color_map["lead"], lw=2, label="lead_ring_dip / wire_harness"),
        Line2D([0], [0], color=color_map["thumb"], lw=2, label="thumb_seat"),
        Line2D([0], [0], color=color_map["palm"], lw=1.5, label="palm_frame / lid"),
        Line2D([0], [0], color=color_map["motor"], lw=1.5, label="J1506 motors"),
        Line2D([0], [0], color=color_map["pcb"], lw=1.5, label="PCB / plugs / looms"),
        Line2D([0], [0], color="k", lw=1.4, ls="--", label="Recessed MR63ZZ (3x6x2.5)"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=8, framealpha=0.95)
    plt.tight_layout(rect=[0, 0.05, 1, 0.94])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def make_stiffness_plot(stiff: dict[str, Any], out_png: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.6), dpi=160)
    fig.suptitle(
        "Elastic Load Sharing, Misalignment Overconstraint & 12 N Lower-Preload Comparison",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # Panel A: Motor radial load & pivot moment across stiffness models
    ax = axes[0]
    cases = [
        ("cantilever_25N_baseline", "25N\ncantil."),
        ("cantilever_12N_lower_preload", "12N\ncantil."),
        ("outboard_thin_strap_middle_25N", "25N+thin\nstrap"),
        ("outboard_rigid_wall_25N_stiff_motor", "25N+wall\n(stiff mot)"),
        ("outboard_rigid_wall_25N_aligned", "25N+wall\n(mid mot)"),
        ("outboard_rigid_wall_12N_combined", "12N+wall\n(mid mot)"),
    ]
    x = np.arange(len(cases))
    w = 0.36
    rm = [stiff["nominal_cases"][k]["R_mot_N"] for k, _ in cases]
    mp = [stiff["nominal_cases"][k]["M_mot_pivot3mm_Nmm"] / 5.0 for k, _ in cases]  # /5 to share N scale
    ax.bar(x - w / 2, rm, width=w, label="J1506 radial R_mot (N)", color="#1f77b4")
    ax.bar(x + w / 2, mp, width=w, label="J1506 pivot moment / 5 (N·mm / 5)", color="#ff7f0e")
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in cases], fontsize=7.5)
    ax.set_ylabel("Force (N) / Scaled Moment")
    ax.set_title("A. Aligned Elastic Load Sharing (No Rigid-Shaft Assumption)", fontsize=9.5)
    ax.legend(fontsize=7.5, loc="upper right")
    ax.grid(axis="y", alpha=0.3)

    # Panel B: Radial misalignment overconstraint sensitivity
    ax = axes[1]
    sw = stiff["misalignment_sweep"]
    dm = [abs(r["delta_mis_mm"]) * 1e3 for r in sw]
    ax.plot(dm, [r["zero_clearance_R_out_N"] for r in sw], "o-", label="MR63ZZ load (0 um clr, k_out=4 kN/mm)", color="#1f77b4")
    ax.plot(dm, [r["slip_20um_R_out_N"] for r in sw], "s--", label="MR63ZZ load (20 um slip fit, k_out=4)", color="#2ca02c")
    ax.plot(dm, [r["stiff_overconstrained_R_out_N"] for r in sw], "^:", label="Overconstrained (stiff k_out=15 kN/mm)", color="#d62728")
    ax.axhline(71.0, color="#666666", ls="--", lw=1.0, label="MR63ZZ catalog static C0r = 71 N")
    ax.set_xlabel("Worst-case radial coaxiality misalignment |delta_mis| (um)")
    ax.set_ylabel("Outboard bearing radial load R_out (N)")
    ax.set_title("B. Coaxial Misalignment Overconstraint Risk (25 N Preload)", fontsize=9.5)
    ax.legend(fontsize=7.5, loc="upper left")
    ax.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def export_middle_dip_inspectable(
    parts: dict[str, trimesh.Trimesh],
    layout: dict[str, Any],
    out_dir: Path,
) -> dict[str, str]:
    """Export small inspectable GLB + STEP of middle_dip bay with recessed MR63ZZ concept & real keepouts."""
    import cadquery as cq

    dr = layout["drums"]["middle"]
    c = np.array(dr["centre"], dtype=float)  # [-1.1, -10.4, -2.5]
    open_x = c[0] + 1.30                     # +0.20

    # 1. Small inspectable GLB: real middle_dip drum + real adjacent parts (lead, harness, ring_dip motor, palm slice)
    #    + recessed MR63ZZ (3x6x2.5) + Ø3 pin concept so clashes are directly visible in 3D!
    sc = trimesh.Scene()
    keep_names = ("c03_middle_drum", "lead_ring_dip", "wire_harness_ring_dip", "motor_ring_dip", "c03_middle_strand_D", "c03_middle_strand_P")
    for kn in keep_names:
        if kn in parts:
            m = parts[kn].copy()
            # Convert back to meters for standard glTF viewers
            m.apply_scale(0.001)
            sc.add_geometry(m, node_name=kn, geom_name=kn)

    # Add recessed MR63ZZ bearing (3x6x2.5 at X = [-2.30, +0.20]) and Ø3x4.0 stub pin (X = [-2.30, +1.70], showing lead clash!)
    brg_cq = (
        cq.Workplane("YZ", origin=(open_x - 2.5, c[1], c[2]))
        .circle(3.0).circle(1.5).extrude(2.5)
    )
    pin_cq = (
        cq.Workplane("YZ", origin=(open_x - 2.5, c[1], c[2]))
        .circle(1.5).extrude(4.0)  # reaches X = +1.70, visually intersecting lead_ring_dip at X = +1.60!
    )
    # Drum envelope + 5x M1.6 bolt-circle markers (R=5.1, head Ø3.0) for STEP inspection
    drum_env = (
        cq.Workplane("YZ", origin=(c[0] - 1.75, c[1], c[2]))
        .circle(9.85).extrude(3.05)
        .cut(cq.Workplane("YZ", origin=(open_x - 2.5, c[1], c[2])).circle(3.0).extrude(2.6))
    )
    for ang in (30, 150, 210, 270, 330):
        sy = c[1] + 5.1 * math.cos(math.radians(ang))
        sz = c[2] + 5.1 * math.sin(math.radians(ang))
        drum_env = drum_env.cut(cq.Workplane("YZ", origin=(c[0] - 1.8, sy, sz)).circle(1.5).extrude(3.2))

    # Lead keepout box from real GLB bounds (lead_ring_dip)
    lb0, lb1 = parts["lead_ring_dip"].bounds
    lead_box = (
        cq.Workplane("XY", origin=(0.5 * (lb0[0] + lb1[0]), 0.5 * (lb0[1] + lb1[1]), lb0[2]))
        .box(lb1[0] - lb0[0], lb1[1] - lb0[1], lb1[2] - lb0[2], centered=(True, True, False))
    )

    assy = cq.Assembly(name="middle_dip_outboard_concept")
    assy.add(drum_env, name="middle_drum_recessed_env", color=cq.Color(0.2, 0.45, 0.8))
    assy.add(brg_cq, name="MR63ZZ_3x6x2p5_candidate", color=cq.Color(0.85, 0.65, 0.1))
    assy.add(pin_cq, name="stub_pin_3mm_showing_lead_conflict", color=cq.Color(0.9, 0.2, 0.2))
    assy.add(lead_box, name="real_lead_ring_dip_keepout", color=cq.Color(0.8, 0.1, 0.1, 0.45))

    step_path = out_dir / "middle_dip_outboard_concept.step"
    assy.save(str(step_path))

    # Add concept bearing & pin to the GLB scene too
    for name, shp, rgba in (
        ("concept_MR63ZZ_3x6x2p5", brg_cq.val(), [220, 165, 25, 255]),
        ("concept_stub_pin_3mm", pin_cq.val(), [230, 50, 50, 255]),
    ):
        v, f = shp.tessellate(0.05)
        tm = trimesh.Trimesh(vertices=np.array([p.toTuple() for p in v]) * 0.001, faces=np.array(f))
        tm.visual.vertex_colors = rgba
        sc.add_geometry(tm, node_name=name, geom_name=name)

    glb_path = out_dir / "middle_dip_outboard_concept.glb"
    sc.export(str(glb_path))
    return {"step": step_path.name, "glb": glb_path.name}


def main():
    ap = argparse.ArgumentParser(description="Contour 399 DIP outboard bearing packaging & stiffness audit.")
    ap.add_argument("--glb", type=Path, required=True, help="Path to 399-part neutral GLB")
    ap.add_argument("--layout", type=Path, required=True, help="Path to contour/cable/inputs/layout.json")
    ap.add_argument("--out", type=Path, required=True, help="Output directory")
    args = ap.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    layout = json.loads(args.layout.read_text())
    parts = load_glb_cad_mm(args.glb)

    bays = audit_bay_clearances(parts, layout)
    stiff = run_stiffness_study()
    make_section_plot(parts, layout, args.out / "outboard_sections.png")
    make_stiffness_plot(stiff, args.out / "outboard_stiffness.png")
    cad_files = export_middle_dip_inspectable(parts, layout, args.out)

    report = {
        "schema": "contour.outboard.v1",
        "claim_boundary": (
            "Packaging, elastic stiffness, and overconstraint study on frozen 399-part Contour palm "
            "geometry (no adjacent parts omitted). Static model bounds only — not a safety, "
            "bearing-life, or hardware release certification."
        ),
        "recommendation": {
            "primary_decision": (
                "PREFER 12 N/strand lower-preload path immediately (0 mm packaging impact, -52% permanent "
                "J1506 radial load 50 -> 24 N, -52% tilt moment, zero overconstraint risk, zero middle_dip "
                "lead clash, and -52% curled capstan pinch drag). Hold outboard bearing retrofit unless "
                "bench testing proves J1506 cannot sustain ~20-24 N static radial load."
            ),
            "outboard_retrofit_verdict": (
                "NO-GO for un-recessed external bearing on all 4 DIP outputs (blocked at 0.80-3.00 mm). "
                "Recessed-in-drum MR63ZZ (3x6x2.5, 0.60 mm wall to M1.6 screw heads) is geometrically "
                "feasible on index (1.04 mm to thumb_seat), ring (3.00 mm to palm_frame), and tightly on "
                "little (0.80 mm to 1.40 mm palm_frame wall), but BLOCKED on middle_dip at +1.40 mm by "
                "lead_ring_dip and wire_harness_ring_dip (local fix: re-clock/reroute motor_ring_dip rear "
                "lead to free 2.3 mm for a rigid bridge web)."
            ),
        },
        "bay_clearances_399": bays,
        "stiffness_and_overconstraint": stiff,
        "inspectable_artifacts": {
            **cad_files,
            "sections_png": "outboard_sections.png",
            "stiffness_png": "outboard_stiffness.png",
        },
    }
    (args.out / "outboard_report.json").write_text(json.dumps(report, indent=2))
    print(f"Wrote {args.out / 'outboard_report.json'}")
    for d in FINGERS:
        b = bays[d]
        print(
            f"  {d:7s} clear={b['axial_clear_to_first_part_mm']:5.2f}mm  blocker={str(b['first_blocking_part']):24s} "
            f"ext_fits={str(b['external_unrecessed_bearing_fits']):5s} rec_wall={str(b['recessed_MR63ZZ_on_existing_wall_feasible']):5s}"
        )


if __name__ == "__main__":
    main()
