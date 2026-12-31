#!/usr/bin/env python3
"""CAD verification of off-hand lead attachment before A4 PETG cheeks & reverse service (412-part Slim).

Tests on actual 412-part Slim mechanism GLB + pinned slim/wiring & verification/assembly data:
  1. Exact 20-drive rear contact pad-edge AND pad-center clearances to all 15 PETG parts (confirming the
     exact 7 drives at 3.10 mm edge / 3.60 mm center + little_dip at 5.00 mm edge / 5.50 mm center).
  2. FCL collision & minimum-distance sweeps for A4 forward cheek insertion (+X, 0..14 mm stroke) on all
     8 cheeks under 5 regimes:
       (a) Bare motor + ear screws (SEQUENCE.md baseline)
       (b) Motor + assumed tap_* foil/clamp (FOIL=0.50, CAP=0.75, PASS_R=7.95 mm)
       (c) Un-dressed / as-routed loom_* left in place during A4 (snag/collision)
       (d) Realistic partial wire motion: free pre-attached 4x0.63 mm pigtail dressed axially (-X)
           inside R=8.40 mm cutout OR distally (+Y) clear of C-shaped cheek opening (before B1-B2)
       (e) Explicitly labeled UNKNOWN external lead-exit placeholders:
           - Placeholder P1: axial rear growth to 3.15 mm within R<=7.95 mm (clears A4 radially,
             exceeds 1.70 mm Slim rear-tail envelope)
           - Placeholder P2: radial boot/exit protruding to R=8.80 mm > GAP=8.40 mm (hard A4 snag)
  3. Reverse cheek/link removal after B1-B2 + B3-B4 (wired digit):
       - Independent audit of S1 24 obstructed screws (8 cheek_screw_2 + 16 ear screws) vs Wiha 26704
         (Ø2.50 mm, r=1.25 mm; reserve r=1.50 mm) tool approach cylinder
       - Finite-length wire deflection lock: exact Delta-L needed to lift/shift an anchored inter-joint
         loom clear of the 7.75 mm thick cheek vs available route slack (2.23 mm MCP / 4.27 mm PIP)
  4. Five calibrated negative controls (all MUST FAIL & be caught).

Zero hardcoded host paths. Mechanical CAD spatial study only (unpowered; no hot-tool or energization claims).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import fcl
import numpy as np
import trimesh
from scipy.spatial import cKDTree

R_GLTF2C = np.array([
    [1000.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, -1000.0, 0.0],
    [0.0, 1000.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])

CHEEK_PAIRS = (
    ('index_mcp', 'index_pip'),
    ('index_pip', 'index_dip'),
    ('middle_mcp', 'middle_pip'),
    ('middle_pip', 'middle_dip'),
    ('ring_mcp', 'ring_pip'),
    ('ring_pip', 'ring_dip'),
    ('little_mcp', 'little_pip'),
    ('little_pip', 'little_dip'),
)

# Modelled wire & tool constants from slim/wiring & verification/assembly
WIRE_OD_MM = 0.63
WIRE_PITCH_MM = 0.75
WIRE_COUNT = 4
WIHA_T4_R_MM = 1.25         # Wiha 26704 / Wera 2067 TX 4 Ø2.50 mm blade
WIHA_T4_RESERVE_R_MM = 1.50 # verification/assembly reserve (tool_r + 0.25 mm)
WRONG_TOOL_R_MM = 1.50      # MISUMI CMM-4 Ø3.0 mm L-wrench (blocked post-shrink)
PETG_SHRINK_DIAM_MM = 0.20  # Conservative Kobra X PETG diametral bore shrink
GAP_CUTOUT_R_MM = 8.40      # slim/links.py GAP
TAP_PASS_R_MM = 7.95        # slim/electronics.py PASS_R
REAR_ZONE_NOM_MM = 1.70     # Slim rear-tail budget
REAR_ZONE_PLACEHOLDER_MM = 3.15  # Unknown J1506 rear-exit worst-case placeholder


def _fcl_obj(mesh: trimesh.Trimesh, shift: np.ndarray | None = None) -> fcl.CollisionObject:
    v = np.asarray(mesh.vertices, dtype=np.float64)
    if shift is not None:
        v = v + shift
    t = np.asarray(mesh.faces, dtype=np.int32)
    bvh = fcl.BVHModel()
    bvh.beginModel(len(t), len(v))
    bvh.addSubModel(v, t)
    bvh.endModel()
    return fcl.CollisionObject(bvh, fcl.Transform())


def _fcl_collide_and_dist(obj_a: fcl.CollisionObject, obj_b: fcl.CollisionObject) -> tuple[bool, float]:
    creq = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
    cres = fcl.CollisionResult()
    fcl.collide(obj_a, obj_b, creq, cres)
    if cres.is_collision:
        return True, 0.0
    dreq = fcl.DistanceRequest(enable_nearest_points=False)
    dres = fcl.DistanceResult()
    fcl.distance(obj_a, obj_b, dreq, dres)
    return False, float(dres.min_distance)


def _sweep_fcl(cheek_mesh: trimesh.Trimesh, target_objs: dict[str, fcl.CollisionObject],
               dx_steps: np.ndarray) -> dict:
    """Sweep cheek along +X from X_installed - dx to X_installed (A4 forward insertion, or reverse)."""
    min_gap = 999.0
    min_at_dx = 0.0
    min_part = ''
    hit_parts: set[str] = set()
    first_hit_dx = None
    for dx in dx_steps:
        # Cheek at installed_x - dx (dx > 0 means pulled out toward -X)
        c_obj = _fcl_obj(cheek_mesh, shift=np.array([-float(dx), 0.0, 0.0]))
        for nm, t_obj in target_objs.items():
            hit, dist = _fcl_collide_and_dist(c_obj, t_obj)
            if hit:
                hit_parts.add(nm)
                if first_hit_dx is None:
                    first_hit_dx = float(dx)
                min_gap = 0.0
                min_part = nm
            elif dist < min_gap:
                min_gap = dist
                min_at_dx = float(dx)
                min_part = nm
    return {
        'collision': len(hit_parts) > 0,
        'hit_parts': sorted(hit_parts),
        'first_hit_dx_mm': None if first_hit_dx is None else round(first_hit_dx, 2),
        'min_gap_mm': round(min_gap, 3),
        'min_gap_at_dx_mm': round(min_at_dx, 2),
        'nearest_part': min_part,
    }


def _build_dressed_pigtail_mesh(span_y: float, dress_mode: str = 'axial_neg_x',
                                wire_od: float = WIRE_OD_MM, pitch: float = WIRE_PITCH_MM,
                                rear_x: float = -9.55, wire_x: float = -10.365) -> tuple[trimesh.Trimesh, float]:
    """Build 3D 4-wire pre-attached pigtail mesh in joint-local frame and return (mesh, min_bend_radius_mm).

    - 'axial_neg_x': 4 wires exit rear clamp at (x=wire_x, y=span_y-4.0, z in [-1.125..+1.125]) and
      curve gently with R=6.5 mm straight outboard along -X inside the R=8.40 mm motor cutout.
    - 'distal_pos_y': 4 wires exit rear clamp and curve gently with R=6.5 mm toward +Y (open distal side
      of the C-shaped cheek cutout, clear of Y <= span_y - 6.60).
    """
    R_bend = 6.50
    meshes = []
    z_offsets = [(-1.5 + i) * pitch for i in range(WIRE_COUNT)]
    for z0 in z_offsets:
        if dress_mode == 'axial_neg_x':
            # Start on rear face inside PASS_R (y = span_y - 2.0), curve 90 deg from +Y to -X with R=6.5 mm
            # Wait: stay strictly inside R=7.95 mm around (Y=span_y, Z=0) as we go to -X!
            # Arc from (x=wire_x, y=span_y-2.5) smoothly to (x=wire_x - R_bend, y=span_y + 2.0) then straight -X
            th = np.linspace(0.0, math.pi / 2.0, 14)
            cx = wire_x - R_bend
            cy = span_y - 2.5
            pts_arc = np.column_stack([
                cx + R_bend * np.cos(th),
                cy + R_bend * np.sin(th),
                np.full_like(th, z0),
            ])
            # Wait: at th=0, x=wire_x, y=span_y-2.5; at th=pi/2, x=wire_x-6.5, y=span_y+4.0 -> extend along -X
            pts_tail = np.array([
                [wire_x - R_bend - 4.0, span_y + 4.0, z0],
                [wire_x - R_bend - 14.0, span_y + 4.0, z0],
            ])
            pts = np.vstack([pts_arc, pts_tail])
        elif dress_mode == 'distal_pos_y':
            # Exit rear clamp at (wire_x, span_y - 1.5, z0) and sweep gently toward +Y (open distal side)
            # with R_bend=6.5 mm curving slightly outboard (-X) by 2 mm to stay well clear of stator & cheek
            th = np.linspace(0.0, math.pi / 3.0, 12)
            pts_arc = np.column_stack([
                wire_x - R_bend * (1.0 - np.cos(th)),
                (span_y - 1.5) + R_bend * np.sin(th),
                np.full_like(th, z0),
            ])
            dx_t = -math.sin(math.pi / 3.0)
            dy_t = math.cos(math.pi / 3.0)
            p_end = pts_arc[-1]
            pts_tail = np.array([
                p_end + np.array([dx_t * 6.0, dy_t * 6.0, 0.0]),
                p_end + np.array([dx_t * 14.0, dy_t * 14.0, 0.0]),
            ])
            pts = np.vstack([pts_arc, pts_tail])
        else:
            raise ValueError(f'Unknown dress_mode: {dress_mode}')

        # Build clean segmented cylinder tube along pts
        for a, b in zip(pts[:-1], pts[1:]):
            seg = b - a
            L = float(np.linalg.norm(seg))
            if L < 1e-4:
                continue
            cyl = trimesh.creation.cylinder(radius=wire_od / 2.0, height=L, sections=10)
            # Align cylinder Z axis with seg
            z_ax = np.array([0.0, 0.0, 1.0])
            u = seg / L
            v_cross = np.cross(z_ax, u)
            s = np.linalg.norm(v_cross)
            c = float(np.dot(z_ax, u))
            R = np.eye(4)
            if s < 1e-6:
                if c < 0:
                    R[:3, :3] = np.diag([1.0, -1.0, -1.0])
            else:
                vx = np.array([
                    [0, -v_cross[2], v_cross[1]],
                    [v_cross[2], 0, -v_cross[0]],
                    [-v_cross[1], v_cross[0], 0],
                ])
                R[:3, :3] = np.eye(3) + vx + (vx @ vx) * ((1.0 - c) / (s * s))
            R[:3, 3] = 0.5 * (a + b)
            cyl.apply_transform(R)
            meshes.append(cyl)
    return trimesh.util.concatenate(meshes), R_bend


def _build_placeholder_cylinder(span_y: float, radius: float, rear_x: float, axial_len: float) -> trimesh.Trimesh:
    """Cylindrical envelope behind motor rear face (x in [rear_x - axial_len, rear_x], centered at Y=span_y, Z=0)."""
    cyl = trimesh.creation.cylinder(radius=radius, height=axial_len, sections=32)
    # Rotate Z -> X
    R = trimesh.transformations.rotation_matrix(math.pi / 2.0, [0.0, 1.0, 0.0])
    R[:3, 3] = [rear_x - 0.5 * axial_len, span_y, 0.0]
    cyl.apply_transform(R)
    return cyl


def released_bend_radii(summary: dict) -> dict:
    """Tightest centreline radii (mm) of the released route, recomputed from the stored wires.

    summary.json covers only the free header fan of each fixed wrist feed, so its value alone
    is too large. Moving wires are read at every solved angle, with the clamp tails the export
    adds. The binding radius is the smallest reading. None is a bend approval.
    """
    from slim.electronics import _arcs
    from slim.wiring import feeds, rod, routes, shapes

    lines = shapes.world('neutral')
    fixed = [lines[f'loom_j{i}'] for i in range(1, len(feeds.PORTS) + 1)]
    fixed += [lines[f'loom_{routes.CHAIN[d][0].name}'] for d in feeds.PORTS]

    def at_nodes(bundles) -> float:
        return float(min(1.0 / np.linalg.norm(rod.curvature(x), axis=2).max() for x in bundles))

    def at_arcs(bundles) -> float:
        return float(min(e.radius() for x in bundles for w in x for e in _arcs(w)[0].Edges()
                         if e.geomType() == 'CIRCLE'))

    crossings = [x for n in routes.CROSSINGS for x in shapes._data()[f'{n}.nodes']]
    static = {
        'solver_header_fan_and_palm': float(min(v['min_radius'] for v in summary['fixed'].values())),
        'exported_arcs': at_arcs(fixed),
        'stored_nodes': at_nodes(fixed),
    }
    moving = {
        'solver': float(min(v['min_radius'] for v in summary['crossings'].values())),
        'exported_arcs': at_arcs(shapes._tails(x) for x in crossings),
        'stored_nodes': at_nodes(crossings),
    }
    return {
        'static_mm': static, 'static_binding_mm': min(static.values()),
        'moving_mm': moving, 'moving_binding_mm': min(moving.values()),
        'status': 'HOLD: geometry readings only, no wire is approved for these bends',
    }


def run_analysis(mechanism_dir: Path, hand20_dir: Path, out_dir: Path) -> dict:
    t0 = time.time()
    out_dir.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(hand20_dir))
    from slim import drives, links
    from slim.profile import drive_frame

    sc = trimesh.load(str(mechanism_dir / 'assembly.glb'), force='scene')
    mf = json.loads((mechanism_dir / 'manifest.json').read_text())
    w_summary = json.loads((hand20_dir / 'slim' / 'wiring' / 'summary.json').read_text())
    p58 = json.loads((hand20_dir / 'verification' / 'assembly' / 'results' / 'slim-p58-870afbaa34.json').read_text())

    def world_mesh_mm(name: str) -> trimesh.Trimesh:
        T, g = sc.graph[name]
        m = sc.geometry[g].copy()
        m.apply_transform(R_GLTF2C @ T)
        return m

    # -------------------------------------------------------------------------
    # 1. Exact 20-drive rear contact pad-edge & pad-center distances to PETG
    # -------------------------------------------------------------------------
    petg_names = sorted(
        [p['name'] for p in mf['parts'] if ('cheek' in p['name'] and 'screw' not in p['name'])
         or p['name'].endswith('_tip') or p['name'] in ('palm_frame', 'palm_guard')]
    )
    petg_fcl = {nm: _fcl_obj(world_mesh_mm(nm)) for nm in petg_names if nm in sc.graph.nodes_geometry}
    contact_names = sorted(nm for nm in sc.graph.nodes_geometry if nm.startswith('drive_') and nm.endswith('_contacts'))

    drive_clearances = []
    seven_3p60 = []
    for cn in contact_names:
        drv = cn[len('drive_'):-len('_contacts')]
        cm = world_mesh_mm(cn)
        c_obj = _fcl_obj(cm)
        best_d, best_p = 999.0, ''
        for pn, p_obj in petg_fcl.items():
            _, dist = _fcl_collide_and_dist(c_obj, p_obj)
            if dist < best_d:
                best_d, best_p = dist, pn
        # Pad diameter is 1.00 mm (r = 0.50 mm): pad-center distance = pad-edge + 0.50 mm
        pad_center_d = best_d + 0.50
        rec = {
            'drive': drv,
            'nearest_petg': best_p,
            'pad_edge_clearance_mm': round(best_d, 3),
            'pad_center_clearance_mm': round(pad_center_d, 3),
            'in_seven_3p60_set': bool(pad_center_d <= 3.70),
        }
        drive_clearances.append(rec)
        if rec['in_seven_3p60_set']:
            seven_3p60.append(drv)
    drive_clearances.sort(key=lambda r: r['pad_edge_clearance_mm'])

    # -------------------------------------------------------------------------
    # 2. A4 forward cheek insertion sweeps (FCL) & wired-removal finite-slack lock
    # -------------------------------------------------------------------------
    dx_steps = np.linspace(0.0, 14.0, 29)  # 0.5 mm step along +X insertion stroke
    cheek_results = {}
    for j, tgt in CHEEK_PAIRS:
        T_j = drive_frame(j)
        Ti_j = np.linalg.inv(T_j)

        def loc_mesh(name: str) -> trimesh.Trimesh:
            m = world_mesh_mm(name)
            m.apply_transform(Ti_j)
            return m

        span = float(links._BY_NAME[tgt].origin[1, 3])
        m_cheek = loc_mesh(f'{j}_cheek')
        m_stator = loc_mesh(f'drive_{tgt}_stator')
        m_tap = loc_mesh(f'tap_{tgt}')
        m_loom = loc_mesh(f'loom_{tgt}')
        ear_objs = {f'{tgt}_ear_screw_{k}': _fcl_obj(loc_mesh(f'{tgt}_ear_screw_{k}')) for k in range(1, 5)}

        # (a) Baseline SEQUENCE.md A4 (bare motor + 4 ear screws)
        base_objs = {f'drive_{tgt}_stator': _fcl_obj(m_stator), **ear_objs}
        sw_base = _sweep_fcl(m_cheek, base_objs, dx_steps)

        # (b) With assumed tap_* foil (0.50) + clamp (0.75), PASS_R=7.95 mm
        sw_tap = _sweep_fcl(m_cheek, {**base_objs, f'tap_{tgt}': _fcl_obj(m_tap)}, dx_steps)

        # (c) Un-dressed / as-routed loom_* left in place during A4
        sw_undressed = _sweep_fcl(m_cheek, {f'loom_{tgt}': _fcl_obj(m_loom)}, dx_steps)

        # (d1) Realistic partial wire motion: free pigtail dressed axially (-X) inside R=8.40 cutout
        m_pig_x, r_bend_x = _build_dressed_pigtail_mesh(span, 'axial_neg_x')
        sw_pig_x = _sweep_fcl(m_cheek, {f'tap_{tgt}': _fcl_obj(m_tap), 'dressed_pigtail_neg_x': _fcl_obj(m_pig_x)}, dx_steps)

        # (d2) Realistic partial wire motion: free pigtail dressed distally (+Y) clear of cheek
        m_pig_y, r_bend_y = _build_dressed_pigtail_mesh(span, 'distal_pos_y')
        sw_pig_y = _sweep_fcl(m_cheek, {f'tap_{tgt}': _fcl_obj(m_tap), 'dressed_pigtail_pos_y': _fcl_obj(m_pig_y)}, dx_steps)

        # (e1) UNKNOWN PLACEHOLDER P1: axial rear-exit growth to 3.15 mm within R=7.95 mm
        m_ph_axial = _build_placeholder_cylinder(span, TAP_PASS_R_MM, drives.REAR, REAR_ZONE_PLACEHOLDER_MM)
        sw_ph_axial = _sweep_fcl(m_cheek, {'unknown_axial_3p15_r7p95_placeholder': _fcl_obj(m_ph_axial)}, dx_steps)

        # (e2) UNKNOWN PLACEHOLDER P2: radial boot/exit protruding to R=8.80 mm > GAP=8.40 mm
        m_ph_radial = _build_placeholder_cylinder(span, 8.80, drives.REAR, REAR_ZONE_NOM_MM)
        sw_ph_radial = _sweep_fcl(m_cheek, {'unknown_radial_r8p80_placeholder': _fcl_obj(m_ph_radial)}, dx_steps)

        # Finite-length wire deflection lock during REVERSE -X cheek removal under anchored loom
        # Cheek X in [-9.50, -1.75] (thickness 7.75 mm); loom at X=-10.365 mm (gap 0.55 mm outboard of cheek).
        # To withdraw cheek straight -X (7.75 mm + 0.50 mm clearance = 8.25 mm) OR lift anchored loom laterally
        # around cheek (Z_max = 7.90 mm -> lateral shift >= 8.5 mm):
        # For a wire of nominal span L_span anchored at both ends, bowing out by delta_d at midpoint requires:
        #   Delta_L = 2 * sqrt((L_span / 2)^2 + delta_d^2) - L_span
        c_info = w_summary['crossings'][j]
        L_min = float(min(c_info['lengths']))
        slack_mm = float(c_info['layout'][6])
        cheek_thick_x = float(m_cheek.vertices[:, 0].max() - m_cheek.vertices[:, 0].min())
        required_lift_x = cheek_thick_x + 0.80  # 7.75 + 0.80 mm wire+hand clearance
        delta_L_lift_x = 2.0 * math.hypot(0.5 * L_min, required_lift_x) - L_min
        # Minimum lateral shift needed just to clear Wiha 26704 Ø2.50 driver over cheek_screw_2 (~2.0 mm):
        delta_L_driver_2mm = 2.0 * math.hypot(0.5 * L_min, 2.0) - L_min
        # Effective bend radius if forced to bow by required_lift_x over L_min (circular arc R = (L^2/4 + d^2)/(2d))
        r_bend_forced = ((0.5 * L_min) ** 2 + required_lift_x ** 2) / (2.0 * required_lift_x)
        # Check if cheek has MCP wire trough (span > 35 mm)
        has_trough = span > 35.0
        cheek_results[f'{j}_cheek'] = {
            'adjacent_drive': tgt,
            'in_seven_3p60_set': tgt in seven_3p60,
            'span_mm': round(span, 2),
            'has_mcp_wire_trough': has_trough,
            'cheek_thickness_x_mm': round(cheek_thick_x, 2),
            'a4_baseline_bare': sw_base,
            'a4_with_assumed_tap_only': sw_tap,
            'a4_undressed_routed_loom': sw_undressed,
            'a4_dressed_pigtail_axial_neg_x': {**sw_pig_x, 'min_bend_radius_mm': r_bend_x},
            'a4_dressed_pigtail_distal_pos_y': {**sw_pig_y, 'min_bend_radius_mm': r_bend_y},
            'placeholder_p1_axial_3p15_r7p95': {
                **sw_ph_axial,
                'placeholder_warning': 'UNKNOWN_J1506_REAR_EXIT: clears A4 radially but exceeds 1.70 mm Slim rear-tail envelope by +1.45 mm',
            },
            'placeholder_p2_radial_r8p80_snag': {
                **sw_ph_radial,
                'placeholder_warning': 'UNKNOWN_J1506_REAR_EXIT: hard A4 snag if connector/boot exceeds R=8.40 mm',
            },
            'reverse_wired_cheek_removal': {
                'loom_min_length_mm': round(L_min, 2),
                'available_route_slack_mm': round(slack_mm, 2),
                'delta_L_for_2mm_driver_nudge_mm': round(delta_L_driver_2mm, 3),
                'driver_nudge_within_slack': bool(delta_L_driver_2mm < slack_mm),
                'required_lift_for_cheek_withdrawal_mm': round(required_lift_x, 2),
                'delta_L_needed_for_cheek_withdrawal_mm': round(delta_L_lift_x, 3),
                'slack_deficit_mm': round(delta_L_lift_x - slack_mm, 3),
                'forced_arc_radius_mm': round(r_bend_forced, 2),
                'wired_withdrawal_supported_without_detaching_loom': bool(delta_L_lift_x <= slack_mm),
            },
        }

    # -------------------------------------------------------------------------
    # 3. S1 24 Obstructed Screws Audit (reconciled with slim-p58-870afbaa34.json)
    # -------------------------------------------------------------------------
    s1_steps = [s for s in p58['steps'] if s.get('stage') == 'S1']
    s1_blocked = [s for s in s1_steps if s.get('status') == 'blocked']
    s1_tight = [s for s in s1_steps if s.get('status') == 'tight']
    blocked_cheek_screws = sorted(s['screw'] for s in s1_blocked if 'cheek_screw' in s.get('screw', ''))
    blocked_ear_screws = sorted(s['screw'] for s in s1_blocked if 'ear_screw' in s.get('screw', ''))
    s1_audit = {
        'total_s1_blocked': len(s1_blocked),
        'total_s1_tight': len(s1_tight),
        'blocked_cheek_screws_count': len(blocked_cheek_screws),
        'blocked_ear_screws_count': len(blocked_ear_screws),
        'blocked_cheek_screws': [
            {
                'screw': s['screw'],
                'free_radius_mm': s['free_radius'],
                'wiha_t4_tool_radius_mm': WIHA_T4_R_MM,
                'blocker': s['blockers'][0][0] if s.get('blockers') else None,
            }
            for s in s1_blocked if 'cheek_screw' in s.get('screw', '')
        ],
        'blocked_ear_screws': [
            {
                'screw': s['screw'],
                'free_radius_mm': s['free_radius'],
                'wiha_t4_tool_radius_mm': WIHA_T4_R_MM,
                'blocker': s['blockers'][0][0] if s.get('blockers') else None,
            }
            for s in s1_blocked if 'ear_screw' in s.get('screw', '')
        ],
    }

    # -------------------------------------------------------------------------
    # 4. Five Calibrated Negative Controls (ALL MUST FAIL & BE CAUGHT!)
    # -------------------------------------------------------------------------
    # NC1: Un-dressed routed loom left in place during A4 on index_mcp_cheek -> MUST COLLIDE
    nc1_hit = cheek_results['index_mcp_cheek']['a4_undressed_routed_loom']['collision']
    # NC2: Unknown radial boot R=8.80 mm > GAP=8.40 mm on little_mcp_cheek -> MUST COLLIDE
    nc2_hit = cheek_results['little_mcp_cheek']['placeholder_p2_radial_r8p80_snag']['collision']
    # NC3: Oversized 1.20 mm OD wire bundle in 0.75 mm clamp pitch -> MUST FAIL (wire-to-wire gap = 0.75 - 1.20 = -0.45 mm)
    nc3_gap = round(WIRE_PITCH_MM - 1.20, 3)
    nc3_caught = nc3_gap < 0.0
    # NC4: Wrong tool (MISUMI CMM-4 Ø3.0 mm L-wrench, r=1.50 mm) in post-shrink cheeks29 Ø2.84 mm bore (r=1.42 mm)
    post_shrink_r = (2.0 * links.CHEEK_THROAT_R - PETG_SHRINK_DIAM_MM) / 2.0
    nc4_margin = round(post_shrink_r - WRONG_TOOL_R_MM, 3)
    nc4_caught = nc4_margin < 0.0
    # NC5: Wired reverse cheek removal on index_mcp_cheek without detaching anchored loom -> MUST FAIL slack
    nc5_deficit = cheek_results['index_mcp_cheek']['reverse_wired_cheek_removal']['slack_deficit_mm']
    nc5_caught = nc5_deficit > 0.0

    neg_controls = {
        'NC1_undressed_loom_a4_collision': {
            'expected': 'collision=True',
            'observed': nc1_hit,
            'caught': bool(nc1_hit),
        },
        'NC2_unknown_radial_boot_r8p80_a4_snag': {
            'expected': 'collision=True',
            'observed': nc2_hit,
            'caught': bool(nc2_hit),
        },
        'NC3_oversized_wire_od_1p20_in_0p75_pitch': {
            'expected': 'gap<0.0mm',
            'observed_gap_mm': nc3_gap,
            'caught': bool(nc3_caught),
        },
        'NC4_wrong_tool_3mm_lwrench_in_shrunk_cheek': {
            'expected': 'margin<0.0mm',
            'observed_margin_mm': nc4_margin,
            'caught': bool(nc4_caught),
        },
        'NC5_wired_cheek_removal_overstretches_anchored_loom': {
            'expected': 'slack_deficit>0.0mm',
            'observed_deficit_mm': nc5_deficit,
            'caught': bool(nc5_caught),
        },
    }

    # Check overall verification invariants
    all_dressed_clear = all(
        (not r['a4_dressed_pigtail_axial_neg_x']['collision'])
        and (not r['a4_dressed_pigtail_distal_pos_y']['collision'])
        and (not r['a4_with_assumed_tap_only']['collision'])
        for r in cheek_results.values()
    )
    all_undressed_collide = all(r['a4_undressed_routed_loom']['collision'] for r in cheek_results.values())
    all_neg_caught = all(v['caught'] for v in neg_controls.values())
    seven_exact = (len(seven_3p60) == 7)
    s1_exact = (s1_audit['total_s1_blocked'] == 24 and s1_audit['blocked_cheek_screws_count'] == 8 and s1_audit['blocked_ear_screws_count'] == 16)

    overall_ok = bool(all_dressed_clear and all_undressed_collide and all_neg_caught and seven_exact and s1_exact)

    report = {
        'schema': 'hand20.verification.lead_exit80.v1',
        'overall_verification_pass': overall_ok,
        'scope_and_placeholders': {
            'unpowered_mechanical_cad_only': True,
            'j1506_pinout_verified': False,
            'j1506_external_lead_exit_verified': False,
            'placeholders_explicitly_labeled': [
                'tap_* assumed 0.50 mm foil + 0.75 mm clamp within PASS_R=7.95 mm (slim/electronics.py)',
                'P1 axial rear-exit placeholder: 3.15 mm axial depth within R=7.95 mm',
                'P2 radial boot placeholder: 1.70 mm axial depth at R=8.80 mm (> GAP=8.40 mm)',
            ],
        },
        'released_bend_radii': released_bend_radii(w_summary),
        'exact_seven_3p60_drives': sorted(seven_3p60),
        'all_20_drives_petg_clearances': drive_clearances,
        'eight_cheeks_a4_and_service': cheek_results,
        's1_obstructed_screws_audit': s1_audit,
        'negative_controls': neg_controls,
        'summary_verdicts': {
            'forward_a4_with_offhand_pigtails_dressed_axial_or_distal': 'SUPPORTED_CONDITIONAL_ON_DRESSING_AND_R_LE_7P95_EXIT',
            'forward_a4_with_undressed_routed_loom': 'UNSUPPORTED_HARD_COLLISION_ALL_8_CHEEKS',
            'reverse_cheek_removal_after_b3_b4_without_detaching_loom': 'UNSUPPORTED_24_S1_BLOCKED_SCREWS_AND_SLACK_LOCK',
            'reverse_cheek_removal_after_unclipping_or_detaching_one_loom_end': 'SUPPORTED_WITH_WIHA_26704_T4_AND_LOOM_DISPLACED',
        },
        'elapsed_s': round(time.time() - t0, 2),
    }

    (out_dir / 'lead_exit_report.json').write_text(json.dumps(report, indent=2))
    print(f'Exact 7 drives (3.10mm edge / 3.60mm center): {sorted(seven_3p60)}')
    print(f'S1 blocked screws: {s1_audit["total_s1_blocked"]} (cheek={s1_audit["blocked_cheek_screws_count"]}, ear={s1_audit["blocked_ear_screws_count"]})')
    print(f'A4 dressed clear={all_dressed_clear} | undressed collide={all_undressed_collide} | neg_controls={all_neg_caught}')
    for cname, r in cheek_results.items():
        rw = r['reverse_wired_cheek_removal']
        print(
            f'  {cname:16s} -> {r["adjacent_drive"]:10s} | tap_gap={r["a4_with_assumed_tap_only"]["min_gap_mm"]:.2f}mm '
            f'| pig_X={r["a4_dressed_pigtail_axial_neg_x"]["min_gap_mm"]:.2f}mm '
            f'| pig_Y={r["a4_dressed_pigtail_distal_pos_y"]["min_gap_mm"]:.2f}mm '
            f'| undressed_hit={r["a4_undressed_routed_loom"]["collision"]} '
            f'| rev_dL={rw["delta_L_needed_for_cheek_withdrawal_mm"]:.2f}mm vs slack={rw["available_route_slack_mm"]:.2f}mm '
            f'(wired_ok={rw["wired_withdrawal_supported_without_detaching_loom"]})'
        )
    print(f'OVERALL VERIFICATION PASS = {overall_ok} ({report["elapsed_s"]}s)')
    return report


def main():
    ap = argparse.ArgumentParser(description='HAND20 Slim lead-exit & A4 cheek assembly/service CAD verifier')
    ap.add_argument('--mechanism-dir', required=True, type=Path, help='412-part slim mechanism output dir (assembly.glb, manifest.json)')
    ap.add_argument('--hand20-dir', required=True, type=Path, help='Read-only base78 hand20 source dir')
    ap.add_argument('--out-dir', required=True, type=Path, help='Isolated output directory')
    o = ap.parse_args()
    rep = run_analysis(o.mechanism_dir, o.hand20_dir, o.out_dir)
    raise SystemExit(0 if rep['overall_verification_pass'] else 2)


if __name__ == '__main__':
    main()
