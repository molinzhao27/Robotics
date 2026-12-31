"""Optional bounded mass, COM, and arm-face load audit for Slim skin variants.

    python -m slim.loads.variants --base PATH/manifest.json \\
        --compare load58=PATH/manifest.json \\
        --variant balanced=PATH/manifest.json \\
        --variant organic=PATH/manifest.json \\
        --out OUT_DIR

Provisional engineering screen only — no physical/build/rating claims. Leaves
the bare mechanism baseline (`ledger.py`, `statics.py`) untouched.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from slim import profile as P
from slim.loads import ledger, statics

MECH_GROUPS = frozenset(ledger.GROUPS.values())
G = statics.G
MOUNT = statics.MOUNT  # arm face Y = -25 mm in palm frame

# Defensible manufacturable intervals (explicitly assumed; zero hardware weighed).
# Printed PETG 4-wall / 40% infill effective mass ratio vs 100% dense solid (1.23 g/cm3),
# grounded in delivery/library.json Kobra X slicer records (tips ~0.90-0.97, cheeks ~0.75-0.79,
# palm_frame stripped ~0.73-0.82).
PETG_FILL_RATIO = (0.75, 0.90)
METAL_TOL = (0.98, 1.02)
FASTENER_TOL = (0.90, 1.10)
ELASTOMER_TOL = (0.95, 1.05)

# Omitted 55 reference electronics/harness bodies (100 wires ~4.2 m 28-30 AWG,
# 10x DF57H mated pairs, 20x rear taps/clamps/solder). Never solid keepout volume.
HARNESS_INTERVAL_G = (9.0, 16.0)

# Knit / textile skin areal density (g/m2) applied to single-sided outer surface
# area (mesh.area / 2), NEVER apparent CAD solid shell volume.
KNIT_GSM = (180.0, 320.0)
KNIT_SKIRT_CORD_G = (2.0, 4.0)

# Organic silicone-dip on seamless knit liner (Shore 10A target): single-sided area
# times (liner gsm + dip thickness * 1.10 g/cm3) + unmodelled wrist lip/trim.
ORGANIC_LINER_GSM = (150.0, 250.0)
ORGANIC_DIP_MM = (0.30, 0.65)
ORGANIC_SILICONE_RHO = 1.10  # g/cm3
ORGANIC_TRIM_G = (2.0, 5.0)

# Rigid/printed/cast skin material densities (g/cm3).
SKIN_DENSITY = (
    ('tpu', 1.20),
    ('elastomer', 1.15),
    ('silicone', 1.12),
    ('petg', 1.23),
    ('pc', 1.20),
)

# Distributed COM Y-range (mm, palm frame) for whole-hand deformable skins & harness
# when bounding worst-case (personal pose) arm-face moment without false point-mass precision.
DISTRIBUTED_Y_BOUNDS_MM = (50.0, 105.0)


@dataclass(frozen=True)
class Interval:
    low: float
    high: float

    def __add__(self, other: Interval) -> Interval:
        return Interval(self.low + other.low, self.high + other.high)

    def as_list(self, digits: int = 2) -> list[float]:
        return [round(self.low, digits), round(self.high, digits)]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prove_base_identity(base_manifest: dict, other_manifest: dict) -> dict:
    """Prove whether the 412-part mechanism subset of two manifests is identical."""
    base_mech = {p['name']: p for p in base_manifest['parts'] if p['group'] in MECH_GROUPS}
    other_mech = {p['name']: p for p in other_manifest['parts'] if p['group'] in MECH_GROUPS}
    only_base = sorted(set(base_mech) - set(other_mech))
    only_other = sorted(set(other_mech) - set(base_mech))
    changed = []
    for name in sorted(set(base_mech) & set(other_mech)):
        a, b = base_mech[name], other_mech[name]
        dv = float(b['volume_mm3']) - float(a['volume_mm3'])
        dc = float(norm(np.asarray(b['center_mm']) - np.asarray(a['center_mm'])))
        if (abs(dv) > 1e-4 or dc > 1e-3 or a['material'] != b['material']
                or a['process'] != b['process'] or a['link'] != b['link']):
            changed.append(dict(
                name=name, dvol_mm3=round(dv, 4), dcenter_mm=round(dc, 4),
                material=[a['material'], b['material']], process=[a['process'], b['process']],
            ))
    skel_match = base_manifest.get('skeleton_sha256') == other_manifest.get('skeleton_sha256')
    frames_match = (
        base_manifest['world_from_body'].keys() == other_manifest['world_from_body'].keys()
        and all(np.allclose(base_manifest['world_from_body'][k],
                            other_manifest['world_from_body'][k], atol=1e-7)
                for k in base_manifest['world_from_body'])
    )
    extra = [p for p in other_manifest['parts'] if p['group'] not in MECH_GROUPS]
    identical = skel_match and frames_match and not only_base and not only_other and not changed
    return dict(
        identical=identical,
        skeleton_match=skel_match,
        frames_match=frames_match,
        base_mechanism_parts=len(base_mech),
        other_mechanism_parts=len(other_mech),
        only_in_base=only_base,
        only_in_other=only_other,
        changed=changed,
        extra_variant_parts=len(extra),
    )


def _mesh_outer_area_m2(folder: Path, row: dict, override_mm2: dict | None = None) -> float:
    """Single-sided outer surface area (m2) of a closed thin shell STL (area / 2)."""
    if override_mm2 and row['name'] in override_mm2:
        return float(override_mm2[row['name']]) * 1e-6 / 2.0
    import trimesh

    mesh = trimesh.load(folder / row['stl'], process=True)
    return float(mesh.area) * 1e-6 / 2.0


def _skin_density(material: str) -> float:
    mat = material.lower()
    rho = next((d for k, d in SKIN_DENSITY if k in mat), None)
    if rho is None:
        raise ledger.Rejected(f'no skin density for material {material!r}')
    return rho


def _skin_part_interval(folder: Path, row: dict, override_mm2: dict | None = None) -> dict:
    """Derive a defensible mass interval for one skin/cover part (counted once).

    Never uses apparent solid CAD volume for knit/textile shells.
    """
    mat = row['material']
    mat_l = mat.lower()
    proc = row['process']
    vol = float(row['volume_mm3'])
    meta = row.get('meta') or {}
    deformable = bool(meta.get('deformable'))

    if proc == 'textile' or ('knit' in mat_l and 'silicone' not in mat_l):
        area_m2 = _mesh_outer_area_m2(folder, row, override_mm2)
        lo = area_m2 * KNIT_GSM[0] + KNIT_SKIRT_CORD_G[0]
        hi = area_m2 * KNIT_GSM[1] + KNIT_SKIRT_CORD_G[1]
        return dict(
            name=row['name'], link=row['link'], process=proc, material=mat,
            deformable=True, method='knit_areal_density',
            outer_area_cm2=round(area_m2 * 1e4, 1),
            apparent_cad_vol_mm3=round(vol, 2),
            mass_g=[round(lo, 2), round(hi, 2)],
            com_justified=False,
        )

    if 'silicone' in mat_l and 'knit' in mat_l:
        area_m2 = _mesh_outer_area_m2(folder, row, override_mm2)
        # Single-sided area * (knit liner gsm + silicone dip mm * 1000 * rho_g_cm3) + wrist lip/trim
        lo = area_m2 * (ORGANIC_LINER_GSM[0] + ORGANIC_DIP_MM[0] * 1000.0 * ORGANIC_SILICONE_RHO) + ORGANIC_TRIM_G[0]
        hi = area_m2 * (ORGANIC_LINER_GSM[1] + ORGANIC_DIP_MM[1] * 1000.0 * ORGANIC_SILICONE_RHO) + ORGANIC_TRIM_G[1]
        # Cross-check upper bound against full-thickness solid cast silicone + trim
        solid_hi = vol * ORGANIC_SILICONE_RHO / 1000.0 + ORGANIC_TRIM_G[1]
        hi = min(hi, solid_hi)
        return dict(
            name=row['name'], link=row['link'], process=proc, material=mat,
            deformable=True, method='silicone_dip_on_knit_area',
            outer_area_cm2=round(area_m2 * 1e4, 1),
            apparent_cad_vol_mm3=round(vol, 2),
            mass_g=[round(lo, 2), round(hi, 2)],
            com_justified=False,
        )

    rho = _skin_density(mat)
    solid_g = vol * rho / 1000.0
    if proc == 'print' and 'cuff' in row['name']:
        lo, hi = solid_g * 0.78, solid_g * 1.00
        method = 'printed_cuff_fill_interval'
    elif proc == 'print':
        lo, hi = solid_g * 0.90, solid_g * 1.05
        method = 'thin_printed_solid_volume'
    else:
        lo, hi = solid_g * 0.95, solid_g * 1.05
        method = 'cast_solid_volume'
    return dict(
        name=row['name'], link=row['link'], process=proc, material=mat,
        deformable=deformable, method=method,
        apparent_cad_vol_mm3=round(vol, 2),
        density_g_cm3=rho,
        mass_g=[round(lo, 3), round(hi, 3)],
        com_justified=not deformable and row['link'] in P.LINKS,
    )


def _wrist_at_pose(model: ledger.Model, pose_name: str = 'personal') -> dict:
    """Exact bare-mechanism COM and arm-face (Y = -25 mm) gravity moment in one pose."""
    q = P.pose(pose_name)
    F = P.frames(q)
    total = sum(m for m, _ in model.links.values())
    com = sum(m * statics.world(F[k], c) for k, (m, c) in model.links.items()) / total
    return dict(
        pose=pose_name,
        mass_g=round(total * 1000.0, 4),
        com_mm=[round(float(x * 1000.0), 2) for x in com],
        arm_face_moment_Nm=round(float(total * G * norm(com - MOUNT)), 4),
        crease_moment_Nm=round(float(total * G * norm(com)), 4),
    )


def audit_mechanism(manifest_path: Path) -> dict:
    """Audit the strict 412-part bare mechanism and derive manufacturable intervals."""
    manifest_path = Path(manifest_path)
    raw = json.loads(manifest_path.read_text())
    model = ledger.load(manifest_path, live=False)

    drives_g = metal_g = petg_g = fasteners_g = other_g = 0.0
    wire_m = 0.0
    for p in raw['parts']:
        if p['process'] == 'reference' and p['group'] != 'drive':
            if (p.get('meta') or {}).get('role') == 'loom':
                wire_m += sum((p.get('meta') or {}).get('drawn_length_mm', [])) / 1000.0
            continue
        g, _ = ledger.grams(p)
        if p['group'] == 'drive':
            drives_g += g
        elif p['process'] == 'machine' and 'pet' not in p['material'].lower():
            metal_g += g
        elif p['process'] == 'print':
            petg_g += g
        elif p['process'] == 'buy' and p['name'] not in ledger.FIXED_ELECTRONICS:
            fasteners_g += g
        else:
            other_g += g

    dense_total = drives_g + metal_g + petg_g + fasteners_g + other_g
    # Manufacturable bare mechanism intervals (drives fixed at 520 g published;
    # drive unweighed tolerance +/-20 g reported separately).
    iv_metal = Interval(metal_g * METAL_TOL[0], metal_g * METAL_TOL[1])
    iv_petg = Interval(petg_g * PETG_FILL_RATIO[0], petg_g * PETG_FILL_RATIO[1])
    iv_fast = Interval(fasteners_g * FASTENER_TOL[0], fasteners_g * FASTENER_TOL[1])
    iv_other = Interval(other_g * ELASTOMER_TOL[0], other_g * ELASTOMER_TOL[1])
    iv_drives = Interval(drives_g, drives_g)
    iv_bare_mfg = iv_drives + iv_metal + iv_petg + iv_fast + iv_other
    iv_harness = Interval(*HARNESS_INTERVAL_G)
    iv_wired = iv_bare_mfg + iv_harness

    wrist_personal = _wrist_at_pose(model, 'personal')
    wrist_fist = _wrist_at_pose(model, 'fist')
    # Conservative wrist moment interval for wired bare mechanism in personal pose:
    # adjust PETG (-9..-21 g mostly on palm_frame Y~40mm) and add harness (+9..+16 g at Y 50..105 mm).
    base_m_kg = dense_total / 1000.0
    base_arm_m = wrist_personal['arm_face_moment_Nm'] / (base_m_kg * G)
    # Approximate moment lever shift bounded conservatively by DISTRIBUTED_Y_BOUNDS_MM
    lever_lo = (DISTRIBUTED_Y_BOUNDS_MM[0] + 25.0) / 1000.0
    lever_hi = (DISTRIBUTED_Y_BOUNDS_MM[1] + 25.0) / 1000.0
    delta_lo_kg = (iv_wired.low - dense_total) / 1000.0
    delta_hi_kg = (iv_wired.high - dense_total) / 1000.0
    m_lo = wrist_personal['arm_face_moment_Nm'] + min(delta_lo_kg * G * lever_lo, delta_lo_kg * G * lever_hi)
    m_hi = wrist_personal['arm_face_moment_Nm'] + max(delta_hi_kg * G * lever_lo, delta_hi_kg * G * lever_hi)

    return dict(
        manifest_sha256=_sha256(manifest_path),
        skeleton_sha256=raw['skeleton_sha256'],
        n_parts=len(raw['parts']),
        massed_parts=model.massed_parts,
        omitted_reference_parts=len(model.skipped),
        drawn_wire_length_m=round(wire_m, 3),
        dense_assumed_g=round(dense_total, 4),
        components_dense_g=dict(
            drives_published=round(drives_g, 4),
            machined_metal=round(metal_g, 4),
            printed_petg_100pct=round(petg_g, 4),
            modelled_fasteners_inserts=round(fasteners_g, 4),
            pcb_elastomer_pet=round(other_g, 4),
        ),
        intervals_g=dict(
            drives_published=iv_drives.as_list(),
            drives_unweighed_note_pm_g=20.0,
            machined_metal=iv_metal.as_list(),
            printed_petg_4wall_40pct=iv_petg.as_list(),
            modelled_fasteners_inserts=iv_fast.as_list(),
            pcb_elastomer_pet=iv_other.as_list(),
            bare_manufacturable=iv_bare_mfg.as_list(),
            omitted_harness_connectors_taps=iv_harness.as_list(),
            wired_mechanism_manufacturable=iv_wired.as_list(),
        ),
        wrist_dense_assumed=dict(personal=wrist_personal, fist=wrist_fist),
        wrist_wired_personal_arm_face_bound_Nm=[round(m_lo, 3), round(m_hi, 3)],
        effective_bare_lever_mm=round(base_arm_m * 1000.0, 2),
        advisories=list(model.advisories),
    )


def _is_plate_guard_screw_only_diff(identity: dict, variant_name: str) -> bool:
    """True when the only 412-core difference is Plate palm_guard_*_screw replacement."""
    return (
        variant_name == 'mechanical'
        and identity['skeleton_match']
        and identity['frames_match']
        and not identity['only_in_base']
        and not identity['only_in_other']
        and bool(identity['changed'])
        and all(c['name'].startswith('palm_guard_') and c['name'].endswith('_screw')
                for c in identity['changed'])
    )


def _rigid_variant_wrist_dense(var_raw: dict) -> dict:
    """Exact dense-assumed full-model COM and arm-face moment for rigid/non-deformable variants.

    Weighs mechanism parts via `ledger.grams` and extra rigid skin parts via `_skin_density`.
    """
    inverse = {k: np.linalg.inv(t) for k, t in P.frames().items()}
    points = {k: [] for k in P.LINKS}
    for p in var_raw['parts']:
        if p['process'] == 'reference' and p['group'] != 'drive':
            continue
        if p['group'] in MECH_GROUPS:
            g, _ = ledger.grams(p)
        else:
            rho = _skin_density(p['material'])
            g = float(p['volume_mm3']) * rho / 1000.0
        c = (inverse[p['link']] @ [*p['center_mm'], 1])[:3] / 1000.0
        points[p['link']].append((g / 1000.0, c))
    links = {
        k: (sum(m for m, _ in v), sum(m * c for m, c in v) / sum(m for m, _ in v) if v else np.zeros(3))
        for k, v in points.items()
    }
    dummy = ledger.Model(links, {}, {}, {}, {}, [], True)
    return {pose: _wrist_at_pose(dummy, pose) for pose in ('neutral', 'personal', 'fist')}


def audit_variant(base_manifest_path: Path, variant_manifest_path: Path,
                  *, mesh_areas_mm2: dict | None = None,
                  allow_plate_guard_screws: bool = False,
                  mech_audit: dict | None = None) -> dict:
    """Audit one named skin variant against the proven base mechanism (single-counted)."""
    base_raw = json.loads(Path(base_manifest_path).read_text())
    var_raw = json.loads(Path(variant_manifest_path).read_text())
    identity = prove_base_identity(base_raw, var_raw)
    screw_delta_g = 0.0
    if not identity['identical']:
        if allow_plate_guard_screws and _is_plate_guard_screw_only_diff(identity, var_raw.get('variant', '')):
            base_by = {p['name']: p for p in base_raw['parts']}
            var_by = {p['name']: p for p in var_raw['parts']}
            for c in identity['changed']:
                gb, _ = ledger.grams(base_by[c['name']])
                gv, _ = ledger.grams(var_by[c['name']])
                screw_delta_g += gv - gb
        else:
            raise ledger.Rejected(f'variant {var_raw.get("variant")!r} mechanism subset differs from base')

    if mech_audit is None:
        mech_audit = audit_mechanism(base_manifest_path)
    extra = [p for p in var_raw['parts'] if p['group'] not in MECH_GROUPS]
    folder = Path(variant_manifest_path).parent
    part_rows = [_skin_part_interval(folder, p, mesh_areas_mm2) for p in extra]

    iv_skin = Interval(sum(r['mass_g'][0] for r in part_rows),
                       sum(r['mass_g'][1] for r in part_rows))
    # Add adhesive allowance once if any skin part specifies adhesive fixing.
    needs_adhesive = any('adhesive' in str((p.get('meta') or {}).get('fixing', '')).lower() for p in extra)
    iv_adh = Interval(0.3, 1.0) if needs_adhesive else Interval(0.0, 0.0)
    iv_screw = Interval(screw_delta_g * FASTENER_TOL[0], screw_delta_g * FASTENER_TOL[1])
    iv_skin_total = iv_skin + iv_adh + iv_screw

    iv_wired = Interval(*mech_audit['intervals_g']['wired_mechanism_manufacturable'])
    iv_installed = iv_wired + iv_skin_total

    # Bound arm-face (Y = -25 mm) moment in personal pose for the added skin mass.
    base_m = mech_audit['wrist_wired_personal_arm_face_bound_Nm']
    lever_lo = (DISTRIBUTED_Y_BOUNDS_MM[0] + 25.0) / 1000.0
    lever_hi = (DISTRIBUTED_Y_BOUNDS_MM[1] + 25.0) / 1000.0
    arm_lo = base_m[0] + (iv_skin_total.low / 1000.0) * G * lever_lo
    arm_hi = base_m[1] + (iv_skin_total.high / 1000.0) * G * lever_hi

    com_ok = all(r['com_justified'] for r in part_rows)
    dense_wrist = _rigid_variant_wrist_dense(var_raw) if com_ok else None

    return dict(
        variant=var_raw['variant'],
        manifest_sha256=_sha256(Path(variant_manifest_path)),
        n_parts=len(var_raw['parts']),
        base_identity=identity,
        screw_replacement_delta_g=round(screw_delta_g, 4),
        skin_parts_count=len(part_rows),
        skin_parts=part_rows,
        adhesive_allowance_g=iv_adh.as_list(),
        skin_total_g=iv_skin_total.as_list(),
        installed_wired_total_g=iv_installed.as_list(),
        com_point_mass_justified=com_ok,
        wrist_dense_assumed=dense_wrist,
        personal_arm_face_moment_bound_Nm=[round(arm_lo, 3), round(arm_hi, 3)],
        status='PROVISIONAL draft — await re-run on geometry/pose freeze; no build/rating claim',
    )


def format_report(base_label: str, mech: dict, comparisons: dict, variants: dict) -> str:
    """Render a compact, self-contained Markdown report with zero personal paths."""
    lines = [
        '# HAND20 Slim Provisional Mass & Variant Audit (`mass166`)',
        '',
        '> **Provisional pre-freeze study only.** Do NOT treat these temporary poses, snapshot IDs, '
        'or intervals as final or as build/force/thermal ratings. Zero hardware has been weighed; '
        're-run once geometry, skins, and poses freeze.',
        '',
        '## 1. Base Mechanism Identity Proof (412 parts)',
        f'- **Base (`{base_label}`):** `manifest_sha256 = {mech["manifest_sha256"][:16]}...`, '
        f'`skeleton_sha256 = {mech["skeleton_sha256"][:16]}...`, '
        f'`{mech["massed_parts"]}` massed + `{mech["omitted_reference_parts"]}` omitted reference bodies.',
    ]
    for label, proof in comparisons.items():
        lines.append(
            f'- **vs `{label}`:** identical=`{proof["identical"]}`, '
            f'skeleton_match=`{proof["skeleton_match"]}`, frames_match=`{proof["frames_match"]}`, '
            f'changed=`{len(proof["changed"])}`, extra_skin_parts=`{proof["extra_variant_parts"]}`.'
        )
    c = mech['components_dense_g']
    iv = mech['intervals_g']
    lines += [
        '',
        '## 2. Bare Mechanism Reconciliation (Dense Assumed vs Manufacturable Interval)',
        '',
        '| Component (counted once) | Dense CAD Assumed (g) | Manufacturable Interval (g) | Basis / Caveat |',
        '|---|---:|---:|---|',
        f'| 20× J1506 drives | {c["drives_published"]:.2f} | {iv["drives_published"][0]:.1f}–{iv["drives_published"][1]:.1f} | Published 26 g/drive (±20 g unweighed note) |',
        f'| Machined metal (4× spread, 4× MCP H900, PIP/DIP/thumb) | {c["machined_metal"]:.2f} | {iv["machined_metal"][0]:.1f}–{iv["machined_metal"][1]:.1f} | ±2% CNC / alloy density |',
        f'| 15× Printed PETG (palm, guard, 8 cheeks, 5 tips) | {c["printed_petg_100pct"]:.2f} | {iv["printed_petg_4wall_40pct"][0]:.1f}–{iv["printed_petg_4wall_40pct"][1]:.1f} | 4-wall / 40% infill (~0.75–0.90× solid, delivery slicer) |',
        f'| Modelled fasteners & inserts | {c["modelled_fasteners_inserts"]:.2f} | {iv["modelled_fasteners_inserts"][0]:.1f}–{iv["modelled_fasteners_inserts"][1]:.1f} | ±10% unweighed catalog/CAD volume |',
        f'| PCB + loom band + thumb pad + PET washers | {c["pcb_elastomer_pet"]:.2f} | {iv["pcb_elastomer_pet"][0]:.1f}–{iv["pcb_elastomer_pet"][1]:.1f} | ±5% handbook density |',
        f'| **Bare mechanism subtotal** | **{mech["dense_assumed_g"]:.2f}** | **{iv["bare_manufacturable"][0]:.1f}–{iv["bare_manufacturable"][1]:.1f}** | Excludes 55 reference harness/connector bodies |',
        f'| Omitted harness + 10× DF57H + 20× rear taps | 0.00 (omitted) | +{iv["omitted_harness_connectors_taps"][0]:.1f}–{iv["omitted_harness_connectors_taps"][1]:.1f} | {mech["drawn_wire_length_m"]:.2f} m 28–30 AWG + connectors/taps |',
        f'| **Wired bare mechanism total** | **{mech["dense_assumed_g"]:.2f}** | **{iv["wired_mechanism_manufacturable"][0]:.1f}–{iv["wired_mechanism_manufacturable"][1]:.1f}** | Arm-face (`Y = -25 mm`, `personal`) bound: `{mech["wrist_wired_personal_arm_face_bound_Nm"][0]:.3f}–{mech["wrist_wired_personal_arm_face_bound_Nm"][1]:.3f} N·m` (dense assumed: `{mech["wrist_dense_assumed"]["personal"]["arm_face_moment_Nm"]:.4f} N·m`) |',
        '',
        '## 3. Named Skin Variants (Single-Counted; Knit Never Treated as Solid Volume)',
        '',
        '| Variant (draft) | Skin Parts | Skin + Adhesive (g) | Installed Wired Total (g) | `personal` Arm-Face Bound (N·m) | COM Screening |',
        '|---|---:|---:|---:|---:|---|',
    ]
    for label, v in variants.items():
        com_note = 'Exact rigid COM' if v['com_point_mass_justified'] else 'Bounded only (deformable whole-hand shell)'
        lines.append(
            f'| `{label}` (`{v["variant"]}`) | {v["skin_parts_count"]} | '
            f'{v["skin_total_g"][0]:.1f}–{v["skin_total_g"][1]:.1f} | '
            f'{v["installed_wired_total_g"][0]:.1f}–{v["installed_wired_total_g"][1]:.1f} | '
            f'{v["personal_arm_face_moment_bound_Nm"][0]:.3f}–{v["personal_arm_face_moment_bound_Nm"][1]:.3f} | '
            f'{com_note} |'
        )
    lines += [
        '',
        '### Key Method Notes & Bounds',
        '- **Knit (`balanced_glove`):** Apparent CAD shell volume (`30,963 mm³`) is **not** used as solid plastic; mass is derived from single-sided outer STL area (`~556 cm²`) × `180–320 g/m²` engineered nylon/elastane knit plus `2–4 g` unmodelled skirt/cord (`12.0–21.8 g`). Cuff (`1.5–1.9 g`) reuses the 2 existing M2×6 palm screws (`+0 g` fasteners).',
        '- **Silicone-dip on knit (`organic_skin`):** Single-sided outer STL area (`~538 cm²`) × (`150–250 g/m²` liner + `0.30–0.65 mm` Shore 10A silicone dip) + `2–5 g` wrist lip/trim, capped by solid cast silicone (`27.8–42.4 g`). Exported in `palm` frame only (*spans every link*), so wrist moment is bounded over distributed `Y ∈ [50, 105] mm` rather than treated as a palm point mass.',
        '- **Unmodelled / awaiting weigh-in:** J1506 drive weight tolerance (`±20 g` across 20 drives), threadlocker, wrist mounting bolts, external payload, and Plate (`mechanical`) full cover set when frozen.',
    ]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--base', type=Path, required=True, help='base strict neutral mechanism manifest.json')
    p.add_argument('--base-label', default='core93/mechanism')
    p.add_argument('--compare', action='append', default=[], help='label=PATH/manifest.json for base identity proof')
    p.add_argument('--variant', action='append', default=[], help='label=PATH/manifest.json for skin variant audit')
    p.add_argument('--out', type=Path, required=True, help='output directory for audit.json and REPORT.md')
    a = p.parse_args(argv)

    base_raw = json.loads(a.base.read_text())
    mech = audit_mechanism(a.base)
    comparisons = {}
    for spec in a.compare:
        label, path = spec.split('=', 1)
        comparisons[label] = prove_base_identity(base_raw, json.loads(Path(path).read_text()))
    variants = {}
    for spec in a.variant:
        label, path = spec.split('=', 1)
        v = audit_variant(a.base, Path(path))
        comparisons[label] = v['base_identity']
        variants[label] = v

    a.out.mkdir(parents=True, exist_ok=True)
    payload = dict(
        schema='hand20.slim.variant_mass_audit.v1',
        status='PROVISIONAL pre-freeze study — await re-run on freeze',
        base_label=a.base_label,
        mechanism=mech,
        base_identity_checks=comparisons,
        variants=variants,
    )
    (a.out / 'audit.json').write_text(json.dumps(payload, indent=2) + '\n')
    (a.out / 'REPORT.md').write_text(format_report(a.base_label, mech, comparisons, variants))
    print(json.dumps({
        'base_dense_g': mech['dense_assumed_g'],
        'wired_mfg_g': mech['intervals_g']['wired_mechanism_manufacturable'],
        'variants': {k: {'skin_g': v['skin_total_g'], 'total_g': v['installed_wired_total_g'],
                         'arm_face_Nm': v['personal_arm_face_moment_bound_Nm']}
                     for k, v in variants.items()},
    }, indent=2))


if __name__ == '__main__':
    main()
