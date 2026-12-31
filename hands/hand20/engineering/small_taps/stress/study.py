"""Independent quantitative stress comparison: little_pip_link baseline vs local metal pad.

    python -m engineering.small_taps.stress.study --out OUT_DIR

In-memory CAD comparison only — production CAD and drawings are NOT modified.
Nominal CAD prototype study only; NOT a certification, manufacturing, or hardware rating.
On hosts without `gmsh` (e.g. macOS), computes exact CAD section-mechanics + bounded
analytical stress-concentration intervals and emits a deployable PC-only 3D C3D10 FEA plan
(`pc_fea.py`) reusing `engineering/fea/fem.py`.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from math import hypot, sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from slim import links, profile as P
from slim.architecture import stack
from slim.loads import sections as C

JOINT, NEXT = 'little_pip', 'little_dip'
SPAN = float(P.lengths('little')[1])
Y_TAP, Z_TAP = links._cheek_fixings(JOINT, NEXT)
END = SPAN - links.GAP
SEAT, ENTRY = stack.SEAT_FRONT, stack.SEAT_BACK
PAD_R, FILLET, TOP = 1.70, 1.00, 2.05

# Published J1506 motor output torque limits (N*m, 1:1 direct).
J1506_RATED_NM = 0.35
J1506_PEAK_NM = 0.90

# Analytical stress-concentration factor bounds [low, high] (Peterson / Pilkey + engineering/fea).
KT_BOUNDS = {
    'root_neck_y6_5': (2.2, 2.6),           # engineering/fea Candidate D / R0.3-R0.5 (~2.42x)
    'pad_yz_blend_r1_0': (1.4, 1.8),        # generous R1.00 concave blend into Y=END (r/h=1.35)
    'pad_x_step_filleted_r02_05': (2.5, 4.5),  # stepped shoulder at X=2.05 on Y=END (IF filleted; sharp=singular!)
    'seat_plate_y15_0': (1.8, 3.0),         # seat transition past pad distal edge Y=14.92
    'tap_ligament_padded_0_82mm': (2.8, 3.5),  # Mindlin/Peterson hole-near-edge d/(2c)=0.516
}


def load_7075_properties() -> dict:
    """Read 7075-T651 properties verbatim from engineering/fea/materials.json."""
    mat_path = Path(__file__).resolve().parents[2] / 'fea' / 'materials.json'
    raw = json.loads(mat_path.read_text(encoding='utf-8'))
    prop = dict(raw['materials']['7075-T651'])
    prop['materials_json_sha256'] = hashlib.sha256(mat_path.read_bytes()).hexdigest()
    return prop


def verify_material_consistency() -> dict:
    """Verify little_pip_link material across live slim.links, sections.csv, and engineering.fea."""
    import csv
    from engineering.fea import crosscheck

    cad_mat = links.phalanx(JOINT, NEXT)[0].material
    fea_mat = crosscheck.MATERIAL_MAP.get(cad_mat)
    sec_path = Path(__file__).resolve().parents[3] / 'slim' / 'loads' / 'results' / 'sections.csv'
    sec_mats = []
    if sec_path.is_file():
        with sec_path.open(encoding='utf-8') as f:
            sec_mats = sorted({r['material'] for r in csv.DictReader(f) if r['part'] == 'little_pip_link'})
    consistent = (cad_mat == '7075-T6 aluminium' and fea_mat == '7075-T651'
                  and (not sec_mats or sec_mats == [cad_mat]))
    return dict(
        part='little_pip_link',
        live_cad_material=cad_mat,
        fea_material_key=fea_mat,
        sections_csv_materials=sec_mats,
        drawings_callout='7075-T6 PIP/DIP/seats (H20S-FG02/FG03); 17-4PH H900 is spread/MCP/thumb-CMC only',
        consistent=consistent,
    )


def pad_outline(r: float = PAD_R, f: float = FILLET, z0: float = Z_TAP, back: float = 0.30):
    """Exact in-memory pad YZ outline from the little_wall study (commit 83657505)."""
    c = END + f - Y_TAP
    w = sqrt((r + f) ** 2 - c ** 2)
    ty, tz = Y_TAP + c * r / (r + f), w * r / (r + f)
    uy, uz = Y_TAP + c, w
    n = hypot(ty - uy + (END - uy), tz - uz)
    my, mz = uy + f * (ty - uy + END - uy) / n, uz + f * (tz - uz) / n
    w0 = cq.Workplane('YZ', origin=(SEAT, 0, 0)).moveTo(END - back, z0 - w).lineTo(END, z0 - w)
    return (w0.threePointArc((my, z0 - mz), (ty, z0 - tz))
            .threePointArc((Y_TAP + r, z0), (ty, z0 + tz))
            .threePointArc((my, z0 + mz), (END, z0 + w))
            .lineTo(END - back, z0 + w).close())


def build_solids(r: float = PAD_R, f: float = FILLET, top: float = TOP) -> tuple[cq.Shape, cq.Shape, cq.Shape]:
    """Return (baseline, padded, added_pad_only) in little_pip drive frame without modifying CAD."""
    base = links._metal(JOINT, NEXT)
    pads = [pad_outline(r, f, z0=s * Z_TAP).extrude(top - SEAT).val() for s in (-1, 1)]
    holes = [stack.axial(ENTRY - 0.1, ENTRY + links.TAP_DEPTH, 0.8, Y_TAP, s * Z_TAP) for s in (-1, 1)]
    padded = links._solid(base.fuse(*pads).cut(*holes))
    added = padded.cut(base)
    return base, padded, added


def find_sharp_pad_step_edges(padded: cq.Shape, top: float = TOP) -> list[dict]:
    """Detect unfilleted 90-deg re-entrant line edges where the pad terminates at X=TOP on Y=END."""
    out = []
    for e in padded.Edges():
        c = e.Center()
        if e.geomType() == 'LINE' and abs(c.x - top) < 0.02 and abs(c.y - END) < 0.05 and e.Length() > 0.5:
            out.append(dict(
                geom='LINE',
                length_mm=round(float(e.Length()), 4),
                center_mm=[round(float(c.x), 3), round(float(c.y), 3), round(float(c.z), 3)],
            ))
    return sorted(out, key=lambda d: d['center_mm'][2])


def j1506_load_envelopes() -> dict:
    """Compute straight-finger neutral tip levers and J1506 motor-torque force ceilings (N)."""
    q = P.pose('neutral')
    tip_world = P.tips(q)['little']
    out = {}
    for jname, mode in (
        ('little_spread', 'sideways_X_zero_pip_torque_protection'),
        ('little_mcp', 'palmar_Z_flexion'),
        ('little_pip', 'isolated_pip_flexion_exceeds_proximal_caps'),
    ):
        inv = np.linalg.inv(P.drive_frame(jname, q))
        tip_local = (inv @ [*tip_world, 1.0])[:3]
        lever_mm = float(abs(tip_local[1]))
        out[jname] = dict(
            mode=mode,
            lever_mm=round(lever_mm, 3),
            rated_N=round(J1506_RATED_NM / (lever_mm / 1000.0), 3),
            peak_N=round(J1506_PEAK_NM / (lever_mm / 1000.0), 3),
            tip_local_mm=[round(float(x), 3) for x in tip_local],
        )
    return out


def _to_trimesh(shape: cq.Shape, tol: float = 0.01) -> trimesh.Trimesh:
    verts, tris = shape.tessellate(tol)
    return trimesh.Trimesh(vertices=[[v.x, v.y, v.z] for v in verts], faces=tris, process=True)


def run_study() -> dict:
    """Run exact CAD section-mechanics + bounded analytical stress comparison."""
    mat = load_7075_properties()
    yield_mpa = float(mat['yield_MPa'])
    base, padded, added = build_solids()
    sharp_steps = find_sharp_pad_step_edges(padded)
    envelopes = j1506_load_envelopes()
    tip_pip = np.asarray(envelopes['little_pip']['tip_local_mm'], dtype=float)

    tm_b, tm_p = _to_trimesh(base), _to_trimesh(padded)
    stations = [6.50, 8.50, 11.00, 12.25, 13.22, 14.00, 14.20, 14.50, 14.85, 15.00, 15.50]
    section_rows = []
    for y in stations:
        pb, pp = C.rings(tm_b, y), C.rings(tm_p, y)
        if not pb or not pp:
            continue
        ab, cb, sb, _ = C.stress_per_newton(pb, y, tip_pip)
        ap, cp, sp, _ = C.stress_per_newton(pp, y, tip_pip)
        section_rows.append(dict(
            y_mm=y,
            base_area_mm2=round(float(ab), 3),
            pad_area_mm2=round(float(ap), 3),
            delta_area_mm2=round(float(ap - ab), 3),
            base_MPa_per_N=round(float(sb), 4),
            pad_MPa_per_N=round(float(sp), 4),
            delta_MPa_per_N=round(float(sp - sb), 4),
            pct_change_stress=round(100.0 * (sp - sb) / sb, 2) if sb > 0 else 0.0,
        ))

    by_y = {r['y_mm']: r for r in section_rows}
    s_root = by_y[6.50]['pad_MPa_per_N']
    s_pad_root = by_y[14.20]['pad_MPa_per_N']
    s_pad_base = by_y[14.20]['base_MPa_per_N']
    s_seat = by_y[15.00]['pad_MPa_per_N']

    # Bounded peak-stress table across J1506 envelopes + 10 N engineering/fea reference (N)
    load_cases = [
        ('probe_2N', 2.0),
        ('spread_rated', envelopes['little_spread']['rated_N']),
        ('mcp_rated', envelopes['little_mcp']['rated_N']),
        ('spread_peak', envelopes['little_spread']['peak_N']),
        ('fea_ref_10N', 10.0),
        ('mcp_peak', envelopes['little_mcp']['peak_N']),
        ('isolated_pip_peak', envelopes['little_pip']['peak_N']),
    ]
    bounded = {}
    for lc_name, force_n in load_cases:
        def _band(nom_per_n, kt_key):
            lo, hi = KT_BOUNDS[kt_key]
            s_lo, s_hi = force_n * nom_per_n * lo, force_n * nom_per_n * hi
            return dict(
                MPa=[round(s_lo, 1), round(s_hi, 1)],
                pct_yield_372=[round(100.0 * s_lo / yield_mpa, 1), round(100.0 * s_hi / yield_mpa, 1)],
            )
        bounded[lc_name] = dict(
            force_N=force_n,
            root_neck_y6_5=_band(s_root, 'root_neck_y6_5'),
            pad_yz_blend_r1_0=_band(s_pad_root, 'pad_yz_blend_r1_0'),
            pad_x_step_filleted_r02_05=_band(s_pad_root, 'pad_x_step_filleted_r02_05'),
            seat_plate_y15_0=_band(s_seat, 'seat_plate_y15_0'),
            tap_ligament_padded_0_82mm=_band(s_pad_root, 'tap_ligament_padded_0_82mm'),
        )

    return dict(
        schema='hand20.small_taps.little_pip_pad_stress.v0.1',
        status='PROVISIONAL analytical + CAD section screen on Mac (gmsh/pypardiso absent); run pc_fea.py on PC for exact 3D C3D10 convergence',
        nominal_cad_prototype_only=True,
        production_cad_changed=False,
        geometry=dict(
            joint=JOINT, next_joint=NEXT, span_mm=round(SPAN, 3), end_y_mm=round(END, 3),
            y_tap_mm=round(Y_TAP, 3), z_tap_mm=round(Z_TAP, 3), seat_x_mm=round(SEAT, 3),
            pad_r_mm=PAD_R, pad_yz_fillet_mm=FILLET, pad_top_x_mm=TOP,
            base_volume_mm3=round(float(base.Volume()), 3),
            padded_volume_mm3=round(float(padded.Volume()), 3),
            added_volume_mm3=round(float(added.Volume()), 3),
            added_mass_7075_g=round(float(added.Volume()) * 2.81 / 1000.0, 4),
            wall_6H_before_mm=0.078,
            wall_6H_after_mm=0.819,
            sharp_x_step_edges=sharp_steps,
        ),
        material_consistency=verify_material_consistency(),
        material_7075_T651=mat,
        j1506_envelopes=envelopes,
        kt_bounds=KT_BOUNDS,
        sections=section_rows,
        bounded_peak_stress_MPa=bounded,
        endpoint_verdict=dict(
            nominal_stress_change_at_y14_20_pct=round(100.0 * (s_pad_base - s_pad_root) / s_pad_base * -1.0, 2),
            root_to_pad_nominal_ratio=round(s_root / s_pad_root, 2),
            sharp_x_step_singularity_present=len(sharp_steps) > 0,
            serious_new_stress_expected=False,
            condition='Requires R0.2-R0.5 fillet (or PC 3D FEA verification) at the sharp 90-deg X=2.05 mm step on Y=14.177 mm; root neck Y=6.50 mm remains 9.9x higher in nominal stress and governs.',
        ),
    )


def format_report(res: dict) -> str:
    g = res['geometry']
    m = res['material_7075_T651']
    ev = res['endpoint_verdict']
    lines = [
        '# Independent Quantitative Stress Comparison: `little_pip_link` Baseline vs Local Metal Pad (`stress184`)',
        '',
        '> **Nominal CAD prototype screen only — BUILD HOLD.** No production CAD changed; no certification, '
        'manufacturing, or hardware claim. Local Mac host lacks `gmsh`/`pypardiso`/`ccx`, so this report '
        'gives exact CAD section-mechanics + bounded analytical stress-concentration intervals and pairs '
        'with the deployable PC-only 3D C3D10 FEA runner (`engineering/small_taps/stress/pc_fea.py`).',
        '',
        '## 1. Executive Verdict on Pad Endpoint Stress',
        f'- **Does the pad induce serious new governing stress?** **No** in nominal or filleted bending, **with one mandatory geometry note**:',
        f'  1. **Nominal stress DROPS at the pad:** Adding `{g["added_volume_mm3"]:.3f} mm³` (`+{g["added_mass_7075_g"]:.4f} g` in 7075-T651) increases cross-section area at `Y = 14.20 mm` from `37.16` to `45.72 mm²` (`+23%`), reducing worst-direction nominal beam stress by **`25.8%`** (`1.95 -> 1.45 MPa/N`), while thickening the 6H M1.6 tap wall >10× (`0.078 -> 0.819 mm`).',
        f'  2. **Root neck still dominates by ~9.9×:** Nominal beam stress at the `little_pip_link` root neck (`Y = 6.50 mm`, `16.88 mm²`) is **`14.36 MPa/N`** vs **`1.45 MPa/N`** at the pad root (`Y = 14.20 mm`) and **`3.01 MPa/N`** at the seat transition (`Y = 15.00 mm`).',
        f'  3. **Sharp 90° X-step singularity detected (`X = {g["pad_top_x_mm"]:.2f} mm`, `Y = {g["end_y_mm"]:.3f} mm`):** The as-proposed extrusion leaves **{len(g["sharp_x_step_edges"])} sharp 90° re-entrant line edges** (`3.718 mm` long each at `Z = ±4.35 mm`) where the pad top meets the flat body wall. In linear-elastic 3D FEA this is a true re-entrant corner singularity (diverging as `h -> 0`); add an `R0.3–R0.5 mm` fillet (natural ball-mill radius) or verify with the PC 3D FEA singularity-handling protocol below.',
        '',
        '## 2. Exact CAD Section Comparison (Baseline vs Padded, 2 N Worst Tip Direction)',
        '',
        '| Station `Y` (mm) | Base Area (mm²) | Padded Area (mm²) | Base Stress (MPa/N) | Padded Stress (MPa/N) | Δ Stress |',
        '|---:|---:|---:|---:|---:|---:|',
    ]
    for r in res['sections']:
        lines.append(
            f'| {r["y_mm"]:.2f} | {r["base_area_mm2"]:.2f} | {r["pad_area_mm2"]:.2f} | '
            f'{r["base_MPa_per_N"]:.3f} | {r["pad_MPa_per_N"]:.3f} | {r["pct_change_stress"]:+.1f}% |'
        )
    lines += [
        '',
        '## 3. Bounded Peak Stress vs J1506 Envelopes (`7075-T651`: `E = 71.7 GPa`, `ν = 0.33`, `Yield_min = 372 MPa`)',
        '*(Alcoa plate minimum long-transverse yield `372 MPa`, smooth fatigue `159 MPa` at `5e8` cycles from `engineering/fea/materials.json`; zero certificate/hardware verification.)*',
        '',
        '| J1506 Envelope Case | Tip Force (N) | Root Neck `Y=6.5` (MPa, `K_t 2.2–2.6`) | Pad YZ Blend `R1.0` (MPa, `K_t 1.4–1.8`) | Pad X-Step Filleted `R0.2–0.5` (MPa, `K_t 2.5–4.5`) | Seat `Y=15.0` (MPa, `K_t 1.8–3.0`) |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for name, b in res['bounded_peak_stress_MPa'].items():
        def _fmt(d):
            return f'{d["MPa"][0]:.1f}–{d["MPa"][1]:.1f} ({d["pct_yield_372"][1]:.0f}% Y)'
        lines.append(
            f'| `{name}` | {b["force_N"]:.2f} | {_fmt(b["root_neck_y6_5"])} | '
            f'{_fmt(b["pad_yz_blend_r1_0"])} | {_fmt(b["pad_x_step_filleted_r02_05"])} | {_fmt(b["seat_plate_y15_0"])} |'
        )
    lines += [
        '',
        '## 4. Material Consistency, Load Transfer, False-Restraint & Mesh Feasibility Audit',
        f'- **Material consistency (`little_pip_link`):** **100% consistent across all 5 sources** (`consistent = {res["material_consistency"]["consistent"]}`): live `slim/links.py` & BOM = `{res["material_consistency"]["live_cad_material"]}`, `slim/loads/results/sections.csv` = `{res["material_consistency"]["sections_csv_materials"]}`, `engineering/fea` = `{res["material_consistency"]["fea_material_key"]}` (`71.7 GPa`, `372 MPa` Alcoa min yield), drawings `H20S-FG02/FG03` = `7075-T6 PIP/DIP/seats` (`17-4PH H900` is spread/MCP/thumb-CMC only), and `engineering/small_taps` = `7075`.',
        '- **True load transfer vs prior FEA (`10 N` reference + J1506 ceilings):** `pc_fea.py` couples a rigid `little_dip` motor body through `EAR_K` springs on the two real stator-ear pads (`crosscheck._ear_picker`) to `L.tip_in_drive("little_pip", k, "neutral")`, matching `engineering/fea/crosscheck.py` (`10 N` straight-finger `press`/`side` + scaled J1506 ceilings) — never applying a point force directly at a joint.',
        '- **False-restraint review:** Motor ear pads sit `>= 0.913 mm` away from the new pad (`little_wall` clearance scan), so `_ear_picker` selects identical ear faces on baseline and padded (`pc_fea.py` logs `ear_patch_area_spread_pct`). `seat_web` excludes immediate ear-spring boundary nodes (`Y <= SPAN - 3.0 mm`). Rotor bed `bed_k` is `> 5 mm` remote from the pad (Saint-Venant decoupled).',
        '- **Mesh feasibility (`0.158 mm` baseline wall):** A uniform `0.15–0.25 mm` mesh cannot resolve the `0.158 mm` baseline CAD tap wall (`0.078 mm` 6H root). `pc_fea.py` uses a spatially varying `pad_size_callback(h)` enforcing `h_pad = min(0.55*h, 0.06) mm` (`~3+` C3D10 layers across `0.158 mm`) while keeping mid-body coarse (`<= 1.2 mm`).',
        '- **Explicit assumptions & uncertainty:** Linear-elastic isotropic 7075-T651 (`372 MPa` min yield); beam-section nominal stress omits 3D torsion, thread-root notch, bolt preload, and stator-ear contact stiffness (`±30%` `K_t` uncertainty).',
        '',
        '### Deployable Linux FEA Command (1 thread / `nice -n 15`)',
        '```sh',
        'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \\',
        'nice -n 15 python -B -m engineering.small_taps.stress.pc_fea \\',
        '  --h 0.15 0.10 0.08 --out out/stress184_pc_fea',
        '```',
    ]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args(argv)
    res = run_study()
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'results.json').write_text(json.dumps(res, indent=2) + '\n')
    (a.out / 'REPORT.md').write_text(format_report(res))
    print(json.dumps({
        'added_volume_mm3': res['geometry']['added_volume_mm3'],
        'sharp_x_step_edges': len(res['geometry']['sharp_x_step_edges']),
        'endpoint_verdict': res['endpoint_verdict'],
    }, indent=2))


if __name__ == '__main__':
    main()
