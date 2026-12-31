"""Build the 16 palm electronic/loom reference envelopes as real STEP B-Reps and merge into canonical 383-solid STEPs.

Additive-only module: reads config/layout.json & config/profile.json (exact same parametric values & transforms as
scene.py palm_motors()) without modifying assemble.py, scene.py, or any existing 383 canonical mechanical solids.
All 16 added solids are explicitly labeled `ref_env_*` (role='reference_envelope', unmeasured keepout envelopes).
"""
from __future__ import annotations
import argparse, json, math, os, sys
from dataclasses import dataclass
from pathlib import Path
import cadquery as cq

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen
from OCP.TDF import TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TCollection import TCollection_ExtendedString
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB

LAYOUT_DIR = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class EnvelopeSpec:
    step_name: str
    glb_name: str
    role: str
    kind: str
    color_hex: str
    shape: cq.Shape
    analytic_vol_mm3: float
    note: str


def _hex_to_cq_color(hx: str) -> cq.Color:
    return cq.Color(*[int(hx[i:i + 2], 16) / 255.0 for i in (1, 3, 5)])


def build_envelopes(layout_dir: Path = LAYOUT_DIR) -> list[EnvelopeSpec]:
    """Build exact 16 B-Rep reference envelopes (1 PCB, 10 plugs, 5 wrist looms) matching scene.py palm_motors()."""
    J = json.loads((layout_dir / 'config' / 'layout.json').read_text())
    p = J['pcb']
    sx, sy, sz = map(float, p['size'])
    cx, cy = map(float, p['centre_xy'])
    z0 = float(p['underside_z'])
    y_wrist = float(J['wrist_face_y'])

    out: list[EnvelopeSpec] = []

    # 1. PCB reference envelope (46 x 30 x 1.2 mm, underside at z0)
    pcb_wp = cq.Workplane('XY', origin=(cx, cy, z0)).rect(sx, sy).extrude(sz)
    out.append(EnvelopeSpec(
        step_name='ref_env_pcb',
        glb_name='pcb',
        role='reference_envelope',
        kind='pcb_keepout',
        color_hex='#1D5F63',
        shape=pcb_wp.val(),
        analytic_vol_mm3=sx * sy * sz,
        note='Unmeasured PCB keepout envelope from config/layout.json (not a measured electronics board).',
    ))

    # 2. Ten connector plug reference envelopes (7.4 x 6.0 x 3.0 mm centered at J1..J10)
    for q in p['plugs']:
        ref = q['ref']
        px, py, pz = map(float, q['centre'])
        plug_wp = cq.Workplane().box(7.4, 6.0, 3.0).translate((px, py, pz))
        out.append(EnvelopeSpec(
            step_name=f'ref_env_plug_{ref}',
            glb_name=f'plug_{ref}',
            role='reference_envelope',
            kind='plug_keepout',
            color_hex='#F2F1EC',
            shape=plug_wp.val(),
            analytic_vol_mm3=7.4 * 6.0 * 3.0,
            note=f'Unmeasured connector plug {ref} keepout envelope (7.4x6.0x3.0 mm).',
        ))

    # 3. Five tilted cylindrical wrist loom reference envelopes (R=1.2 mm, wrist face to PCB rear)
    for i in range(5):
        x = -3.2 + 3.1 * i
        a = cq.Vector(x, y_wrist, 11.0)
        b = cq.Vector(x, cy - 15.05, 12.0)
        axis = b - a
        L = float(axis.Length)
        loom_solid = cq.Solid.makeCylinder(1.2, L, a, axis)
        out.append(EnvelopeSpec(
            step_name=f'ref_env_loom_{i}',
            glb_name=f'loom_{i}',
            role='reference_envelope',
            kind='loom_keepout',
            color_hex='#3A3F43',
            shape=loom_solid,
            analytic_vol_mm3=math.pi * (1.2 ** 2) * L,
            note=f'Unmeasured wrist loom {i} swept cylindrical keepout (R=1.2 mm, L={L:.3f} mm).',
        ))

    assert len(out) == 16, f'Expected 16 envelopes, got {len(out)}'
    return out


def read_xcaf_named_colored_shapes(step_path: Path):
    """Read an existing canonical STEP via XCAF, preserving exact names, world transforms, and RGB colors."""
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    status = reader.ReadFile(str(step_path))
    assert str(status).endswith('RetDone'), f'Failed to read STEP {step_path}: {status}'
    reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def get_name(lbl) -> str:
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if lbl.FindAttribute(TDataStd_Name.GetID_s(), attr) else ''

    def get_color(lbl) -> cq.Color | None:
        sh = st.GetShape_s(lbl)
        if sh.IsNull():
            return None
        qc = Quantity_Color()
        for ctype in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if ct.GetColor(sh, ctype, qc):
                r, g, b = qc.Values(Quantity_TOC_sRGB)
                return cq.Color(r, g, b)
        return None

    items = []

    def walk(lbl, loc: TopLoc_Location, prefix='', col=None):
        name = get_name(lbl)
        c_here = get_color(lbl) or col
        if st.IsReference_s(lbl):
            ref = lbl.__class__()
            st.GetReferredShape_s(lbl, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(lbl)), name or prefix, c_here)
            return
        if st.IsAssembly_s(lbl):
            comps = TDF_LabelSequence()
            st.GetComponents_s(lbl, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc, name or prefix, c_here)
            return
        sh = st.GetShape_s(lbl)
        if not sh.IsNull():
            sh = sh.Moved(loc)
            items.append((prefix or name, cq.Shape(sh), c_here or cq.Color(0.6, 0.6, 0.6)))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location())
    return items


def export_envelopes_overlay(out_path: Path, layout_dir: Path = LAYOUT_DIR) -> list[EnvelopeSpec]:
    """Export standalone 16-part reference envelope STEP overlay."""
    envs = build_envelopes(layout_dir)
    asm = cq.Assembly(name='contour_v42_envelopes_16_ref')
    for e in envs:
        asm.add(e.shape, name=e.step_name, color=_hex_to_cq_color(e.color_hex))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    asm.export(str(out_path))
    return envs


def merge_complete_step(mech_step: Path, out_step: Path, pose_name: str, layout_dir: Path = LAYOUT_DIR) -> dict:
    """Merge canonical 383-solid mechanical STEP verbatim with the 16 exact parametric reference envelopes -> 399 solids."""
    mech_items = read_xcaf_named_colored_shapes(mech_step)
    envs = build_envelopes(layout_dir)
    asm = cq.Assembly(name=f'contour_v42_{pose_name}_complete399')
    for name, sh, col in mech_items:
        asm.add(sh, name=name, color=col)
    for e in envs:
        asm.add(e.shape, name=e.step_name, color=_hex_to_cq_color(e.color_hex))
    out_step.parent.mkdir(parents=True, exist_ok=True)
    asm.export(str(out_step))
    return dict(
        pose=pose_name,
        mech_input=mech_step.name,
        complete_output=out_step.name,
        mech_solids=len(mech_items),
        ref_envelope_solids=len(envs),
        total_solids=len(mech_items) + len(envs),
    )


def main():
    ap = argparse.ArgumentParser(description='Emit 16 reference envelopes overlay and complete 399-solid STEPs.')
    ap.add_argument('--mech-step-dir', required=True, type=Path, help='Directory containing contour_v42_{neutral,graceful}.step')
    ap.add_argument('--out', required=True, type=Path, help='Output directory for complete STEPs and manifest')
    ap.add_argument('--poses', default='neutral,graceful', help='Comma-separated STEP poses to merge')
    args = ap.parse_args()

    step_out = args.out / 'step'
    res_out = args.out / 'results'
    step_out.mkdir(parents=True, exist_ok=True)
    res_out.mkdir(parents=True, exist_ok=True)

    overlay_path = step_out / 'contour_v42_envelopes_16_ref.step'
    envs = export_envelopes_overlay(overlay_path)
    print(f'Exported 16-part reference overlay -> {overlay_path.name} ({overlay_path.stat().st_size // 1024} KB)', flush=True)

    merged = []
    for pose in [p.strip() for p in args.poses.split(',') if p.strip()]:
        in_step = args.mech_step_dir / f'contour_v42_{pose}.step'
        out_step = step_out / f'contour_v42_{pose}_complete399.step'
        info = merge_complete_step(in_step, out_step, pose)
        merged.append(info)
        print(f'Merged {pose}: {info["mech_solids"]} mech + {info["ref_envelope_solids"]} ref_env = {info["total_solids"]} -> {out_step.name} ({out_step.stat().st_size // 1024} KB)', flush=True)

    manifest = dict(
        schema='contour.step_envelopes.v0.1',
        role_policy='All 16 added solids are unmeasured keepout/reference envelopes (ref_env_*), NOT measured physical electronics.',
        overlay=overlay_path.name,
        envelopes=[dict(step_name=e.step_name, glb_name=e.glb_name, role=e.role, kind=e.kind,
                        color_hex=e.color_hex, analytic_vol_mm3=round(e.analytic_vol_mm3, 4), note=e.note) for e in envs],
        merged_steps=merged,
    )
    (res_out / 'step_envelopes_manifest.json').write_text(json.dumps(manifest, indent=2))


if __name__ == '__main__':
    main()
