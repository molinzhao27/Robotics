#!/usr/bin/env python3
"""Assemble 399-solid analytic B-Rep STEPs (contour_fitted_{neutral,graceful}_complete399.step) for core71.

Reads existing 399-solid XCAF STEPs (383 mechanical + 16 ref_env_* envelopes), replaces the 4
metal_{index,middle,ring,little}_distal_tip solids with true analytic CadQuery B-Reps from
contour.tip.build_tips.build_tip_solid (tip70, NO meshes to STEP), preserving all 395 unchanged solids,
names, colors, and reference envelope flags. Reimports both exported STEPs to verify exact 399 valid
solids AND world-pair B-Rep overlap == 0.0000 mm^3 against actual in-STEP tip_screw, distal_fork,
c03_side_plate, and c03_tension_screw solids on BOTH neutral and graceful.
Zero hardcoded host paths.
"""
from __future__ import annotations
import argparse, json, sys, time
from pathlib import Path
import cadquery as cq
import numpy as np

from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen
from OCP.TDF import TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TCollection import TCollection_ExtendedString
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.gp import gp_Trsf

DIGITS = ('index', 'middle', 'ring', 'little')
TIP_NAMES = {f'metal_{d}_distal_tip': d for d in DIGITS}


def read_xcaf_named_colored_shapes(step_path: Path):
    """Read XCAF STEP preserving exact names, world transforms, and sRGB colors."""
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


def _rigid_trsf(T4: np.ndarray) -> TopLoc_Location:
    tr = gp_Trsf()
    tr.SetValues(
        float(T4[0, 0]), float(T4[0, 1]), float(T4[0, 2]), float(T4[0, 3]),
        float(T4[1, 0]), float(T4[1, 1]), float(T4[1, 2]), float(T4[1, 3]),
        float(T4[2, 0]), float(T4[2, 1]), float(T4[2, 2]), float(T4[2, 3]),
    )
    return TopLoc_Location(tr)


def _brep_overlap_mm3(sh_a: cq.Shape, sh_b: cq.Shape) -> float:
    common = BRepAlgoAPI_Common(sh_a.wrapped, sh_b.wrapped)
    common.Build()
    if not common.IsDone():
        return -1.0
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(common.Shape(), props)
    return round(max(0.0, float(props.Mass())), 5)


def _pose_analytic_tip(digit: str, pose_name: str, F_mod, build_tip_solid) -> cq.Shape:
    """Build pure analytic B-Rep tip70 solid and place in world mm (analytic YZ mirror for side=-1 + rigid gp_Trsf)."""
    wp = build_tip_solid(digit)
    side = int(F_mod.CONFIG['digits'][digit].get('side', 1))
    if side < 0:
        # Exact analytic B-Rep reflection across YZ plane (X -> -X) with valid outward orientation
        wp = wp.mirror('YZ')
    T_world = F_mod.frames(pose_name)[f'{digit}_dip']
    sh_moved = wp.val().wrapped.Moved(_rigid_trsf(T_world))
    return cq.Shape(sh_moved)


def assemble_steps(complete_step_dir: Path, layout_dir: Path, tip_repo_dir: Path, out_dir: Path, poses=('neutral', 'graceful')) -> dict:
    t0 = time.time()
    sys.path.insert(0, str(layout_dir))
    sys.path.insert(0, str(tip_repo_dir))
    from contour.layout import frames as F_mod
    from contour.tip.build_tips import build_tip_solid

    step_out = out_dir / 'step'
    step_out.mkdir(parents=True, exist_ok=True)
    res = {'schema': 'contour.core71.step_parity.v1', 'poses': {}}
    all_ok = True

    for pname in poses:
        in_step = complete_step_dir / f'contour_v42_{pname}_complete399.step'
        out_step = step_out / f'contour_fitted_{pname}_complete399.step'
        print(f'[STEP {pname}] Reading {in_step.name}...', flush=True)
        items = read_xcaf_named_colored_shapes(in_step)
        assert len(items) == 399, f'Expected 399 solids in {in_step.name}, got {len(items)}'

        asm = cq.Assembly(name=f'contour_fitted_{pname}_complete399')
        replaced = []
        ref_envs = 0
        for name, sh, col in items:
            if name.startswith('ref_env_'):
                ref_envs += 1
            if name in TIP_NAMES:
                d = TIP_NAMES[name]
                new_sh = _pose_analytic_tip(d, pname, F_mod, build_tip_solid)
                asm.add(new_sh, name=name, color=col)
                replaced.append(name)
            else:
                asm.add(sh, name=name, color=col)

        assert sorted(replaced) == sorted(TIP_NAMES.keys()), f'Missing tip replacements in {in_step.name}: {replaced}'
        asm.export(str(out_step))

        # Reimport exported STEP via XCAF to verify exact 399 valid analytic B-Rep solids + world-pair B-Rep overlaps
        chk_items = read_xcaf_named_colored_shapes(out_step)
        chk_names = [nm for nm, _, _ in chk_items]
        chk_map = {nm: sh for nm, sh, _ in chk_items}
        chk_ref = sum(1 for nm in chk_names if nm.startswith('ref_env_'))
        tip_info = {}
        world_pair_overlaps = {}
        for nm, sh, _ in chk_items:
            if nm in TIP_NAMES:
                d = TIP_NAMES[nm]
                bb = sh.BoundingBox()
                ov_screw = _brep_overlap_mm3(sh, chk_map[f'metal_{d}_tip_screw'])
                ov_fork = _brep_overlap_mm3(sh, chk_map[f'metal_{d}_distal_fork'])
                ov_plate = _brep_overlap_mm3(sh, chk_map[f'c03_{d}_side_plate'])
                ov_tscr = _brep_overlap_mm3(sh, chk_map[f'c03_{d}_tension_screw'])
                pair_ok = (ov_screw == 0.0 and ov_fork == 0.0 and ov_plate == 0.0 and ov_tscr == 0.0)
                world_pair_overlaps[d] = {
                    'tip_vs_tip_screw_mm3': ov_screw,
                    'tip_vs_distal_fork_mm3': ov_fork,
                    'tip_vs_c03_side_plate_mm3': ov_plate,
                    'tip_vs_c03_tension_screw_mm3': ov_tscr,
                    'pass_zero_overlap': pair_ok,
                }
                tip_info[nm] = {
                    'valid': bool(sh.isValid()),
                    'volume_mm3': round(float(sh.Volume()), 2),
                    'bbox_world_mm': {
                        'min': [round(bb.xmin, 2), round(bb.ymin, 2), round(bb.zmin, 2)],
                        'max': [round(bb.xmax, 2), round(bb.ymax, 2), round(bb.zmax, 2)],
                    },
                }
        ok = bool(
            len(chk_items) == 399
            and len(set(chk_names)) == 399
            and chk_ref == 16
            and len(tip_info) == 4
            and all(v['valid'] and v['volume_mm3'] > 100.0 for v in tip_info.values())
            and all(v['pass_zero_overlap'] for v in world_pair_overlaps.values())
        )
        if not ok:
            all_ok = False
        res['poses'][pname] = {
            'output_step': out_step.name,
            'size_mb': round(out_step.stat().st_size / (1024 * 1024), 2),
            'total_solids': len(chk_items),
            'unique_names': len(set(chk_names)),
            'ref_env_solids': chk_ref,
            'replaced_tips': tip_info,
            'world_pair_brep_overlaps': world_pair_overlaps,
            'pass': ok,
        }
        print(f'[STEP {pname}] pass={ok} solids={len(chk_items)} ref_env={chk_ref} world_brep_zero={all(v["pass_zero_overlap"] for v in world_pair_overlaps.values())} size={res["poses"][pname]["size_mb"]}MB', flush=True)

    res['overall_pass'] = all_ok
    res['elapsed_s'] = round(time.time() - t0, 2)
    (out_dir / 'step_parity.json').write_text(json.dumps(res, indent=2))
    return res


def main():
    ap = argparse.ArgumentParser(description='Assemble 399-solid analytic B-Rep STEPs with tip70 replacements')
    ap.add_argument('--complete-step-dir', required=True, type=Path)
    ap.add_argument('--layout-dir', required=True, type=Path)
    ap.add_argument('--tip-repo-dir', required=True, type=Path)
    ap.add_argument('--out-dir', required=True, type=Path)
    o = ap.parse_args()
    res = assemble_steps(o.complete_step_dir, o.layout_dir, o.tip_repo_dir, o.out_dir)
    raise SystemExit(0 if res['overall_pass'] else 2)


if __name__ == '__main__':
    main()
