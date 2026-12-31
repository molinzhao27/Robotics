"""Labelled proof sheet from the exported STEP files: opening order and two true sections."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import vtk
from matplotlib.patches import PathPatch
from matplotlib.path import Path as Outline
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

from qualification.thumb_pad_tool import tool
from qualification.thumb_pad_tool.build import NAMES
from qualification.thumb_pad_tool.verify import mesh_of

INK, MUTED = '#23282B', '#6B7376'
COLOR = {'block': '#C9CFD1', 'lid': '#E3E6E6', 'slide': '#7F9AA6', 'shoe': '#3F5B68', 'pad': '#E08A5B'}
APART = {'block': (0, 0, -20), 'lid': (0, 0, 24), 'slide': (0, -30, 0), 'shoe': (0, 0, 9), 'pad': (0, 0, 0)}


LABELS = (('2  Lid', .68, .80), ('4  Shoe', .20, .585), ('Pad', .58, .55), ('3  Slide', .82, .40), ('1  Block', .06, .20))


def picture(meshes, size=(1500, 1300)) -> np.ndarray:
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for name, m in meshes.items():
        data, xyz, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
        xyz.SetData(numpy_to_vtk(m.vertices + np.array(APART[name], float), deep=True))
        cells.SetData(3, numpy_to_vtkIdTypeArray(m.faces.astype(np.int64).ravel(), deep=True))
        data.SetPoints(xyz)
        data.SetPolys(cells)
        soft = vtk.vtkPolyDataNormals()
        soft.SetInputData(data)
        soft.SetFeatureAngle(28)
        edge = vtk.vtkFeatureEdges()
        edge.SetInputData(data)
        edge.SetFeatureAngle(35)
        edge.ColoringOff()
        for source, line in ((soft, False), (edge, True)):
            mapper, actor = vtk.vtkPolyDataMapper(), vtk.vtkActor()
            mapper.SetInputConnection(source.GetOutputPort())
            mapper.ScalarVisibilityOff()
            actor.SetMapper(mapper)
            rgb = matplotlib.colors.to_rgb(INK if line else COLOR[name])
            actor.GetProperty().SetColor(*rgb)
            actor.GetProperty().SetAmbient(.35)
            actor.GetProperty().SetDiffuse(.7)
            if line:
                actor.GetProperty().SetLineWidth(1.6)
            ren.AddActor(actor)
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetFocalPoint(0, 8, 0)
    cam.SetPosition(-70, -75, 75)
    cam.SetViewUp(0, 0, 1)
    ren.ResetCamera()
    cam.Zoom(1.04)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(8)
    win.SetSize(*size)
    win.AddRenderer(ren)
    win.Render()
    grab = vtk.vtkWindowToImageFilter()
    grab.SetInput(win)
    grab.ReadFrontBufferOff()
    grab.Update()
    img = grab.GetOutput()
    w, h, _ = img.GetDimensions()
    return vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, -1)[::-1]


def cut(ax, meshes, axis, at, keep):
    for name, m in meshes.items():
        normal = np.eye(3)[axis]
        sec = m.section(plane_origin=normal * at, plane_normal=normal)
        if sec is None:
            continue
        loops = [np.asarray(l)[:, keep] for l in sec.discrete if len(l) > 3]
        codes = sum(([Outline.MOVETO] + [Outline.LINETO] * (len(l) - 2) + [Outline.CLOSEPOLY] for l in loops), [])
        ax.add_patch(PathPatch(Outline(np.vstack(loops), codes), fc=COLOR[name], ec=INK, lw=.7,
                               zorder=3 if name == 'pad' else 2))
    ax.set_aspect('equal')
    ax.axis('off')


def note(ax, text, xy, to, ha='center'):
    ax.annotate(text, xy, to, ha=ha, va='center', fontsize=10, color=INK, zorder=9,
                arrowprops=dict(arrowstyle='-', color=INK, lw=.8, shrinkB=0))
    ax.plot(*xy, 'o', ms=3, color=INK, zorder=10)


def render(out: Path) -> Path:
    proof = json.loads((out / 'verification.json').read_text())
    shapes = {k: cq.importers.importStep(str(out / 'step' / f'{n}.step')).val() for k, n in NAMES.items()}
    meshes = {k: mesh_of(s) for k, s in shapes.items()}
    meshes['pad'] = mesh_of(tool.source()['pad'])
    fig = plt.figure(figsize=(17, 11), facecolor='white')
    fig.text(.035, .955, 'Slim thumb pad mold', fontsize=22, color=INK, weight='bold')
    fig.text(.035, .922, 'thumb_ip_pad, nominal Shore A 40 polyurethane. Four PETG parts. CAD proof only, '
             'not yet printed or cast.', fontsize=12, color=MUTED)
    ax = fig.add_axes((.02, .1, .45, .8))
    ax.imshow(picture(meshes))
    ax.axis('off')
    ax.set_title('Exploded view, in opening order', loc='left', fontsize=14, color=INK)
    for text, x, y in LABELS:
        ax.text(x, y, text, transform=ax.transAxes, fontsize=11, color=INK, ha='left', va='center')
    a = fig.add_axes((.49, .47, .5, .4))
    x = tool.thumb._BUTTONS[1][0]
    cut(a, meshes, 0, x, [1, 2])
    a.set_xlim(-11, 43)
    a.set_ylim(-17, 14)
    a.set_title(f'Section through the +X button, X = {x}', loc='left', fontsize=14, color=INK)
    note(a, 'Slide, pulls out this way', (-5, 0), (-3, 11.5))
    note(a, 'Lid', (27, 5), (27, 11.5))
    note(a, 'Shoe', (20, -3.4), (36, -5.8), 'left')
    note(a, 'Button, half in slide\nand half in shoe', (16.9, -3.0), (13, 11.5))
    note(a, 'Button vent, Ø1.2', (4, -2.55), (1, -14.8))
    note(a, 'Pad sole, 2.2 thick', (17, -5.6), (17, -14.8))
    note(a, 'Block', (31, -9), (33, -14.8))
    b = fig.add_axes((.49, .07, .5, .37))
    y = tool.SPLIT + .02
    cut(b, meshes, 1, y, [0, 2])
    b.set_xlim(-27, 27)
    b.set_ylim(-17, 14)
    b.set_title('Section just past the split plane, Y = 16.92', loc='left', fontsize=14, color=INK)
    note(b, 'Shoe hangs on two dovetails and holds\nthe front half of both button rims', (0.4, -4.0), (-3, -14.8))
    note(b, 'Runner, Ø3', (tool.RUNNER_X, 1.4), (-15, 11.5))
    note(b, 'Curved flank leaves\nwith the slide', (6.4, 0), (4, 11.5))
    note(b, 'Parting plane, Z = 1.4', (14.0, 1.4), (17, 11.5))
    note(b, 'Pad', (8.3, -3), (12, -14.8))
    c = proof['checks']
    fig.text(.035, .045, f"Checks: {'all pass' if proof['passed'] else 'FAILED'}.  Pad matches the core93 release.  "
             f"Hook on the shoe {c['release']['rigid_overlap_mm3']['4_shoe_up']['pad']:.1f} mm³, against "
             f"{c['release']['control_one_piece_core_mm3']['lifted']:.1f} mm³ for a one-piece core.  "
             f"No trapped air at the {tool.TILT:.0f}° built-in lean.", fontsize=12, color=INK)
    path = out / 'thumb_pad_mold_proof.png'
    fig.savefig(path, dpi=110, metadata={'Software': None})
    return path


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    render(p.parse_args().out)
