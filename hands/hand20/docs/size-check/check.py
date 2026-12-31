"""Check the size-check sheets. Standard library, plus pdftoppm for the ruler test.

    python3 check.py [--root PATH]

Confirms the committed PDFs match make.py and the current data, that the geometry behind
widths.json is unchanged and that provisional widths are labelled, then renders the pages at
10 pixels per mm and measures margins, both 100 mm bars and one reach dimension.
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import subprocess
import sys
import tempfile
from math import dist
from pathlib import Path

sys.dont_write_bytecode = True
import make  # noqa: E402

PX = 10          # pixels per mm at 254 dpi


def read_pgm(path):
    magic, size, _, pixels = path.read_bytes().split(b'\n', 3)
    w, h = map(int, size.split())
    assert magic == b'P5' and len(pixels) == w * h
    return w, h, pixels


def marks(values, start):
    """Centres, in mm, of the dark runs along one row or column that begins at `start` mm."""
    runs = []
    for i, v in enumerate(values):
        if v < 160:
            if runs and i - runs[-1][-1] <= 1:
                runs[-1].append(i)
            else:
                runs.append([i])
    return [start + (r[0] + r[-1] + 1) / 2 / PX for r in runs]


def row(image, y, x0, x1):
    w, h, px = image
    r = h - 1 - round(y * PX)
    return marks(px[r*w + x0*PX: r*w + x1*PX], x0)


def column(image, x, y0, y1):
    w, h, px = image
    c = round(x * PX)
    return marks((px[(h - 1 - i) * w + c] for i in range(round(y0 * PX), round(y1 * PX))), y0)


def margins(image):
    w, h, px = image
    rows = [(i, px[i*w:(i+1)*w]) for i in range(h)]
    inked = [(i, r) for i, r in rows if r.count(255) != w]
    left = min(w - len(r.lstrip(b'\xff')) for _, r in inked)
    right = min(w - len(r.rstrip(b'\xff')) for _, r in inked)
    return left / PX, right / PX, inked[0][0] / PX, (h - 1 - inked[-1][0]) / PX


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=make.HERE.parents[1])
    root = parser.parse_args().root

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        data = make.build(root, tmp)
        for paper in make.PAPERS:
            name = f'hand20-size-check-{paper}.pdf'
            pdf = (make.HERE / name).read_bytes()
            assert pdf == (tmp / name).read_bytes(), f'{name} is stale, run make.py'
            assert b'/PrintScaling /None' in pdf and b'/Info' not in pdf and b'/Users/' not in pdf

        widths = data['widths']
        assert widths['schema'] == 'hand20.size-check.widths.v1' and widths['status'] in ('provisional', 'final')
        for name, expected in make.width_sources().items():
            found = hashlib.sha256((root / name).read_bytes()).hexdigest()
            assert found == expected, f'{name} changed, export again and run measure_widths.py'
        for paper in make.PAPERS:
            labelled = b'PROVISIONAL' in (make.HERE / f'hand20-size-check-{paper}.pdf').read_bytes()
            assert labelled == (widths['status'] == 'provisional'), f'{paper} page 4 status label is wrong'
        noted = 'Page 4 is provisional' in (make.HERE / 'README.md').read_text(encoding='utf-8')
        assert noted == (widths['status'] == 'provisional'), 'README.md disagrees with the width status'
        print(f'Widths are {widths["status"].upper()} and their geometry sources are unchanged')
        for digit in make.DIGITS:
            gap = dist(data['slim']['personal'][digit][4], data['personal']['straight'][digit])
            assert gap < 0.3, f'{digit} straight tips differ by {gap:.2f} mm'
        print('PDFs match the data; straight Slim tips are within 0.3 mm of Personal')

        if not shutil.which('pdftoppm'):
            print('SKIPPED ruler test, pdftoppm not found')
            return
        for paper, (width, height) in make.PAPERS.items():
            subprocess.run(['pdftoppm', '-gray', '-r', '254', str(tmp / f'hand20-size-check-{paper}.pdf'),
                            str(tmp / paper)], check=True, timeout=120)
            images = [read_pgm(p) for p in sorted(tmp.glob(f'{paper}-*.pgm'))]
            assert len(images) == 4
            for number, image in enumerate(images, 1):
                assert abs(image[0] / PX - width) < 0.2 and abs(image[1] / PX - height) < 0.2
                edge = margins(image)
                assert min(edge) >= 10, f'{paper} page {number} margin {min(edge):.1f} mm'
                across = row(image, 14.4, 5, 125)
                up = column(image, width - 14.4, 40, 160)
                for label, found in (('across', across), ('up', up)):
                    assert len(found) == 2 and abs(found[1] - found[0] - 100) <= 0.15, (paper, number, label, found)
                print(f'{paper} page {number}: margins >= {min(edge):.1f} mm, bars '
                      f'{across[1] - across[0]:.2f} x {up[1] - up[0]:.2f} mm')
            tip = data['personal']['straight']['middle']
            x = width / 2 + 13.5 + tip[0] - 2.6
            base, top = column(images[0], x, 35, 41), column(images[0], x, 38 + tip[1] - 3, 38 + tip[1] + 3)
            assert len(base) == len(top) == 1 and abs(top[0] - base[0] - tip[1]) <= 0.15, (base, top)
            print(f'{paper} crease to middle tip {top[0] - base[0]:.2f} mm, expected {tip[1]:.2f}')


if __name__ == '__main__':
    main()
