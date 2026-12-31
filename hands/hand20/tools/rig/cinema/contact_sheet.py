"""Assemble clean contact sheets and horizontal filmstrips from PNG frames (PIL, 1 CPU core)."""
from __future__ import annotations

import argparse
from pathlib import Path

from PIL import Image


def build_grid(image_paths: list[Path], cols: int, thumb: int | None = None, pad: int = 8, bg=(14, 15, 16)) -> Image.Image:
    imgs = []
    for p in image_paths:
        im = Image.open(p).convert("RGB")
        if thumb is not None:
            im = im.resize((thumb, thumb), Image.Resampling.LANCZOS)
        imgs.append(im)
    w, h = imgs[0].size
    rows = (len(imgs) + cols - 1) // cols
    canvas = Image.new("RGB", (cols * w + (cols + 1) * pad, rows * h + (rows + 1) * pad), bg)
    for idx, im in enumerate(imgs):
        r, c = divmod(idx, cols)
        canvas.paste(im, (pad + c * (w + pad), pad + r * (h + pad)))
    return canvas


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--cols", type=int, default=4)
    p.add_argument("--thumb", type=int, default=None, help="optional square resize per tile")
    p.add_argument("images", type=Path, nargs="+")
    a = p.parse_args()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    sheet = build_grid(a.images, a.cols, a.thumb)
    sheet.save(a.out, optimize=True)
    print(f"SHEET {a.out.name} {sheet.size} ({a.out.stat().st_size} B)")


if __name__ == "__main__":
    main()
