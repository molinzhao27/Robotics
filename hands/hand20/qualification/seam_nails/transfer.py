"""Make the whole package for the slicing computer in one go. Run from hands/hand20:

python -m qualification.seam_nails.transfer --export NEUTRAL --hero HERO --out EMPTY_FOLDER [--blender BLENDER] [--previous OLD_PACKAGE]

Builds the kit, runs every check, writes READY.md and SHA256SUMS. Stops if anything fails.
"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
from pathlib import Path

from . import build, render_proof, verify
from .source import DIGITS, LETTER, REVISION, changed, sha256

HERE = Path(__file__).parent
PATHS = re.compile(rb"/(Users|home|mnt|private|tmp|root|Volumes)/|[\w.]+@[\w-]+\.\w+")


def table(head, rows):
    return "\n".join(["| " + " | ".join(r) + " |" for r in (head, ["---"] * len(head), *rows)])


def ready(doc, seen) -> str:
    n, q = doc["nails"], seen["digits"]
    size = lambda d, a, b: f"{n[d][a]:.1f} x {n[d][b]:.1f}"
    rows = [["Tool letter", *(LETTER[d] for d in DIGITS)],
            ["Cut size, width x length", *(size(d, "flat_width_mm", "flat_length_mm") for d in DIGITS)],
            ["On the finger, seen from above", *(size(d, "width_on_finger_mm", "length_on_finger_mm") for d in DIGITS)],
            ["Knit showing beside the nail, each side", *(f"{sum(q[d]['poses']['knit_beside_nail_mm']) / 2:.1f}" for d in DIGITS)],
            ["Front edge to glove tip", *(f"{n[d]['front_edge_to_glove_tip_mm']:.1f}" for d in DIGITS)],
            ["Nail to nearest grip dot or pad", *(f"{q[d]['nail_to_contact_pad_mm']:.1f}" for d in DIGITS)],
            ["Most the film must stretch", *(f"{n[d]['film_stretch_max_pct']:.1f}%" for d in DIGITS)],
            ["Most the film must squeeze, front edge", *(f"{n[d]['film_squeeze_max_pct']:.1f}%" for d in DIGITS)],
            ["Cut line to CAD film edge, worst of both poses",
             *(f"{max(q[d]['poses'][p]['cut_to_film_edge_max_mm'] for p in ('neutral', 'hero')):.2f}" for d in DIGITS)],
            ["Film to knit, worst of both poses",
             *(f"{max(q[d]['poses'][p]['underside_to_knit_max_mm'] for p in ('neutral', 'hero')):.2f}" for d in DIGITS)],
            ["Knit must stretch to pull the form out", *(f"{q[d]['poses']['form_pull_out']['knit_must_stretch_pct']:.0f}%" for d in DIGITS)]]
    caught = sum(len(seen[k]) for k in ("negative_controls", "plate_controls", "pose_controls"))
    src = doc["source"]
    return f"""# Seam film nail tools: ready for slicing

{doc['status']}

{doc['use']}

Seam export `{src['revision']}`, right hand. **Do not mix with an older kit.** Every file is listed in `SHA256SUMS`.

## What to do

1. Run `sha256sum -c SHA256SUMS` in this folder.
2. Slice `middle_trial.3mf`, then `remaining_eight.3mf`. Follow `PRINT_GUIDE.md`. `all_ten.3mf` has the same ten tools on one plate.
3. `README.md` is for the person who cuts and sticks the nails. They need one of the two PDF pages.

## Sizes, mm

{table(["", *DIGITS], rows)}

## Checked on the computer

- All checks passed on the written files. All {caught} deliberately wrong inputs were caught.
- The nails and the knit under them are the same in the straight and the hero pose, so one pattern serves both.
- The gauges are for a **straight finger on its form**. In the hero pose the bent joint pushes the knit into a gauge's rear bar.
- The three 3MF files hold the exact STL shapes, at true size, flat on the bed. They hold no printer settings and are **not sliced**.

## Still open

- **Slicing:** no plate has been sliced yet. Plates of an older kit do not count.
- **Film and knit:** whether the film sticks and lies flat is unknown. The one-nail trial decides.
- **Knit thickness:** gauges and forms assume 0.6 mm.
- **Glove wall:** if it changes, ask `source` whether the kit still belongs to it. See below.

## Make it again

From `hands/hand20` of the project, with the neutral and hero Seam exports as folders:

```sh
python -m qualification.seam_nails.source NEUTRAL                              # SAME or CHANGED
python -m qualification.seam_nails.source NEUTRAL --hero HERO --lock NAME      # only if CHANGED
python -m qualification.seam_nails.transfer --export NEUTRAL --hero HERO --out EMPTY_FOLDER --previous THIS_FOLDER
```

It takes a few minutes. The last line also names the tools that came out identical. Those need no new slicing.

| Source file | SHA256 |
|---|---|
| neutral manifest | `{src['manifests']['neutral']}` |
| hero manifest | `{src['manifests']['hero']}` |
| glove | `{src['balanced_glove']}` |
""" + "".join(f"| {d} nail | `{src['nails'][d]}` |\n" for d in DIGITS)


def same_tools(old, new) -> tuple[list, list]:
    """Tool files of a new package that are, and are not, identical to those of an old one."""
    a, b = (json.loads((Path(p) / "manifest.json").read_text())["files"] for p in (old, new))
    tools = [f for f in b if f.startswith("stl/")]
    return [f for f in tools if a.get(f) == b[f]], [f for f in tools if a.get(f) != b[f]]


def leaks(folder) -> list:
    """Files that name a folder of this computer or a mail address."""
    import io
    import zipfile
    out = []
    for f in sorted(p for p in Path(folder).rglob("*") if p.is_file()):
        data = f.read_bytes()
        if f.suffix == ".3mf":
            z = zipfile.ZipFile(io.BytesIO(data))
            data = b"".join(z.read(n) for n in z.namelist())
        if f.suffix == ".pdf":                 # packed streams can look like an address by chance, so read what they say
            import pymupdf
            q = pymupdf.open(f)
            data = " ".join([*(page.get_text() for page in q), *(str(v) for v in q.metadata.values()), q.get_xml_metadata()]).encode()
        if f.suffix not in (".stl", ".png") and PATHS.search(data):
            out.append(f.relative_to(folder).as_posix())
    return out


def seal(folder):
    folder = Path(folder)
    bad = leaks(folder)
    if bad:
        raise ValueError(f"private paths in {bad}")
    files = sorted(p for p in folder.rglob("*") if p.is_file() and p.name != "SHA256SUMS")
    (folder / "SHA256SUMS").write_text("".join(f"{sha256(p)}  {p.relative_to(folder).as_posix()}\n" for p in files))


def make(export, hero, out, blender=None):
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError("the output folder must be empty")
    if changed(export):
        raise ValueError("this export is not the locked one. See README, When to make the kit again.")
    doc = build.build(export, out)
    if leaks(out):                             # before the slow checks
        raise ValueError(f"private paths in {leaks(out)}")
    for part in verify.PARTS:
        (out / f"verify_{part}.json").write_text(json.dumps(verify.measure(part, export, out, hero)))
        print("checked", part, flush=True)
    seen = verify.collect(out)
    if not seen["pass"]:
        raise ValueError("checks failed: " + "; ".join(seen["failed"]))
    for part in verify.PARTS:
        (out / f"verify_{part}.json").unlink()
    if blender:
        render_proof.collect(export, out)
        subprocess.run([blender, "-b", "--factory-startup", "-t", "1", "-P", HERE / "render_proof.py", "--",
                        out / "proof.npz", out / "proof"], check=True, stdout=subprocess.DEVNULL)
        (out / "proof.npz").unlink()
    for f in ("README.md", "PRINT_GUIDE.md"):
        shutil.copy(HERE / f, out / f)
    (out / "READY.md").write_text(ready(doc, seen))
    seal(out)


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--export", required=True)
    a.add_argument("--hero", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--blender", help="Blender program, for the two proof pictures (processor only)")
    a.add_argument("--previous", help="an older package, to name the tools that did not change")
    a = a.parse_args()
    make(a.export, a.hero, a.out, a.blender)
    print("READY", REVISION)
    if a.previous:
        same, new = same_tools(a.previous, a.out)
        print("identical, no new slicing:", ", ".join(same) or "none")
        print("changed, slice again:", ", ".join(new) or "none")
