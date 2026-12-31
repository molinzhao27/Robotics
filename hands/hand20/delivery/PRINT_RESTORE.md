# Restoring the Reviewed Print Library Without the Working Cache

Reviewed Kobra X `.3mf` projects are too large for Git, and macOS cannot run headless Anycubic slicing. To keep every reviewed print kit usable in a fresh source clone after archiving or cleaning your private working cache (`X`), restore `dist/print/` from an **already-extracted** portable release folder.

## 1. Restore from an Extracted Release (No Cache, No Slicer)

From `hands/hand20`:

```sh
# 1. Verify an extracted release folder (holding dist/print/) or standalone print-library folder:
python3 delivery/restore_print.py verify --from /path/to/extracted-release --hand .

# 2. Restore into a fresh/empty dist/print/ (never overwrites an existing folder):
python3 delivery/restore_print.py restore --from /path/to/extracted-release --out dist/print --hand .
```

For an internal-review/draft print library (for example `v24`, before `docs/size-check` is regenerated), pass `--allow-internal-review`; the command still verifies every hash, link, symlink, G-code, `plater_name`, and forbidden-part gate, and prints warnings for outdated size sheets or internal-review markers.

What `restore_print.py` enforces:
- Operates only on an **already-extracted** directory (no untrusted ZIP extraction).
- Refuses to overwrite an existing non-empty `--out` directory.
- Refuses symlinks, path traversal, private paths, G-code, named `plater_name`, and `library.FORBIDDEN_PART_DIGESTS`.
- Verifies `SHA256SUMS` (no missing or unlisted extra files) and `MANIFEST.json` parity (no manifest drift).
- Enforces release size-check rules: rejects known outdated size-check digests (even if renamed) and `internal review only` libraries unless `--allow-internal-review` is explicitly passed, and checks `size-check/*.pdf` against canonical `docs/size-check/*.pdf` when `--hand` is given.

## 2. Release Bundle vs. Dev-Only Regeneration (Can We Clean the Cache?)

- **Using or restoring the reviewed print library as-is:** **Yes** — once you have an immutable portable release (containing verified `dist/print/`) plus the immutable standalone passive archive (`Hand20-unpowered-*.zip`), you do **not** need the working cache `X` to open, browse, verify, or restore `dist/print/` in a fresh clone.
- **Re-running `delivery/library.py` or `delivery/passive_pack.py` (dev-only regeneration):** Those builders read upstream review records (`plates.json`, `README.md`) and the 23 individual passive part STEPs (`passbuild125/assets/step/*.step`) that are intentionally not duplicated inside `dist/print/`. Keep only this minimum archive subset if you plan to regenerate future library editions without re-slicing on Linux:
  1. **Active `print-review*/` folders** referenced by `delivery/library.json` (`1, 2, 30, 33, 35, 38, 52, 62, 79, 82, 83, 84, 85, 109, 110, 111, 116, 121, 151, 152, 163, 169, 177, 178, 215, 216, 218, 219, 220, 225, 226, 227, 229` plus `snapshots/print-review235/out`, `snapshots/print-review236/out`, `snapshots/print-review237/out`, `snapshots/print-review238/out`; `slicer-frozen/print-review4`, `slicer-frozen/print-review5`, `print-review34`, `print-review44`, `print-review67`, `print-review69`, `print-review76`, `print-review80`, `print-review86`, `print-review117`, `print-review118`, `print-review124`, `print-review136`, `print-review141`, `print-review147`, `print-review166`, `print-review168`, `print-review170`, `print-review171`, `print-review172`, `print-review173`, `print-review176`, `print-review185`, `print-review188`, `print-review192`, and `print-review228` are retired/excluded/blacklisted; `print-review228/README.md` is retained as read-only parity documentation only).
  2. **Staged CAD/guide inputs** referenced by `delivery/library.json` and `delivery/passive_pack.py`: `size220/`, `mock212/transfer/`, `profile214/transfer/`, `template215/`, `palm_fit214/stl/`, `sew232/transfer/{form,sleeves,reports}/`, `cast224/transfer/`, `snapshots/cast235/out/`, `snapshots/fittool237/out/`, `seam235/transfer/`, `loom225/transfer/`, `passbuild125/assets/`, `rigstock109/rig/`, `cuff-release93/out/`, `cuff109/stub_v2/`, `stencil182/`, `opp177/stl/plate_all_8.stl`, and `thumbtool140/out/stl/` + `thumbjig144/stl/`.
  3. All other scratch/old snapshots (`print-library-v1..v33`, superseded `print-review*`, `pack*`, `passbuild117`, `passive-guide85/117/125`, `knit90`, `thick179`, `cast173`) are **not** needed for regeneration.
