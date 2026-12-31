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

## 2. Preserve the current v40 evidence before archiving a cache

For browsing/restoring, keep an immutable verified extracted R120 L8 v40 library or ZIP containing it; the legacy standalone v25 passive archive is not a substitute.

For reproducing v40, preserve the exact complete staged tree (including SHA256SUMS), the two independent evidence directories (`--passive-evidence`, `--cover-evidence`) and the checked-in pinned recipe. The current [catalog](library.json)'s cache/source paths and `review` digests govern. Do not delete input material based on a pre-R120 review-folder list. Only after offline verification of the preserved v40 copy and separate review inputs decide whether to archive scratch files. No slicer or physical authorization follows.
