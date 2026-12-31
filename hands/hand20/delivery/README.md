# HAND20 delivery index and print kit library: release contract v1

`build.py` writes `dist/index.html`, the offline front door a person opens from Finder, then checks the whole release. `library.py` assembles the curated reviewed print-kit library (full digital reference or unpowered-only scope) (`dist/print/`, or a staged folder such as `print-library-next/`). Standard library only; use the canonical Python 3.12 track. Neither tool renders, slices or launches CAD/slicers, and every page works from `file://` with no server or network.

## Run it last

After exports, viewer, renders, drawings and reviewed print files are final. Any later change under `dist/` means running `build.py` again.

```sh
cd hands/hand20
# If reviewed v40 files are already staged:
python3.12 delivery/restore_print.py verify --from dist/print --hand .
# OR reconstruct the exact archived review inputs into an empty output:
# python3.12 delivery/library.py --cache PRINT_STAGE --passive-evidence PASSIVE_EVIDENCE --cover-evidence COVER_EVIDENCE --out dist/print --home ../index.html --scope unpowered
python3 delivery/build.py            # release: stops and lists what is missing
python3 delivery/build.py --draft    # accepts gaps, page says Draft. Never publish it
python3 delivery/check.py            # read-only integrity recheck (notes if dist/ is a draft)
python3 delivery/package.py create --root . --out hand20-release.zip
python3 delivery/package.py verify hand20-release.zip --release
python3 -m unittest delivery/test_delivery.py delivery/test_library.py delivery/test_package.py
nice -n 15 node delivery/smoke.mjs dist/index.html SHOTS_DIR     # optional, needs Chrome and Node 22+
```

`--root PATH` points at another HAND20 folder. `--config PATH` replaces `delivery/config.json` (or `delivery/library.json`). A failed release removes the three generated files, so a half-checked page cannot be mistaken for a finished one. Neither tool overwrites an `index.html` or library folder it did not write.

## Current R120 L8 print kit library (`library.py`)

[`library.json`](library.json) is the pinned `hand20.r120l8.v40` catalog. It binds the R120 L8 profile `065c7ac1…`, skeleton `f73037e5…`, wire bank `0ba8aacb2a20a409`, reviewed stage and both independent evidence directories. Use `--scope unpowered` for 14 kits / 34 projects, or `--scope all` for the complete 19-kit / 48-project digital reference. The latter includes held mechanism and casting references. **Neither scope authorizes physical printing, casting, machining, procurement or powered motion.** See [STATUS](../STATUS.md) and [first-print](../docs/first-print.md).

- Start with the paper size checks, then the `1-printer-check` / `0-fingertip-sample` projects only after the actual filament spool and printer process hold is resolved.
- `2-passive-hand` contains seven required reviewed R120 L8 projects for the 23 unpowered hand pieces and separate gauge. Use its current guide and BOM, not the former p58/poses62 plates or old passive74 tips. Move the thumb first with fingers straight, then curl manually; stop at first touch. No motor control.
- `fit-only` is an independent unpowered polymer yoke witness, never a substitute for the held metal yoke or part of kit 8. Kits `2c`, `2d`, `3`, `4`, `4c`, `4e`, `5`, `6`, `7` are separately scoped unpowered fit, tooling, gauge or workholding references. `4c` is only the rigid thumb-tip alignment aid and 1:1 mask, independent of withdrawn 4b/4d. `8c-plate-digit-covers` is a reviewed **nominal unpowered digit-cover fit trial** only.
- The full catalog additionally keeps `8`, `8a`, `8e`, `10b`, `10c` on their separate mechanism/casting holds. Never use these as production or motor approvals. Do not mix Working cups, Plate covers or historical glove tools.
- Withheld/withdrawn kits `2b`, `2e`, `4b`, `4d`, `8b`, `8d` and archived design kits `11` (Contour), `12` (Baseline) are not active v40 kits. Retired profile-sample27, loom-fit32 and earlier mounts are not active alternatives. The live catalog lists each current project, review digest, role and hold.

Use the exact pinned recipe, `--passive-evidence` and `--cover-evidence`; v40 rejects overlays, preserve/refresh/withdraw arguments and modified recipe bytes. Restoration of a verified staged library is documented in [PRINT_RESTORE.md](PRINT_RESTORE.md). The older `delivery/passive_pack.py` tool and v25 standalone archive are historical and are not a canonical R120 L8 delivery path. Without reviewed 3MF inputs, [`tools/passive_kit`](../tools/passive_kit/README.md) can regenerate raw **unpowered geometry only** (STL/STEP), not reviewed slicer projects. Never substitute it for the v40 evidence.

The v40 producer verifies catalog identities, exact SHA-256 values, reviewed project geometry and proof inputs, and archive checks (zero G-code and blank plate names). A successful digital library remains physical-hold-only. Exit `0` means the requested digital scope was written; `1` means refused; the legacy producer may return `3` for written but held-back items.

## Paths the release needs (`build.py`)

Relative to `hands/hand20/`. Names are matched, not guessed: change `delivery/config.json` if yours differ.

| Path | Release needs |
|---|---|
| `dist/viewer/hand20.html` | built from the Slim exports, without `--draft`. Its staged moves must all have a current audit result |
| `dist/slim/{mechanism,balanced,organic,mechanical}/` | `manifest.json` (`hand20.export.v1`, `profile: slim`, neutral, all modules, not diagnostic, no errors), `assembly.step`, `stl/` matching the manifest hashes (`assembly.glb` and optional `assembly.blend` linked when present) |
| `dist/renders/` | at least one image per covering (with a three-quarter `portrait`/`hero` view leading), each with its studio `.json` beside it |
| `dist/drawings/` | at least one PDF. A sheet's `.json` status is shown, so baseline sheets are labelled |
| `dist/native/` | editable CAD and Blender files |
| `dist/print/` | `MANIFEST.json` written by `library.py`, at least one `.3mf` and the STL kit |

Optional (listed when present, never block a release when absent):

- `dist/parts/{slim,baseline}/<variant>/` single fabricated-part STEP files. One link per folder, plus its `manifest.json` if there is one.
- `dist/urdf/` and `dist/physics/` (or `dist/simulation/`) URDF kinematics, MuJoCo XML and physics summaries, with mesh folders collapsed to one row each.
- `dist/contour/` alternate Contour design study, kept in its own section with a do-not-mix warning. Optional inside it: `viewer/contour-fork.html` for the current revised fork and `viewer/contour-v42.html` for the earlier version (see `contour/viewer/README.md`; a file holding another version is refused, and the front page links straight to the white glove only when the page holds it), `BOM_fork_revision_399.csv` for the part totals, and `renders/` for pictures of the revised fork only. The totals count the buckets named in `config.json`, so the loose fit coupon stays out of the 399.
- `dist/motion/hand20_slim_motion.mp4` with `dist/motion/pinch.png` as its still: the optional simulated-motion film, right after the coverings. It waits for a click, is muted and loops, and has a plain download link in case the browser lacks the codec. Without the file the section is left out. Use H.264 with `yuv420p`, which every current browser plays.
- `dist/baseline/<variant>/` the earlier hand, listed apart. Its gaps never block.
- `dist/validation/` and `dist/evidence/` reports and evidence.
- Source folders beside `dist/` (`printing/`, `prototype/`, `qualification/`, `docs/`, `slim/`, `handcad/`, `electronics/`, `verification/`, `engineering/`, `simulation/`), linked with `../` paths when present. Set `"source_links": false` only for a standalone browsing page. An R120 L8 portable CAD ZIP requires `source_links: true` to retain canonical profile and wire evidence.

## Renders

A file name holds `mechanism` or `bare`, `balanced` or `seam`, `organic` or `pearl`, `mechanical` or `plate`. A name matching none or several (the line-up) goes on top. Three-quarter views (`portrait`/`hero`) lead, preferring `open`, then `rest`, then `neutral`. Names with `diagnostic`, `draft`, `preview`, `debug` or `concept` are refused.

The studio gives both hands the same file names, so the page trusts the `hand20.render.v1` record, not the name. A render of the other hand, of older `skeleton_sha256` joint axes, or of a diagnostic export never reaches the page. A release also refuses a render without a record, or a neutral one whose `glb_sha256` differs from the shipped `assembly.glb`.

So render from the shipped exports: `sh render/shoot.sh dist/slim output/photos`, then copy the PNG and JSON files into `dist/renders/`. If the studio used a separate export run, whose bytes can differ for identical CAD, set `"match_render_models": false`.

## Check results on the front page

Without this file the page lists reports and claims nothing. `dist/validation/summary.json`:

```json
{"schema": "hand20.checks.v1", "checks": [
  {"title": "Slim hinge sweep", "status": "pass", "detail": "0.38 mm smallest gap", "file": "clearance.json"}
]}
```

`status` is `pass`, `fail` or `not_run`. `file` is relative to `dist/validation/` and must exist. A `fail` is shown, not hidden.

Facts and limits are read at build time from `viewer/notes-slim.json` and each manifest's `not_checked`. Cover names come from `viewer/notes.json`. Plain titles for documents, kits and Contour files are in `config.json` under `names`, `print_groups` and `contour.labels`. A kit missing from `print_groups` still shows, under More kits.

## Portable ZIP packaging and relocated verification (`package.py`)

`package.py create` writes a deterministic `.zip` containing `dist/` plus **only** the linked sibling files recorded in `dist/inventory.json` (`docs/`, `verification/`, `hardware/`, `slim/`, `handcad/`, `config/`, `simulation/`, `electronics/` as siblings of `dist/` under one `hand20/` root folder), plus `PACKAGE.json` (`hand20.package.v1`) and `PACKAGE.SHA256SUMS`. It excludes unlinked files, caches, symlinks, G-code, and forbidden proprietary/personal folders (`attachments/`, `vendor-raw/`, `personal/`), and refuses drafts unless `--allow-draft` is passed (always recorded as `"draft": true`).

`package.py verify` inspects zip members for traversal, symlinks, caches, G-code, and forbidden folders, extracts the archive into a fresh relocated temporary directory, verifies `PACKAGE.SHA256SUMS`, checks the manifest file records, counts, byte sizes and Working-hand metadata against the extracted payload, and runs `check.check()` on the relocated root (confirming every relative link between `dist/` and sibling folders, `dist/SHA256SUMS`, `dist/inventory.json`, `dist/print/MANIFEST.json`, zero private paths, and zero named `plater_name` entries). Passing `--release` fails if the archive is a draft.

## Outputs and mandatory safety checks

`dist/index.html`, `dist/inventory.json` (size and SHA-256 of every file, plus linked files outside `dist/`) and `dist/SHA256SUMS` (`cd dist && shasum -a 256 -c SHA256SUMS`). Same inputs give the same bytes. The lists leave themselves out, along with `.DS_Store`, `__pycache__`, `.pytest_cache` and `*.pyc`.

The static safety scan (`check.py`) is **explicitly a geometry-only / unnamed-plate archive and path scan** — it never launches Anycubic Slicer Next on macOS or any external CAD/slicer binary. It fails on:

- a missing, wrong-case, absolute or outbound link, or any network address in a page
- a home, temporary or volume path in any shipped or linked file, including inside 3MF and ZIP members, PNG text chunks, PDF streams and compressed `.blend` files
- G-code (`.gcode`, `.gco`, `.bgcode`, `.nc`), or G-code inside a 3MF/ZIP archive
- **Mac Anycubic named-plate crash guard (mandatory):** any non-empty `plater_name` metadata (XML attribute, XML element body, or JSON) inside a `.3mf` archive, which crashes Anycubic Slicer Next on macOS
- a symlink in `dist/`
- files changed since `SHA256SUMS` or `dist/print/MANIFEST.json` was written

Dead links inside guides outside `dist/` are printed as notes. It does not judge clearance, strength, fit or whether a report's claims are true.

**For producers:** turn off Blender's file-path render metadata, keep absolute paths out of reports and sidecars, and leave 3MF `plater_name` empty.
