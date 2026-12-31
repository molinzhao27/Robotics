# HAND20 delivery index and print kit library: release contract v1

`build.py` writes `dist/index.html`, the offline front door a person opens from Finder, then checks the whole release. `library.py` assembles the curated no-motor print kit library (`dist/print/`, or a staged folder such as `print-library-next/`). Standard library only, Python 3.9+. Neither tool renders, slices or launches CAD/slicers, and every page works from `file://` with no server or network.

## Run it last

After exports, viewer, renders, drawings and reviewed print files are final. Any later change under `dist/` means running `build.py` again.

```sh
cd hands/hand20
python3 delivery/library.py --cache WORK --out dist/print --home ../index.html
python3 delivery/build.py            # release: stops and lists what is missing
python3 delivery/build.py --draft    # accepts gaps, page says Draft. Never publish it
python3 delivery/check.py            # read-only integrity recheck (notes if dist/ is a draft)
python3 delivery/package.py create --root . --out hand20-release.zip
python3 delivery/package.py verify hand20-release.zip --release
python3 -m unittest delivery/test_delivery.py delivery/test_library.py delivery/test_package.py
nice -n 15 node delivery/smoke.mjs dist/index.html SHOTS_DIR     # optional, needs Chrome and Node 22+
```

`--root PATH` points at another HAND20 folder. `--config PATH` replaces `delivery/config.json` (or `delivery/library.json`). A failed release removes the three generated files, so a half-checked page cannot be mistaken for a finished one. Neither tool overwrites an `index.html` or library folder it did not write.

## Print kit library (`library.py`)

`library.py` copies only what `delivery/library.json` (its `edition` field names the current print edition; built for `p58 (poses62)`, `profile.json` `3fdec0ce035c`, canonical `skeleton_sha256` `7961ee5f7b87`, `tipshape.py` comment-only `1ab8d26659fe`) plus any `--overlay` verified review manifests name, from the repo (`--hand`) and the review cache (`--cache`). Unreviewed Linux sidecars, scripts, symlinks, superseded/failed/alternative/rejected reviews (`not_promoted_reviews`: `print-review31`, `32`, `36`, `37`, `39`, `43`, `49`, `51`, `55`, `58`, `61`, `68`), withdrawn obsolete mixed-plate lots (`contour-fab38-tips-and-thumb-x5`), and unclassified directories are never copied:

- **0-fingertip-sample** *(highest-priority standalone White PETG check)*: `profile-sample27-plate_PETG_White_L0.12.3mf` (`0.12 mm`, `1 h 00 min`, `9.08 g`, no supports, no brim, Linux 2.0.0.7 verified in `print-review30`). Passive 1:1 appearance check + silhouette gauges.
- **Size check** (`size-check/`): A4 and US Letter 1:1 paper fit sheets and guide.
- **1-printer-check**: optional no-motor PETG tolerance ladder (plus dummy fixture and TPU strip).
- **2-passive-hand**: the 23-part unpowered hand on the Slim s0.2 `p58 (poses62)` axes: palm, 15 digit links, 5 swept tips and a 2-piece split wrist (never mix with powered kits; unpowered prints are never load-approved, and this revision does not qualify purchase of all actuators). Current passive hardware decision is **82 solids** (`23` unchanged prints + `59` hardware: `17× M3×18`, `5× M3×14` fully threaded ISO 4762/DIN 912, `22× DIN 985 M3` locknuts, and default `15× DIN 433 / ISO 7092 M3` small `3.2×6×0.50 mm` washers under the 15 flexion socket **heads** only — never under the nut, none on wrist or spread; fit gauge separate; trial one joint first and verify `<= 0.25 mm` bare / `<= 0 mm` covered tail protrusion; legacy `16/12` `67`-solid control is for reproducing older audits only; see [`docs/first-print.md`](../docs/first-print.md)). Seven required projects, `206.33 g` and `9 h 59 m 49 s`: plate 0 (gauge and `index_3_middle`), the five tips, plate 1 (palm), plate 2 (index and middle), plate 3 (ring and little), plate 4 (thumb) and the wrist pair. Two optional projects: desk stand and wrist coupon. Sliced offline on Linux Anycubic Slicer Next 2.0.0.7 (`print-review76`, `83`, `84`, `85`); not printed. Three rigid-tip pinches (`pinch_index` / `pinch`, `pinch_middle`, `pinch_ring`) touch early at `~95 %` (`0` non-tip hits), so stop at first contact. `2-passive-hand/stl/` holds the palm, links, gauge and stand; the tips and wrist come as 3MF only. The trial plates written by [`slim/mockup/export.py`](../slim/mockup/export.py) are a different set and are not copied.
- **2b-cold-sleeve-form**: standalone middle-finger cold-sleeve dressing form (`form74-dressing-form-middle_PETG_L0.16.3mf`, `print-review80`) and standalone middle trial SVG/PDF (`middle_trial_p58`). Standalone middle trial only — no full sewing pattern is released.
- **2c-overtravel-gauge**: optional unpowered hand-turned overtravel gauge rig with its own separate screw kit (`1× M3×16` + `1× M3` locknut + `3× M1.6×6` ISO 4762; never mix with passive hand or powered kits). Unpowered bench trial only.
- **2d-open-collar-bench**: latest open test collar & groove gauge bench trial (`cuff-release93` glove collar and groove gauge, `print-review109`, plus `cuff109` solid wrist stub v2, `print-review111`). Unpowered fit trial only.

Without the review cache, [`tools/passive_kit`](../tools/passive_kit/README.md) builds the same 23-part hand from tracked CAD as STL and STEP, with a separate fit gauge and an optional hardware assembly (current passive build uses the `82`-solid `18/14` + `DIN 433` washer set above; legacy `16/12` `67`-solid assemblies are for reproducing older audits only). It writes no 3MF.

The passive hand also builds as a standalone ZIP (`required/`, `optional/` and assembly cards) from the review cache, holding the seven required and two optional 3MF projects:

```sh
python3 delivery/passive_pack.py create --cache WORK --out hand20-passive.zip
python3 delivery/passive_pack.py verify hand20-passive.zip
```

- **3-bench-jigs**: two separate 0.16 mm Grey PETG workholding jig plates from `print-review30` — metal screw sorting & ear-protrusion cradle (`sorting29-sorting-plate_PETG_L0.16.3mf`, `1 h 4 min`, `17.48 g`) and single-finger spread-zero setup carrier (`zero29-spread-setup-carrier_PETG_L0.16.3mf`, `25 min`, `5.29 g`), with linked procedures and explicit workholding-only limitations (never printed precision datums).
- **4-wiring-fit**: 13-body support-free PETG cold-fit rehearsal plate (`loom-fit32-plate_PETG_L0.16.3mf`, `1 h 12 min`, `18.63 g`, Linux 2.0.0.7 verified in `print-review34`), resolving all 3 `little_drop_coupon` cantilevers with documented permitted two-sided bridges (`0.94 mm` / `1.43–3.22 mm`). Unpowered spatial rehearsal only.
- **5-play-fixture**: 6-body support-free PETG passive J1506 axial-tilt & free-play fixture (`play33-j1506-fixture-plate_PETG_L0.16.3mf`, `3 h 18 min`, `65.73 g`, Linux 2.0.0.7 verified in `print-review35`), resolving all 69 prior thin-wall spots with mandatory `rigid_dummy` zero-play trial. Unpowered metrology only.
- **6-motor-gauges**: G1 outline gauges (`print-review1`) and refreshed four-piece Ø13.14 mm Slim one-motor gauge (`slim-one-motor-gauge-r62_PETG_L0.10.3mf`, `41 min`, `7.66 g`, `0.10 mm`, support-free, `print-review62`, replacing the stale Ø13.20 mm root trial from `print-review2`; unpowered toolpath proof only, not real printed tolerance).
- **7-wrist-stand**: WF1 hole gauge and unpowered bench stand (Linux 2.0.0.7).
- **8-slim-powered-parts** *(Hold until one motor passes)*: all **15** printed PETG components for direct-drive HAND20 Slim (printed parts only, no motors/metal/gearing; **unpowered prints are never load-approved**) across 4 verified Linux 2.0.0.7 plates — 5 hard fingertips revised to reinforced `little42` (`slim-t44-tips-x5_PETG_L0.16.3mf`, `22 min`, `4.0 g`, support-free, `print-review44`, current vs `load44`, superseding `31/32/36/37/39/43`), grouped 8-cheek Ø3.04-relief plate (`slim-c29-cheeks-all-x8_PETG_L0.16.3mf`, `46 min`, `11.7 g`, support-free, `print-review33`), `palm_guard` (`print-review4`), and `palm_frame` (`print-review5`). Hold printing the full 15-part set until one motor passes bench qualification.
- **8b-plate-palm-covers** *(unpowered fit trial on the Slim mechanism only, never on the passive hand)*: three separate projects from `print-review86`, sliced offline and not printed: palm shield (White PETG, `0.08 mm`, Arachne walls), palm panel (PETG, `0.12 mm`, `8 mm` brim) and palm grip (TPU 95A from the external spool, `0.16 mm`). The shield needs 4× `M2×8` countersunk screws in place of the guard's `M2×6`. This kit covers the palm only. Finger covers are not in it: the older powered finger cover plates are withheld, and replacement Plate work is still pending.
- **9-plate-cosmetic-nails**: revised all-5 Plate C-wrap PETG nails on-edge (`nail67-cwrap-all5-on-edge_PETG_L0.12_F0.16_arachne65.3mf`, `12 min`, `0.65 g`, `L0.12`, `F0.16`, Arachne `65%/15%`, 3 mm brim, support-free, 0 flags, `print-review67`, replacing superseded `print-review55` and failed `print-review61`; alternative `print-review68` excluded). Pre-Opus cosmetic/fit study only; electromechanical hardware absent.
- **10-tip-mold-demo**: matching two-plate seated middle casting tool, mandrel + nail (`cast65-seated-mold-and-mandrel-x3_PETG_L0.12_F0.16.3mf`, `2 h 17 min`, `26.44 g`, brim-free, 0 flags + `cast65-nail61-middle-on-edge_PETG_L0.12_F0.16_arachne65.3mf`, `3 min`, `0.14 g`, 3 mm brim, `print-review69`, replacing plain mold `print-review58`). Pre-Opus passive process trial only; electromechanical hardware absent.
- **11-contour-prototype**: strictly separate exploratory tendon Contour RP geometric/fit prototype only (unpowered prints are never load-approved) — 5 unchanged verified plates: complete passive 3-part RP fit frame (`print-review52` wrist + shelves + `print-review57` corrected floor; paired source `contour/layout/manufacture/rp_frame_v57.py`) plus the 2 unchanged `print-review38` plates (fit coupon and bed-snug palm lid, matching `contour-core69` `palm_lid`). Mixed `print-review38` is explicitly isolated: obsolete pre-`tip68` `contour-fab38-tips-and-thumb-x5_PETG_L0.16.3mf` is **withdrawn in v12** (Opus review item 6) until updated `contour-core69` (`tip68` + separated `thumb_ip_tip`) models are qualified and sliced. No old single-piece palm frame.
- **12-baseline-bench**: baseline practice pieces, clearly marked not to mix with Slim or Contour.
- **Deterministic review overlays (`--overlay PATH`):** pass one or more `hand20.print-library.overlay.v1` JSON files to promote future verified Linux reviews (e.g. updated cover/skin plates) without editing code; every overlay project still passes exact SHA-256, `plates.json`, mesh, and archive safety gates.

Before writing, `library.py` checks every reviewed 3MF by exact SHA-256 and slicing record (`plates.json`, including `accepted_plates`, `delivered_plates`, `same_motion_as_prior`, `deterministic_reopen`, and `deterministic_reopen_x2`), runs `meshes.py` (volume and bounding-box geometry match against current CAD STLs), and runs `check.py` (static archive safety scan). Exit `0` is complete, `3` is written with held-back items, `1` wrote nothing.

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
- Source folders beside `dist/` (`printing/`, `prototype/`, `qualification/`, `docs/`, `slim/`, `handcad/`, `electronics/`, `verification/`, `engineering/`, `simulation/`), linked with `../` paths when present. Set `"source_links": false` for a `dist/` that travels alone.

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

`package.py verify` inspects zip members for traversal, symlinks, caches, G-code, and forbidden folders, extracts the archive into a fresh relocated temporary directory, verifies `PACKAGE.SHA256SUMS`, and runs `check.check()` on the relocated root (confirming every relative link between `dist/` and sibling folders, `dist/SHA256SUMS`, `dist/inventory.json`, `dist/print/MANIFEST.json`, zero private paths, and zero named `plater_name` entries). Passing `--release` fails if the archive is a draft.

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
