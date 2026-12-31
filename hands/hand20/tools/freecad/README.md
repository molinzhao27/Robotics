# HAND20 in FreeCAD

`hand20_freecad.py` turns a strict HAND20 export into native `.FCStd` files
and reopens them to check every part, datum and (in pose mode) serial-chain
kinematics against `manifest.json`.

**The `.FCStd` is derived CAD, not the design source.** It contains exact B-rep
solids you can measure, section, move, hide and export. Solid geometry itself
has no sketches or feature history; the parametric geometry source is the
Python/CadQuery project. Change dimensions there, export again and rebuild.

## Two modes

* **`--mode static` (default):** Exact export snapshot. `Palm` and each
  `Link: <axis>` `App::Part` sit at their `world_from_body` datum origin from
  `manifest.json` for direct native CAD measurements and rigid subassembly
  `Transform` inspection.
* **`--mode pose` (articulated serial-chain hand):** Requires a `neutral`
  `mechanism` (412-part bare) or `working` (416-part compact working hand: 412
  bare + 4 cast fingertip contact cups in `group=mechanical`, verified via
  `working_hand.json` + `SHA256SUMS`) export. Working-hand exports do **not**
  inherit 412-part bare or 443-part Plate `motion_guard` pins; instead,
  `evaluate_staged_paths` integrates directly with `tools.working_hand.motion`
  (`--allowlist-json tools/working_hand/motion_allowlist.json` +
  `--inventory-json tools/working_hand/motion_inventory.json`, schemas
  `hand20.working_hand.motion_*`), verifying live `pinned()`/`allowlist()`/
  `staged_move()`, `identity_errors()`, exact `manifest_sha256`, `parents` +
  `wire_stamp`, neutral pose, and all 8 inventory columns (`link, group,
  pose_mode, role, stl_sha256, process, material, sku`). Any absent, stale,
  substituted, or Plate/bare pin fails closed to `STALE_OR_UNCHECKED` /
  `STALE_OR_UNCHECKED_EXPORT_MISMATCH` (`0` clear routes) while keeping all 20
  manual `JointPose` axes editable. Builds a true 20-DOF nested `App::Part`
  serial chain driven by standard FreeCAD objects only (zero embedded Python
  macros or scripts):
  * **`JointPose` (`App::VarSet`):** 20 degree parameters (`App::PropertyAngle`),
    grouped by `Index`, `Middle`, `Ring`, `Little`, and `Thumb`. Changing any
    proximal joint (e.g. `index_mcp` or `thumb_opposition`) automatically carries
    all distal links (`PIP`, `DIP` / `CMC`, `MCP`, `IP`) in exact serial-chain
    forward kinematics via native `Placement` expressions.
  * **`PoseControl` (`Spreadsheet::Sheet`):** Live dashboard showing all 20
    angles, per-axis bounds `[Min_deg, Max_deg]`, live `OK` / `UNDER_MIN` /
    `OVER_MAX` flags, the Slim coupled `thumb_cmc >= 5 deg` guard for
    `thumb_opposition in [20, 70] deg`, a live `Static_Wires_Status` flag
    (`NEUTRAL_WIRES_VALID` vs `STALE_AT_NONZERO_POSE_KEEP_HIDDEN`), an explicit
    unswept-motion safety notice, and (when `--profile-json` / `--waypoints-json`
    are passed) a read-only reference table of checked named presets + pregrasp
    poses.
  * **`StagedPaths` (`Spreadsheet::Sheet`, optional via `--waypoints-json`):**
    Passive read-only reference table of staged routes with **fail-closed**
    `slim.architecture.motion_guard` authority when `--allowlist-json` and
    `--inventory-json` are supplied at authoring:
    * `SAMPLE_CHECKED_CLEAR` is displayed **only** when the project's own
      `motion_guard` accepts the stored audit at authoring (same CAD, wire and
      pose sources, same method), `staged_move` returns that exact route, and
      the exported part inventory matches the audited one (nominal geometry
      only; never a motor approval). Matching hashes in the two files are not
      enough.
    * `BLOCKED_GUARD_UNAVAILABLE` is displayed when `motion_guard` cannot be
      loaded from the `hands/hand20` folder that holds this script. Run it from
      there: a copy of the script on its own never shows a clear route.
    * `BLOCKED_BELOW_<target>MM_TARGET` (or `BLOCKED_<CAUSE>`) explicitly flags
      any audited route refused by `motion_guard` (never marked clear).
    * `STALE_OR_UNCHECKED` is displayed fail-closed whenever allowlist/inventory
      data is absent, stale (e.g., revised waypoints, CAD, wires or poses), or does
      not match the exact exported geometry inventory (e.g., bare mechanism vs
      an audited covered inventory of any part count).
  * **Manual kinematic preview preserved:** All 20 axes in `JointPose` remain
    freely editable as **unverified kinematic preview** even when `StagedPaths`
    is `STALE_OR_UNCHECKED`.
  * **Pose locks:** `Palm` and all 20 articulated `Link: <axis>` `App::Part`
    placements are marked read-only so users articulate exclusively via
    `JointPose` without accidentally desyncing the serial chain.
  * Static non-deforming layers (`Wiring`, `Reference`, and any `Skin: ...`) are
    **hidden by default** in pose mode so frozen neutral wires/covers do not
    float behind articulated fingers.

## What you need

FreeCAD 26.3 (official release from github.com/FreeCAD/FreeCAD) and this script.
Checked `StagedPaths` also need the rest of `hands/hand20`. Nothing else: NumPy is bundled, and no display, network or graphics card is used.
Always run the script with the Python **inside** FreeCAD:

| System | FreeCAD Python | Status |
| --- | --- | --- |
| Linux AppImage | `./FreeCAD_26.3-Linux-x86_64.AppImage python` | tested, extracted with `--appimage-extract` and run as `squashfs-root/AppRun python` |
| macOS | `Contents/Resources/bin/python` inside the installed FreeCAD app bundle | expected path, not tested |

## Rebuild from a strict export

```sh
# 1. In hands/hand20, with the project's own Python
python -m slim.build --variant mechanism --pose neutral --final --out output/slim

# 2. With FreeCAD's Python (extracted Linux AppImage example)
freecad_python() { ./squashfs-root/AppRun python "$@"; }

# Exact static mode (default)
freecad_python tools/freecad/hand20_freecad.py build output/hand20-slim.FCStd output/slim --revision pose27
freecad_python tools/freecad/hand20_freecad.py check output/hand20-slim.FCStd output/slim --report output/slim-check.json

# Articulated 20-DOF serial-chain pose mode (fail-closed guard authority)
freecad_python tools/freecad/hand20_freecad.py build output/hand20-slim-pose.FCStd output/slim \
    --revision base91 --mode pose \
    --profile-json slim/architecture/profile.json \
    --waypoints-json slim/reach/results/waypoints.json \
    --allowlist-json slim/architecture/motion_allowlist.json \
    --inventory-json slim/architecture/motion_inventory.json
freecad_python tools/freecad/hand20_freecad.py check output/hand20-slim-pose.FCStd output/slim --report output/slim-pose-check.json
```

`build` stops if an export is diagnostic, has errors, or (in `--mode pose`) if
the mechanism export is not in the `neutral` pose. `check` opens the saved file
in a fresh process and exits 1 on any geometry, placement, datum, serial-chain
FK, colour, folder, metadata, scripted-object or local-path mismatch.

## Using the file

* **Mechanism** > `Palm` (by subsystem) and `Index finger` ... `Thumb` > one
  `Link: <axis>` `App::Part` per rigid moving link (real physical parts only:
  `machine`, `print`, `buy`, `cast`). In `--mode pose`, links are nested
  serially (`Palm` -> `*_spread` -> `*_mcp` -> `*_pip` -> `*_dip`, and `Palm`
  -> `thumb_opposition` -> `thumb_cmc` -> `thumb_mcp` -> `thumb_ip`).
* **Wiring** > deformable wire looms (`loom_*`, 4 distinct wire solids per loom
  in Slim), grouped by digit. Toggle with Space (hidden by default in pose mode).
* **Reference** > `Reference: keepouts` (`connectors`, `rear taps`) and
  `Reference: drive envelopes` (`rotors`, `contacts`). Toggle with Space (hidden
  by default in pose mode).
* **Skin: ...** (when included) start hidden. Show one at a time at neutral.
* **Shared part definitions (hidden, keep)** holds one centered master solid per
  repeated part; copies are native `App::Link` instances. Do not delete it.

## Safety & FreeCAD behaviour worth knowing

* **No collision-free claim:** In `--mode pose`, custom joint commands are
  **unswept** and **not collision-checked**. Staying inside per-axis bounds in
  `PoseControl` does not prevent neighbouring fingers or the thumb from
  colliding.
* Static `Wiring` and `Skin: ...` solids do not deform when joints articulate.
* `check` rejects any scripted (`*Python*`) objects and fails if any file inside
  the `.FCStd` archive contains a local machine path.
* FreeCAD merges multi-solid STEP parts (`loom_*`, `drive_*_contacts`) while
  dropping their colours; this script preserves exact solid counts (zero shape
  flattening) and restores all colours from `manifest.json`.
