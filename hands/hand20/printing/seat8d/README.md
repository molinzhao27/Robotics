# Plate 443 · optional 8d thumb seat

**The relieved TPU cap is an unsigned, detached dry-fit trial.** Keep the original nail and cap pair on hold for assembly. The original components belong to the optional Plate 443 hand. The Working 416 hand uses neither part. This folder does not install geometry, modify a guard, or grant manufacturing or motor approval.

## Which result applies

| Record | Meaning |
|---|---|
| Frozen 8d study on source `2ea33e2619b7d2ff340abb14a1233abcb64d5e72` | The installed inventory used skeleton `f9616ce1…`. Its refusal is an archived observation. All measurements in that study keep this provenance. |
| Stock R120 L8 on source `f8efeb49d10a64e65f65df3f6f464668a492873a` | The original 443 meshes use skeleton `f73037e5…`, inventory `70651fc6…` and allowlist `fe3359d2…`. Native stock clearance covers 20 hinges, 44 staged moves and 88 ordered readbacks. That review leaves fixed-seat fit and motor approval separate. |
| Relieved 8d trial | The cap changes a stock part. No stock signature transfers to the replacement. The archived geometry study found 0.01267 mm minimum nominal separation and up to 0.60 mm² of the 110 mm² provisional P2 footprint affected. First-layer contact, physical fit, adhesion, retention and powered use remain unqualified. |

The stock motion review does not resolve the two original same-link overlaps. Their total native volume is 0.01390653 mm³. No nail, mount, fingertip, drive, wire, command or pose is changed by this source overlay.

## Runtime

Use the CPython 3.12 CAD environment described in the source tree’s `docs/reproduce.md`. The diagnostic imports CadQuery and OCP even when it only reads files. The full study also uses `tools/runtime/tracks/fcl.txt`, `printing/requirements.txt` and VTK. The frozen versions include python-fcl 0.7.0.11, Matplotlib 3.11.2 and VTK 9.6.2.

Examples use a POSIX shell and GNU `timeout`. On managed hosts, set SINGLE to the site's one-thread Python launcher and apply local admission limits. The launcher lives outside this folder. For an independent copy without that launcher, the following shell function also constrains the OCCT pool and numerical libraries. Use this function for the file-path examples below.

```sh
seat_python() {
  limit=$1
  shift
  if [ -n "${SINGLE:-}" ]; then
    timeout "$limit" nice -n 15 python -B "$SINGLE" "$@"
  else
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 \
    VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VTK_SMP_MAX_THREADS=1 \
    timeout "$limit" nice -n 15 python -B - "$@" <<'PY'
from pathlib import Path
import runpy, sys
from OCP.OSD import OSD_Parallel, OSD_ThreadPool

OSD_Parallel.SetUseOcctThreads_s(True)
pool = OSD_ThreadPool.DefaultPool_s(1)
if pool.NbThreads() != 1:
    pool.Init(1)
pool.SetNbDefaultThreadsToLaunch(1)
if pool.NbThreads() != 1 or not OSD_Parallel.ToUseOcctThreads_s():
    raise RuntimeError("OCCT thread limit unavailable")
sys.argv = sys.argv[1:]
script = Path(sys.argv[0]).resolve()
sys.path[0] = str(script.parent)
runpy.run_path(str(script), run_name="__main__")
PY
  fi
}
```

## Check a copied installation without rebuilding geometry

Run from the source tree's **hand20** directory with the HAND20 Python environment. Set PLATE to the actual neutral 443 export containing its manifest and STL tree. This command reads the installed rules and all 443 STL digests. It prints JSON and performs no geometry build, signed move, slicing or sweep. It needs no previous study output or archived inventory.

```sh
python -B -m printing.seat8d.audit8d diagnose "$PLATE"
```

The same diagnostic works by file path. To compare the original study and stock evidence, set TRIAL to the frozen 8d package containing proof and geometry, READBACK to the original stock Plate readback JSON, and SCRATCH to an existing private directory. Respect local resource admission for all examples.

```sh
seat_python 180 printing/seat8d/audit8d.py diagnose "$PLATE" \
  --trial "$TRIAL" --readback "$READBACK" --report "$SCRATCH/registration.json"
```

All four diagnostic flags are optional. Use `--readback` only with the matching active stock source. The report path must be new. With `--trial`, the command verifies the original report digest and the geometry and proof digests listed in it. The historical refusal stays under `frozen_trial`. With `--inputs "$INPUT"`, it additionally verifies all 27 original full-audit inputs. Only `full_input_pins_verified` confirms a fresh check of the external files. The `unchanged_original_inputs` count in `frozen_trial` compares the original pin table. Without `--inputs` the original master BReps, cover proofs, old projects and library are unnecessary for this diagnostic.

[The registration code](audit8d.py) accepts only the two exact inventory and allowlist pairs above. It calls the installed guard and checks the active inventory against the entire stock manifest. A mixed, changed or unknown pair fails closed. A future stock release needs a separately verified pair and matching evidence. Never substitute an old file to manufacture a refusal.

## Short replay of the original cutter delta

Set PAIR to the two original local masters, `plate_thumb_ip_shell.brep` and `plate_thumb_ip_nail.brep`. TRIAL is the frozen package root. The source folder by itself does not contain those cutters or masters. The command writes one new local cap file, checking the original pins, containment and clearance. It refuses an existing output file. Keep the cutters outside the printable assembly.

```sh
seat_python 300 printing/seat8d/apply_cap.py "$PAIR" "$TRIAL" "$SCRATCH/replayed_cap.brep"
```

All dimensions are in mm in the right thumb IP link frame. The original study used CadQuery 2.8.0 and cadquery-ocp 7.9.3.1.1. Other versions can change exchange or integration results.

## Full audit from immutable inputs

A fresh run may use either registered stock context. The original study used the earlier source in the table. A new run records the observed stock digests and records the earlier revision only as the frozen study's provenance. It cannot reuse an older motion registration. Always start with unused WORK and OUT directories. Keep the original evidence sealed. A full audit still needs the exact 8d masters, archived library and cover-fit data below.

Create a private input map outside the delivery, with paths relative to the map or absolute on your machine. Replace the example locations with exact pinned inputs. The names below describe the input roles. The corresponding SHA-256 values are in [pins.json](pins.json). The baseline stage fails if the inputs disagree.

```json
{
  "plate": "neutral-plate-443",
  "working": "neutral-working-416",
  "owner": "cover-fit-proofs",
  "native": "native-pair",
  "print_register": "print-cad-proof/library.json",
  "library": "archived-print-library",
  "program": "program/waypoints.json",
  "contacts": "reach/contacts.json",
  "round_ok": "inspection/round_ok.json",
  "guard": "approved-guard/motion_guard.py"
}
```

The plate directory contains the production manifest, neutral STEP, GLB and per-part STL tree. The working directory needs only its manifest. The cover-fit proof folder contains the five JSON inputs listed in the pins. The native folder contains `plate_thumb_ip_shell.brep` and `plate_thumb_ip_nail.brep`. The library includes its original manifest and both original 8d projects. The guard must equal the copy in the source tree byte for byte. No replacement search or transform fitting is performed.

The last four keys are optional on a complete current tree. Defaults use `slim/reach/results/waypoints.json`, `slim/reach/results/contacts.json`, `verification/working416/round_ok.json` and `slim/architecture/motion_guard.py`. Their required hashes are unchanged. Supply missing files explicitly on older trees. A supplied path takes precedence and a hash mismatch stops the check.

The following are arguments for the one-thread Python launcher. Set INPUT to the map, WORK to unused scratch storage, OUT to a new export directory, and SCRIPT to this folder's `audit8d.py`. When running the script outside the checkout, put the matching hand20 directory on PYTHONPATH. On a managed host, apply the host admission checks and resource limits separately to each invocation.

```sh
run_seat_stage() {
  seat_python 600 "$SCRIPT" "$1" "$INPUT" "$WORK" "$OUT" --pose "${2:-register}"
}
set -eu
run_seat_stage baseline
run_seat_stage exchange
run_seat_stage seat
run_seat_stage meshes
run_seat_stage access
run_seat_stage localfit
run_seat_stage sections
run_seat_stage sheet8d
run_seat_stage motion register
for pose in neutral open spread rest personal fist hero pinch_index pinch_middle pinch_ring pinch_little round_ok hinge summary
do
  run_seat_stage motion "$pose"
done
run_seat_stage verify
```

## Reproducing the two bed meshes

Start from clean copies of the native shapes. The stock source-to-bed matrices determine both orientations. The only correction after placement shifts Z to zero by less than 0.0000003 mm. Never combine the two bed meshes as local registration.

| Mesh control | Unchanged PETG | Relieved TPU |
|---|---|---|
| Absolute chord setting | 0.001 mm | 0.001 mm |
| Angular setting | 0.04 rad | 0.60 rad |
| Postprocessing | None | Manifold 4.0.0, local plane tolerance 0.0006 mm |
| Shipped triangle count | 33,348 | 32,572 |
| Sampled surface deviation from CAD | 0.00144 mm | 0.00401 mm |

The cap export first gives 51,832 triangles. Sliver reduction applies only to the exported tessellation. VTK 9.6.2 checked vertices, edge midpoints and face centres in both directions between this initial mesh and the reopened bed STL. Across 253,216 samples, the largest difference was 0.000380 mm. This sampled comparison measures the mesh change. The separate CAD comparison uses the production surface sampler. Neither value is a manufacturing tolerance or a full surface error bound.

The rejected 0.04 rad cap tessellation is recreated in memory to expose the failing float conversion. No rejected mesh is shipped. A second run in the verification stage rebuilds the actual selected files in memory and compares SHA-256 digests. The generated file `proof/meshes.json` records the archived 3MF placements, negative controls and per-file settings. The drawing script uses Matplotlib 3.11.2.

## How the checks work

- [baseline.py](baseline.py) regenerates the two local masters from the neutral world solids. The two BReps and two exported meshes must reproduce their pinned digests.
- [exchange.py](exchange.py) extracts complete product records from the exact single-level AP214 assembly. It retains the common header and placements and rejects broken references. The 30 thumb IP and MCP products must match the production name, centre, solid count and volume. Readback omits the unrelated colour catalogue.
- [relief8d.py](relief8d.py) constructs the two tools directly from the original measured datums. The first opens two distal pockets and keeps the middle of the rim. The second clears the internal shoulder. It reuses the original cap crown, shoulder wrap and seat outline. The PETG solid stays intact.
- [seat.py](seat.py) checks the failed distal-only control, face coincidence, volumes, set inclusion, cutter replay, named colours and STEP readbacks. It integrates the removed material with span-aware Gauss–Kronrod quadrature. The original production quadrature is also recorded. Subtracting two rounded production volumes is inaccurate on trimmed lofts.
- [meshes.py](meshes.py) reads the 3MF component and build transforms, then inverts the registered source-to-bed matrix without refitting. It measures positive volume with Manifold and closest surface distance with FCL. It reopens the bed files in floating-point STL precision. [sections.py](sections.py) checks planar intersections through them. Neither stage generates extrusion paths.
- [access.py](access.py) uses the full-height cavity generated by the original PETG underside. All lower cutters are vertical prisms or continuous lower blockers over the nail footprint, so the cavity has no roof below Z 14. The nail is inside that upward envelope. The cap clears it. Additional lift stations use translated solids. During rigid lift by distance L, endpoint separations d and e give the lower bound (d + e − L) / 2. Close intervals are bisected until separated.
- [localfit.py](localfit.py) compares unaltered and corrected seat sections and independently checks the attachment zones. Vertical ray gaps differ from shortest 3D distances. No tape material is modeled.
- [motion.py](motion.py) registers the 44 waypoint lists, four pad contacts and separate Round OK endpoint. Actual FK and the solved wire bank place all neighbours for focused mesh snapshots. Separation of the corrected CAD from anything previously clear also follows directly from rigid set inclusion. This study has no authority to approve or override a motion.
- [preflight.py](preflight.py) compares samples of every original neutral wire STL to its solved centreline, records the exact stock context and checks margins again with a larger rigid mesh allowance. The installed guard, inventory and allowlist remain read-only. The mesh rounding study runs entirely in memory.
- [verify.py](verify.py) rechecks pins, tool replay and final trial evidence. The frozen delivery has its own checksum list. Generate a new list for any new run and hash the list separately.

All outputs describe rigid nominal geometry. A valid STL says nothing about printer compensation, dry seating, retention strength, part removal forces or powered use.
