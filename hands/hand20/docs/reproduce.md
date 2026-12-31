# Reproduce HAND20 from source

Run these commands from `hands/hand20` in a checkout. Use CPython 3.12 on Linux (x86-64) or Apple Silicon macOS. Canonical design sources and configuration are checked in; generated files under `dist/` and `output/` are ignored by git. Exact historical neutral exports, the review cache for pre-sliced print projects, and some simulation study archives are external local artifacts. See each kit’s prerequisites. A source-only hash audit does not establish that those artifacts are available.

## 1. Fast offline checks (standard library)

```sh
python3.12 -I -B tools/release/check_canonical_proofs.py
python3.12 -B -m unittest tools.release.test_check_canonical_proofs qualification.test_input_guards
python3.12 -B tools/release/smoke.py
python3.12 -B -m unittest delivery/test_delivery.py
```

* `python3.12 -B electronics/check.py` verifies the checked-in R120 L8 wire bank (`0ba8aacb2a20a409`) and source-hash parity. For `--pcb`, install `kiutils==1.4.8` in an isolated venv (or append its site-packages to `PYTHONPATH` with `PYTHONDONTWRITEBYTECODE=1`; `kiutils` is not in `requirements*.txt` or `tools/runtime/tracks/*.txt`).
* `tools/release/check_canonical_proofs.py` audits frozen R120 L8 bytes before project-code imports, including the unchanged Working/Plate/drive-loss/CMC evidence and reach cover delta. It is an identity check only, not a new CAD, collision, dynamics, or physical qualification run. On macOS, existing GNU `sha256sum -c SHA256SUMS` commands can use `shasum -a 256 -c SHA256SUMS`. The Python audit needs neither.
* `tools/release/smoke.py` checks checked-in evidence hygiene (and with `--exports`, a historical baseline all-variant export).

## 2. Isolated Python environments & optional tools

Do not merge all tracks into a single virtual environment; keep CAD/FCL, URDF, and FEA separate per [tools/runtime/README.md](../tools/runtime/README.md):

```sh
# 2a. Core CAD, viewer, drawings, and FCL motion-guard track (includes networkx==3.7)
python3.12 -m venv output/repro-env
. output/repro-env/bin/activate
python -m pip install \
  -r requirements.txt \
  -r viewer/requirements.txt \
  -r requirements-drawings.txt \
  -r tools/runtime/tracks/fcl.txt

# 2b. Optional URDF export & physics verify venv (Pinocchio, MuJoCo, vhacdx, check_urdf)
python3.12 -m venv output/urdf-env
output/urdf-env/bin/python -m pip install -r tools/runtime/tracks/urdf.txt
# For tools.urdf verify / check_urdf, prepend <urdf-env>/lib/python3.12/site-packages/cmeel.prefix/bin
# to PATH and .../cmeel.prefix/lib to LD_LIBRARY_PATH (for liburdfdom_model.so.6).

# 2c. Optional 3D static FEA venv (Linux x86-64; headless gmsh also requires system libGLU.so.1)
python3.12 -m venv output/fea-env
output/fea-env/bin/python -m pip install -r tools/runtime/tracks/fea-linux-x86_64.txt
# On Apple Silicon macOS (meshing only, without Intel MKL pypardiso), use tools/runtime/tracks/gmsh.txt.
```

* **Optional desktop / OS tools:** **Blender 5.3+** (bundled `bpy`, invoked via `blender -b --python ...` for `tools/rig` and studio renders), **FreeCAD 26.3+** headless Python (`tools/freecad`), **`poppler-utils` (`pdftoppm`)** for the PDF ruler check in `docs/size-check/check.py` (skipped if absent), and **Chromium/Chrome + Node.js 22+** for optional viewer browser smoke tests.
* **Knit donning unit test path:** Running `verification/knit_fit/donning/test_bare_donning.py` requires `PYTHONPATH=.:verification/knit_fit/donning`.

## 3. Unpowered passive kit (ready now)

Regenerate raw unpowered 23-part passive-hand STLs, STEPs, and fit gauge (CAD geometry only, no slicing):

```sh
python -m tools.passive_kit --out dist/passive_kit
```

See [tools/passive_kit/README.md](../tools/passive_kit/README.md).

## 4. R120 L8 main exports, working hand 416, viewer, and rig checks

With the canonical R120 L8 wire bank (`0ba8aacb2a20a409`) checked in:

```sh
# Bare 412 (mechanism) and Plate 443 (mechanical)
python -m slim.build --variant mechanism  --pose neutral --final --out dist/slim/mechanism
python -m slim.build --variant mechanical --pose neutral --final --out dist/slim/mechanical

# Primary 416 working hand (proved against exact 412 + 443 parent manifests; portable SHA-256 helper)
BARE_SHA=$(python -c "import hashlib; print(hashlib.sha256(open('dist/slim/mechanism/manifest.json','rb').read()).hexdigest())")
PLATE_SHA=$(python -c "import hashlib; print(hashlib.sha256(open('dist/slim/mechanical/manifest.json','rb').read()).hexdigest())")
python -m tools.working_hand build \
  --bare dist/slim/mechanism --bare-sha256 "$BARE_SHA" \
  --plate dist/slim/mechanical --plate-sha256 "$PLATE_SHA" \
  --pose neutral --out dist/slim/working
python -m tools.working_hand verify \
  --bare dist/slim/mechanism --bare-sha256 "$BARE_SHA" \
  --plate dist/slim/mechanical --plate-sha256 "$PLATE_SHA" \
  dist/slim/working
```

* **Rig & real-export verification (CPython, no Blender required):** Run all 10 `tools/rig/tests/` modules against the three real neutral exports (requires `networkx==3.7` from `requirements.txt` and `PYTHONPATH=.:tools/rig:tools/rig/tests`):

```sh
PYTHONPATH=.:tools/rig:tools/rig/tests \
HAND20_PROJECT=. \
HAND20_BARE_EXPORT=dist/slim/mechanism \
HAND20_WORKING_EXPORT=dist/slim/working \
HAND20_PLATE_EXPORT=dist/slim/mechanical \
  python -B -m pytest -q tools/rig/tests/
```

  * To also run `tools/rig/tests/test_rig_tools.py::test_motion_against_slim_profile`, pass `HAND20_RIG_MOTION=<working416_motion_plan.json>` (a freshly guarded R120 L8 working-hand motion plan).
  * To exercise the fail-closed non-Plate negative control in `tools/rig/tests/test_motion_guard_rig.py::test_optional_real_master58_and_motion81_audits`, pass `HAND20_EXPORT_MANIFEST=dist/slim/mechanism/manifest.json` (leave `HAND20_MOTION81_PLAN` unset unless testing an archived negative fixture).
* **Interactive viewer:** Build the 416 working-hand HTML viewer per [viewer/README.md](../viewer/README.md). To pack existing exports without CAD, install only `viewer/requirements.txt`. Optional browser smoke tests require Chromium/Chrome and Node.js 22+.
* **Drawings & assembly study:** Rebuild Slim drawings with `python -m drawings --profile slim --final --out dist/drawings --cache output/drawing-cache && python -m drawings.check dist/drawings` ([guide](../drawings/README.md)). Run CAD assembly access checks with `python -m verification.assembly --design slim --out output/assembly-slim` ([guide](../verification/assembly/README.md)).

### Replay the sealed motion program

Use the repository and section 2a environment. The first two commands need only the checked-in files. The last command also checks the three exact neutral exports. For Plate alone, omit both `--working` and `--bare`.

```sh
python -m tools.working_program validate --proof verification/working416
python -B tools/replay_motion/rebuild.py
python -B tools/replay_motion/rebuild.py --scene dist/slim/mechanical \
  --working dist/slim/working --bare dist/slim/mechanism
```

The repository-only guide at `tools/replay_motion/README.md` explains why direct assembly and the standalone Plate verifier refuse the later cover sources. Replay reconstructs the verified reach inputs in a temporary directory and checks both rebuilt JSON files byte for byte. It leaves the installed audits intact. To measure changed geometry, use a separate development copy for the `pin`, `run` and `write` steps in `slim.architecture.motion_audit` and `tools.working_hand.motion`.

## 5. Offline print library and delivery packaging

A fresh checkout holds source only and does not include pre-sliced `.3mf` print kits. After staging `dist/slim/`, `dist/working/`, `dist/print/` (verified against its `MANIFEST.json`), `dist/native/`, `dist/intake/`, and `dist/drawings/` listed in [delivery/README.md](../delivery/README.md):

```sh
python delivery/restore_print.py verify --from dist/print --hand .
python delivery/build.py
python delivery/check.py
python delivery/package.py create --root . --out output/hand20-r120l8.zip
python delivery/package.py verify --release output/hand20-r120l8.zip
```

## Optional producer tools and notices

* The [simulation study](../simulation/README.md) and [reach cross-check](../engineering/reach/README.md) add their own Python requirements. Studio renders and native KiCad review use their respective desktop tools. See [first-print.md](first-print.md) for macOS slicer restrictions.
* The viewer embeds the [three.js and OrbitControls MIT notice](../viewer/vendor/LICENSE-three.txt) and the [Instrument Sans OFL notice](../viewer/vendor/LICENSE-instrument-sans.txt). PyMuPDF is a local drawing-check dependency distributed under AGPL or a commercial license ([license terms](https://pymupdf.readthedocs.io/en/latest/about.html#license-and-copyright)).
