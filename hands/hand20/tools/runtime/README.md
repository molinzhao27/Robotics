# HAND20 Optional Runtime Bootstrap & Diagnostics (`tools/runtime`)

Portable, isolated environment setup and smoke verification for HAND20's optional tracks on **CPython 3.12** (Apple Silicon macOS `arm64` and Ubuntu `x86_64`).

Each track is kept separate so workers install only what they need, without mutating shared Python environments, Homebrew, or global system installs.

## Track Matrix

| Track | Manifest | Key Pins | Rationale | Platforms |
|---|---|---|---|---|
| `cad` | [`tracks/cad.txt`](tracks/cad.txt) | `cadquery==2.8.0`, `cadquery-ocp==7.9.3.1.1`, `numpy==2.5.5`, `scipy==1.18.1`, `scikit-image==0.26.0`, `networkx==3.7`, `trimesh==5.2.6`, `shapely==2.2.0`, `manifold3d==4.0.0`, `rtree==1.4.1` | B-rep CAD generation, STEP/STL/GLB export, clearance/assembly checks, and marching-cubes surface meshes (`docs/design/slim/shell.py`, `contour/glove/`, `verification/fingertips/`) | macOS `arm64`, Linux `x86_64` |
| `test` | [`tracks/test.txt`](tracks/test.txt) | `pytest==9.2.0`, `matplotlib==3.11.2`, `numpy==2.5.5` | Test runner and headless `Agg` diagnostic plots (`printing/`, `engineering/fea/report.py`) | macOS `arm64`, Linux `x86_64` |
| `mujoco` | [`tracks/mujoco.txt`](tracks/mujoco.txt) | `mujoco==4.2.0`, `numpy==2.5.5`, `scipy==1.18.1`, `trimesh==5.2.6`, `shapely==2.2.0`, `rtree==1.4.1`, `manifold3d==4.0.0` | Headless CPU dynamics (`simulation/`, `slim/simulation/`). Includes `shapely` and `rtree` because `slim/simulation/replay.py` calls `trimesh.slice_plane()` and `slim/simulation/tests` calls `trimesh.contains()` | macOS `arm64`, Linux `x86_64` |
| `fcl` | [`tracks/fcl.txt`](tracks/fcl.txt) | `python-fcl==0.7.0.11`, `numpy==2.5.5` | Exact BVH triangle-mesh collision audit (`slim/simulation/audit.py`). Prebuilt wheel verified with `numpy==2.5.5` on Apple Silicon and Linux `x86_64` | macOS `arm64`, Linux `x86_64` |
| `urdf` | [`tracks/urdf.txt`](tracks/urdf.txt) | `pin==4.1.0`, `vhacdx==0.1.1`, `yourdfpy==0.0.60`, `mujoco==4.2.0`, `trimesh==5.2.6`, `numpy==2.5.5` | `tools/urdf` convex-hull export (`vhacdx`) and independent Pinocchio + MuJoCo + `check_urdf` (`cmeel-urdfdom`) verification | macOS `arm64`, Linux `x86_64` |
| `gmsh` | [`tracks/gmsh.txt`](tracks/gmsh.txt) | `gmsh==5.0.0`, `numpy==2.5.5` | 3D tetrahedral B-rep meshing (`contour/strength/test_strength.py`, `engineering/fea` meshing) independent of Linux-only `pypardiso`/MKL | macOS `arm64`, Linux `x86_64` |
| `fea` | [`tracks/fea-linux-x86_64.txt`](tracks/fea-linux-x86_64.txt) | `gmsh==5.0.0`, `pypardiso>=0.4.6`, `matplotlib==3.11.2`, `numpy==2.5.5`, `scipy==1.18.1` (+ optional `ccx`) | 3D static FEA meshing and sparse Cholesky solves (`engineering/fea/fem.py`) | **Linux `x86_64` only** for full solves (see Packaging Notes) |
| `blender` | External binary | Blender `5.2.2 LTS` (macOS) / `5.3.1` (Linux) | Headless Cycles studio renders (`render/studio.py`), no add-ons | macOS (`Blender.app`), Linux (`/snap/bin/blender` or `blender`) |

## Quick Setup (Isolated Venv)

Run all commands from `hands/hand20`. Replace `<RUNTIME_DIR>` with a local cache or scratch directory outside the repo.

### 1. Standalone simulation + FCL + pytest venv (~255 MB, prebuilt wheels only)

```sh
python3.12 -B -m tools.runtime.bootstrap \
  --venv <RUNTIME_DIR>/sim-venv \
  --tracks mujoco,fcl,test
```

Verify with the built-in doctor (includes positive/negative FCL collision check and `numpy==2.5.5` compatibility):

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 MPLBACKEND=Agg \
  nice -n 15 <RUNTIME_DIR>/sim-venv/bin/python -B -m tools.runtime \
  --tracks test,mujoco,fcl --require test,mujoco,fcl
```

Run the Slim simulation test suite:

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 MPLBACKEND=Agg \
  nice -n 15 <RUNTIME_DIR>/sim-venv/bin/python -B -m pytest -q slim/simulation/tests
```

### 2. Lightweight `fcl` / `gmsh` / `scikit-image` overlays for an existing CAD venv (zero mutation)

If you already have a shared CAD venv (`<CAD_VENV>`) that has `cadquery`, `OCP`, `numpy==2.5.5`, `scipy==1.18.1`, `Pillow==13.0.0`, `mujoco`, `matplotlib`, and `pytest` but lacks `python-fcl`, `gmsh`, or `scikit-image` / `networkx` (needed by `verification/fingertips/test_fingertips.py`, `docs/design/slim/shell.py`, and `contour/glove/`), install only the missing wheel(s) into an isolated target directory and prepend it to `PYTHONPATH`:

```sh
uv pip install --python <CAD_VENV>/bin/python \
  --target <RUNTIME_DIR>/fcl-overlay \
  --no-deps --only-binary :all: python-fcl==0.7.0.11

uv pip install --python <CAD_VENV>/bin/python \
  --target <RUNTIME_DIR>/gmsh-overlay \
  --no-deps --only-binary :all: gmsh==5.0.0

uv pip install --python <CAD_VENV>/bin/python \
  --target <RUNTIME_DIR>/skimage-overlay \
  --no-deps --only-binary :all: \
  networkx==3.7 scikit-image==0.26.0 imageio==2.39.0 lazy-loader==0.6 tifffile==2026.12.12 packaging==26.4
```

Then run CAD + fingertip + simulation + FCL + Gmsh checks with bounded single-thread OCCT (if you use an `one_thread.py` wrapper):

```sh
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 MPLBACKEND=Agg \
PYTHONPATH="<RUNTIME_DIR>/skimage-overlay:<RUNTIME_DIR>/gmsh-overlay:<RUNTIME_DIR>/fcl-overlay:." \
  nice -n 15 <CAD_VENV>/bin/python -B <ONE_THREAD_WRAPPER> -m pytest -q verification/fingertips/test_fingertips.py slim/simulation/tests contour/strength/test_strength.py
```

### 3. Optional URDF verification venv (`pin`, `vhacdx`, `check_urdf`, `mujoco`)

```sh
python3.12 -B -m tools.runtime.bootstrap \
  --venv <RUNTIME_DIR>/urdf-venv \
  --tracks urdf,test
```

### 4. Optional FEA venv (Linux `x86_64` only)

```sh
python3.12 -B -m tools.runtime.bootstrap \
  --venv <RUNTIME_DIR>/fea-venv \
  --tracks cad,fea,test
```

### 5. Blender headless smoke check

Use the explicit Blender binary (`BLENDER_BIN` or `--blender`):

```sh
# macOS
/Applications/Blender.app/Contents/MacOS/Blender \
  --background --factory-startup --python-exit-code 1 \
  --python-expr "import bpy; print(bpy.app.version_string)"

# Linux
/snap/bin/blender \
  --background --factory-startup --python-exit-code 1 \
  --python-expr "import bpy; print(bpy.app.version_string)"
```

## Full Diagnostic Check

Inspect all tracks at once (human-readable table or `--json`):

```sh
python -B -m tools.runtime --tracks cad,test,mujoco,fcl,urdf,fea,blender
python -B -m tools.runtime --tracks cad,test,mujoco,fcl --require cad,test,mujoco,fcl --json
```

## Packaging Notes & Known Dead-Ends

- **`pypardiso` / Intel MKL on Apple Silicon (`arm64`):** `engineering/fea/fem.py` imports `pypardiso` directly for sparse Cholesky solves (`Factor`). `pypardiso` depends on Intel `mkl` and `mkl-service`, which publish wheels only for `manylinux_2_28_x86_64` and `win_amd64`. `gmsh==5.0.0` installs cleanly on macOS `arm64`, but full 3D FEA solves must run on Linux `x86_64`.
- **Standalone `slim/simulation` mesh helpers:** `slim/simulation/requirements.txt` omits `shapely` and `rtree` (which are normally inherited from the CAD venv). `tracks/mujoco.txt` pins `shapely==2.2.0` and `rtree==1.4.1` so standalone simulation venvs pass `slim/simulation/tests` without installing CadQuery/OCP.
- **`uv`-created venvs lack `pip`:** Environments created with `uv venv` do not bundle `pip` by default. Use `uv pip list` or `python -m tools.runtime` (stdlib `importlib.metadata`) to inspect installed packages.
- **CPU-only / thread caps:** Keep `OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 NUMEXPR_NUM_THREADS=1 MPLBACKEND=Agg` and `nice -n 15` on shared workstations; wrap OCCT/CadQuery invocations with an `OSD_ThreadPool` 1-thread cap before importing `cadquery`.
