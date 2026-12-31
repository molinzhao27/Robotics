# `hand20.printing.linux_review` — Repeatable Isolated Linux Kobra X Workflow

Portable, Linux-only helper package designed to sit alongside `hand20/printing/production/` without duplicating `kobra.py`, `produce.py`, `geometry.py`, or `toolpaths.py`, and without packaging any slicer binary, private config, or hardcoded machine path.

## Module Layout
- `confine.py`: portable first-party Linux Landlock (ABI >= 3) confinement helper with zero host-specific paths (used automatically by `runner.py` in standalone mode when `HAND20_NEXT_CONFINE` is unset).
- `preflight.py`: unnamed `.3mf` preflight (`plater_name` blank, zero `.gcode`, zero local path leaks) + pure-Python `inject_cylindrical_blockers()` for native `<part subtype="support_blocker">` cylinders (`PALM_WRIST_BLOCKERS`, `PALM_SYNC_SNUG_SETTINGS`).
- `runner.py`: Linux-only isolated reopen verifier (`run_reopen_check`) delegating either to an existing verified `next_linux.py` (`HAND20_NEXT_GUARD`) or directly to `systemd-run --user` + Landlock `confine.py` (`HAND20_NEXT_APP`, `HAND20_NEXT_RUNTIME`, `HAND20_NEXT_CONFINE`).
- `tests/test_linux_review.py`: offline unit tests (Linux-only guard, preflight rejections, 4-blocker injection, zero hardcoded paths).

## Safety & Isolation Invariants
- **Linux only** (`sys.platform == "linux"`). macOS AnycubicSlicerNext CLI crashes on named plates and is refused.
- **Preflight enforced before every launch:** blank `plater_name`, zero `.gcode` inside `.3mf`, zero `/home/`, `/mnt/`, `/tmp/`, `/Users/` paths.
- **Non-user ephemeral workspace:** `HOME`, `TMPDIR`, `XDG_RUNTIME_DIR`, and `--datadir` live inside a temporary directory deleted immediately after inspection. Zero user settings read or written; zero persistent G-code files.
- **Network & device isolation:** `RestrictAddressFamilies=AF_UNIX`, `NoNewPrivileges=yes`, Landlock read-only system/app/input mounts, no printer/device access, no CLI postprocessing, `LIBGL_ALWAYS_SOFTWARE=1`, `CUDA_VISIBLE_DEVICES=""`.
- **Resource caps & crash latch:** 2-core `CPUAffinity`, `CPUQuota=200%`, `Nice=15`, `MemoryMax=6G`, `LimitCORE=0`, `RuntimeMaxSec=240`, first-crash abort via latch file.

## Usage

### 1. Run portable unit tests (no slicer binary required)
```bash
python3 -m unittest discover -s hand20/printing/linux_review/tests -v
```

### 2. Reopen-verify a clean unnamed `.3mf` on Linux 2.0.0.7
**Option A — via existing verified `next_linux.py` guard (recommended on this host):**
```bash
HAND20_NEXT_GUARD=/path/to/print-linux/scripts/next_linux.py \
HAND20_NEXT_WORK=/path/to/scratch_tmp \
HAND20_NEXT_CPUS="2 3" \
taskset -c 2,3 nice -n 15 python3 -m printing.linux_review.runner \
  --project /path/to/unnamed_project.3mf --repeat 2
```

**Option B — standalone `systemd-run` + bundled `confine.py` (no host guard script needed):**
```bash
HAND20_NEXT_APP=/path/to/next-2.0.0.7 \
HAND20_NEXT_RUNTIME=/path/to/runtime/usr/lib/x86_64-linux-gnu \
HAND20_NEXT_WORK=/path/to/scratch_tmp \
HAND20_NEXT_CRASH_LATCH=/path/to/CRASH.json \
taskset -c 2,3 nice -n 15 python3 -m printing.linux_review.runner \
  --project /path/to/unnamed_project.3mf --repeat 2
```

## Portability Limitations
- Requires Linux kernel with **Landlock ABI >= 3** and user **systemd (`systemd-run --user`)** for network/cgroup/filesystem confinement.
- Requires an external unpacked **AnycubicSlicerNext 2.0.0.7** Linux binary (`sha256: 18562b63fa9da65d6b8f7dfb7292a2bb5e4fb93a7e704702b93298b957714df4`) and its runtime libs; not bundled here.
- `inject_cylindrical_blockers()` assumes single-plate Bambu/Anycubic 3MF layout (`3D/Objects/*.model` + `Metadata/model_settings.config`).
- `run_reopen_check()` verifies reopen determinism, mass, time, bed margins, and branch warnings; full geometric layer-by-layer auditing (`missing_edge`, `horizontal_bores`, `overhang`) still uses existing `hand20/printing/production/toolpaths.py` and `produce.py`.
