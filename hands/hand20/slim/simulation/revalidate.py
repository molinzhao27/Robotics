"""Single-command portable revalidation entrypoint for HAND20 Slim Plate & Bare hardware.

Primary grasp model: true strict Plate export (`slim.build --variant mechanical --final`).
Controls: true strict bare mechanism (`--variant mechanism --final`) and optional
nominal 2 mm fingertip stand-in (`standin --from-manifest`).

    python -m slim.simulation.revalidate --out .work/plate-reval --one-thread ../ops/cap/one_thread.py --jobs 2
    python -m slim.simulation.revalidate --out .work/plate-reval --full --jobs 2
"""
import argparse
from pathlib import Path
import subprocess
import sys


def _run(cmd, *, label):
    print(f"=== {label} ===", flush=True)
    print("+", " ".join(map(str, cmd)), flush=True)
    res = subprocess.run(cmd)
    if res.returncode != 0:
        raise SystemExit(f"{label} failed with exit code {res.returncode}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, required=True, help="Output directory for manifests and checks")
    parser.add_argument("--jobs", type=int, default=2, help="Parallel MuJoCo worker processes (keep <= 2 on shared hosts)")
    parser.add_argument("--one-thread", type=Path, default=None, help="Optional path to ops/cap/one_thread.py for OCCT export")
    parser.add_argument("--plate-manifest", type=Path, default=None, help="Pre-exported strict mechanical manifest.json")
    parser.add_argument("--bare-manifest", type=Path, default=None, help="Pre-exported strict mechanism manifest.json")
    parser.add_argument("--full", action="store_true", help="Run full sweeps instead of --quick nominal + controls")
    parser.add_argument("--with-2mm-control", action="store_true", help="Also run nominal 2 mm stand-in control")
    args = parser.parse_args()

    py = sys.executable
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    cad_prefix = [py, str(args.one_thread)] if args.one_thread else [py]

    _run([py, "-m", "pytest", "-q", "slim/simulation/tests"], label="1. Pytest FK, rig, hygiene & negative-control tests")

    # Primary: strict mechanical (Plate cups over tip44 + thumb_ip_pad/shell + nails + palm covers)
    if args.plate_manifest:
        plate_manifest = args.plate_manifest
    else:
        plate_dir = out / "strict-mechanical"
        _run([*cad_prefix, "-m", "slim.build", "--variant", "mechanical", "--final", "--out", str(plate_dir)],
             label="2. Strict Plate export (slim.build --variant mechanical --final)")
        plate_manifest = plate_dir / "manifest.json"

    plate_cmd = [
        py, "-m", "slim.simulation.check",
        "--manifest", str(plate_manifest),
        "--expect-variant", "mechanical",
        "--grasps", "slim/simulation/grasps_pads.json",
        "--surface", "slab",
        "--jobs", str(args.jobs),
        "--out", str(out / "check-plate"),
    ]
    if not args.full:
        plate_cmd.append("--quick")
    _run(plate_cmd, label="3. Primary Plate slab MuJoCo check")

    # Control 1: strict bare mechanism
    if args.bare_manifest:
        bare_manifest = args.bare_manifest
    else:
        bare_dir = out / "strict-mechanism"
        _run([*cad_prefix, "-m", "slim.build", "--variant", "mechanism", "--final", "--out", str(bare_dir)],
             label="4. Strict bare mechanism export (slim.build --variant mechanism --final)")
        bare_manifest = bare_dir / "manifest.json"

    bare_cmd = [
        py, "-m", "slim.simulation.check",
        "--manifest", str(bare_manifest),
        "--expect-variant", "mechanism",
        "--grasps", "slim/simulation/grasps_bare_retuned.json",
        "--surface", "slab",
        "--jobs", str(args.jobs),
        "--out", str(out / "check-bare"),
    ]
    if not args.full:
        bare_cmd.append("--quick")
    _run(bare_cmd, label="5. Bare mechanism slab MuJoCo control")

    # Control 2 (optional): nominal 2 mm fingertip stand-in overlaid on strict mechanism
    if args.with_2mm_control:
        pads_dir = out / "control-pads2mm"
        _run([*cad_prefix, "-m", "slim.simulation.standin", "--from-manifest", str(bare_manifest), "--out", str(pads_dir)],
             label="6. Export nominal 2 mm stand-in control from strict mechanism")
        pads_cmd = [
            py, "-m", "slim.simulation.check",
            "--manifest", str(pads_dir / "manifest.json"),
            "--grasps", "slim/simulation/grasps_pads.json",
            "--provisional", "--surface", "slab",
            "--jobs", str(args.jobs),
            "--out", str(out / "check-pads2mm"),
        ]
        if not args.full:
            pads_cmd.append("--quick")
        _run(pads_cmd, label="7. Nominal 2 mm stand-in slab MuJoCo control")

    print(f"Revalidation complete. Outputs in {out}", flush=True)


if __name__ == "__main__":
    main()
