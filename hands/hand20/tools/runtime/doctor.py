"""Smoke diagnostics for HAND20 optional runtime tracks.

Stdlib-only at import time so it can inspect any Python 3.12 interpreter.
Run from ``hands/hand20``::

    python -m tools.runtime --tracks cad,fcl,mujoco,test,urdf,fea,blender
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import importlib
import importlib.metadata as metadata
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
from typing import Any

ALL_TRACKS: tuple[str, ...] = ("cad", "test", "mujoco", "fcl", "urdf", "gmsh", "fea", "blender")

TRACK_META: dict[str, dict[str, str]] = {
    "cad": {
        "purpose": "CadQuery / OpenCASCADE B-rep CAD generation, export, and clearance checks",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12)",
    },
    "test": {
        "purpose": "pytest runner and headless Agg matplotlib plots",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12)",
    },
    "mujoco": {
        "purpose": "Headless CPU MuJoCo dynamics (simulation/, slim/simulation/)",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12)",
    },
    "fcl": {
        "purpose": "Exact BVH triangle-mesh collision audit (slim/simulation/audit.py)",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12, numpy==2.5.5)",
    },
    "urdf": {
        "purpose": "URDF export (vhacdx) and independent Pinocchio/MuJoCo/check_urdf verify",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12)",
    },
    "gmsh": {
        "purpose": "3D tetrahedral B-rep meshing (contour/strength, engineering/fea meshing)",
        "platforms": "macOS arm64, Linux x86_64 (CPython 3.12)",
    },
    "fea": {
        "purpose": "3D static FEA meshing (gmsh) and sparse Cholesky solves (pypardiso/MKL)",
        "platforms": "Linux x86_64 for full solves (pypardiso/MKL has no macOS arm64 wheel)",
    },
    "blender": {
        "purpose": "Headless Cycles product renders (render/studio.py)",
        "platforms": "macOS (Blender 5.2.2 LTS), Linux (Blender 5.3.1)",
    },
}


@dataclass
class TrackReport:
    track: str
    status: str  # "ok" | "missing" | "unsupported" | "error"
    versions: dict[str, str] = field(default_factory=dict)
    smoke: dict[str, Any] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)


def _dist_version(dist_name: str, mod_name: str | None = None) -> str | None:
    try:
        return metadata.version(dist_name)
    except metadata.PackageNotFoundError:
        pass
    if mod_name:
        try:
            mod = importlib.import_module(mod_name)
            return str(getattr(mod, "__version__", "installed"))
        except Exception:
            return None
    return None


def _check_cad() -> TrackReport:
    rep = TrackReport(track="cad", status="ok")
    for dist, mod in (
        ("cadquery", "cadquery"),
        ("cadquery-ocp", "OCP"),
        ("numpy", "numpy"),
        ("scipy", "scipy"),
        ("scikit-image", "skimage"),
        ("networkx", "networkx"),
        ("trimesh", "trimesh"),
        ("shapely", "shapely"),
        ("manifold3d", "manifold3d"),
        ("rtree", "rtree"),
    ):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    try:
        import cadquery as cq
        from OCP.OSD import OSD_ThreadPool
        from skimage.measure import marching_cubes

        box = cq.Workplane("XY").box(2.0, 2.0, 2.0)
        vol = float(box.val().Volume())
        pool = OSD_ThreadPool.DefaultPool_s()
        rep.smoke = {
            "box_volume_mm3": round(vol, 6),
            "occt_pool_threads": int(pool.NbThreads()),
            "marching_cubes": bool(callable(marching_cubes)),
        }
        if abs(vol - 8.0) > 1e-6:
            rep.status = "error"
            rep.notes.append(f"Expected box volume 8.0, got {vol}")
    except ModuleNotFoundError as exc:
        rep.status = "missing"
        rep.notes.append(f"Missing module: {exc.name}")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def _check_test() -> TrackReport:
    rep = TrackReport(track="test", status="ok")
    for dist, mod in (("pytest", "pytest"), ("matplotlib", "matplotlib"), ("numpy", "numpy")):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    try:
        import matplotlib

        matplotlib.use("Agg", force=True)
        import matplotlib.pyplot as plt
        import pytest

        fig = plt.figure(figsize=(1, 1))
        plt.close(fig)
        rep.smoke = {"pytest": pytest.__version__, "mpl_backend": matplotlib.get_backend()}
    except ModuleNotFoundError as exc:
        rep.status = "missing"
        rep.notes.append(f"Missing module: {exc.name}")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def _check_mujoco() -> TrackReport:
    rep = TrackReport(track="mujoco", status="ok")
    for dist, mod in (
        ("mujoco", "mujoco"),
        ("numpy", "numpy"),
        ("scipy", "scipy"),
        ("trimesh", "trimesh"),
        ("shapely", "shapely"),
        ("rtree", "rtree"),
        ("manifold3d", "manifold3d"),
    ):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    missing_helpers = [k for k in ("trimesh", "shapely", "rtree", "manifold3d") if k not in rep.versions]
    try:
        import mujoco as mj
        import numpy as np

        xml = (
            "<mujoco><worldbody>"
            "<body name='b' pos='0 0 0.1'><freejoint/>"
            "<geom type='sphere' size='0.01' mass='0.01'/>"
            "</body></worldbody></mujoco>"
        )
        model = mj.MjModel.from_xml_string(xml)
        data = mj.MjData(model)
        mj.mj_step(model, data)
        rep.smoke = {
            "mujoco": mj.__version__,
            "nq": int(model.nq),
            "qpos_finite": bool(np.all(np.isfinite(data.qpos))),
        }
        if not rep.smoke["qpos_finite"]:
            rep.status = "error"
            rep.notes.append("Non-finite qpos after single MuJoCo step")
        if missing_helpers:
            rep.notes.append(
                "Missing slim/simulation mesh helpers: " + ", ".join(missing_helpers)
            )
    except ModuleNotFoundError as exc:
        rep.status = "missing"
        rep.notes.append(f"Missing module: {exc.name}")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def _check_fcl() -> TrackReport:
    rep = TrackReport(track="fcl", status="ok")
    for dist, mod in (("python-fcl", "fcl"), ("numpy", "numpy")):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    try:
        import fcl
        import numpy as np

        # Unit box centered at origin: [-5, 5]^3
        verts = np.array(
            [
                [-5.0, -5.0, -5.0],
                [5.0, -5.0, -5.0],
                [5.0, 5.0, -5.0],
                [-5.0, 5.0, -5.0],
                [-5.0, -5.0, 5.0],
                [5.0, -5.0, 5.0],
                [5.0, 5.0, 5.0],
                [-5.0, 5.0, 5.0],
            ],
            dtype=np.float64,
        )
        faces = np.array(
            [
                [0, 1, 2], [0, 2, 3],
                [4, 6, 5], [4, 7, 6],
                [0, 4, 5], [0, 5, 1],
                [2, 6, 7], [2, 7, 3],
                [0, 3, 7], [0, 7, 4],
                [1, 5, 6], [1, 6, 2],
            ],
            dtype=np.int64,
        )
        bvh = fcl.BVHModel()
        bvh.beginModel(len(verts), len(faces))
        bvh.addSubModel(verts, faces)
        bvh.endModel()
        box_obj = fcl.CollisionObject(bvh, fcl.Transform())

        req = fcl.CollisionRequest(num_max_contacts=8, enable_contact=True)
        hit_obj = fcl.CollisionObject(
            fcl.Sphere(2.0), fcl.Transform(np.array([4.0, 0.0, 0.0], dtype=np.float64))
        )
        hit_res = fcl.CollisionResult()
        n_hit = int(fcl.collide(box_obj, hit_obj, req, hit_res))

        miss_obj = fcl.CollisionObject(
            fcl.Sphere(2.0), fcl.Transform(np.array([20.0, 0.0, 0.0], dtype=np.float64))
        )
        miss_res = fcl.CollisionResult()
        n_miss = int(fcl.collide(box_obj, miss_obj, req, miss_res))

        rep.versions.setdefault("python-fcl", str(getattr(fcl, "__version__", "installed")))
        rep.smoke = {
            "positive_hit": bool(hit_res.is_collision),
            "positive_contacts": n_hit,
            "negative_hit": bool(miss_res.is_collision),
            "negative_contacts": n_miss,
            "numpy": np.__version__,
        }
        if not (hit_res.is_collision and n_hit > 0 and not miss_res.is_collision and n_miss == 0):
            rep.status = "error"
            rep.notes.append("FCL positive/negative collision assertion failed")
    except ModuleNotFoundError as exc:
        rep.status = "missing"
        rep.notes.append(f"Missing module: {exc.name}")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def _check_urdf() -> TrackReport:
    rep = TrackReport(track="urdf", status="ok")
    for dist, mod in (
        ("pin", "pinocchio"),
        ("vhacdx", "vhacdx"),
        ("yourdfpy", "yourdfpy"),
        ("mujoco", "mujoco"),
        ("trimesh", "trimesh"),
        ("numpy", "numpy"),
    ):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    cand = Path(sys.executable).parent / "check_urdf"
    check_urdf_bin = str(cand) if cand.is_file() else shutil.which("check_urdf")
    rep.smoke["check_urdf"] = check_urdf_bin or "not-found"
    missing: list[str] = []
    for mod in ("pinocchio", "vhacdx", "mujoco"):
        try:
            importlib.import_module(mod)
        except ModuleNotFoundError:
            missing.append(mod)
    if missing:
        rep.status = "missing"
        rep.notes.append("Missing modules: " + ", ".join(missing))
    else:
        import pinocchio as pin

        rep.smoke["pinocchio"] = str(getattr(pin, "__version__", "ok"))
    return rep


def _check_gmsh() -> TrackReport:
    rep = TrackReport(track="gmsh", status="ok")
    for dist, mod in (("gmsh", "gmsh"), ("numpy", "numpy")):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    try:
        import gmsh

        gmsh.initialize(interruptible=False)
        try:
            gmsh.option.setNumber("General.Terminal", 0)
            gmsh.option.setNumber("General.NumThreads", 1)
            gmsh.model.add("hand20_runtime_smoke")
            gmsh.model.occ.addBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0)
            gmsh.model.occ.synchronize()
            gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 1.5)
            gmsh.model.mesh.generate(3)
            node_tags, _, _ = gmsh.model.mesh.getNodes()
            n_nodes = int(len(node_tags))
        finally:
            gmsh.finalize()
        rep.smoke = {"mesh_nodes": n_nodes}
        if n_nodes <= 0:
            rep.status = "error"
            rep.notes.append("Gmsh generated 0 mesh nodes")
    except ModuleNotFoundError as exc:
        rep.status = "missing"
        rep.notes.append(f"Missing module: {exc.name}")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def _check_fea() -> TrackReport:
    rep = TrackReport(track="fea", status="ok")
    for dist, mod in (
        ("gmsh", "gmsh"),
        ("pypardiso", "pypardiso"),
        ("matplotlib", "matplotlib"),
        ("scipy", "scipy"),
        ("numpy", "numpy"),
    ):
        ver = _dist_version(dist, mod)
        if ver:
            rep.versions[dist] = ver
    ccx = shutil.which("ccx")
    rep.smoke["ccx"] = ccx or "not-found"
    is_macos_arm64 = sys.platform == "darwin" and platform.machine().lower() in ("arm64", "aarch64")
    missing = [m for m in ("gmsh", "pypardiso") if m not in rep.versions]
    if missing:
        if is_macos_arm64 and "pypardiso" in missing:
            rep.status = "unsupported"
            rep.notes.append(
                "pypardiso requires Intel MKL wheels (x86_64 Linux/Windows only); "
                "run full 3D FEA solves on Linux x86_64."
            )
        else:
            rep.status = "missing"
            rep.notes.append("Missing modules: " + ", ".join(missing))
    return rep


def _find_blender(explicit: str | None = None) -> str | None:
    if explicit:
        return explicit if Path(explicit).is_file() else shutil.which(explicit)
    env_bin = os.environ.get("BLENDER_BIN")
    if env_bin:
        return env_bin if Path(env_bin).is_file() else shutil.which(env_bin)
    for cand in (
        shutil.which("blender"),
        "/Applications/Blender.app/Contents/MacOS/Blender",
        "/snap/bin/blender",
    ):
        if cand and Path(cand).is_file():
            return cand
    return None


def _check_blender(explicit_bin: str | None = None, timeout: int = 20) -> TrackReport:
    rep = TrackReport(track="blender", status="ok")
    exe = _find_blender(explicit_bin)
    if not exe:
        rep.status = "missing"
        rep.notes.append("Blender binary not found on PATH or standard install locations")
        return rep
    rep.smoke["binary"] = exe
    try:
        proc = subprocess.run(
            [
                exe,
                "--background",
                "--factory-startup",
                "--python-exit-code",
                "1",
                "--python-expr",
                "import bpy; print('HAND20_BPY=' + bpy.app.version_string)",
            ],
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        ver_line = next(
            (line.split("HAND20_BPY=", 1)[1].strip() for line in proc.stdout.splitlines() if "HAND20_BPY=" in line),
            None,
        )
        if proc.returncode != 0 or not ver_line:
            rep.status = "error"
            rep.notes.append(f"Blender exited {proc.returncode}")
        else:
            rep.versions["blender"] = ver_line
            rep.smoke["headless_bpy"] = True
    except subprocess.TimeoutExpired:
        rep.status = "error"
        rep.notes.append(f"Blender smoke timed out after {timeout}s")
    except Exception as exc:
        rep.status = "error"
        rep.notes.append(f"{type(exc).__name__}: {exc}")
    return rep


def check_tracks(
    tracks: tuple[str, ...] = ALL_TRACKS,
    *,
    blender_bin: str | None = None,
) -> dict[str, Any]:
    checks = {
        "cad": _check_cad,
        "test": _check_test,
        "mujoco": _check_mujoco,
        "fcl": _check_fcl,
        "urdf": _check_urdf,
        "gmsh": _check_gmsh,
        "fea": _check_fea,
        "blender": lambda: _check_blender(explicit_bin=blender_bin),
    }
    results = {}
    for name in tracks:
        if name not in checks:
            raise ValueError(f"Unknown track {name!r}; expected one of {', '.join(ALL_TRACKS)}")
        results[name] = asdict(checks[name]())
    return {
        "python": platform.python_version(),
        "platform": f"{sys.platform}-{platform.machine()}",
        "tracks": results,
    }


def _format_table(report: dict[str, Any]) -> str:
    lines = [
        f"HAND20 runtime doctor | Python {report['python']} | {report['platform']}",
        "",
        f"{'Track':<10} {'Status':<12} {'Key Versions / Smoke'}",
        f"{'-'*10} {'-'*12} {'-'*56}",
    ]
    for name, row in report["tracks"].items():
        vers = ", ".join(f"{k}={v}" for k, v in row["versions"].items())
        detail = vers or "(none)"
        if row["notes"]:
            detail = f"{detail} | {'; '.join(row['notes'])}" if vers else "; ".join(row["notes"])
        lines.append(f"{name:<10} {row['status']:<12} {detail}")
    return "\n".join(lines)


def run_doctor(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m tools.runtime",
        description="Verify HAND20 optional runtime tracks and run lightweight smoke checks.",
    )
    parser.add_argument(
        "--tracks",
        default=",".join(ALL_TRACKS),
        help=f"Comma-separated subset of tracks ({','.join(ALL_TRACKS)}).",
    )
    parser.add_argument(
        "--require",
        default="",
        help="Comma-separated tracks that must report status 'ok' (exits 1 otherwise).",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Exit 1 if any checked track is not 'ok'.",
    )
    parser.add_argument(
        "--blender",
        default=None,
        help="Explicit Blender executable path for the blender track.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit machine-readable JSON.",
    )
    args = parser.parse_args(argv)
    tracks = tuple(t.strip() for t in args.tracks.split(",") if t.strip())
    required = {t.strip() for t in args.require.split(",") if t.strip()}
    report = check_tracks(tracks, blender_bin=args.blender)

    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print(_format_table(report))

    if args.strict:
        failed = [k for k, v in report["tracks"].items() if v["status"] != "ok"]
        return 1 if failed else 0
    if required:
        failed = [k for k in required if report["tracks"].get(k, {}).get("status") != "ok"]
        return 1 if failed else 0
    return 0


if __name__ == "__main__":
    raise SystemExit(run_doctor())
