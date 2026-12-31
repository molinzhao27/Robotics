"""Neutral meshes of the assembly, built two modules at a time and cached.

Renders and the interference check share these, so both see the same geometry.
An entry is reused only while the sources it depends on are byte identical.
"""
from __future__ import annotations

import hashlib
import pickle
import sys
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
from pathlib import Path

LINEAR, ANGULAR = .02, .15      # mm, rad
SHARED = {"core", "skeleton", "mounts"}


def _sources(module, section):
    if module == "mechanical":
        own = {"mechanical_shell", "mechanical_palm" if section == "palm" else "mechanical_digits", "palm"} | SHARED
        return [p for p in sorted(Path("handcad").glob("*.py")) if p.stem in own]
    return [p for p in sorted(Path("handcad").glob("*.py")) if p.stem in SHARED | {"palm"} or p.stem.startswith(module)]


def _build(job):
    from OCP.OSD import OSD_ThreadPool
    OSD_ThreadPool.DefaultPool_s().Init(2)      # stay polite on a shared machine
    name, cache = job
    module, _, section = name.partition(":")
    key = hashlib.sha1(b"".join(p.read_bytes() for p in _sources(module, section))).hexdigest()[:16]
    file = cache / f"{module}-{section or 'all'}-{key}.pkl"
    if file.exists():
        return name, pickle.loads(file.read_bytes()), None
    try:
        items = []
        builder = import_module(f"handcad.{module}")
        for part in builder.build_section(section) if section else builder.build():
            v, f = part.shape.tessellate(LINEAR, ANGULAR)
            info = {"name": part.name, "color": part.color, "group": part.group, "link": part.link,
                    "process": part.process, "material": part.material, "keepout": bool(part.meta.get("keepout"))}
            items.append((info, [q.toTuple() for q in v], f))
    except Exception as exc:
        return name, [], f"{name}: {type(exc).__name__}: {exc}"
    file.write_bytes(pickle.dumps(items))
    return name, items, None


def load(cache, variant="mechanical", modules=None):
    """Return ([(info, vertices, faces)], errors) in the neutral pose."""
    sys.path.insert(0, str(Path.cwd()))
    from handcad.assembly import selection
    from handcad.mechanical import SECTIONS
    names = selection(variant, modules)
    jobs = [m for m in names if m != "mechanical"]
    jobs += [f"mechanical:{s}" for s in SECTIONS] if "mechanical" in names else []
    cache = Path(cache)
    cache.mkdir(parents=True, exist_ok=True)
    items, errors = [], []
    with ProcessPoolExecutor(2) as pool:
        for _, found, error in pool.map(_build, [(j, cache) for j in jobs]):
            items += found
            errors += [error] if error else []
    return items, errors
