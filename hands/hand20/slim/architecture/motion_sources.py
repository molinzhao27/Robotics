"""Which project files decide the solids, poses and wires of a Plate export, and their hashes.

`slim.export` writes `table()` into every full Plate manifest, `motion_audit pin` keeps it with the
audited parts, and `motion_guard` compares it with the files on disk. One changed, added or removed
file makes the stored audit stale. That is meant: nothing here judges whether an edit matters.

The list is found by following imports from ROOTS, without importing anything, so it is the same on
every machine and needs no CAD. Data files cannot be found that way and are named in DATA.
`motion_audit pin` refuses when a build reads a project file this list does not hold.

The guard, its stored results and `slim.reach` are not in the list. An audit can therefore be
written without making itself stale. Waypoints are compared one move at a time.
"""
from __future__ import annotations

import ast
from functools import lru_cache
from hashlib import sha256
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]

# What `slim.build --variant mechanical` starts from. slim.assembly loads the builders by name.
ROOTS = ('slim.build', 'slim.export', 'slim.assembly', 'slim.fingers', 'slim.thumb', 'slim.palm', 'slim.drives',
         'slim.electronics', 'slim.mechanical', 'slim.mechanical_palm')
# Pearl and Seam wrist collar. slim.assembly loads it for those covers only, never for Plate.
OTHER_COVERS = 'qualification',
DATA = ('slim/architecture/profile.json', 'slim/wiring/shapes.npz', 'config/skeleton.json')
PINS, KERNEL = 'requirements.txt', ('cadquery', 'cadquery-ocp', 'numpy', 'trimesh')


@lru_cache(maxsize=256)
def _imports(text: str, package: tuple[str, ...]) -> frozenset[str]:
    """Every module a file names in an import, inside functions too."""
    out = set()
    try:
        tree = ast.parse(text)
    except SyntaxError:                          # half-edited. Its hash differs from any audited one
        return frozenset()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            out |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            base = package[:len(package) - node.level + 1] if node.level else ()
            name = '.'.join((*base, *([node.module] if node.module else [])))
            out |= {name, *(f'{name}.{a.name}' for a in node.names)}
    return frozenset(out)


def files(root: Path = PROJECT) -> list[str]:
    """Project paths, sorted, with forward slashes."""
    found, todo, seen = set(DATA), list(ROOTS), set()
    while todo:
        name = todo.pop()
        if name in seen or name.split('.')[0] in OTHER_COVERS:
            continue
        seen.add(name)
        if '.' in name:
            todo.append(name.rpartition('.')[0])
        stem = root / Path(*name.split('.'))
        for path in (stem.with_suffix('.py'), stem / '__init__.py'):
            if path.is_file():
                package = path.relative_to(root).parent.parts
                found.add(path.relative_to(root).as_posix())
                todo += _imports(path.read_text(encoding='utf-8'), package)
    return sorted(found)


def file_sha(path: Path) -> str:
    if not path.is_file():
        return 'missing'
    raw = path.read_bytes()
    if path.suffix != '.npz':
        raw = raw.replace(b'\r\n', b'\n')        # the same on a checkout with Windows line ends
    return sha256(raw).hexdigest()


def table(root: Path = PROJECT) -> dict[str, str]:
    """path -> SHA-256 of the files on disk now, and of the pinned CAD package versions."""
    pins = root / PINS
    lines = pins.read_text(encoding='utf-8').splitlines() if pins.is_file() else []
    kernel = sorted(s.replace(' ', '') for s in lines if s.split('=')[0].strip() in KERNEL)
    return {**{name: file_sha(root / name) for name in files(root)},
            f'{PINS}#cad': sha256('\n'.join(kernel).encode()).hexdigest()}


def changed(recorded: dict[str, str], root: Path = PROJECT) -> list[str]:
    """Files that differ from the recorded table, or are in only one of the two."""
    now = table(root)
    return sorted(k for k in {*now, *recorded} if now.get(k) != recorded.get(k))
