"""Small helpers shared by build.py and check.py."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
MARKER = '<meta name="generator" content="hand20-delivery">'
INDEX, INVENTORY, SUMS = "index.html", "inventory.json", "SHA256SUMS"
CACHE_DIRS = {"__pycache__", ".pytest_cache"}


def load_config(path: Path | None = None) -> dict:
    return json.loads((path or HERE / "config.json").read_text(encoding="utf-8"))


def ignored(path: Path) -> bool:
    """Caches and Finder litter. They are never listed, hashed or linked."""
    name = path.name
    return (bool(CACHE_DIRS & set(path.parts)) or name == ".DS_Store"
            or name.startswith("._") or name.endswith(".pyc"))


def walk(folder: Path) -> list[Path]:
    """Every real file and every symlink below a folder, in a stable order."""
    found = []
    stack = [folder]
    while stack:
        here = stack.pop()
        if not here.is_dir():
            continue
        for child in here.iterdir():
            if ignored(child.relative_to(folder)):
                continue
            if child.is_dir() and not child.is_symlink():
                stack.append(child)
            else:
                found.append(child)
    return sorted(found, key=lambda p: p.relative_to(folder).as_posix())


def match(root: Path, patterns: list[str]) -> list[Path]:
    """Visible files matching any pattern, relative to the HAND20 folder."""
    found = set()
    for pattern in patterns:
        for path in root.glob(pattern):
            relative = path.relative_to(root)
            hidden = any(part.startswith(".") for part in relative.parts)
            if path.is_file() and not hidden and not ignored(relative):
                found.add(path)
    return sorted(found, key=lambda p: p.relative_to(root).as_posix())


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def record(path: Path, base: Path) -> dict:
    return {"path": path.relative_to(base).as_posix(), "bytes": path.stat().st_size,
            "sha256": sha256(path)}
