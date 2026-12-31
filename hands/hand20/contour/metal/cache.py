"""Content-hashed build & tessellation cache (portable: uses $METAL_CACHE or package-local .cache)."""
from __future__ import annotations
import hashlib, os, pickle
from pathlib import Path
import numpy as np
from .base import CONTOUR, HERE
from .metal import build, build_thumb_tip


def _cache_dir(cache_dir: Path | None = None) -> Path:
    if cache_dir is not None:
        return Path(cache_dir)
    if os.environ.get('METAL_CACHE'):
        return Path(os.environ['METAL_CACHE'])
    return HERE / '.cache'


def _key() -> str:
    files = (HERE / 'metal.py', HERE / 'base.py',
             CONTOUR / 'config' / 'profile.json',
             CONTOUR / 'config' / 'layout.json',
             CONTOUR / 'digit' / 'src' / 'digit.py')
    return hashlib.sha256(b''.join(p.read_bytes() for p in files)).hexdigest()[:16]


def tess(s, tol=.02, ang=.2):
    v, f = s.tessellate(tol, ang)
    return np.array([p.toTuple() for p in v], dtype=float), np.array(f, dtype=np.int32)


def load_digit(name: str, cache_dir: Path | None = None):
    """Return [Part] with .mesh = (v, f) attached; rebuilt automatically when sources or config change."""
    cdir = _cache_dir(cache_dir)
    cdir.mkdir(parents=True, exist_ok=True)
    p = cdir / f'{name}-{_key()}.pkl'
    if not p.exists():
        parts = build(name)
        for k in parts:
            k.mesh = tess(k.shape)
        p.write_bytes(pickle.dumps(parts))
    return pickle.loads(p.read_bytes())


def load_thumb_tip(cache_dir: Path | None = None):
    """Return [Part] for the V3 anatomical thumb distal tip with .mesh attached."""
    cdir = _cache_dir(cache_dir)
    cdir.mkdir(parents=True, exist_ok=True)
    p = cdir / f'thumb_tip-{_key()}.pkl'
    if not p.exists():
        parts = build_thumb_tip()
        for k in parts:
            k.mesh = tess(k.shape)
        p.write_bytes(pickle.dumps(parts))
    return pickle.loads(p.read_bytes())
