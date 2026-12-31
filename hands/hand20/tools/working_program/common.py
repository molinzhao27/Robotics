"""Small strict JSON and byte identity helpers. No CAD runtime is needed here."""
from pathlib import Path
from hashlib import sha256
import json
import math

HERE = Path(__file__).resolve().parent
TITLE = "HAND20_R120_L8"
STEP = "0febdece51c3c6b12e24ea10410f43aae3e6113ed990a2c5782cf61840da1f55"
MAIN = {
    "slim/architecture/profile.json": "4dd41061916bfba55f35142b2d93909bc1cc63aefa193535b7ca29fde3f087f5",
    "slim/profile.py": "85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1",
    "slim/thumb.py": "c62b3e0c058dc9abf371126fabf0ef564e41d4e6a8c562e538b28abfc81c8817",
}
STUDY = "proof/r120l8"
GUARD = "0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9"


def require(value, message):
    if not value:
        raise ValueError(message)


def digest(path):
    with Path(path).open("rb") as stream:
        result = sha256()
        for chunk in iter(lambda: stream.read(1048576), b""):
            result.update(chunk)
    return result.hexdigest()


def _object(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), "duplicate JSON key")
    return obj


def _float(s):
    v = float(s)
    require(math.isfinite(v), "only finite values allowed")
    return v


def read(path):
    return json.loads(Path(path).read_text(), object_pairs_hook=_object, parse_constant=_float, parse_float=_float)


def encoded(data):
    return json.dumps(data, separators=(",", ":"), sort_keys=True, allow_nan=False).encode()


def fingerprint(data):
    return sha256(encoded(data)).hexdigest()


def write(path, obj, *, indent=2):
    path = Path(path)
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=indent, allow_nan=False) + "\n")
    tmp.replace(path)


def verify(root, table):
    for name, want in table.items():
        require(digest(Path(root) / name) == want, "wrong or stale input " + name)


def inputs():
    path = HERE / "inputs.json"
    require(digest(path) == "072226059d8c7ea133109f5901969a05728b0ac93dfab03c95e7d240bf46678b", "stale input pins")
    return read(path)


def route(poses):
    """Visual distance allocation in degrees. Every leg remains a line in joint space."""
    lengths = [max(abs(b[k]-a[k]) for k in a) for a, b in zip(poses, poses[1:])]
    require(lengths and min(lengths) > 0., "duplicate route knots")
    den = sum(lengths)
    return dict(waypoints_deg=poses, progress=[sum(lengths[:k])/den for k in range(len(poses))])
