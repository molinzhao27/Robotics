"""Single-threaded OpenCascade narrow phase, in millimetres.

No meshes, fusions, geometry repairs or alterations to the purchased parts.
Inputs are neutral-world shapes. The second body moves relative to the first.
"""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from contextlib import closing, nullcontext
from functools import lru_cache
from hashlib import sha256
from io import BytesIO
from itertools import batched, product
import json
import math
import multiprocessing
from pathlib import Path
import sqlite3

import cadquery as cq
import numpy as np
import OCP
from OCP.Bnd import Bnd_Box
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.OSD import OSD_ThreadPool
from OCP.TopAbs import TopAbs_IN
from OCP.TopTools import TopTools_ListOfShape
from OCP.gp import gp_Pnt

from handcad.core import place


def limit_occt():
    pool = OSD_ThreadPool.DefaultPool_s(1)
    pool.SetNbDefaultThreadsToLaunch(1)


def bounds(shape):
    """Analytic extrema, enlarged by shape tolerances. Never use a stale mesh."""
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, box, False, True)
    xyz = np.asarray(box.Get()).reshape(2, 3)
    if not np.isfinite(xyz).all() or np.any(xyz[0] >= xyz[1]):
        raise ValueError("nonfinite or degenerate solid bounds")
    return xyz


def inspect_solid(shape):
    """Fail closed on invalid B-reps, open surfaces and inverted solids."""
    if shape.isNull() or not shape.isValid():
        raise ValueError("null or invalid B-rep")
    solids = shape.Solids()
    if not solids or any(not shell.Closed() for s in solids for shell in s.Shells()):
        raise ValueError("requires closed solids")
    if len(shape.Faces()) > sum(len(s.Faces()) for s in solids):
        raise ValueError("unbound faces in compound")
    volumes = [s.Volume() for s in solids]
    if not all(math.isfinite(v) and v > 0 for v in volumes):
        raise ValueError("nonpositive solid volume")
    return bounds(shape), sum(volumes)


def _common(a, b):
    """Common volume from closed solid components only, never area of contact."""
    args, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    args.Append(a.wrapped)
    tools.Append(b.wrapped)
    op = BRepAlgoAPI_Common()
    op.SetArguments(args)
    op.SetTools(tools)
    op.SetRunParallel(False)
    op.SetNonDestructive(True)
    op.SetToFillHistory(False)
    op.Build()
    if not op.IsDone() or op.Shape().IsNull():
        raise RuntimeError("OCCT common failed")
    result = cq.Shape.cast(op.Shape())
    solids = result.Solids()
    if not solids:
        return 0.0, None
    if not result.isValid():
        raise RuntimeError("invalid common solid")
    volume, moment = 0.0, np.zeros(3)
    for solid in solids:
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid.wrapped, props, 1e-7, True, False)
        v = props.Mass()
        if not math.isfinite(v) or v <= 0:
            raise RuntimeError(f"invalid common volume {v}")
        volume += v
        moment += v * np.asarray(props.CentreOfMass().Coord())
    centre = moment / volume
    if not np.isfinite(centre).all():
        raise RuntimeError("nonfinite common centroid")
    return volume, centre.tolist()


def _distance(a, b):
    distance = BRepExtrema_DistShapeShape()
    distance.SetMultiThread(False)
    distance.LoadS1(a.wrapped)
    distance.LoadS2(b.wrapped)
    distance.SetDeflection(1e-7)
    distance.Perform()
    if not distance.IsDone() or distance.NbSolution() < 1:
        raise RuntimeError("OCCT distance failed")
    if not math.isfinite(distance.Value()) or distance.Value() < 0:
        raise RuntimeError(f"invalid separation {distance.Value()}")
    return distance


def _interior_proof(a, b, distance):
    """Guard against an empty common on crossing periodic surfaces.

    OCCT 7.9 can return a valid *empty* common on the two DIP stators at
    +3/-3 deg spread. Probe either side of contact witnesses. A point strictly
    inside both solids and its distances to *all* boundary shells give an
    inscribed-ball lower bound. Absence of a probe hit is never a gap proof.
    """
    def containing(classifiers, point):
        for solid, classifier in classifiers:
            classifier.Perform(point, 1e-7)
            if classifier.State() == TopAbs_IN:
                return solid

    groups = [[(s, BRepClass3d_SolidClassifier(s.wrapped)) for s in shape.Solids()]
              for shape in (a, b)]
    count = distance.NbSolution()
    for i in dict.fromkeys((1, count // 2 + 1, count)):
        base = np.array(distance.PointOnShape1(i).Coord())
        for scale in (.03, .001):
            for direction in product((0, -1, 1), repeat=3):
                xyz = base + scale * np.asarray(direction)
                point = gp_Pnt(*xyz)
                sa = containing(groups[0], point)
                if sa is None:
                    continue
                sb = containing(groups[1], point)
                if sb is None:
                    continue
                vertex = cq.Vertex.makeVertex(*xyz)
                radius = min(_distance(vertex, shell).Value()
                             for solid in (sa, sb) for shell in solid.Shells()) - 1e-6
                if radius > 1e-6:
                    return dict(method="interior_proof", common_mm3=None, gap_mm=0.,
                                inside_mm=xyz.tolist(), radius_mm=radius,
                                common_lower_mm3=4. * math.pi * radius**3 / 3.)


def measure(a, b, possible_overlap=True):
    """A positive *box* lower bound proves zero common volume, never the gap.

    Always take a solid common on overlapping boxes, even for compounds and
    complete containment, where boundary-to-boundary distances can mislead.
    """
    volume, centre = _common(a, b) if possible_overlap else (0.0, None)
    if volume:
        return dict(method="common", common_mm3=volume, gap_mm=0.0,
                    centroid_mm=centre)
    distance = _distance(a, b)
    gap = distance.Value()
    if possible_overlap and gap <= 1e-7:
        proof = _interior_proof(a, b, distance)
        if proof:
            return proof
    if distance.InnerSolution():
        raise RuntimeError("OCCT containment contradicts empty common")
    pts = [list(point(1).Coord()) for point in (distance.PointOnShape1, distance.PointOnShape2)]
    if not np.isfinite(pts).all() or abs(math.dist(*pts) - gap) > 1e-5:
        raise RuntimeError("inconsistent distance witness")
    return dict(method="common+distance" if possible_overlap else "distance",
                common_mm3=0.0, gap_mm=gap, closest_mm=pts)


def _init(shapes):
    global _shapes
    limit_occt()
    _shape.cache_clear()
    _shapes = shapes


@lru_cache(maxsize=16)
def _shape(index):
    source = _shapes[index]
    return cq.Shape.importBin(str(source)) if isinstance(source, Path) else source


def _measure_job(task):
    i, j, relative, overlap = task
    try:
        b = _shape(j) if relative is None else place(_shape(j), relative)
        return measure(_shape(i), b, overlap)
    except Exception as exc:
        return {"error": f"{type(exc).__name__}: {exc}"}


def _fingerprint(shape):
    if isinstance(shape, Path):
        return sha256(shape.read_bytes()).digest()
    buf = BytesIO()
    shape.exportBin(buf)
    return sha256(buf.getbuffer()).digest()


def evaluate(shapes, tasks, jobs, cache_path=None):
    """Ordered results. Only the parent writes SQLite. Never cache OCCT errors.

    A spawn pool avoids forking live OCCT threads on Linux. A shape is sent
    once per worker, not per pair. Bounded batches also bound unconsumed work.
    """
    if cache_path:
        cache_path.parent.mkdir(parents=True, exist_ok=True)
    connection = closing(sqlite3.connect(cache_path, timeout=30)) if cache_path else nullcontext()
    pool = (ProcessPoolExecutor(jobs, mp_context=multiprocessing.get_context("spawn"),
                                initializer=_init, initargs=(shapes,)) if jobs > 1
            else nullcontext())
    with connection as db, pool as workers:
        if db:
            db.execute("CREATE TABLE IF NOT EXISTS measures (key BLOB PRIMARY KEY, data TEXT)")
            version = sha256(Path(__file__).read_bytes() +
                             f"{cq.__version__}/{OCP.__version__}".encode()).digest()
            geometry = [_fingerprint(shape) for shape in shapes]
        if workers is None:
            _init(shapes)
        for batch in batched(tasks, max(64, jobs * 32)):
            keys, cached, pending = [], {}, []
            for k, task in enumerate(batch):
                if db:
                    i, j, relative, overlap = task
                    matrix = b"" if relative is None else relative.astype("<f8").tobytes()
                    key = sha256(version + geometry[i] + geometry[j] + matrix +
                                 bytes([overlap])).digest()
                    keys.append(key)
                    row = db.execute("SELECT data FROM measures WHERE key=?", (key,)).fetchone()
                    if row:
                        cached[k] = json.loads(row[0])
                        continue
                pending.append(task)
            results = (workers.map(_measure_job, pending, chunksize=2)
                       if workers and pending else map(_measure_job, pending))
            writes = []
            for k in range(len(batch)):
                if k in cached:
                    yield cached[k], True
                else:
                    data = next(results)
                    if db and "error" not in data:
                        writes.append((keys[k], json.dumps(data, allow_nan=False)))
                    yield data, False
            if writes:
                with db:
                    db.executemany("INSERT OR REPLACE INTO measures VALUES (?, ?)", writes)
