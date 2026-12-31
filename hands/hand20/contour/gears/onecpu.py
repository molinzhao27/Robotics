"""Optional single-thread cap for OpenCascade (OCCT) and manifold3d (oneTBB).

Safe to import on any platform; only activates when limit_one_thread() is called
or when CONTOUR_SINGLE_THREAD=1 is set in the environment.
"""
from __future__ import annotations
import ctypes
import os

_LIMIT_HANDLE = None


class _TbbControl(ctypes.Structure):  # tbb::detail::d1::global_control
    _fields_ = [("value", ctypes.c_size_t), ("reserved", ctypes.c_ssize_t), ("param", ctypes.c_int)]


def limit_one_thread(strict: bool = False) -> dict[str, bool]:
    """Constrain OCCT and manifold3d oneTBB pools to 1 thread for the current process."""
    global _LIMIT_HANDLE
    for var in (
        "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
        "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS", "TBB_NUM_THREADS",
    ):
        os.environ.setdefault(var, "1")

    status = {"occt": False, "manifold3d": False}

    try:
        from OCP.OSD import OSD_Parallel, OSD_ThreadPool

        OSD_Parallel.SetUseOcctThreads_s(True)
        pool = OSD_ThreadPool.DefaultPool_s(1)
        if pool.NbThreads() != 1:
            pool.Init(1)
        pool.SetNbDefaultThreadsToLaunch(1)
        status["occt"] = pool.NbThreads() == 1
    except Exception:
        if strict:
            raise

    try:
        import manifold3d

        tbb = ctypes.CDLL(manifold3d.__file__)
        if _LIMIT_HANDLE is None:
            ctrl = _TbbControl(1, 0, 0)  # 0 = max_allowed_parallelism; keep alive for process lifetime
            getattr(tbb, "_ZN3tbb6detail2r16createERNS0_2d114global_controlE")(ctypes.byref(ctrl))
            _LIMIT_HANDLE = ctrl
        active = getattr(tbb, "_ZN3tbb6detail2r127global_control_active_valueEi")
        active.restype = ctypes.c_size_t
        status["manifold3d"] = active(0) == 1
        if strict and not status["manifold3d"]:
            raise RuntimeError("manifold3d is not capped to 1 thread")
    except Exception:
        if strict:
            raise

    return status


if os.environ.get("CONTOUR_SINGLE_THREAD") == "1":
    limit_one_thread(strict=False)
