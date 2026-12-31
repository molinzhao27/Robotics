"""Write one Slim export directory through the shared handcad exporter."""

from __future__ import annotations

from dataclasses import replace

from handcad.export import SCHEMA, Batch, Project
from handcad.export import export as write

from . import assembly, profile
from .architecture import motion_sources

__all__ = ["SCHEMA", "SLIM", "Batch", "export"]

SLIM = Project(
    assembly=assembly,
    skeleton=profile,
    package="slim",
    title="hand20_slim",
    check=assembly.check,
    extra={
        "profile": "slim",
        "profile_schema": profile.CONFIG["schema"],
        "profile_status": profile.CONFIG["status"],
        "drive_interface": profile.CONFIG["interface"],
        "joint_limits_degrees": {j.name: list(j.limits) for j in profile.joints()},
        "not_checked": [
            "clearance or collisions in any pose",
            "strength, stiffness and motor bearing load",
            "fit to a measured J1506, lead, fastener or print",
            "wire bending and skin strain",
        ],
    },
)


# Taken when the builders load, so a file edited during a long build is noticed.
_LOADED = motion_sources.table()


def _with_sources():
    """The project, plus the hashes of the files a full Plate export was built from.

    The hashes are None if a file changed since this process started. The export itself is still
    valid, but `motion_audit pin` and `motion_guard` refuse it.
    """
    extra = dict(SLIM.extra)

    def check(parts, modules):                   # runs once, after every builder
        extra["sources_sha256"] = _LOADED if not motion_sources.changed(_LOADED) else None
        return assembly.check(parts, modules)

    return replace(SLIM, extra=extra, check=check)


def export(out, variant="mechanism", modules=None, pose="neutral", *, diagnostic=False, cache=None):
    """Export a pose the coupled finger spread rule allows. Never adjusts the pose."""
    asked, allowed = profile.pose(pose, check_limits=True), profile.feasible_spread(pose)
    moved = [k for k in asked if abs(asked[k] - allowed[k]) > 1e-6]
    if moved:
        raise ValueError(f"spread pose breaks the coupled convergence limit at {moved}")
    full = variant == "mechanical" and assembly.selection(variant, modules) == assembly.selection(variant)
    return write(
        out, variant, modules, pose, diagnostic=diagnostic, cache=cache,
        project=_with_sources() if full else SLIM,
    )
