"""HAND20 Contour custom m0.5/z20 90-degree straight miter drive package.

Import API for PC assembly (relative, no hardcoded paths):
    from gears import JOINTS, Part, drive, gear_spec, motor, cassette, pinion_sweep
    # or with gears/ on sys.path:
    import miter
    parts = miter.drive("index_mcp")                # native digit frame (+X gear, -X wire)
    parts = miter.drive("index_mcp", mirror=True)   # X-mirrored for side=-1 digits
"""
from .miter import (
    JOINTS,
    JN,
    M,
    Z,
    ALPHA,
    Part,
    cassette,
    drive,
    gear_spec,
    motor,
    pinion_angle,
    pinion_sweep,
    tooth_numbers,
)

__all__ = [
    "JOINTS",
    "JN",
    "M",
    "Z",
    "ALPHA",
    "Part",
    "cassette",
    "drive",
    "gear_spec",
    "motor",
    "pinion_angle",
    "pinion_sweep",
    "tooth_numbers",
]
