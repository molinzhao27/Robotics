"""Unpowered positioning aid for thumb C1 twin-strip adhesive alignment (qualification/thumb_stencil)."""
from .jig import (
    C1_DIST_POCKET,
    C1_PROX_POCKET,
    P4A_TRIM_SIZE_MM,
    P4B_TRIM_SIZE_MM,
    PEG_CENTERS_XY,
    SCREW_CENTERS_XY,
    build_cradle,
    build_pin_bridge,
    export_package,
    tolerance_stackup_report,
    write_mask_svg,
)

__all__ = [
    "C1_DIST_POCKET",
    "C1_PROX_POCKET",
    "P4A_TRIM_SIZE_MM",
    "P4B_TRIM_SIZE_MM",
    "PEG_CENTERS_XY",
    "SCREW_CENTERS_XY",
    "build_cradle",
    "build_pin_bridge",
    "export_package",
    "tolerance_stackup_report",
    "write_mask_svg",
]
