"""Supplemental neutral appearance comparison assembly builder & verifier for FreeCAD.

Builds a macro-free, embedded-only native FreeCAD (.FCStd) document containing
ONE shared Slim mechanism core with togglable physical cover groups
(balanced/Seam, organic/Pearl, mechanical/Plate) and automatic isolation of
mutually exclusive replacement hardware (such as Plate's 4 shield screws).
"""

from .layers import (
    ALLOWED_PLATE_S8P_SCREWS,
    BARE_S8_SKU,
    PLATE_S8P_SKU,
    REQUIRED_MECHANISM_MODULES,
    REQUIRED_RELEASE_VARIANTS,
    SCHEMA,
    VARIANT_TITLES,
    build_layers,
    check_layers,
    load_variant_exports,
    partition_parts,
)

__all__ = [
    "ALLOWED_PLATE_S8P_SCREWS",
    "BARE_S8_SKU",
    "PLATE_S8P_SKU",
    "REQUIRED_MECHANISM_MODULES",
    "REQUIRED_RELEASE_VARIANTS",
    "SCHEMA",
    "VARIANT_TITLES",
    "build_layers",
    "check_layers",
    "load_variant_exports",
    "partition_parts",
]
