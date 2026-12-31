"""HAND20 Slim Plate cover: slender matte-white articulated shells and natural nails.

See slim/docs/mechanical.md for printable wall dimensions, retention/donning,
exposed pivot access, inter-finger clearance, and print process.
"""
from __future__ import annotations

from slim.profile import DIGITS, Part

from .mechanical_digits import build_digit
from .mechanical_palm import build_palm

SECTIONS = ("palm", *DIGITS)


def build_section(name: str) -> list[Part]:
    """One independent piece of the Slim Plate cover."""
    return build_palm() if name == "palm" else build_digit(name)


def build() -> list[Part]:
    return [part for name in SECTIONS for part in build_section(name)]
