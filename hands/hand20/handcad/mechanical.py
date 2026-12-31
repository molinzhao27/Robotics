"""C Plate, the articulated white cover. See docs/gloves/mechanical.md."""
from __future__ import annotations

from .core import Part
from .mechanical_digits import build_digit
from .mechanical_palm import build_palm
from .skeleton import DIGITS

SECTIONS = ("palm", *DIGITS)


def build_section(name: str) -> list[Part]:
    """One independent piece of the cover, so callers may build in parallel."""
    return build_palm() if name == "palm" else build_digit(name)


def build() -> list[Part]:
    return [part for name in SECTIONS for part in build_section(name)]
