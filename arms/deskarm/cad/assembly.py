from .base import base_parts
from .common import Design
from .extras import extras
from .hand import hand
from .hardware import hardware
from .links import links


def build():
    d = Design()
    base_parts(d)
    links(d)
    hand(d)
    hardware(d)
    from .claw import claw

    claw(d)
    extras(d)
    return d
