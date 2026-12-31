"""Compose the Slim hand. Same functions as handcad.assembly, on Slim frames.

The baseline assembly is never patched. Slim has no transmission module, the
finger, palm and thumb builders own the metal roots and all drive screws.
"""

from __future__ import annotations

from importlib import import_module
import json

import numpy as np

from handcad.assembly import Component
from handcad.core import SKINS, place

from . import profile
from .architecture import stack
from .profile import Part

MECHANISM = ("fingers", "thumb", "palm", "drives", "electronics")
VARIANTS = ("mechanism", *SKINS)
MODULES = (*MECHANISM, *SKINS)
STATION_TOLERANCE = 0.05
# Cover part -> submodule whose replacements() lists the fasteners it needs.
FASTENERS = {"plate_shield": "mechanical_palm"}
# Closed fit-up rings that the openable wrist collar replaces.
COLLARED = {"balanced_cuff", "organic_cuff"}
GROUPS = {m: {"fingers": "finger", "drives": "drive"}.get(m, m) for m in MODULES}


def selection(variant="mechanism", modules=None):
    """Resolve a subset in canonical order. Only one cover fits at a time."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant!r}")
    allowed = MECHANISM if variant == "mechanism" else (*MECHANISM, variant)
    if modules is None:
        return allowed
    requested = (modules,) if isinstance(modules, str) else tuple(modules)
    if requested == ("all",):
        return allowed
    if not requested or len(set(requested)) != len(requested) or set(requested) - set(allowed):
        raise ValueError(f"select unique modules from {allowed}, or 'all' alone")
    return tuple(m for m in allowed if m in requested)


def _is_posed_world(module, builder):
    return module == "organic" or getattr(builder, "POSED_WORLD", False) is True


def _built(module, pose, builder=None):
    """Run one builder. Pose-aware modules return the requested pose directly."""
    builder = builder or import_module(f"{__package__}.{module}")
    posed_world = _is_posed_world(module, builder)
    if not posed_world or pose == "neutral":
        return list(builder.build()), posed_world
    supported = getattr(builder, "SUPPORTED_POSES", None)
    if supported is not None and isinstance(pose, str) and pose not in supported:
        raise ValueError(f"unsupported cover pose {pose!r}")
    # A failed solve must never fall back to the undeformed geometry.
    return list(builder.build(pose)), posed_world


def _swap_fasteners(parts, source):
    """Give one cover its own fasteners, under the same names and count.

    Works on this call's parts only, so the cached mechanism and every other
    variant keep the bare hardware.
    """
    for name, part in source.replacements().items():
        if name not in parts:
            continue  # that mechanism module was not selected
        old = parts[name].part
        if any(getattr(part, k) != getattr(old, k) for k in ("name", "link", "group", "process")):
            raise ValueError(f"{name}: replacement does not match the part it swaps")
        parts[name] = Component(part, False)


def _with_collar(parts):
    """Same names, links and count. The collar and its checks live in qualification."""
    from qualification.cuff_release.production import with_collar
    return with_collar(parts)


def components(variant, pose, modules, *, cache=None, errors=None) -> list[Component]:
    """Resolve builders once. Cache neutral rigid mechanism parts; rebuild pose-aware modules per pose."""
    q = profile.pose(pose)
    pose_key = json.dumps(q, sort_keys=True)
    parts = {}
    for module in selection(variant, modules):
        try:
            builder = import_module(f"{__package__}.{module}")
            posed_world = _is_posed_world(module, builder)
            cache_key = f"{module}@{pose_key}" if posed_world else module
            if module in MECHANISM and cache is not None and cache_key in cache:
                items = cache[cache_key]
            else:
                items, posed_world = _built(module, pose, builder)
                if COLLARED & {part.name for part in items}:
                    items = _with_collar(items)
            if not items:
                raise ValueError("builder returned no parts")
            pending = {}
            for part in items:
                # A baseline Part would pose with the wide hand's frames.
                if not isinstance(part, Part):
                    raise ValueError(f"expected slim.profile.Part, got {part!r}")
                if part.group != GROUPS[module]:
                    raise ValueError(f"{part.name}: expected group {GROUPS[module]}")
                if part.name in parts or part.name in pending:
                    raise ValueError(f"duplicate part {part.name!r}")
                pending[part.name] = Component(part, posed_world)
            parts.update(pending)
            if cache is not None and module in MECHANISM:
                cache[cache_key] = items
            for name in FASTENERS.keys() & pending.keys():
                _swap_fasteners(parts, import_module(f"{__package__}.{FASTENERS[name]}"))
        except Exception as exc:
            if errors is None:
                raise ValueError(f"{module}: {exc}") from exc
            errors.append(f"{module}: {type(exc).__name__}: {exc}")
    return [parts[name] for name in sorted(parts)]


def collect(variant="mechanism", modules=None, *, cache=None, errors=None) -> list[Part]:
    """Return neutral world parts. Only diagnostic callers supply an error list."""
    sources = components(variant, "neutral", modules, cache=cache, errors=errors)
    return [source.part for source in sources]


def build(variant="mechanism", pose="neutral", modules=None) -> list[Part]:
    """Return world parts at the requested pose, with each displacement applied once."""
    return [source.world_part(pose) for source in components(variant, pose, modules)]


def _hardware(modules):
    """Yield name, link and nominal local box of each required purchased part."""
    cfg, half_ear = profile.CONFIG["interface"], 8.0
    half, head = cfg["motor_length"] / 2, cfg["head_height"]
    radius = cfg["head_diameter"] / 2
    seat = stack.FRONT - stack.CBORE_DEPTH
    rotor_x = seat - cfg["rotor_screw_length"], seat + head
    ear_x = stack.SEAT_BACK - head, stack.SEAT_BACK + 4.0
    for joint in profile.joints():
        moving = "thumb" if joint.digit == "thumb" else "fingers"
        if "drives" in modules:
            # The bezel ends 0.10 behind the output face, so a reversed motor shows.
            box = (-half, half - 0.1), (0.0, 0.0), half_ear
            yield joint, f"drive_{joint.name}_stator", joint.parent, box
        if moving in modules:
            for i, yz in enumerate(stack.ROTOR_YZ, 1):
                yield joint, f"{joint.name}_rotor_screw_{i}", joint.child, (rotor_x, yz, radius)
        if ("palm" if joint.parent == "palm" else moving) in modules:
            for i, yz in enumerate(stack.EAR_YZ, 1):
                yield joint, f"{joint.name}_ear_screw_{i}", joint.parent, (ear_x, yz, radius)


def check(sources, modules) -> list[str]:
    """Confirm drives and their screws sit on the Slim frames, with none missing.

    Catches a baseline builder reused with wide-hand positions, a wrong link or
    a baseline-length rotor screw. It is not a fit, thread or clearance check.
    """
    parts = {s.part.name: s.part for s in sources}
    errors = []
    for joint, name, link, ((x0, x1), (y, z), radius) in _hardware(modules):
        part = parts.get(name)
        if part is None:
            errors.append(f"missing {name}")
            continue
        if part.link != link or part.process != "buy":
            errors.append(f"{name}: expected a purchased part on link {link}")
            continue
        local = place(part.shape, np.linalg.inv(profile.drive_frame(joint.name)))
        box = local.BoundingBox(0.01)
        want = [x0, x1, y - radius, y + radius, z - radius, z + radius]
        got = [box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax]
        off = max(abs(a - b) for a, b in zip(got, want))
        if off > STATION_TOLERANCE:
            errors.append(f"{name}: {off:.3f} mm off its Slim station or size")
    return errors
