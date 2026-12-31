"""Compose rigid links and pose-specific world-space covers for HAND20."""

from __future__ import annotations

from dataclasses import dataclass
from importlib import import_module

from . import skeleton
from .core import SKINS, Part

MECHANISM = ("fingers", "thumb", "palm", "drives", "transmission", "electronics")
VARIANTS = ("mechanism", *SKINS)
MODULES = (*MECHANISM, *SKINS)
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


@dataclass(frozen=True)
class Component:
    """Builder geometry is either neutral world or already in the requested pose."""

    part: Part
    posed_world: bool

    def world_part(self, pose):
        if self.posed_world or pose == "neutral":
            return self.part
        return self.part.posed(pose)


def components(variant, pose, modules, *, cache=None, errors=None) -> list[Component]:
    """Resolve builders once. Cache only neutral mechanism parts across variants."""
    skeleton.pose(pose)
    parts = {}
    for module in selection(variant, modules):
        try:
            posed_world = False
            if module in MECHANISM and cache is not None and module in cache:
                items = cache[module]
            else:
                builder = import_module(f".{module}", __package__)
                posed_world = module == "organic" or (
                    module in SKINS and getattr(builder, "POSED_WORLD", False) is True
                )
                if posed_world and pose != "neutral":
                    supported = getattr(builder, "SUPPORTED_POSES", None)
                    if supported is not None and isinstance(pose, str) and pose not in supported:
                        raise ValueError(f"unsupported cover pose {pose!r}")
                    # A failed solve must never fall back to the undeformed skin.
                    items = list(builder.build(pose))
                else:
                    items = list(builder.build())
            if not items:
                raise ValueError("builder returned no parts")
            pending = {}
            for part in items:
                if not isinstance(part, Part) or part.group != GROUPS[module]:
                    raise ValueError(f"expected a {GROUPS[module]} Part, got {part!r}")
                if part.name in parts or part.name in pending:
                    raise ValueError(f"duplicate part {part.name!r}")
                pending[part.name] = Component(part, posed_world)
            parts.update(pending)
            if cache is not None and module in MECHANISM:
                cache[module] = items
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
