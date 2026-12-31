"""Adapter connecting hand20.contour.metal (v3) to HAND20 contourcad (frames, scene, export_hand).

Maps native link frames (wire on -X, carrier origin at MCP) into Contour world/link frames:
  - carrier  -> {digit}_spread (origin shifted to spread pivot)
  - proximal -> {digit}_mcp
  - middle   -> {digit}_pip
  - distal   -> {digit}_dip
  - thumb_ip -> thumb_ip (anatomical V3 thumb distal tip, zero change to s0.2 thumb_ip_blade)
  - X mirrored for side == -1 (index, middle, ring) via contourcad.frames.embed(digit).
"""
from __future__ import annotations
import numpy as np
from contourcad import frames as F
from .base import FINGERS
from .cache import load_digit, load_thumb_tip

LINK_MAP = lambda d: dict(carrier=f'{d}_spread', proximal=f'{d}_mcp', middle=f'{d}_pip', distal=f'{d}_dip')

COLORS = {
    '7075-T6': '#C9CBCA',
    '17-4PH H900': '#8D959C',
    'PA12-MJF': '#2D3136',
    'PA12': '#2D3136',
    'bronze-PTFE': '#B8844A',
    'steel': '#A8ADB2',
    'hardened steel': '#7C8288',
    'purchased': '#3A3F43',
    'wire': '#B5483A',
    'space': '#D97B38',
}


def part_color(p) -> str:
    if p.material in COLORS:
        return COLORS[p.material]
    if p.material.startswith('A2-70') or p.material.startswith('steel'):
        return '#5A6066'
    return '#9A9DA0'


def digit_meshes(digit_name: str, include_owners=('metal', 'purchased', 'gears', 'cable'), exclude_spaces=True, cache_dir=None):
    """Yield (name, contour_link, color, vertices_mm, faces) in Contour link frames."""
    E = F.embed(digit_name)
    mirror = E[0, 0] < 0
    P = F.CONFIG['spread_pivot_local']
    shift = np.array([E[0, 0] * P['x'], P['y'], 0.0])
    lmap = LINK_MAP(digit_name)
    for p in load_digit(digit_name, cache_dir=cache_dir):
        if include_owners is not None and p.owner not in include_owners:
            continue
        if exclude_spaces and p.material == 'space':
            continue
        v, f = p.mesh
        v = v.astype(float).copy()
        f = f.copy()
        if mirror:
            v[:, 0] *= -1.0
            f = f[:, ::-1]
        link = lmap[p.link]
        if link.endswith('_spread'):
            v = v - shift
        yield f'{digit_name}_{p.name}', link, part_color(p), v, f


def thumb_tip_meshes(cache_dir=None):
    """Yield (name, 'thumb_ip', color, vertices_mm, faces) in Contour thumb_ip link frame."""
    for p in load_thumb_tip(cache_dir=cache_dir):
        v, f = p.mesh
        yield p.name, p.link, part_color(p), v.astype(float).copy(), f.copy()


def hand_bodies(include_owners=('metal', 'purchased'), exclude_spaces=True, include_thumb_tip=True, cache_dir=None):
    """Yield (name, contour_link, vertices_mm, faces) for all 4 fingers (+ thumb V3 tip)."""
    for d in FINGERS:
        for n, l, _, v, f in digit_meshes(d, include_owners=include_owners, exclude_spaces=exclude_spaces, cache_dir=cache_dir):
            yield n, l, v, f
    if include_thumb_tip:
        for n, l, _, v, f in thumb_tip_meshes(cache_dir=cache_dir):
            yield n, l, v, f


def hand_parts_world(pose=None, include_owners=('metal', 'purchased', 'gears', 'cable'), exclude_spaces=True, include_thumb_tip=True, cache_dir=None):
    """Return [(name, link, color, world_vertices_mm, faces)] at `pose` for GLB export or collision checks."""
    M = F.frames(pose)
    out = []
    for d in FINGERS:
        for n, l, c, v, f in digit_meshes(d, include_owners=include_owners, exclude_spaces=exclude_spaces, cache_dir=cache_dir):
            T = M[l]
            out.append((n, l, c, v @ T[:3, :3].T + T[:3, 3], f))
    if include_thumb_tip:
        for n, l, c, v, f in thumb_tip_meshes(cache_dir=cache_dir):
            T = M[l]
            out.append((n, l, c, v @ T[:3, :3].T + T[:3, 3], f))
    return out
