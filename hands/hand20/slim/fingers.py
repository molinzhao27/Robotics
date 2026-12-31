"""Four independent Slim fingers, from the spread rotors to the printed tips.

`build()` returns the parts. The motion rule lives in `slim.profile` alone,
`feasible()` only forwards to it.
"""
from __future__ import annotations

from slim import links, profile
from slim.profile import FINGERS, Part, Pose


def build() -> list[Part]:
    """Neutral world parts. The palm owns the spread seats and their ear screws."""
    parts = []
    for digit in FINGERS:
        spread, mcp, pip, dip = (f'{digit}_{s}' for s in ('spread', 'mcp', 'pip', 'dip'))
        parts += [*links.yoke(spread), *links.phalanx(mcp, pip),
                  *links.phalanx(pip, dip), *links.terminal(dip)]
    return parts


def feasible(p: Pose) -> dict[str, float]:
    """`profile.feasible_pose`, under the name older callers use."""
    return profile.feasible_pose(p)


def base_gap(digit: str, p: Pose) -> float:
    """`profile.curl_gaps` for one finger, kept for the architecture test."""
    return profile.curl_gaps(p)[digit]
