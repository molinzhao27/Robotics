"""Four independent long fingers, from each spread output to its hard tip."""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np

from . import mounts
from .core import Part, place
from .skeleton import CONFIG, FINGERS, drive_frame, frames


@lru_cache(maxsize=1)
def _spread_yoke() -> cq.Shape:
    """One cross-axis elbow, machined in the neutral spread-link frame."""
    # The two legs are perpendicular. Use the skeleton's own clocking so
    # the missing sixth rotor hole stays in phase with the spread motor.
    base = f"{FINGERS[0]}_spread"
    drive = np.linalg.inv(frames()[base]) @ drive_frame(base)
    reach = CONFIG["spread_offset"]
    end = reach - 8.65
    plate = place(mounts.arm(end, 9.2), drive)
    seat = mounts.seat().translate((0, reach, 0))
    # Leave a flat web through the lug plane, then flare into the output
    # plate above the spread motor. The transverse opening is milled from Y.
    rib = (cq.Workplane("XZ", origin=(0, end, 0)).moveTo(-1.75, -4.4)
           .lineTo(-1.75, 4.0)
           .bezier([(-1.75, 6.9), (-4.6, 7.45), (-4.6, 11.05)], includeCurrent=True)
           .lineTo(4.6, 11.05)
           .bezier([(4.6, 7.45), (.75, 6.9), (.75, 4.)], includeCurrent=True)
           .lineTo(.75, -4.4).close().extrude(end - 12.45)
           .edges("|Y and <Z").fillet(.8).val())
    aperture = (cq.Workplane("XZ", origin=(-.30, end + .1, 8.70))
                .slot2D(3.8, 2.1).extrude(4.).val())
    return rib.cut(aperture).fuse(plate, seat).clean()


def build() -> list[Part]:
    """Each output carries its bridge and the stationary half of the next drive."""
    result = []
    neutral = frames()
    for digit in FINGERS:
        spread, mcp, pip, dip = (f"{digit}_{suffix}" for suffix in ("spread", "mcp", "pip", "dip"))
        result.extend([
            Part(f"{spread}_yoke", spread, place(_spread_yoke(), neutral[spread]),
                 "7075-T6 aluminium", "machine", "#23282B", "finger",
                 {"joint": spread, "seat": mcp, "role": "Cross-axis elbow",
                  "finish": "Graphite anodise, mask seats and holes"}),
            *mounts.ear_screws(mcp, "finger"),
            *mounts.bridge(mcp, pip, "finger"),
            *mounts.bridge(pip, dip, "finger"),
            *mounts.terminal(dip, "finger"),
        ])
    return result
