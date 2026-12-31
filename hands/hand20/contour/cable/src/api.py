"""Public 3D model API for Contour remote DIP cable drives (all 4 fingers: index, middle, ring, little).

Designed for direct consumption by the entire-hand Contour owner (matching contourcad/frames.py conventions):
  - World frame: mm, degrees, wrist crease Y=0, +X little, +Y distal, +Z dorsal.
  - Digit-local frame ('local' / 'digit'): wire on -X, gear on +X, origin on neutral MCP axis.
  - Index, middle, ring have side=-1 (X-mirrored into world via embed(digit)); little has side=+1.
  - Palmar torque dowel deleted; dorsal-only Ø2 dowel at X=-1.60 (L=6 MCP, L=5 PIP) is respected.
  - Fingertip tensioner uses a serviceable +X side adjuster (unbroken dorsal nail surface).
"""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import sys

_SRC = str(Path(__file__).resolve().parent)
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

import numpy as np
import cadquery as cq
import a1_digit as A1
import params as C
import route as R
import parts as P
import build as B


@dataclass(frozen=True)
class Part3D:
    name: str
    digit: str
    link: str
    contour_link: str
    shape: cq.Shape
    color: str
    frame: str


def digits() -> tuple[str, ...]:
    """Return the four Contour remote-DIP cable digits."""
    return C.FINGERS


def embed(digit: str) -> np.ndarray:
    """4x4 local-digit-to-world-orientation matrix (X mirror for side=-1, identity for little)."""
    return np.diag([float(C.side(digit)), 1.0, 1.0, 1.0])


def digit_to_world(digit: str) -> np.ndarray:
    """4x4 transform from neutral MCP digit-local frame (wire on -X) to Contour world frame."""
    T = embed(digit)
    T[:3, 3] = C.PROFILE["digits"][digit]["mcp"]
    return T


def _contour_link_name(digit: str, local_link: str) -> str:
    mapping = {
        "drum": "palm",
        "carrier": f"{digit}_spread",
        "mcp_wheel": f"{digit}_spread",
        "proximal": f"{digit}_mcp",
        "pip_wheel": f"{digit}_mcp",
        "middle": f"{digit}_pip",
        "distal": f"{digit}_dip",
        "digit": "palm",
    }
    return mapping[local_link]


def _normalize_pose(digit: str, q=None) -> tuple[float, float, float, float]:
    """Accept (spread, mcp, pip, dip) in world signs or dict of Contour joint names; return local-digit q."""
    if q is None:
        return (0.0, 0.0, 0.0, 0.0)
    if isinstance(q, dict):
        sp = float(q.get(f"{digit}_spread", 0.0))
        m = float(q.get(f"{digit}_mcp", 0.0))
        p = float(q.get(f"{digit}_pip", 0.0))
        t = float(q.get(f"{digit}_dip", 0.0))
        return (C.side(digit) * sp, m, p, t)
    sp, m, p, t = map(float, q)
    return (C.side(digit) * sp, m, p, t)


def check_little_coupling(mcp: float, pip: float, dip: float) -> dict:
    """Evaluate the little-finger MCP crossover coupling rule: 5.4*MCP + 7.7*PIP + 7.2*DIP <= 1587.6 deg."""
    r1, r2, r3 = C.radii("little")
    lhs = r1 * mcp + r2 * pip + r3 * dip
    rhs = r1 * C.LITTLE_WHEEL_MAX  # 5.4 * 294.0 = 1587.6
    wheel_deg = lhs / r1
    return dict(
        allowed=wheel_deg <= C.LITTLE_WHEEL_MAX + 1e-6,
        wheel_turn_deg=round(wheel_deg, 3),
        limit_wheel_deg=C.LITTLE_WHEEL_MAX,
        margin_wheel_deg=round(C.LITTLE_WHEEL_MAX - wheel_deg, 3),
        linear_lhs=round(lhs, 2),
        linear_limit=round(rhs, 2),
    )


def drum_angle(digit: str, q=None) -> float:
    """DIP drum rotation (deg) in local sign (positive flexes DIP) for world-sign pose q."""
    return float(R.drum_turn(digit, _normalize_pose(digit, q)))


def _transform_shape(shape: cq.Shape, T: np.ndarray) -> cq.Shape:
    """Apply a rigid or mirror (det=-1) 4x4 affine transform to a CadQuery Shape."""
    s = shape.val() if isinstance(shape, cq.Workplane) else shape
    M = np.asarray(T, dtype=float)
    det = float(np.linalg.det(M[:3, :3]))
    if det < 0:
        # Mirror across YZ (X -> -X), then apply the remaining proper rigid transform
        s = cq.Workplane(obj=s).mirror("YZ").val()
        M = M @ np.diag([-1.0, 1.0, 1.0, 1.0])
    return s.moved(B.loc(M))


def variants() -> tuple[str, ...]:
    """Return supported wire/groove variants ('ss045' baseline, 'w035' custom OEM qualification)."""
    return tuple(C.VARIANTS.keys())


def link_parts(digit: str, slide: float | None = None, variant: str | None = None) -> list[Part3D]:
    """Return cable-owned solids in their own local link frames (wire on -X)."""
    if variant is not None:
        C.set_variant(variant)
    h = C.TENSION_STROKE / 2 if slide is None else float(slide)
    raw = B.parts(digit)
    out = []
    for name, link, shape, color in raw:
        if name == "tension_slider" and slide is not None:
            shape = B.S(P.to_bay(P.slider().translate((h, 0, 0))))
        out.append(Part3D(name=name, digit=digit, link=link, contour_link=_contour_link_name(digit, link), shape=shape, color=color, frame="local"))
    return out


def posed_parts(
    digit: str,
    q=None,
    frame: str = "world",
    include_strands: bool = True,
    include_ref_housings: bool = False,
    slide: float | None = None,
    variant: str | None = None,
) -> list[Part3D]:
    """Return posed cable solids (and optional 3D wire strands / ref housings) in 'world' or 'digit' frame.

    q may be None, a 4-tuple (spread, mcp, pip, dip) in Contour world signs, or a dict of Contour joint angles.
    """
    if variant is not None:
        C.set_variant(variant)
    if frame not in ("world", "digit"):
        raise ValueError(f"frame must be 'world' or 'digit', got {frame!r}")
    ql = _normalize_pose(digit, q)
    F = B.frame(digit, ql)
    W = digit_to_world(digit) if frame == "world" else np.eye(4)

    items = [(p.name, p.link, p.shape, p.color) for p in link_parts(digit, slide=slide)]
    if include_ref_housings:
        items += [(f"ref_{n}", l, s, c) for n, l, s, c in B.housings(digit)]

    out = []
    for name, link, shape, color in items:
        T = W @ F[link]
        out.append(Part3D(
            name=name, digit=digit, link=link,
            contour_link=_contour_link_name(digit, link),
            shape=_transform_shape(shape, T), color=color, frame=frame,
        ))
    if include_strands:
        for s in "DP":
            st = B.strand(digit, ql, s)
            out.append(Part3D(
                name=f"strand_{s}", digit=digit, link="digit",
                contour_link="palm",
                shape=_transform_shape(st, W), color=B.COL[s], frame=frame,
            ))
    return out


def hand_assembly(
    pose_dict: dict | None = None,
    include_strands: bool = True,
    include_ref_housings: bool = False,
    variant: str | None = None,
) -> cq.Assembly:
    """Build a complete 4-finger Contour cable cq.Assembly in Contour world coordinates."""
    if variant is not None:
        C.set_variant(variant)
    asm = cq.Assembly(name=f"contour_cable_4digits_{C.WIRE_VARIANT}")
    for d in C.FINGERS:
        for p in posed_parts(d, q=pose_dict, frame="world", include_strands=include_strands, include_ref_housings=include_ref_housings):
            asm.add(p.shape, name=f"{d}_{p.name}", color=cq.Color(p.color))
    return asm


def export_step(
    path: str | Path,
    digit: str | None = None,
    q=None,
    frame: str = "world",
    include_strands: bool = True,
    include_ref_housings: bool = False,
    variant: str | None = None,
) -> Path:
    """Export one digit or all 4 digits as a posed STEP assembly."""
    if variant is not None:
        C.set_variant(variant)
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if digit is None:
        asm = hand_assembly(pose_dict=q if isinstance(q, dict) else None, include_strands=include_strands, include_ref_housings=include_ref_housings)
    else:
        asm = cq.Assembly(name=f"{digit}_cable_{C.WIRE_VARIANT}_{frame}")
        for p in posed_parts(digit, q=q, frame=frame, include_strands=include_strands, include_ref_housings=include_ref_housings):
            asm.add(p.shape, name=p.name, color=cq.Color(p.color))
    asm.export(str(out))
    return out


def side_adjuster_keepout(digit: str) -> dict:
    """Return exact +X side-retainer & hex-driver keepout envelope in distal-local and neutral-world frames."""
    plate = B.S(P.to_bay(P.side_plate()))
    screw = B.S(P.to_bay(P.tension_screw()))
    bb_p = plate.BoundingBox()
    bb_s = screw.BoundingBox()
    # Hex driver approach zone: 1.5 mm radius cylinder extending 12 mm outward from +X screw head
    p_head = R.bay_to_tip(bb_s.xmax, C.BAY["v_screw"], 0.0)
    # Transform corners to Contour world neutral distal frame
    F0 = B.frame(digit, (0.0, 0.0, 0.0, 0.0))["distal"]
    W = digit_to_world(digit) @ F0
    def _wbox(bb):
        pts = np.array([
            [x, y, z, 1.0]
            for x in (bb.xmin, bb.xmax) for y in (bb.ymin, bb.ymax) for z in (bb.zmin, bb.zmax)
        ]) @ W.T
        return dict(
            x=[round(float(pts[:, 0].min()), 2), round(float(pts[:, 0].max()), 2)],
            y=[round(float(pts[:, 1].min()), 2), round(float(pts[:, 1].max()), 2)],
            z=[round(float(pts[:, 2].min()), 2), round(float(pts[:, 2].max()), 2)],
        )
    w_head = (W @ np.array([*p_head, 1.0]))[:3]
    w_dir = (W[:3, :3] @ np.array([1.0, 0.0, 0.0]))
    return dict(
        digit=digit,
        local_access_side="+X",
        world_access_side="-X (radial/thumb side)" if C.side(digit) < 0 else "+X (ulnar/outer side)",
        distal_local_plate_bbox=dict(
            x=[round(bb_p.xmin, 2), round(bb_p.xmax, 2)],
            y=[round(bb_p.ymin, 2), round(bb_p.ymax, 2)],
            z=[round(bb_p.zmin, 2), round(bb_p.zmax, 2)],
        ),
        distal_local_screw_head_bbox=dict(
            x=[round(C.BAY["plate_x"][1], 2), round(bb_s.xmax, 2)],
            y=[round(bb_s.ymin, 2), round(bb_s.ymax, 2)],
            z=[round(bb_s.zmin, 2), round(bb_s.zmax, 2)],
        ),
        distal_local_hex_axis_origin=[round(v, 2) for v in p_head],
        distal_local_hex_approach_dir=[1.0, 0.0, 0.0],
        hex_driver_clearance_radius_mm=1.8,
        world_neutral_plate_bbox=_wbox(bb_p),
        world_neutral_hex_axis_origin=[round(float(v), 2) for v in w_head],
        world_neutral_hex_approach_dir=[round(float(v), 1) for v in w_dir],
    )
