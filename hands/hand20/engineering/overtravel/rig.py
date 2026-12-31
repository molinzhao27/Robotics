"""Hand-turned single-joint print rig for the PIP limiters. No motor, no metal.

The rig is cut from the released solids, so its contact faces are the hand's own.

* `base`   released middle_mcp_link from the PIP back to a grip, with the seat,
           the ears and the front of the motor barrel grown up from it
* `lever`  released middle_pip_link, extended, turning on an M3x16 screw
* `cheek`  the trial cheek with wider screw pockets, see `cheek` below. The bar slot
           and every face that meets another part are the hand's own
* `bar`    the folding stop, exactly as it would go in the hand
* `arch_fit`   the hand's arch, a fit gauge only when printed
* `arch_push`  same contact faces and 3 mm thicker, for pushing against
* `check_back`, `check_bend`  angle templates for the two stops

Frame is the drive frame of middle_pip. Everything prints without supports.
"""
from __future__ import annotations

from math import cos, radians, sin

import cadquery as cq
import numpy as np

from engineering.overtravel import limiter as L
from handcad.core import place
from slim import links
from slim import profile as S
from slim.architecture import stack

JOINT, PROUD = 'middle_pip', 3.0
SEAT_BACK = stack.SEAT_BACK
GRIP = (-64., -39.)                 # Y of the block to hold or clamp
REACH = 62.                         # Y of the end of the lever
FLAT = 10.                          # Z of the two straight reference faces
PIVOT = 1.55                        # chase with a 3.0 drill, then an M3 screw turns in it
NUT_AF, NUT_DEEP = 5.7, 2.6
SCREW = .72                         # M1.6 cuts its own thread in PETG
POCKET = 5.6                        # half width of the wire pocket in the released link
RIB = 2.                            # half length of the rib between them, 2.4 less overlap
BITE = .1                           # filling runs this far into the wall round it
HEAD_R = 1.80                       # pocket for an ordinary M1.6 socket head, 3.14 at most
LANE = 3.15, 1.75                   # half width and depth of the wire lane in the cheek
EDGE = (42., 60.)                   # part of the reference faces the templates touch


def _hex(x0, x1, af):
    r = af / 2 / cos(radians(30))
    return L._prism([(r * cos(radians(60 * i)), r * sin(radians(60 * i))) for i in range(6)], x0, x1)


def base(release) -> cq.Shape:
    to = np.linalg.inv(S.drive_frame(JOINT))
    link = place(release['middle_mcp_link'], to)
    body = link.intersect(links._box(SEAT_BACK, 6., -45., 12., -12., 12.))
    # Fill the pocket behind the end wall. Nothing in the rig enters it.
    body = body.fuse(links._box(SEAT_BACK, 4.5, -40., -12., -5.4, 5.4))
    # It must overlap the pocket walls, a thin slot left there cannot be printed.
    # The rib between the two pockets keeps its cheek screw holes as they were.
    rib = place(release['middle_mcp_cheek_screw_1'], to).BoundingBox().center.y
    for a, b in ((-40., rib - RIB), (rib + RIB, -12.)):
        body = body.fuse(links._box(SEAT_BACK, 4.5, a, b, -POCKET - BITE, POCKET + BITE))
    body = body.fuse(links._box(SEAT_BACK, 6., *GRIP, -7., FLAT))
    stator = place(release['drive_middle_pip_stator'], to)
    body = body.fuse(stator.intersect(links._box(.7, 2.25, -12, 12, -12, 12)))
    body = body.fuse(stack.axial(SEAT_BACK, 9.45, L.BARREL))
    # The hand's motor has 0.05 of air in this bore. Here the barrel is part of the
    # link, so it is thicker inside the seat only, where nothing moves or touches.
    body = body.fuse(stack.axial(SEAT_BACK, stack.SEAT_FRONT, stack.BORE_R + BITE))
    for e in stack.EAR_YZ:
        body = body.fuse(stack.axial(SEAT_BACK, L.EAR_FRONT, 1.2, *e))
        body = body.cut(stack.axial(SEAT_BACK - 1, L.EAR_FRONT + 1, .9 if e == L.NEAR_EAR else SCREW, *e))
    for i in (1, 2):
        s = place(release[f'middle_mcp_cheek_screw_{i}'], to).BoundingBox()
        body = body.cut(stack.axial(SEAT_BACK - 1, 5., SCREW, s.center.y, s.center.z))
    body = body.cut(stack.axial(SEAT_BACK - 1, 12, PIVOT), _hex(SEAT_BACK - 1, SEAT_BACK + NUT_DEEP, NUT_AF))
    return links._solid(body)


def lever(release) -> cq.Shape:
    link = place(release['middle_pip_link'], np.linalg.inv(S.drive_frame(JOINT)))
    body = link.intersect(links._box(SEAT_BACK, 12., -12., 17., -12., 12.))
    face = stack.I['root_x'][1]
    body = body.fuse(stack.axial(stack.I['neck_x'][0], face, 7.2))      # rotor screw holes closed
    body = body.fuse(stack.axial(stack.I['root_x'][0], face, 6.5))
    body = body.fuse(links._box(8.0, face, 8.7, 17., -4.6, 6.))         # outside every contact face
    # Join it to the pivot disc at the outer face, 0.05 of air there would split the first layers.
    body = body.fuse(links._box(face - .3, face, 8.7 - 2 * BITE, 8.7 + BITE, -4.6, 6.))
    body = body.fuse(links._box(2.65, face, 13., REACH, -5., 6.))
    body = body.fuse(links._box(2.65, face, 32., REACH, -5., FLAT))
    return links._solid(body.cut(stack.axial(0, 14, PIVOT)))


def cheek(release) -> cq.Shape:
    """The trial cheek, opened for stock socket screws. For this rig only.

    The hand uses 2.4 wide heads in 3.04 pockets. An ISO 4762 head is 3.00, or
    3.14 knurled, and would jam there once the print has shrunk. The 1.80 floor
    under the heads stays. The rig has no wires, so the lane is filled between
    the two pockets, where the wider ones would leave a 0.60 wall.
    """
    to = np.linalg.inv(S.drive_frame(JOINT))
    body = L.trial_cheek(JOINT, place(release['middle_mcp_cheek'], to))
    at = [place(release[f'middle_mcp_cheek_screw_{i}'], to).BoundingBox().center for i in (1, 2)]
    y, (half, deep), floor = at[0].y, LANE, SEAT_BACK - links.FLOOR
    long = HEAD_R + .8
    body = body.fuse(links._box(links.REAR, links.REAR + deep + BITE, y - long, y + long, -half - BITE, half + BITE))
    for c in at:
        side = 12. if c.z > 0 else -12.
        body = body.cut(stack.axial(-14., floor, HEAD_R, c.y, c.z),
                        links._box(-14., floor, c.y - HEAD_R, c.y + HEAD_R, *sorted((c.z, side))))
    return links._solid(body.cut(stack.axial(-14., SEAT_BACK + 1., HEAD_R, *L.NEAR_EAR)))


def _line(y, turn):
    return L._rot(y, FLAT, -turn)


def template(turn: float) -> cq.Shape:
    """Flat strip whose two inner edges lie on both reference faces at `turn`."""
    a, b = EDGE
    inner = [(-b, FLAT), (-a, FLAT)]
    crown = 17.
    if turn > 20.:
        inner += [(crown * cos(radians(t)), crown * sin(radians(t))) for t in np.linspace(120., 90. - turn + 30., 7)]
    else:
        inner += [(0., 15.)]
    inner += [_line(a, turn), _line(b, turn)]
    wide = 9.
    outer = [_line2(b, turn, wide), _line2(a, turn, wide)]
    if turn > 20.:
        outer += [((crown + wide) * cos(radians(t)), (crown + wide) * sin(radians(t)))
                  for t in np.linspace(90. - turn + 30., 120., 7)]
    else:
        outer += [(0., 15. + wide)]
    outer += [(-a, FLAT + wide), (-b, FLAT + wide)]
    return links._solid(L._prism(inner + outer, 0., 3.))


def _line2(y, turn, wide):
    return L._rot(y, FLAT + wide, -turn)


def parts(release) -> dict[str, cq.Shape]:
    return {'base': base(release), 'lever': lever(release),
            'cheek': cheek(release), 'bar': L.bar(JOINT),
            'arch_fit': L.arch(JOINT), 'arch_push': L.arch(JOINT, proud=PROUD),
            'check_back': template(L.stop_angle(JOINT, -1)), 'check_bend': template(L.stop_angle(JOINT, 1))}


# Which way is down on the bed, in the joint frame.
# The released cheek prints on its mating face too. The arches stand on their flat
# front end, because the ear end has a step for a screw head.
DOWN = {'lever': 1, 'cheek': 1, 'arch_fit': 1, 'arch_push': 1}


def flat(name: str, shape: cq.Shape) -> cq.Shape:
    """Turned onto the bed with X vertical. The lever stands on its outer face."""
    turn = 90. if DOWN.get(name, -1) > 0 else -90.
    s = shape.rotate(cq.Vector(), cq.Vector(0, 1, 0), turn)
    b = s.BoundingBox()
    return s.translate(cq.Vector(-b.center.x, -b.center.y, -b.zmin))
