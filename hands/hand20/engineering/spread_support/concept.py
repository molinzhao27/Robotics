"""Optional middle-spread overload journal. Never imported by the hand builder.

All dimensions in mm in hand axes centred at the joint
(+z dorsal). Two replacement parts inherit the exact current mating geometry.
"""
from dataclasses import dataclass

import cadquery as cq

from handcad import transmission as tr
from handcad.core import Part
from handcad.skeleton import CONFIG, frames

JOINT = "middle_spread"
SEAT = "palm_middle_spread_seat"
YOKE = "middle_spread_yoke"
ORIGIN = tuple(frames()[JOINT][:3, 3])
LAND = CONFIG["interface"]["arm_x"][1]
BOLTS = ((-1.85, -10.4), (1.85, -10.4))


@dataclass(frozen=True)
class Design:
    bottom: float = 13.75
    thickness: float = 3.0
    radius: float = 2.0
    gap: float = .030  # unloaded radial play, after finish
    glue: float = .120  # radial retention film, not drawn
    recess: float = .6
    key: float = .8
    fit: float = .010  # lateral pocket clearance per wall

    @property
    def top(self):
        return self.bottom + self.thickness


def cylinder(r, lo, hi, xy=(0., 0.)):
    return cq.Solid.makeCylinder(r, hi - lo, (*xy, lo))


def register(lo, hi, relief=0.):
    return (cq.Workplane("XY", origin=(0, -10.4, lo))
            .rect(6.5 + 2*relief, 3.4 + 2*relief).extrude(hi-lo)
            .edges("|Z").fillet(.60 + relief).val())


def tower(d):
    # Taper the back of the mast away from the flat spread feed.
    section = [(-16.6, .55), (-16.6, 5.0), (-12.1, 8.5),
               (-12.1, 9.), (-8.7, 9.), (-8.7, .55)]
    return (cq.Workplane("YZ", origin=(-3.25, 0, 0)).polyline(section)
            .close().extrude(6.5).val().fuse(register(9., d.bottom + d.key)).clean())


def journal(d):
    # Integral stub, tangent R0.35 foot and a 0.15 lead at the free end.
    r, f = d.radius, .35
    return (cq.Workplane("XZ").moveTo(0, LAND).lineTo(r+f, LAND)
            .radiusArc((r, LAND+f), f).lineTo(r, d.top-.30)
            .lineTo(r-.15, d.top-.15).lineTo(0, d.top-.15).close()
            .revolve(360, (0, 0), (0, 1)).val())


def bridge(d):
    h = d.bottom
    blank = (cq.Workplane("XY", origin=(0, 0, h)).moveTo(-4.25, -13.1)
             .lineTo(4.25, -13.1).lineTo(4.25, 0)
             .threePointArc((0, 4.25), (-4.25, 0)).close()
             .extrude(d.thickness).edges("|Z and <Y").fillet(.65).val())
    cuts = [cylinder(3., h-1, d.top+1), register(h-.1, h+d.key, d.fit)]
    for xy in BOLTS:
        cuts += [cylinder(1., h-1, d.top+1, xy),
                 cylinder(1.55, d.top-d.recess, d.top+1, xy)]
    return blank.cut(*cuts).clean()


def build(stock, d=Design()):
    """Return only the isolated kit. Stock is keyed by Part.name."""
    def local(name):
        return stock[name].shape.translate(tuple(-v for v in ORIGIN))

    def part(name, shape, material="7075-T6 aluminium", color="#427E89",
             moving=False, **meta):
        return Part("trial_" + name, JOINT if moving else "palm",
                    shape.translate(ORIGIN), material, "buy" if "sku" in meta else "machine",
                    color, "finger" if moving else "palm", {"prototype": True, **meta})

    grip = d.thickness - d.recess - d.key
    if not (3.0 <= tr.LENGTH-grip <= 3.6 and d.recess >= tr.HEAD_HEIGHT
            and d.bottom >= 13.65 and 0 < d.gap < .1 and 0 < d.glue <= .15
            and 1.8 <= d.radius <= 2.4 and 0 < d.fit < .05 and .6 <= d.key <= 1.):
        raise ValueError("Outside proposed journal, stack or engagement envelope")
    base = local(SEAT).fuse(tower(d)).clean()
    # Thread major envelope, plus tip relief. These are not drill diameters.
    base = base.cut(*(cylinder(.8, d.bottom+d.key-4.2, d.bottom+d.key+.1, p) for p in BOLTS))
    arm = local(YOKE).fuse(journal(d)).clean()
    sleeve = cylinder(3.-d.glue, d.bottom, d.top).cut(
        cylinder(d.radius+d.gap, d.bottom-.1, d.top+.1))
    screw = tr.screw().rotate((0, 0, 0), (0, 1, 0), -90)
    return [
        part("carrier", base, replaces=SEAT),
        part("yoke", arm, color="#DD7544", moving=True, replaces=YOKE),
        part("bridge", bridge(d)),
        part("sleeve", sleeve, "bearing bronze", "#B8935A"),
        *(part(f"bolt_{i}", screw.translate((*p, d.top-d.recess-tr.SEAT_X)),
               "SUSXM7", "#444444", sku=tr.SKU) for i, p in enumerate(BOLTS, 1))
    ]
