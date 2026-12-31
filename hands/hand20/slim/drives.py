"""Twenty unmodified Mosrac J1506 modules on the Slim frames (mm, g).

The purchased shape comes from `handcad.drives`, its placement only from
`slim.profile`. Nothing here mounts, trims or scales a motor. Seats, roots,
screws and wires belong to their own Slim modules. See docs/drives.md.
"""
from __future__ import annotations

from functools import lru_cache
from types import MappingProxyType

import cadquery as cq

from handcad import drives as purchased
from handcad.core import place
from slim.profile import CONFIG, Part, drive_frame, joints

SKU = 'Mosrac J1506'
# Purchased dimensions. A contract may move a motor, never redefine one.
CATALOGUE = MappingProxyType({key: purchased._INTERFACE[key] for key in (
    'motor_diameter', 'motor_length', 'stator_ear_x', 'stator_pcd',
    'stator_angles', 'output_pcd', 'output_angles')})
FRONT, REAR = purchased._FRONT, purchased._REAR
FLANGE_BACK = purchased._FACE_BACK
THREAD_MAX = purchased._MAX_DEPTH          # Drawing: M1.6 x 0.35, 2.2 deep MAX
THREAD_LIMIT_X = FRONT - THREAD_MAX        # No screw tip may pass behind this
EAR_HOLES, OUTPUT_HOLES = purchased.EAR_HOLES, purchased.OUTPUT_HOLES
PAD_CENTRES, PAD_DIAMETER = purchased.PAD_CENTRES, 1.
MASS = MappingProxyType({'stator': 23.59, 'rotor': 2.40, 'contacts': .01})


def _bores(start: float, end: float) -> cq.Workplane:
    return purchased._discs(OUTPUT_HOLES, purchased._THREAD, start, end)


@lru_cache(maxsize=1)
def local_shapes() -> MappingProxyType:
    """Stator, rotor and contacts of one motor in its drive frame.

    The baseline rotor closes its output holes with a 0.2 floor. The vendor
    STEP runs them through the 2.40 flange, so the floor is opened here.
    2.2 stays the insertion limit. It is not a surface a screw can bottom on.
    """
    pads = purchased._discs(PAD_CENTRES, PAD_DIAMETER, REAR,
                            REAR + purchased._PAD_THICKNESS)
    rotor = purchased._rotor().cut(_bores(FLANGE_BACK - .1, FRONT + .1).combine().val())
    return MappingProxyType({
        'stator': purchased._stator(pads),
        'rotor': rotor.Solids()[0] if len(rotor.Solids()) == 1 else rotor,
        'contacts': cq.Compound.makeCompound(pads.vals()),
    })


def over_depth() -> cq.Shape:
    """Drive-local check volume, not a part. A legal rotor screw stays out."""
    return cq.Compound.makeCompound(_bores(FLANGE_BACK, THREAD_LIMIT_X).vals())


def build() -> list[Part]:
    """Three neutral records per axis. Only the stator record is purchased."""
    for key, value in CATALOGUE.items():
        if CONFIG['interface'][key] != value:
            raise ValueError(f'Slim profile redefines the purchased J1506 {key}')
    shapes = local_shapes()
    looks = {'stator': ('SUS304 / motor assembly', '#C9CBCA'),
             'rotor': ('SUS304 output', '#D4D6D5'),
             'contacts': ('plated copper (assumed)', '#D5A755')}
    parts = []
    for joint in joints():
        frame = drive_frame(joint.name)
        for role, (material, color) in looks.items():
            meta = {'joint': joint.name, 'role': role, 'mass_g': MASS[role],
                    'mass_basis': 'estimated share of 26 g J1506'}
            if role == 'stator':
                meta.update(sku=SKU, source=purchased._INTERFACE['source'])
            else:
                meta['included_in'] = f'drive_{joint.name}_stator'
            if role == 'rotor':
                meta.update(thread='M1.6 x 0.35', thread_depth_max_mm=THREAD_MAX,
                            hole_basis='through flange per vendor STEP, not a depth stop')
            parts.append(Part(
                f'drive_{joint.name}_{role}',
                joint.child if role == 'rotor' else joint.parent,
                place(shapes[role], frame), material,
                'buy' if role == 'stator' else 'reference', color, 'drive', meta))
    return parts
