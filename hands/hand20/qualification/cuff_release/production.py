"""Fits the collar to a finished glove. `slim.assembly` calls it for the covers in its COLLARED table.

    from qualification.cuff_release.production import with_collar
    parts = with_collar(slim.organic.build(pose))        # or slim.balanced.build(pose)
"""
from __future__ import annotations
from dataclasses import replace
from slim.profile import Part
from . import collar as C

COVERS = {'balanced_cuff': 'balanced', 'organic_cuff': 'organic'}
COLOR = '#EFF0F1'


def collar_part(name):
    """Same solid for both covers, under the part name that cover already uses."""
    return Part(name, 'palm', C.collar(), 'White PETG', 'print', COLOR, COVERS[name], dict(
        status='HOLD: experimental. Not worn or pulled.', deformable=False, print_face='arm side down, no support',
        fasteners='The 2 existing M2x6 cuff screws. Snug by hand, no torque given', interface='slim.palm bead groove, thumb-side key slot and cuff lands',
        bond='None. Bond nothing to the collar', needs='Glove with an inner skirt and hemmed elastic cord, neither is modelled'))


def with_lip(skin):
    """Pearl skin with its soft wrist lip as one cast body. The lip is the neutral one; its buried rim takes up the small
    change of the wrist between poses. A pose where it does not is refused."""
    lip = C.pearl_lip(); body = skin.shape.fuse(lip)
    if len(body.Solids()) != 1 or not body.isValid(): raise ValueError('the wrist lip does not join the Pearl skin')
    if len(lip.cut(skin.shape).Solids()) != 1: raise ValueError('the wrist lip cuts through the Pearl skin')
    return replace(skin, shape=body.Solids()[0], meta={**skin.meta, 'wrist_lip': 'Cast with the skin, Y -2.5 to -0.5. Inside 60 x 29 mm, touches the collar'})


def with_collar(parts):
    """The same list with the closed ring replaced, and the lip on the Pearl skin. Refuses a list without exactly one ring."""
    n = [i for i, p in enumerate(parts) if p.name in COVERS]
    if len(n) != 1: raise ValueError(f'expected one glove ring, found {len(n)}')
    out = [with_lip(p) if p.name == 'organic_skin' else p for p in parts]; out[n[0]] = collar_part(out[n[0]].name); return out
