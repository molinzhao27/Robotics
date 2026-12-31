"""Exact dry seating and straight dorsal lift in the neutral local thumb assembly."""
import numpy as np
from audit8d import CAP, NAIL, box, check, gap, material, read
from exchange import load
from relief8d import insertion_envelope


def sep(a, b):
    return float(np.linalg.norm(np.maximum(0., np.maximum(b[0]-a[1], a[0]-b[1]))))


def withdrawal(asset, obstacle, A, B):
    """Any intermediate distance is bounded from below by endpoint distance minus travel."""
    swept = A.copy()
    swept[1, 2] = max(A[1, 2], B[1, 2]+1.)
    broad = sep(swept, B)
    common = material(asset.intersect(obstacle))
    check(common['solids'] == 0, 'installed interference')
    out = dict(installed_boolean=common, sweep_box_bound_mm=broad)
    # Retain exact installed distances on every close neighbour, even if boxes separate.
    if broad > 1.5:
        return out
    end = max(0., B[1, 2]-A[0, 2]+.25)
    samples = {}
    def at(z):
        if z not in samples:
            a = asset.translate((0., 0., z)) if z else asset
            samples[z] = gap(a, obstacle)
        return samples[z]['closest']['mm']
    d0 = at(0.)
    out['installed'] = samples[0.]['closest']
    if broad > 0. or not end:
        return out
    pending = [(0., end, d0, at(end))]
    low = []
    while pending:
        start, stop, a, b = pending.pop()
        # Intersect the two lower-bound cones. Also cap by both endpoint distances.
        bound = min(a, b, .5*(a+b-(stop-start)))
        if bound > .01:
            low.append(bound)
            continue
        check(len(samples)<128 and min(a,b) > .01, 'inconclusive lift interval')
        mid = (start+stop)/2
        d = at(mid)
        pending.extend(((start,mid,a,d), (mid,stop,d,b)))
    out.update(swept_bound_mm=min(min(low),.25),
               above_z_mm=end, samples=[dict(height_mm=t, **v) for t,v in sorted(samples.items())])
    return out


def run(j):
    cap, nail = j.candidate(), j.native(NAIL)
    envelope = insertion_envelope()
    containment = material(nail.cut(envelope))
    clear = gap(envelope, cap)
    check(containment['solids']==0 and clear['closest']['mm']>.012, 'nail pull blocked')
    required = float(box(cap)[1,2]-box(nail)[0,2])
    lift = 4.
    check(required < lift < 14.-box(nail)[1,2], 'envelope height')
    print('Dorsal access', clear['closest']['mm'], 'fully clear after', required)
    # Extra direct booleans test actual translated solids as a separate cross-check.
    direct = [dict(z_mm=z, **gap(nail.translate((0,0,z)),cap)) for z in (.03,.18,.75,2.,lift)]
    obstacles = read(j.proof/'exchange.json')['parts']
    scene = {}
    for name in sorted(set(obstacles)-{NAIL,CAP}):
        obj = load(j, name)
        bounds = box(obj)
        row = {k:withdrawal(s, obj, box(s), bounds) for k,s in [(NAIL,nail),(CAP,cap)]}
        scene[name] = row
        if 'installed' in row[CAP]:
            print(name,'installed',row[CAP]['installed']['mm'],'bound',
                  row[CAP].get('swept_bound_mm',row[CAP]['sweep_box_bound_mm']))
    check(len(scene) == 28, 'missing local components')
    j.save('access', dict(frame='thumb_ip', direction=[0,0,1], pose='neutral', neighbours=scene,
                          envelope=dict(bounds_mm=box(envelope), outside=containment,
                                        clearance=clear, lift_mm=lift, clear_after_mm=required,
                                        checks=direct),
                          limit='Offline rigid translation. No tape, deformation, hand, tool or cable manipulation.'))


