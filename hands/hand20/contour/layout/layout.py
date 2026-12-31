"""Palm layout: writes config/layout.json from a few chosen numbers, so every datum is derived, not typed twice."""
import json
import numpy as np
from . import frames as F
WRIST = 29.0
SPREAD_XY = dict(index=(-10.3, 28.5), middle=(-10.3, 46.5), ring=(10.3, 44.5), little=(12., 26.5))
SPREAD_FACE_Z, CRANK_R, ROD_Z = 11.5, 8.0, 14.45
DIP = dict(index=(-20.7, 9.6, -1), little=(30.8, 9.6, 1), middle=(-1.1, -10.4, 1), ring=(24.2, -10.4, 1))  # drum x, y, output sign on X
DIP_Z, DRUM_TO_FACE = dict(index=-1.6, little=-1.6, middle=-2.5, ring=-2.5), 1.8
PCB_C = (3.0, -2.0, 9.4)                 # centre x, y and underside z
def build():
    out = {'schema': 'contour.layout.v0.2', 'wrist_face_y': -WRIST, 'motors': {}, 'drums': {}, 'rods': {}, 'wires_palm': {}}
    N = F.frames()
    for d in F.FINGERS:
        side = F.CONFIG['digits'][d]['side']; pv = N[f'{d}_spread'][:3, 3]
        x, y = SPREAD_XY[d]; M = F.T((x, y, SPREAD_FACE_Z-9.55), (0, 1, 0), -90)       # +X output to world +Z
        out['motors'][f'{d}_spread'] = dict(T_palm_motor=M.round(9).tolist(), output='+Z')
        u = pv[:2]-[x, y]; L = float(np.hypot(*u)); n = np.array([-u[1], u[0]])/L*CRANK_R*(-1 if side > 0 else 1)
        out['rods'][d] = dict(length=round(L, 4), z=ROD_Z, crank_centre=[x, y], crank_pin=(np.array([x, y])+n).round(4).tolist(), carrier_pin=(pv[:2]+n).round(4).tolist(), radius=CRANK_R)
        dx, dy, s = DIP[d]; c = dx - s*(DRUM_TO_FACE+9.55); M = F.T((c, dy, DIP_Z[d])) if s > 0 else F.T((c, dy, DIP_Z[d]), (0, 0, 1), 180)
        out['motors'][f'{d}_dip'] = dict(T_palm_motor=M.round(9).tolist(), output='+X' if s > 0 else '-X')
        out['drums'][d] = dict(centre=[dx, dy, DIP_Z[d]], axis='X', pitch_radius=F.CONFIG['drum_radius'], face_x=dx-s*DRUM_TO_FACE)
        rd, w = F.CONFIG['drum_radius'], {}
        for name, sg in (('dorsal', 1), ('palmar', -1)):
            a = np.array([dy, DIP_Z[d]]); b = np.array([pv[1], pv[2]+sg*8.9]); v = b-a; D = np.hypot(*v)      # tangent from drum to the pivot point, YZ plane
            th = np.arctan2(v[1], v[0]); ph = np.arccos(rd/D); t = a + rd*np.array([np.cos(th+sg*ph), np.sin(th+sg*ph)])
            lane = {1: .35, -1: -.85} if d in ('index', 'little') else {1: .85, -1: -.35}                          # cable c0.1, local X from the drum centre
            w[name] = [[round(float(q), 4) for q in p] for p in ((dx+side*lane[sg], *t), (pv[0]+side*.3*sg, *b))]
        out['wires_palm'][d] = w
    out['pcb'] = dict(centre_xy=PCB_C[:2], underside_z=PCB_C[2], size=F.CONFIG['pcb']['size'],
                      plugs=[dict(ref=f'J{1+i+5*r}', centre=[PCB_C[0]+px, PCB_C[1]+py, PCB_C[2]+1.2+1.5]) for r, py in enumerate(F.CONFIG['pcb']['connector_y']) for i, px in enumerate(F.CONFIG['pcb']['connector_x'])])
    (F.ROOT/'config'/'layout.json').write_text(json.dumps(out, indent=1)); return out
if __name__ == '__main__':
    o = build(); print(json.dumps(o['rods'], indent=None)); print({k: v['centre'] for k, v in o['drums'].items()}); print(o['wires_palm'])
