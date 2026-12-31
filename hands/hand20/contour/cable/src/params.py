"""Cable drive parameters. A1 datums come from a1_digit; everything named here is owned by contour/cable. mm, N, deg."""
import json
import os
from pathlib import Path
import a1_digit as A1

# --- Interchangeable wire / groove variants ------------------------------------------------------------------
# Practical verified stock-SKU baseline: 'ss045' = bare 0.45 mm 6x19-WSC (7x19) stainless steel, GROOVE_R = 0.24.
#   - Carl Stahl SE000022 (316 SS, 145 N MBL) / Strand CB-0018-719-CS (316 SS 146.8 N; 304 SS 164.6 N).
#   - Bare ONLY: PA12-coated 0.45->0.61 mm exceeds the 0.60 mm lane pitch.
# Custom OEM qualification path: 'w035' = 0.35 mm stranded tungsten 6x19-WSC, GROOVE_R = 0.185.
#   - Preserves the baseline 0.35 world reproducibly. UNVERIFIED: no public stock-SKU MBL or supplier CBOS
#     fatigue curve; custom OEM RFQ + bench pull/CBOS qualification required. NEVER substitute solid W wire.
VARIANTS = {
    'ss045': dict(
        name='ss045',
        label='0.45 mm bare 6x19-WSC (7x19) stainless steel [practical verified stock-SKU baseline]',
        cable_key='stainless 316 6x19-WSC 0.45',
        wire=0.45,
        groove_r=0.240,        # 1.067 x wire radius (Carl Stahl 0.53*d = 0.2385 mm)
        eye_hole=0.300,        # Ø0.60 mm bore (+0.15 mm diametral clearance on bare 0.45 wire)
        wire_slot_r=0.275,     # Ø0.55 mm entry slots at drum, palmar tip anchor, and slider
        qualification='stock_sku_verified_mbl_no_cbos_claim',
    ),
    'w035': dict(
        name='w035',
        label='0.35 mm stranded tungsten 6x19-WSC [custom OEM qualification path only]',
        cable_key='tungsten 6x19-WSC 0.35 (UNVERIFIED custom OEM)',
        wire=0.35,
        groove_r=0.185,        # 1.057 x wire radius
        eye_hole=0.250,        # Ø0.50 mm bore (+0.15 mm diametral clearance on 0.35 wire)
        wire_slot_r=0.225,     # Ø0.45 mm entry slots at drum, palmar tip anchor, and slider
        qualification='custom_oem_unverified_qualification_only',
    ),
}
DEFAULT_VARIANT = 'ss045'
WIRE_VARIANT = DEFAULT_VARIANT
CABLES = {
    'A1 stainless 7x7 0.54 (disqualified D:d)': dict(
        d=.54, mbf=235., area=.1374, E_eff=90e3, E_wire=193e3, M_mult=9, Dd=(42, 30),
        verified=True, sku='Carl Stahl SE000006'),
    'stainless 316 6x7-WSC 0.45 (disqualified D:d)': dict(
        d=.45, mbf=151., area=.096, E_eff=90e3, E_wire=193e3, M_mult=9, Dd=(42, 30),
        verified=True, sku='Carl Stahl SE000005 / Strand CB-0018-707-CS'),
    'stainless 316 6x19-WSC 0.45': dict(
        d=.45, mbf=145., area=.81/7.93, E_eff=90e3, E_wire=193e3, M_mult=15, Dd=(24, 18),
        verified=True, sku='Carl Stahl SE000022 / Strand CB-0018-719-CS'),
    'stainless 304 7x19 0.457': dict(
        d=.457, mbf=164.6, area=.81/7.93, E_eff=90e3, E_wire=193e3, M_mult=15, Dd=(24, 18),
        verified=True, sku='Strand CB-0018-719-CS (304)'),
    'Vectran 12-strand 0.419 (PU coated)': dict(
        d=.419, mbf=222., mbf_unspliced=249., area=.098, E_eff=75e3, E_wire=75e3, M_mult=None, Dd=None,
        verified=True, sku='Cortland Vectran 12-Strand 0.0165"'),
    'tungsten 6x19-WSC 0.35 (UNVERIFIED custom OEM)': dict(
        d=.35, mbf=180., area=1.30/19.25, E_eff=240e3, E_wire=405e3, M_mult=15, Dd=(24, 18),
        verified=False, sku='Custom OEM RFQ only (FWM / Strand / Asahi / Sava); no stock MBL or CBOS curve'),
}                                                  # Dd: CMA/Cablecraft preferred and absolute minimum for 7x7, 7x19
for c in CABLES.values(): c['AE'] = c['area']*c['E_eff']
WIRE = VARIANTS[DEFAULT_VARIANT]['wire']
CABLE = VARIANTS[DEFAULT_VARIANT]['cable_key']
GROOVE_R = VARIANTS[DEFAULT_VARIANT]['groove_r']
EYE_HOLE = VARIANTS[DEFAULT_VARIANT]['eye_hole']
WIRE_SLOT_R = VARIANTS[DEFAULT_VARIANT]['wire_slot_r']


def set_variant(name: str = DEFAULT_VARIANT) -> dict:
    """Switch active wire/groove variant ('ss045' or 'w035') cleanly at runtime."""
    global WIRE_VARIANT, WIRE, CABLE, GROOVE_R, EYE_HOLE, WIRE_SLOT_R
    if name not in VARIANTS:
        raise ValueError(f"Unknown wire variant {name!r}; expected one of {tuple(VARIANTS)}")
    v = VARIANTS[name]
    WIRE_VARIANT = name
    WIRE = v['wire']
    CABLE = v['cable_key']
    GROOVE_R = v['groove_r']
    EYE_HOLE = v['eye_hole']
    WIRE_SLOT_R = v['wire_slot_r']
    return v


if os.environ.get('CONTOUR_CABLE_VARIANT'):
    set_variant(os.environ['CONTOUR_CABLE_VARIANT'])

RIM = .35                                          # rim above wire centre, as A1, so A1 envelopes hold
# --- lanes, digit frame x. Mean of D and P1 sits on the spread axis
PITCH = .60
X_D, X_P1, X_P2 = -6.2, -6.8, -7.4
WHEEL_X = (-7.95, -5.75)
CROSS_L = 3.44                                     # arc length of the crossover, lateral radius about 4 (static)
CHEEK_X = (-9.5, -8.30)
EYE_R, EYE_HALF = 5.3, 1.9                         # spread eyelet: lip surface radius, half length (EYE_HOLE set by variant)
SHOE_R = 5.5                                       # wire centreline radius (|Z|=8.65 is wire centre; surface R=5.5-WIRE/2)
# --- torque dowels (dorsal only; palmar dowel deleted due to clash, per contour-gears.md)
DOWEL_D = 2.0
DOWEL_X = -1.60
DOWEL_MCP_Z = (-1.0, 5.0)                          # length 6 mm in proximal frame
DOWEL_PIP_Z = (-1.0, 4.0)                          # length 5 mm in middle frame
# --- drum (palm motor), x from the spread axis plane
DRUM_R = A1.R_DRUM
DRUM_WRAP_MIN = 25.                                # least wrap left ahead of each stop
# --- fingertip with serviceable +X side adjuster (unbroken dorsal nail surface)
TIP_R = A1.R_DIP; TIP_X = (-7.6, -5.7)
TIP_P_ANCHOR = 120.                                # P stop, deg from palmar tangent round the distal side
TIP_D_EXIT = 36.                                   # D leaves wheel downward into internal guide below nail bed
STOP_D, STOP_L, STOP_BORE = 1.3, 2.6, 1.4          # swaged stop, supplier to confirm
TENSION_STROKE = 3.2
PRETENSION = 25.                                   # N nominal pretension per strand
MOTOR_LIMIT = .277                                 # N m at the DIP motor = 0.21 N m at the DIP joint
KEEPER_D = 1.0; KEEPER_R = RIM + .1 + KEEPER_D/2    # keeper pin centre above pitch radius: pin 0.1 off the rim
# Side-access transverse tensioner (bay coords: v along wire exit from DIP wheel, n normal to bay plane, x along +X):
# Dorsal wire runs straight at x=X_D from v=0..v_turn, turns 90 deg around static R=4.0 guide to +X at v=v_wire,
# then terminates in a slider pulled toward +X by an M1.6 screw accessible from the +X side face (no nail removal).
BAY = dict(
    tilt=TIP_D_EXIT,
    bend_r=4.0,
    v_turn=5.0,                                    # straight lead-in from DIP wheel to 90 deg guide
    v_wire=9.0,                                    # v_turn + bend_r: wire axis in transverse slider
    v_screw=11.1,                                  # parallel M1.6 draw-screw axis in slider
    x_start=-2.0,                                  # slider left face at zero tension (x_end_bend = -6.2 + 4.0 = -2.2)
    slider=(3.2, 4.2, 2.4),                        # (sx along X, sv along v, sn along n)
    plate_x=(4.5, 5.7),                            # removable +X side retainer / thrust plate (1.2 mm thick)
    access_side='+X',
)
DRUM_X = (-1.3, 1.75)                              # v0.1 envelope, +x = motor side in drum frame
DRUM_NEAR, DRUM_FAR = .85, -.35                    # groove x from drum centre: motor side, open side

_I = Path(__file__).resolve().parents[1]/'inputs'
PROFILE, LAYOUT, POSES = (json.loads((_I/f'{n}.json').read_text()) for n in ('profile', 'layout', 'poses'))
FINGERS = ('index', 'middle', 'ring', 'little')


def radii(d): return A1.R_MCP[d], A1.R_PIPD[d], A1.R_DIP
def side(d): return PROFILE['digits'][d]['side']


def limits(d):
    """Local signs: spread is flipped for a mirrored finger, where local -X is the wire side."""
    L = PROFILE['limits']; s = sorted(side(d)*v for v in L['spread'][d])
    return dict(spread=tuple(s), mcp=tuple(L['mcp'][d]), pip=tuple(L['pip']), dip=tuple(L['dip']))


def drum(d):
    """Drum centre in the neutral MCP frame, and +1 or -1 for the motor on local +X or -X."""
    c, m = LAYOUT['drums'][d]['centre'], PROFILE['digits'][d]['mcp']; s = side(d)
    return (s*(c[0]-m[0]), c[1]-m[1], c[2]-m[2]), s*(1 if LAYOUT['drums'][d]['face_x'] > c[0] else -1)


def drum_groove(d, strand):
    """Groove x from drum centre, local. D takes the local +X groove so the strands never cross."""
    m = drum(d)[1]; return m*(DRUM_NEAR if (m > 0) == (strand == 'D') else DRUM_FAR)


CROSS_MARGIN = 5.                                  # least angle from a crossover end to a wire touch point
LITTLE_WHEEL_MAX = 294.                            # deg, little MCP wheel. One full turn cannot carry more. See route.clock
LIP_R, LIP_GAP, LIP_BACK = 5.3, .03, 1.15          # dorsal hold-down lip: radius, gap to a seated wire, distance behind the wheel touch point
D_RIM = -.02                                       # rim beside the dorsal lane stops at wire centre so the lip can reach the wire
LIP_CRADLE = .12                                   # how far the lip grips down past the top of the wire
