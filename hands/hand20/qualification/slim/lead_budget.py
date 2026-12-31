"""Judge one motor's lead space against Slim s0.2. All readings in mm.

    python lead_budget.py --height 12.00 --rear 1.70 --lead 0.45

height  tail gauge, bottom face to rail plane, measured with calipers
rear    gap from the straightedge down to the bare motor back
lead    gap from the straightedge down to the highest wire, joint or plug.
        If something lifts the straightedge, enter that amount as negative
bound   how far off these results may be in total, both ways
"""
import argparse
import math

EAR_TO_REAR, BUDGET, GAP = 10.30, 1.70, 0.40   # contract s0.2, checked in test_coupon
CODES = {'fits': 0, 'fails': 1, 'unresolved': 2}


def judge(height, rear, lead, bound=.08):
    """Compare the complete measured axial envelope, not just the lead.

    A printing error in the gauge cancels because height is measured.
    A fits verdict is this axial screen only, not installed-route or motor approval.
    """
    if not all(math.isfinite(v) for v in (height, rear, lead, bound)):
        raise ValueError('All readings and the bound must be finite')
    if bound <= 0:
        raise ValueError('Give a real measuring bound above zero')
    if not 11.5 < height < 12.5 or not 0 <= rear <= height or lead > height:
        raise ValueError('Measurement is not plausible, measure again')
    lead_top = height - lead
    top = max(height - rear, lead_top)
    allowed = EAR_TO_REAR + BUDGET - GAP
    if top + bound <= allowed + 1e-9:
        verdict = 'fits'
    elif top - bound > allowed + 1e-9:
        verdict = 'fails'
    else:
        verdict = 'unresolved'
    return {'verdict': verdict, 'ear_to_rear': round(height - rear, 3),
            'lead_above_rear': round(rear - lead, 3), 'lead_above_seat': round(lead_top, 3),
            'envelope_above_seat': round(top, 3),
            'gap_left': round(EAR_TO_REAR + BUDGET - top, 3),
            'tail_needed': round(top - EAR_TO_REAR + GAP, 3)}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    for name in ('height', 'rear', 'lead'):
        p.add_argument(f'--{name}', type=float, required=True)
    p.add_argument('--bound', type=float, default=.08)
    r = judge(**vars(p.parse_args()))
    print(f"{r['verdict'].upper()}: gap left {r['gap_left']:.2f}, needs {GAP:.2f}. "
          f"Rear zone this motor needs {r['tail_needed']:.2f}, Slim has {BUDGET:.2f}")
    print(f"motor back {r['ear_to_rear']:.2f} from the ears (nominal {EAR_TO_REAR:.2f}), "
          f"lead {r['lead_above_rear']:.2f} above it")
    return CODES[r['verdict']]


if __name__ == '__main__':
    raise SystemExit(main())
