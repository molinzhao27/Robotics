"""Estimate how far one joint axis can sit from the drive barrel, in mm radial.

    python centring.py
    python centring.py --cup 16.12 --barrel 15.99 --land 13.31 --root 13.18 --coax 0.03

Hole float is uniform over each clearance circle. Barrel to running axis runout is
unknown and excluded, so results are lower than the true axis error.
"""

import argparse

import numpy as np

THREAD = (1.496, 1.581)  # M1.6 6g major diameter range
HOLE = (1.90, 1.94)
POSITION = 0.025  # radial, Ø0.050 position zone on the mating part
GAIN = 0.10  # our limit for using a cup, less than half the hole float


def hole_worst():
    return (HOLE[1] - THREAD[0]) / 2 + POSITION + 0.005


def cup_worst(cup, barrel, land, root, coax):
    gaps = cup - barrel, land - root
    if min(gaps) <= 0:
        raise ValueError("Cup must slide freely over both diameters")
    return sum(gaps) / 2 + coax


def disc(rng, radius, n):
    angle = rng.uniform(0, 2 * np.pi, n)
    return (radius * np.sqrt(rng.random(n)))[:, None] * np.c_[np.cos(angle), np.sin(angle)]


def simulate(rotor=None, ear=None, n=200_000):
    """None means free screw holes. A number replaces that side's float by a centred limit."""
    rng = np.random.default_rng(20)
    total = np.zeros((n, 2))
    for limit in (rotor, ear):
        if limit is None:
            total += disc(rng, (np.mean(HOLE) - np.mean(THREAD)) / 2, n) + disc(rng, POSITION, n)
        else:
            total += disc(rng, limit, n)
    size = np.hypot(*total.T)
    return round(float(np.percentile(size, 95)), 3), round(float(size.max()), 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name, value, text in [
        ("cup", 16.05, "measured G2 bore"),
        ("barrel", 15.99, "measured drive barrel"),
        ("land", 13.25, "measured G2 land"),
        ("root", 13.18, "smaller measured adapter or arm root diameter"),
        ("coax", 0.015, "G2 bore to land axis offset, half the measured runout"),
    ]:
        parser.add_argument(f"--{name}", type=float, default=value, help=text)
    a = parser.parse_args()
    cup = cup_worst(a.cup, a.barrel, a.land, a.root, a.coax)
    print(f"Output side worst case   holes {hole_worst():.3f}   G2 {cup:.3f}")
    print("Whole joint p95 / max    holes only %.3f / %.3f" % simulate())
    print("                         G2, ears still free %.3f / %.3f" % simulate(rotor=cup))
    print("                         G2 and ears held to 0.05 %.3f / %.3f" % simulate(cup, 0.05))
    good = cup <= GAIN + 1e-9
    print("G2 is worth using" if good else f"REJECT this cup, above our {GAIN:.2f} limit")
    return int(not good)


if __name__ == "__main__":
    raise SystemExit(main())
