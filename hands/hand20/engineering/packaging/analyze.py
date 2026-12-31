"""HAND20 baseline screening with simplified boxes. Writes results.json. About 30 s.

Use baseline_check.py for clearance of the real CAD. Mass lives in engineering/loads.
"""
import argparse
import json
import sys

import numpy as np

import clash
import hand as h
import thumb

IN, D, Env = h.IN, h.IN["drive"], h.IN["envelope"]


def crosscheck(path):
    sys.path.insert(0, path)
    from handcad import skeleton as s
    e = 0
    for n in IN["poses"]:
        p, t = h.pose(n), s.tips(n)
        for d in h.DIGITS:
            S, _, tip = h.chain(d, p[d])
            e = max(e, np.abs(tip - t[d]).max(), *(np.abs(S[i] - s.drive_frame(
                f"{d}_{h.SUFFIX[d][i]}", n)).max() for i in range(4)))
    return float(e)


def widths():
    front, rear = Env["rotor_x"][1], -Env["rear_x"][0]
    stacks = {"bare motor, no wires or arm": 19.1, "contract v1": front + rear,
              "one-piece arm root, same rear": 12.05 + rear,
              "one-piece root + 1.5 rear tail (needs sample)": 12.05 + 11.05,
              "18 x 22 sensitivity motor, contract extras": front + rear + 2.9}
    out = {}
    for k, w in stacks.items():
        out[k] = dict(stack=round(w, 2), gap_at_27=round(27 - w, 2),
                      pitch_for_two_1mm_covers_plus_1mm_air=round(w + 3, 2),
                      covered_finger_width=round(w + 2, 2),
                      vs_personal_middle_pip=round((w + 2) / 20.4, 2),
                      knuckle_breadth_covered=round(81 + w + 2, 1))
    # largest bare stack that would fit unchanged personal pitch and width
    out["max_stack_for_personal"] = dict(
        by_tightest_pitch=round(min(IN["personal"]["pitch"]) - 3, 1),
        by_pip_width=[round(w - 2, 1) for w in IN["personal"]["pip_width"]],
        scale_so_contract_stack_matches_width=round((front + rear + 2) / 20.4, 2))
    return out


def adduction():
    """How far one finger can close toward its neighbour before the boxes, which include the
    reserved 3.15 rear wire zone, come within 0.4. baseline_check has the real solids."""
    out = {}
    for flex in (0, 45, 80):
        for a, b in zip(h.FINGERS, h.FINGERS[1:]):
            def gap(x):
                p = {a: [x, flex, 0, 0], b: [0, flex, 0, 0]}
                r = [c for c in clash.check(p, digits=(a, b)) if c[2].split("_")[0] != c[3].split("_")[0]]
                return r[0][0] if r else 9
            lo, hi = -2.0, 18.0
            if gap(hi) >= .4:
                out[f"{a}-{b}@mcp{flex}"] = 18.0
                continue
            for _ in range(8):
                m = (lo + hi) / 2
                lo, hi = (m, hi) if gap(m) >= .4 else (lo, m)
            out[f"{a}-{b}@mcp{flex}"] = round(lo, 1)
    return out


def poses():
    out = {}
    for n in IN["poses"]:
        r = clash.check(h.pose(n))
        x = [c for c in r if c[2].split("_")[0] != c[3].split("_")[0]]
        out[n] = dict(min_cross_digit=x[0] if x else ">3", min_same_digit=next(
            (c for c in r if c[2].split("_")[0] == c[3].split("_")[0]), ">3"))
    return out


def flex_limits():
    """First flexion (5 deg steps) where adjacent links of one digit come within 0.4."""
    out = {}
    for d in ("middle", "little", "thumb"):
        for j in (1, 2, 3):
            for a in range(80, 141, 5):
                q = [0, 0, 0, 0]
                q[j] = a
                r = clash.check({d: q}, digits=(d,))
                if r and r[0][0] < .4:
                    break
            out[f"{d}_{h.SUFFIX[d][j]}"] = dict(limit=float(h.limits(d)[j][1]), first_under_0p4=a)
    return out


def personal_fit():
    ref = IN["personal"]["tips"]
    return {n: {d: np.round(h.chain(d, IN["poses"][n][d])[2] - ref[n][d], 1).tolist() for d in h.DIGITS}
            for n in ref}


def loads(digit, q, p, F):
    """Per joint: drive torque and overturning moment (N m), radial force (N)."""
    S, L, _ = h.chain(digit, q)
    out = []
    for i, s in enumerate(S):
        ax = s[:3, 0] if i == 0 else -s[:3, 0]
        o = s[:3, 3] + s[:3, 0] * Env["barrel_x"][1]      # at the output face
        M = np.cross(p - o, F) / 1000
        out.append((abs(M @ ax), np.linalg.norm(M - (M @ ax) * ax), np.linalg.norm(F - (F @ ax) * ax)))
    return np.array(out)


def forces(pinches):
    out = {}
    for f, z, r in pinches:
        if z != -23 or not r:
            continue
        q = r[0]["q"]
        a, b = h.chain(f, q[:4]), h.chain("thumb", q[4:])
        ca, cb = thumb.sphere(a[1][3], h.lengths(f)[2])[0], thumb.sphere(b[1][3], h.lengths("thumb")[2])[0]
        u, c = (ca - cb) / np.linalg.norm(ca - cb), (ca + cb) / 2
        A, B = loads(f, q[:4], c, u), loads("thumb", q[4:], c, -u)
        t = max(A[:, 0].max(), B[:, 0].max())
        out["pinch_" + f] = dict(
            N_at_rated=round(D["rated_Nm"] / t, 1), N_at_peak=round(D["peak_Nm"] / t, 1),
            limiting=(f"{f}_{h.SUFFIX[f][A[:, 0].argmax()]}" if A[:, 0].max() > B[:, 0].max()
                      else f"thumb_{h.SUFFIX['thumb'][B[:, 0].argmax()]}"),
            overturn_Nm_at_5N=round(5 * max(A[:, 1].max(), B[:, 1].max()), 2))
    for d in ("middle", "little", "thumb"):
        _, _, tip = h.chain(d, [0] * 4)
        S = h.chain(d, [0] * 4)[0]
        lat = S[3][:3, 0] if d == "thumb" else np.array([1., 0, 0])
        pal = -S[3][:3, 2]
        o, l = loads(d, [0] * 4, tip, pal), loads(d, [0] * 4, tip, lat)
        out["straight_" + d] = dict(
            palmar_N_rated=round(D["rated_Nm"] / o[:, 0].max(), 1),
            palmar_N_peak=round(D["peak_Nm"] / o[:, 0].max(), 1),
            side_5N_overturn_Nm=np.round(5 * l[:, 1], 2).tolist(),
            palmar_5N_overturn_Nm=np.round(5 * o[:, 1], 2).tolist())
    return out


def bearing():
    """Illustrative only. OEM bearing is unknown. Shows sensitivity, not capacity."""
    out = {}
    for M in (0.25, 0.5, 1.0):
        out[f"{M} Nm"] = {f"two rows {s} mm apart": round(1000 * M / s) for s in (2, 4, 8)}
        out[f"{M} Nm"]["outboard support 22 mm away"] = round(1000 * M / 22)
    # Tilt from internal play acting over a support span; tip sag at 100 mm
    out["tip_play_mm_at_100"] = {f"play {p} um, span {s}": round(p / 1000 / s * 100, 2)
                                 for p in (5, 10, 20) for s in (4, 8, 22)}
    out["backlash_tip_mm"] = {d: round(sum(np.radians(3 / 60) * x for x in
                              np.cumsum(h.lengths(d)[::-1])), 2) for d in ("middle", "thumb")}
    # five M1.6 rotor screws, class 70 stainless, 60% of 0.2% proof preload
    pre, mu, n, r = 0.6 * 450 * 1.27, 0.15, 5, 5.1e-3
    out["rotor_screws"] = dict(preload_N=round(pre), friction_torque_Nm=round(mu * pre * n * r, 2),
                               tension_N_at_0p5_Nm_overturn=round(2 * 0.5 / (n * r)),
                               ear_edge_wall_mm=round(10.745 - 9.6 - 0.8, 2))
    return out


def electrical_context():
    """Products of published numbers. Neither is an operating limit or a heat estimate."""
    return dict(
        input_product_W_if_1p5A_is_dc_supply=D["V"] * D["rated_A"],
        output_product_W_if_rated_torque_and_speed_coincide=round(
            D["rated_Nm"] * D["rated_rpm"] * np.pi / 30, 1),
        heat_W=None, temperature_rise=None, approved_current_A=None, approved_duty=None,
        see="electronics/limits.md")


def rear_space():
    res = Env["rear_x"][1] - Env["rear_x"][0]
    return dict(reserved=round(res, 2), local_pigtail_estimate=1.6, round_bundle=2.4, flat_loom=0.8,
                with_round=round(res - 4.0, 2), with_flat=round(res - 2.4, 2))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--handcad", help="hand20 dir to cross-check kinematics against")
    a = ap.parse_args()
    pin = thumb.run(zs=(-23, -21, -19, -15), n=12)
    out = dict(widths=widths(), poses=poses(), adduction_deg=adduction(), rear_space=rear_space(),
               flex_limits=flex_limits(), tip_error_vs_personal=personal_fit(),
               thumb=[dict(finger=f, cmc_z=z, best=r[0] if r else None) for f, z, r in pin],
               forces=forces(pin), bearing=bearing(), electrical_context=electrical_context())
    if a.handcad:
        out["kinematics_error_mm"] = crosscheck(a.handcad)
    h.HERE.joinpath("results.json").write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=None))
