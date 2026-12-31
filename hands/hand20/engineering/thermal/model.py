"""HAND20 lumped-parameter heat model. Standard library only.

One four-axis digit plus one fifth of the palm: at most 13 nodes. All five digits are
assumed identical and equally loaded. Every number is a sensitivity case, not a
rating, limit or permission to power anything.

    python3 -B model.py          compare results.md and diagnostic.svg with a fresh run
    python3 -B model.py --write  regenerate them from assumptions.json
"""
import argparse
import json
import math
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent
A = json.loads((HERE / "assumptions.json").read_text())
F, U = A["fixed"], A["uncertain"]
SIGMA = 5.670374e-8
CONFIGS = ("exposed", "textile", "textile_foam", "silicone", "textile_blocked")
JOINTS = ("base", "mcp", "pip", "dip")


def nominal():
    return {k: v[1] for k, v in U.items()}


def draw(rng):
    """Independent uniform or log-uniform draw over each stated range."""
    out = {}
    for k, (lo, _, hi, how) in U.items():
        out[k] = math.exp(rng.uniform(math.log(lo), math.log(hi))) if how == "log" else rng.uniform(lo, hi)
    return out


def h_conv(dT, D, T_film_C):
    """Churchill-Chu natural convection, long horizontal cylinder."""
    dT = max(abs(dT), 0.05)
    nu, al = F["nu_air_m2_s"], F["alpha_air_m2_s"]
    ra = 9.80665 / (T_film_C + 273.15) * dT * D**3 / (nu * al)
    nusselt = (0.60 + 0.387 * ra**(1/6) / (1 + (0.559 / (nu / al))**(9/16))**(8/27))**2
    return nusselt * F["k_air_W_mK"] / D


def h_rad(Ts_C, Ta_C, eps):
    s, a = Ts_C + 273.15, Ta_C + 273.15
    return eps * SIGMA * (s*s + a*a) * (s + a)


def solve(M, b):
    """Gaussian elimination. The matrix is diagonally dominant, so no pivoting."""
    n = len(b)
    for i in range(n):
        for r in range(i + 1, n):
            if M[r][i]:
                f = M[r][i] / M[i][i]
                for c in range(i, n):
                    M[r][c] -= f * M[i][c]
                b[r] -= f * b[i]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (b[i] - sum(M[i][c] * x[c] for c in range(i + 1, n))) / M[i][i]
    return x


class Net:
    def __init__(self):
        self.names, self.C, self.links, self.sinks = [], [], [], []

    def node(self, name, capacity):
        self.names.append(name)
        self.C.append(capacity)
        return len(self.names) - 1

    def link(self, i, j, G):
        self.links.append((i, j, G))

    def sink(self, i, area, D, eps):
        self.sinks.append((i, area, D, eps))

    def matrix(self, T, p):
        n, Ta = len(T), p["ambient_C"]
        M, b = [[0.0] * n for _ in range(n)], [0.0] * n
        for i, j, G in self.links:
            M[i][i] += G
            M[j][j] += G
            M[i][j] -= G
            M[j][i] -= G
        for i, area, D, eps in self.sinks:
            h = p["h_mult"] * h_conv(T[i] - Ta, D, (T[i] + Ta) / 2) + h_rad(T[i], Ta, eps)
            M[i][i] += h * area
            b[i] += h * area * Ta
        return M, b


def cover(p, config, area_in, area_out):
    """Resistance K/W from a warm body to the outer face of the cover."""
    k_air = F["k_air_W_mK"]
    gap = p["silicone_gap_mm" if config == "silicone" else "gap_mm"] / 1000
    # Trapped air conducts; radiation across the gap is limited by the metal side.
    R = 1 / ((k_air / gap + 6 * p["eps_metal"]) * area_in)
    layers = {"textile": [("textile_mm", "textile_k")],
              "textile_blocked": [("textile_mm", "textile_k")],
              "textile_foam": [("textile_mm", "textile_k"), ("foam_mm", "foam_k")],
              "silicone": [("silicone_mm", "silicone_k")]}[config]
    for t, k in layers:
        R += p[t] / 1000 / (p[k] * (area_in + area_out) / 2)
    return R


def build(p, config):
    """Node order: wN, cN (winding+drive hot spot, case+adjacent metal), sN (cover outer face)."""
    net, w, c, s = Net(), [], [], []
    bare = config == "exposed"
    open_fraction = p["f_blocked" if config == "textile_blocked" else "f_open"]
    eps = {"exposed": p["eps_metal"], "silicone": p["eps_silicone"]}.get(config, p["eps_textile"])
    for j, name in enumerate(JOINTS):
        w.append(net.node(f"w_{name}", p["C_winding"]))
        c.append(net.node(f"c_{name}", p["C_case"]))
        net.link(w[j], c[j], 1 / p["R_winding_case"])
    palm = net.node("palm", p["C_palm"])
    palm_s = net.node("s_palm", 0.5 if bare else 4.0)
    palm_area = F["palm_area_share_mm2"] * 1e-6 * p["area_mult"]
    wall = p["R_palm_wall"] + (0 if bare else cover(p, config, palm_area, palm_area))
    net.link(palm, palm_s, 1 / wall)
    net.sink(palm_s, palm_area * open_fraction, F["D_palm_m"], p["eps_plastic"] if bare else eps)
    # Base motor sits inside the palm: metal seat to frame, inside air to skin, four thin copper leads.
    wire_G = 400 * 4 * 0.081e-6 / F["segment_length_m"][0]
    net.link(c[0], palm, 1 / p["R_base_palm"] + wire_G)
    net.link(c[0], palm_s, 1 / p["R_base_air"])
    s.append(palm_s)
    for j in range(1, 4):
        net.link(c[j-1], c[j], 1 / p["R_link"])
        area_in = p["bare_area_mm2"] * 1e-6
        if bare:
            s.append(c[j])
            net.sink(c[j], area_in * open_fraction, F["D_exposed_m"], eps)
        else:
            area_out = F["segment_area_mm2"][j] * 1e-6 * p["area_mult"]
            node = net.node(f"s_{JOINTS[j]}", 3.0 if config == "silicone" else 1.2)
            net.link(c[j], node, 1 / cover(p, config, area_in, area_out))
            net.sink(node, area_out * open_fraction, F["D_covered_finger_m"], eps)
            s.append(node)
    net.w, net.c, net.s, net.palm = w, c, s, palm
    return net


def harness(p, amps, wiring):
    """In-hand copper heat for one digit from DC bus currents only.

    Returns (palm_W, [W next to each joint case], tether_W outside the hand).
    'bus' is a shared trunk with taps; 'direct' gives each drive its own pair.
    Neither is a wiring assignment: drive pads and pass-through are unknown.
    """
    r, rc, rt = p["wire_ohm_per_m"], p["contact_ohm"], p["tap_ohm"]
    lengths, joint, palm, tether = F["segment_length_m"], [0.0] * 4, 0.0, 0.0
    if wiring == "bus":
        total = sum(amps)
        tether = total**2 * 2 * 0.5 * r
        palm = total**2 * 4 * rc
        for i, L in enumerate(lengths):
            current = sum(amps[i:])
            heat = current**2 * (2 * L * r + rt)
            if i:
                joint[i] += heat
            else:
                palm += heat
    else:
        for i, amp in enumerate(amps):
            tether += amp**2 * 2 * 0.5 * r
            palm += amp**2 * (4 * rc + 2 * lengths[0] * r)
            for k in range(1, i + 1):
                joint[k] += amp**2 * 2 * lengths[k] * r
    return palm, joint, tether


def copper(p, torque, T_w):
    """Holding copper loss from output torque, via an assumed motor constant."""
    motor_torque = torque / (F["gear_ratio"] * p["eta_hold"])
    return motor_torque**2 / p["Km2_Nm2_per_W"] * (1 + F["copper_alpha_per_K"] * (T_w - 25))


def powers(net, p, load, T, wiring):
    """load: powered, torque[4] (holding), loss[4] fixed W, mech[4] W leaving the hand."""
    q = [0.0] * len(T)
    if not load.get("powered", True):
        return q
    amps = []
    for j in range(4):
        if "loss" in load:
            winding, idle = load["loss"][j], 0.0
        else:
            winding, idle = copper(p, load.get("torque", (0,)*4)[j], T[net.w[j]]), p["P_idle_W"]
        q[net.w[j]] += winding
        q[net.c[j]] += idle
        amps.append((winding + idle + load.get("mech", (0,)*4)[j]) / F["bus_V"])
    palm, joint, _ = harness(p, amps, wiring)
    q[net.palm] += palm
    for j in range(1, 4):
        q[net.c[j]] += joint[j]
    return q


def steady(net, p, load, wiring="bus"):
    T = [p["ambient_C"] + 10.0] * len(net.names)
    for _ in range(200):
        M, b = net.matrix(T, p)
        q = powers(net, p, load, T, wiring)
        new = solve(M, [x + y for x, y in zip(b, q)])
        if max(new) > 1000:
            return [math.inf] * len(T)
        delta = max(abs(x - y) for x, y in zip(new, T))
        T = [0.3 * y + 0.7 * x for x, y in zip(new, T)]
        if delta < 1e-5:
            return T
    return [math.inf] * len(T)


def transient(net, p, segments, wiring="bus", dt_min=0.5, dt_max=10.0, growth=0.05):
    """Implicit Euler. Step grows after each load change. Yields (t, T, segment index)."""
    T = [p["ambient_C"]] * len(net.names)
    t = 0.0
    yield t, T, 0
    for index, (duration, load) in enumerate(segments):
        done = 0.0
        while done < duration - 1e-9:
            dt = min(max(dt_min, growth * done), dt_max, duration - done)
            M, b = net.matrix(T, p)
            q = powers(net, p, load, T, wiring)
            for i, C in enumerate(net.C):
                M[i][i] += C / dt
                b[i] += q[i] + C / dt * T[i]
            T = [min(x, 2000.0) for x in solve(M, b)]
            done += dt
            t += dt
            yield t, T, index


def hot(net, p, T):
    """Hottest rise above ambient: winding, case, outer surface."""
    Ta = p["ambient_C"]
    return tuple(max(T[i] for i in group) - Ta for group in (net.w, net.c, net.s))


def quantile(values, q):
    v = sorted(values)
    x = q * (len(v) - 1)
    i = int(x)
    return v[i] if x == i or v[i] == v[i+1] else v[i] + (x - i) * (v[i+1] - v[i])


def band(values):
    return tuple(quantile(values, q) for q in (0.05, 0.5, 0.95))


def fmt_K(x):
    return ">125" if x > 125 else f"{x:.0f}"


def cell(values):
    lo, mid, hi = band(values)
    return f"{fmt_K(mid)} ({fmt_K(lo)}–{fmt_K(hi)})"


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    return "\n".join(out + ["| " + " | ".join(str(x) for x in r) + " |" for r in rows])


# Holding demand from slim/loads/results/joints.csv, pose neutral, hold_at_2N_Nm: straight middle
# finger, 2 N on the pad, worst wrist direction. test_slim_case.py checks these against that file.
PROBE_2N = (0.0, 0.239, 0.099, 0.036)
IDLE = {}
OFF = {"powered": False}
REST = 5400  # s simulated after the load is removed


def scenarios():
    """name -> (segments, index of the first segment counted as recovery)."""
    hold = {"torque": PROBE_2N}
    return {
        "S1 powered, holding nothing, 60 min": ([(3600, IDLE), (REST, OFF)], 1),
        "S2 2 N hold, 10 s in every 60 s, 20 min": ([(10, hold), (50, IDLE)] * 20 + [(REST, OFF)], 40),
        "S3 2 N hold, 5 min continuous": ([(300, hold), (REST, OFF)], 1),
        "S4 0.35 N·m at MCP and PIP, 30 s": ([(30, {"torque": (0, .35, .35, 0)}), (REST, OFF)], 1),
        "S5 0.9 N·m at MCP, 2 s": ([(2, {"torque": (0, .9, 0, 0)}), (REST, OFF)], 1),
        "S6 S3 but left powered afterwards": ([(300, hold), (REST, IDLE)], 1),
    }


def run_scenario(p, config, segments, first_recovery):
    net = build(p, config)
    peak, start, back = [0.0, 0.0, 0.0], None, None
    for t, T, index in transient(net, p, segments):
        rise = hot(net, p, T)
        peak = [max(a, b) for a, b in zip(peak, rise)]
        if index >= first_recovery:
            if start is None:
                start = previous
            if back is None and max(rise) <= 5:
                back = t - start
        previous = t
    return peak, (back if back is not None else math.inf)


def ensemble():
    rng = random.Random(A["seed"])
    return [draw(rng) for _ in range(A["samples"])]


def rating_rows():
    """Rated-point arithmetic, and the related bare DQ1508 drawing applied as an analogy."""
    w_out = F["rated_torque_Nm"] * F["rated_rpm"] * 2 * math.pi / 60
    n_motor = F["rated_rpm"] * F["gear_ratio"]
    tau_stall, n0 = 0.019, 18000
    return {
        "output_W": w_out,
        "motor_rpm_rated": n_motor,
        "motor_rpm_max": F["max_rpm"] * F["gear_ratio"],
        "dq_line_torque_at_rated_speed": tau_stall * (1 - n_motor / n0),
        "dq_line_output_at_rated_speed": tau_stall * (1 - n_motor / n0) * F["gear_ratio"],
        "dq_line_torque_at_10000": tau_stall * (1 - 10000 / n0),
        "dq_rated_out_W": 0.008 * 10000 * 2 * math.pi / 60,
        "dq_rated_in_W": 24 * 0.72,
        "dq_Km2_rated": 0.008**2 / (24 * 0.72 - 0.008 * 10000 * 2 * math.pi / 60),
        "dq_Km2_stall": tau_stall**2 / (24 * 2.0),
        "gear_eta_needed_rated": F["rated_torque_Nm"] / (F["gear_ratio"] * 0.008),
        "gear_eta_needed_max": F["max_torque_Nm"] / (F["gear_ratio"] * tau_stall),
    }


def conventions():
    """Per-drive input and heat at the listed 0.35 N·m, 150 rpm under different readings of the data."""
    out = rating_rows()["output_W"]
    return [("1.5 A is DC supply current at that point", 36.0, 36.0),
            ("DQ1508 analogy, 0.72 A DC", 0.72 * 24, 0.72 * 24),
            ("Assumed wire-to-shaft efficiency 55% down to 20%", out / 0.55, out / 0.20)]


def report():
    R, out = rating_rows(), []
    add = out.append
    samples = ensemble()
    nom = nominal()
    add("# HAND20 thermal model results\n")
    add("Generated by `python3 -B model.py --write`. Do not edit by hand. **Modelled, not measured.** "
        "Temperatures are rises above ambient in kelvin (same size as °C steps). Each cell is the median "
        f"(5th–95th percentile) of {A['samples']} draws over the ranges in `assumptions.json`. The percentiles "
        "describe those chosen ranges, not real probability. No row is a limit or an approved operation.\n")

    add("## 1. Listed rating against itself\n")
    add(table(["Quantity", "Value"], [
        ["Shaft power if 0.35 N·m and 150 rpm happen together", f"{R['output_W']:.2f} W"],
        ["Motor speed at 150 / 200 rpm through 100:1", f"{R['motor_rpm_rated']} / {R['motor_rpm_max']} rpm"],
        ["Bare DQ1508 rated / no-load speed", "10000 / 18000 rpm"],
        ["DQ1508 straight speed–torque line at 10000 rpm (its rating is 0.008 N·m)", f"{R['dq_line_torque_at_10000']*1000:.1f} mN·m"],
        ["Same line at 15000 rpm", f"{R['dq_line_torque_at_rated_speed']*1000:.1f} mN·m"],
        ["J1506 output that allows at 150 rpm with a lossless gear", f"{R['dq_line_output_at_rated_speed']:.3f} N·m (rating: 0.35)"],
        ["Gear efficiency needed for 0.35 N·m at DQ1508 rated torque", f"{R['gear_eta_needed_rated']:.0%}"],
        ["Gear efficiency needed for 0.9 N·m at DQ1508 stall torque", f"{R['gear_eta_needed_max']:.0%}"],
        ["DQ1508 input / output / heat at its own rated point, if 0.72 A is DC", f"{R['dq_rated_in_W']:.1f} / {R['dq_rated_out_W']:.1f} / {R['dq_rated_in_W']-R['dq_rated_out_W']:.1f} W"],
        ["Torque²/heat from DQ1508 rated point and from its stall figures", f"{R['dq_Km2_rated']:.1e} and {R['dq_Km2_stall']:.1e} N²m²/W"],
    ]))

    add("\n## 2. Heat per drive at the listed point, by reading of the data\n")
    rows = [[name, f"{lo:.1f}" if lo == hi else f"{lo:.0f}–{hi:.0f}",
             f"{lo-R['output_W']:.1f}" if lo == hi else f"{lo-R['output_W']:.0f}–{hi-R['output_W']:.0f}",
             f"{lo/24:.2f}" if lo == hi else f"{lo/24:.2f}–{hi/24:.2f}"] for name, lo, hi in conventions()]
    rows.append(["1.5 A is motor phase current", "not derivable", "needs phase resistance, iron and drive loss", "not derivable"])
    add(table(["Reading", "Input W", "Heat W", "DC bus A"], rows))
    add("\nIf 1.5 A is phase current, copper loss alone is 3·I²·R for an rms value or 1.5·I²·R for a peak "
        "value (R per phase). For a purely illustrative R of 1 to 6 Ω that spans "
        f"{1.5*1.5**2*1:.1f} to {3*1.5**2*6:.1f} W. Phase current is never used as bus current in this model.")

    add("\n**Holding copper loss from the analogy**, nominal motor constant and hold efficiency, winding at 25 °C. "
        "Range is for the two unknowns at their ends. Idle draw is extra.\n")
    rows = []
    for torque in (0.036, 0.099, 0.239, 0.35, 0.9):
        watts = [copper({**nom, "Km2_Nm2_per_W": k, "eta_hold": e}, torque, 25) for k, e in
                 ((nom["Km2_Nm2_per_W"], nom["eta_hold"]), (U["Km2_Nm2_per_W"][2], U["eta_hold"][2]),
                  (U["Km2_Nm2_per_W"][0], U["eta_hold"][0]))]
        rows.append([f"{torque:g}", f"{watts[0]:.2f}", f"{watts[1]:.2f}–{watts[2]:.1f}"])
    add(table(["Output N·m held", "Heat W, nominal", "Heat W, range"], rows))

    add("\n## 3. All 20 drives at the same steady heat\n")
    add("Constant heat per drive until everything settles, wiring heat added. Hand total is 20 times the column. "
        "Hottest joint of one digit.\n")
    losses = (0.25, 0.5, 1.0, 2.0)
    store = {}
    for config in CONFIGS:
        for loss in losses:
            res = []
            for p in samples:
                net = build(p, config)
                res.append(hot(net, p, steady(net, p, {"loss": (loss,)*4})))
            store[config, loss] = res
    for index, label in ((1, "Motor case"), (2, "Outer surface (bare: the case itself or the palm)"), (0, "Winding / drive hot spot")):
        add(f"**{label}, K above ambient**\n")
        add(table(["Build"] + [f"{x} W each" for x in losses],
                  [[c] + [cell([r[index] for r in store[c, x]]) for x in losses] for c in CONFIGS]))
        add("")
    add("**Equivalent case resistance at 1 W per drive** (compare 10, 30, 45 and 73 K/W used earlier)\n")
    add(table(["Build", "K/W, median (5th–95th)"],
              [[c, cell([r[1] for r in store[c, 1.0]])] for c in CONFIGS]))

    add("\n## 4. Bursts, holds and recovery\n")
    add("All five digits do the same thing. Heat now comes from the holding-torque estimate "
        "(motor constant and hold efficiency unknown) plus an unknown idle draw of "
        f"{U['P_idle_W'][0]}–{U['P_idle_W'][2]} W per drive. The 2 N demands are from `slim/loads/results`. "
        "Recovery is the time after the load is removed until every node shown is within 5 K of ambient "
        "(a comparison mark only). `never` means more than the 90 min simulated.\n")
    for name, (segments, first) in scenarios().items():
        rows = []
        for config in CONFIGS:
            res = [run_scenario(p, config, segments, first) for p in samples]
            times = [r[1] for r in res]
            lo, mid, hi = band(times)
            fmt = lambda x: "never" if math.isinf(x) else f"{x/60:.0f}"
            rows.append([config] + [cell([r[0][i] for r in res]) for i in range(3)] + [f"{fmt(mid)} ({fmt(lo)}–{fmt(hi)})"])
        add(f"**{name}**\n")
        add(table(["Build", "Peak winding K", "Peak case K", "Peak surface K", "Recovery min"], rows))
        add("")

    add("**S7 2 N hold on all five digits until everything settles**\n")
    rows = []
    for config in CONFIGS:
        res = []
        for p in samples:
            net = build(p, config)
            res.append(hot(net, p, steady(net, p, {"torque": PROBE_2N})))
        rows.append([config] + [cell([r[i] for r in res]) for i in range(3)])
    add(table(["Build", "Winding K", "Case K", "Surface K"], rows))
    add("")

    add("## 5. Wiring heat per digit, nominal resistances\n")
    add("From DC input power only. `bus` is a shared trunk with taps, `direct` is one pair per drive. "
        "Neither is an assignment: pads, pass-through and pin map are unknown.\n")
    rows = []
    for label, watts in (("0.96 W per drive (40 mA DC)", 0.96), ("4.8 W per drive (0.2 A DC)", 4.8),
                         ("17.3 W per drive (0.72 A DC)", 17.28), ("36 W per drive (1.5 A DC)", 36.0)):
        for wiring in ("bus", "direct"):
            palm, joint, tether = harness(nom, [watts/24]*4, wiring)
            rows.append([label, wiring, f"{4*watts/24:.2f}", f"{palm:.3f}", f"{sum(joint):.3f}", f"{tether:.3f}"])
    add(table(["Load on all four", "Wiring", "Feed A", "Palm W", "Finger W", "Tether W"], rows))
    add("\n**One insulated 28 AWG pair in still air** (hand formula, 0.6 mm jacket, outside any motor or cover)\n")
    add(table(["DC A per wire", "W/m (two wires)", "Rise K, each wire in free air"],
              [[a, f"{w:.2f}", fmt_K(dT)] for a, w, dT in wire_rows()]))

    add("\n## 6. What moves the answer\n")
    add("One input at a time from its low to its high value, textile build, continuous 2 N hold on all five "
        "digits (steady state). Nominal rise: winding "
        "{:.0f} K, surface {:.0f} K. Sorted by surface swing.\n".format(*(lambda r: (r[0], r[2]))(sens_point(nom))))
    add(table(["Input", "Low → high", "Winding K", "Surface K"],
              [[k, f"{U[k][0]:g} → {U[k][2]:g}", f"{fmt_K(a[0])} → {fmt_K(b[0])}", f"{fmt_K(a[2])} → {fmt_K(b[2])}"]
               for k, a, b in sensitivity()[:14]]))

    add("\n## 7. Whole-hand cross-check\n")
    add("A single warm body, total heat ÷ (h·A), should land near the network's mean surface rise.\n")
    q, mean, one = crosscheck()
    add(table(["Check, textile, 1 W per drive, nominal", "Value"],
              [["Total heat", f"{q:.1f} W"], ["One-body estimate", f"{one:.0f} K"],
               ["Network area-weighted surface rise", f"{mean:.0f} K"]]))
    return "\n".join(out) + "\n"


def sens_point(p):
    net = build(p, "textile")
    return hot(net, p, steady(net, p, {"torque": PROBE_2N}))


def sensitivity():
    rows = []
    for k, (lo, _, hi, _) in U.items():
        a, b = (sens_point({**nominal(), k: v}) for v in (lo, hi))
        if a != b:
            rows.append((k, a, b))
    return sorted(rows, key=lambda r: -abs(r[2][2] - r[1][2]))


def crosscheck():
    """(total W, network area-weighted surface rise, one-body estimate)."""
    p = nominal()
    net = build(p, "textile")
    T = steady(net, p, {"loss": (1.0,)*4})
    Ta = p["ambient_C"]
    areas = [area for _, area, _, _ in net.sinks]
    mean = sum(a * (T[i] - Ta) for i, a, _, _ in net.sinks) / sum(areas)
    heat = 5 * sum(powers(net, p, {"loss": (1.0,)*4}, T, "bus"))
    total = 5 * sum(areas)
    dT = 20.0
    for _ in range(50):
        h = p["h_mult"] * h_conv(dT, F["D_covered_finger_m"], Ta + dT/2) + h_rad(Ta + dT, Ta, p["eps_textile"])
        dT = heat / (h * total)
    return heat, mean, dT


def wire_rows():
    out, d, k_ins = [], 0.0006, 0.2
    d_cu = 0.000321
    for amps in (0.16, 0.8, 1.5, 6.0):
        per_wire = amps**2 * U["wire_ohm_per_m"][1]
        dT = 20.0
        for _ in range(100):
            h = h_conv(dT, d, 25 + dT/2) + h_rad(25 + dT, 25, 0.9)
            R = math.log(d / d_cu) / (2 * math.pi * k_ins) + 1 / (h * math.pi * d)
            dT = 0.5 * dT + 0.5 * min(per_wire * (1 + F["copper_alpha_per_K"] * dT) * R, 2000)
        out.append((amps, 2 * per_wire, dT))
    return out


def trace(config, segments, until):
    p = nominal()
    net = build(p, config)
    pts = []
    for t, T, _ in transient(net, p, segments, dt_min=0.25, dt_max=5, growth=0.02):
        if t <= until + 1e-6:
            pts.append((t, hot(net, p, T)))
    return pts


def svg():
    """Two small panels: internal versus surface heat, textile build, nominal inputs."""
    names = scenarios()
    panels = [("A · 0.35 N·m at MCP and PIP for 30 s, then off", "S4 0.35 N·m at MCP and PIP, 30 s", 300, 30, "s", 1, 60),
              ("B · 2 N hold for 5 min, then off", "S3 2 N hold, 5 min continuous", 2100, 300, "min", 60, 300)]
    colors = ("#257de0", "#f47230", "#00b894")
    labels = ("winding / drive hot spot", "motor case", "cover outer surface")
    W, H = 860, 390
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="system-ui,sans-serif">',
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
         '<text x="16" y="24" font-size="15" font-weight="600" fill="#191919">The surface lags and understates the heat inside</text>',
         '<text x="16" y="43" font-size="12" fill="#666666">Modelled rise above ambient, K, hottest node of each kind. Textile build, nominal inputs. Not measured, not a duty approval.</text>']
    for i, (label, color) in enumerate(zip(labels, colors)):
        x = 16 + i * 200
        s.append(f'<rect x="{x}" y="58" width="16" height="3" fill="{color}"/><text x="{x+22}" y="63" font-size="12" fill="#191919">{label}</text>')
    for n, (title, key, until, off, unit, div, tick) in enumerate(panels):
        pts = trace("textile", names[key][0], until)
        x0, y0, pw, ph = 52 + n * 430, 100, 355, 235
        top = max(v[0] for _, v in pts)
        step = 5 if top <= 30 else 10 if top <= 60 else 20 if top <= 120 else 50
        top = math.ceil(top / step) * step
        X = lambda t: x0 + pw * t / until
        Y = lambda v: y0 + ph * (1 - v / top)
        s.append(f'<text x="{x0-36}" y="88" font-size="12.5" font-weight="600" fill="#191919">{title}</text>')
        for k in range(0, int(top) + 1, step):
            s.append(f'<line x1="{x0}" x2="{x0+pw}" y1="{Y(k):.1f}" y2="{Y(k):.1f}" stroke="#e6e6e6"/>'
                     f'<text x="{x0-6}" y="{Y(k)+4:.1f}" font-size="11" text-anchor="end" fill="#666666">{k}</text>')
        for k in range(0, until + 1, tick):
            s.append(f'<text x="{X(k):.1f}" y="{y0+ph+16}" font-size="11" text-anchor="middle" fill="#666666">{k//div}</text>')
        s.append(f'<text x="{x0+pw/2}" y="{y0+ph+34}" font-size="11" text-anchor="middle" fill="#666666">time, {unit}</text>')
        s.append(f'<line x1="{X(off):.1f}" x2="{X(off):.1f}" y1="{y0}" y2="{y0+ph}" stroke="#999999" stroke-dasharray="3 3"/>'
                 f'<text x="{X(off)+4:.1f}" y="{y0-2}" font-size="11" fill="#666666">power off</text>')
        for i, color in enumerate(colors):
            path = " ".join(f"{X(t):.1f},{Y(v[i]):.1f}" for t, v in pts)
            s.append(f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="2" stroke-linejoin="round"/>')
            t, v = max(pts, key=lambda q: q[1][i])
            s.append(f'<circle cx="{X(t):.1f}" cy="{Y(v[i]):.1f}" r="4" fill="{color}" stroke="#ffffff" stroke-width="2"/>'
                     f'<text x="{X(t) + (-7 if i == 1 else 7):.1f}" y="{Y(v[i])-5:.1f}" font-size="11" '
                     f'text-anchor="{"end" if i == 1 else "start"}" fill="#191919">{v[i]:.0f} K</text>')
    return "\n".join(s + ["</svg>"]) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    outputs = {"results.md": report(), "diagnostic.svg": svg()}
    stale = []
    for name, text in outputs.items():
        path = HERE / name
        if args.write:
            path.write_text(text)
        elif not path.exists() or path.read_text() != text:
            stale.append(name)
    if stale:
        raise SystemExit("out of date: " + ", ".join(stale) + " (run with --write)")
    print("written" if args.write else "outputs match assumptions.json")


if __name__ == "__main__":
    main()
