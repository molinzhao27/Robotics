"""HAND20 Slim thermal comparison. No measured or approved operating point.

Run slim_case.py to verify the saved comparison or --write to regenerate it.
slim_inputs.py checks the compact evidence against the original exports.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import model as m

HERE = Path(__file__).resolve().parent
A = json.loads((HERE / "slim_assumptions.json").read_text())
U = A["uncertain"]
ANCHORS = HERE / "slim_anchors.json"
EVIDENCE_SHA256 = "c5a76eb10e76a39a4f6a913ca8edbdf1727fcb57aabbb4e569bff01d891e569c"
DIGITS = ("index", "middle", "ring", "little", "thumb")
COVERS = ("bare", "working", "plate", "seam", "pearl")
NAMES = {"bare": "Bare 412", "working": "Working 416", "plate": "Plate 443", "seam": "Seam 431", "pearl": "Pearl 419"}
CP = {"7075-T6 aluminium": 960, "17-4PH H900 stainless steel": 460, "PETG": 1200, "Brass": 380,
      "FR-4": 900, "SUS304 output": 500, "SUS304 / motor assembly": 500}
CP_OTHER = 500
METAL = {"17-4PH H900 stainless steel": (7800, 18.0), "7075-T6 aluminium": (2810, 130.0)}  # kg/m3, W/mK
CP_COVER = 1300
CAP_K = 75  # existing reporting cutoff in K, never a component or touch rating
PINCHES = tuple("pinch_" + d for d in DIGITS[:-1])
HOLD_S, IDLE_S, AFTER_S = 30, 600, 300


def joint_names(digit):
    return (["thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip"] if digit == "thumb"
            else [f"{digit}_{n}" for n in ("spread", "mcp", "pip", "dip")])


def read_evidence(path=ANCHORS):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != EVIDENCE_SHA256:
        raise ValueError("thermal evidence changed, repeat the export and load audit")
    return json.loads(raw)


def load_anchors(path=ANCHORS):
    """Use only the reviewed extracts. Never pick up a local load table by default."""
    import slim_exposed as se

    evidence = read_evidence(path)
    an, = se.load_anchors(evidence=evidence)
    if any(se.sha(se.HAND / path) != checksum for path, checksum in evidence["native_sha256"].items()):
        raise ValueError("the reach or load evidence changed")
    if evidence["released"] is not False or set(evidence["surface"]) != set(PINCHES):
        raise ValueError("unexpected release claim or incomplete contacts")
    return an, evidence


def torques(data, case, force_N=2.0):
    """Bare gravity and normal-force moments in N·m at the registered contact poses."""
    an, evidence = data
    if case == "idle":
        return dict.fromkeys(an["drive_parent_link"], 0.0)
    if case == "neutral":
        return evidence["gravity_Nm"][case].copy()
    if case not in PINCHES or not math.isfinite(force_N) or force_N < 0:
        raise ValueError(f"no admitted contact for {case} at {force_N} N")
    out = evidence["gravity_Nm"][case].copy()
    for j, mm in evidence["surface"][case]["arms_mm"].items():
        out[j] += force_N * mm / 1000
    return out


def nominal():
    return {k: v[1] for k, v in U.items()}


def corner():
    """Every unknown at the designated adverse end. No physical bound is implied."""
    return {k: v[0] if v[4] == "low" else v[2] for k, v in U.items()}


def copper_W(p, tau, T=25):
    return m.copper(p, tau, T)


def cover_R(p, cover, data, area_in, area_out):
    """K/W: trapped air (conduction and weak radiation) then the cover wall."""
    wall = data[0]["covers"][cover]["wall_mm"] / 1000
    gap = p[{"seam": "gap_textile_mm", "working": "gap_silicone_mm", "pearl": "gap_silicone_mm", "plate": "gap_plate_mm"}[cover]] / 1000
    k = p[{"seam": "textile_k", "working": "silicone_k", "pearl": "silicone_k", "plate": "petg_k"}[cover]]
    return 1 / ((m.F["k_air_W_mK"] / gap + 6 * p["eps_bare"]) * area_in) + wall / (k * (area_in + area_out) / 2)


class Hand:
    """Nodes are numbered leaves first, so elimination creates no fill."""

    def __init__(self, p, cover, data):
        an = data[0]
        self.p, self.cover = p, cover
        self.names, self.C, self.links, self.sinks, self.index = [], [], [], [], {}
        eps_cover = p[{"seam": "eps_textile", "working": "eps_silicone", "pearl": "eps_silicone"}.get(cover, "eps_petg")]
        perimeter = p["perimeter_mm"]
        seg_area = {(d, k): perimeter * an["segment_mm"][d][k] for d in DIGITS for k in range(4)}
        if cover not in COVERS:
            raise ValueError(f"no reviewed thermal inputs for {cover}")
        glove = cover in ("seam", "pearl")
        skin = an["covers"].get(cover, {})
        footprint = skin.get("footprint_mm2", {})
        # Exposed palm areas follow slim_exposed. Only the full glove uses a skin envelope.
        envelope = (skin["area_mm2"] - sum(seg_area.values()) if glove
                    else an["stl_area_mm2"]["palm"] * p["wet_fraction"])
        if envelope <= 0:
            raise ValueError("digit areas exceed the audited skin area")
        share = {(d, k): 1.0 if glove else min(0.9, footprint.get(f"{d}:{k}", 0) / area)
                 for (d, k), area in seg_area.items()}

        for d in DIGITS:
            for j in joint_names(d):
                self.node("w:" + j, p["C_winding"])
        for d in DIGITS:
            for k, link in enumerate(joint_names(d)):
                if share[d, k]:
                    fraction = (seg_area[d, k] / skin["area_mm2"] if glove
                                else footprint[f"{d}:{k}"] / sum(footprint.values()))
                    grams = skin["mass_g"] * fraction
                    self.node("s:" + link, max(0.1, grams / 1000 * CP_COVER))
        structure = {}
        for link, by_material in an["mass_g"].items():
            structure[link] = sum(g / 1000 * CP.get(mat, CP_OTHER) for mat, g in by_material.items())
        stator_C = 23.59e-3 * CP["SUS304 / motor assembly"]
        for d in DIGITS:
            for k in (3, 2, 1, 0):
                link = joint_names(d)[k]
                motors = sum(1 for parent in an["drive_parent_link"].values() if parent == link)
                self.node("b:" + link, max(0.5, structure[link] - motors * p["C_winding"]))
        for d in DIGITS:
            self.node("base:" + d, max(0.5, stator_C - p["C_winding"]))
        covered = min(0.9, footprint["palm"] / envelope) if cover == "plate" else 0.0
        if covered:
            self.node("s:plate", an["covers"]["plate"]["mass_g"] * footprint["palm"] / sum(footprint.values()) / 1000 * CP_COVER)
        self.node("palm", (structure["palm"] - 5 * stator_C) * p["palm_capacity_fraction"])
        self.node("s:palm", 3.0)

        self.motor = {}                         # joint -> node holding that motor's case
        for d in DIGITS:
            names = joint_names(d)
            for k, j in enumerate(names):
                self.motor[j] = f"base:{d}" if k == 0 else "b:" + names[k-1]
                if an["drive_parent_link"][j] != ("palm" if k == 0 else names[k-1]):
                    raise ValueError("drive placement differs from the export")
                self.link("w:" + j, self.motor[j], 1 / p["R_winding_case"])
            chain = [f"base:{d}"] + ["b:" + n for n in names]
            for k, link in enumerate(names):
                R = p["R_rotor"] + self.body_R(an, d, k, link) + (p["R_seat"] if k < 3 else 0)
                self.link(chain[k], chain[k+1], 1 / R)
            self.link(f"base:{d}", "palm", 1 / p["R_base_frame"])
            self.link(f"base:{d}", "s:palm", 1 / p["R_base_air"])

        for d in DIGITS:
            for k, link in enumerate(joint_names(d)):
                node, phi = "b:" + link, share[d, k]
                area_in = an["stl_area_mm2"][link] * p["wet_fraction"] * 1e-6
                if phi:
                    out = (seg_area[d, k] * 1e-6 if glove else footprint[f"{d}:{k}"] * 1e-6)
                    self.link(node, "s:" + link, 1 / cover_R(p, cover, data, area_in * phi, out))
                    self.sink("s:" + link, out * p["f_open"], 0.022, eps_cover)
                if phi < 1:
                    self.sink(node, area_in * (1 - phi) * p["f_open"], 0.016, p["eps_bare"])
        area = envelope * 1e-6
        if glove:
            self.link("palm", "s:palm", 1 / (p["R_palm_wall"] + cover_R(p, cover, data, area, area)))
            self.sink("s:palm", area * p["f_open"], 0.06, eps_cover)
        else:
            self.link("palm", "s:palm", (1 - covered) / p["R_palm_wall"])
            self.sink("s:palm", area * (1 - covered) * p["f_open"], 0.06, p["eps_petg"])
        if covered:
            fp = area * covered
            self.link("palm", "s:plate", 1 / (p["R_palm_wall"] / covered + cover_R(p, cover, data, fp, fp)))
            self.sink("s:plate", fp * p["f_open"], 0.06, eps_cover)

    def body_R(self, an, d, k, link):
        """Conduction along the link body: length² / (k · metal volume)."""
        length = an["segment_mm"][d][k] / 1000
        best = 0.0
        for mat, (rho, cond) in METAL.items():
            grams = an["mass_g"][link].get(mat, 0)
            best += cond * grams / 1000 / rho
        return length**2 / best if best else 60.0

    def node(self, name, C):
        self.index[name] = len(self.names)
        self.names.append(name)
        self.C.append(C)

    def link(self, a, b, G):
        self.links.append((self.index[a], self.index[b], G))

    def sink(self, a, area, D, eps):
        self.sinks.append((self.index[a], area, D, eps))

    def matrix(self, T):
        p, n = self.p, len(T)
        Ta = p["ambient_C"]
        M, b = [{i: 0.0} for i in range(n)], [0.0] * n
        for i, j, G in self.links:
            M[i][i] += G
            M[j][j] += G
            M[i][j] = M[i].get(j, 0.0) - G
            M[j][i] = M[j].get(i, 0.0) - G
        for i, area, D, eps in self.sinks:
            h = p["h_mult"] * m.h_conv(T[i] - Ta, D, (T[i] + Ta) / 2) + m.h_rad(T[i], Ta, eps)
            M[i][i] += h * area
            b[i] += h * area * Ta
        return M, b


def solve(M, b):
    """Sparse elimination in node order. Diagonally dominant, no pivoting."""
    n = len(b)
    for i in range(n):
        row, pivot = M[i], M[i][i]
        later = [c for c in row if c > i]
        for r in later:
            f = M[r].get(i, 0.0) / pivot
            for c in later:
                M[r][c] = M[r].get(c, 0.0) - f * row[c]
            b[r] -= f * b[i]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (b[i] - sum(v * x[c] for c, v in M[i].items() if c > i)) / M[i][i]
    return x


def wiring(p, data, amps):
    """In-hand copper heat from DC currents for five bus chains. {node: W}, per-bundle W, tether W."""
    wire = data[0]["wire_mm"]
    heat, bundles, tether = {}, {}, 0.0

    def add(node, watts, bundle):
        heat[node] = heat.get(node, 0.0) + watts
        bundles[bundle] = bundles.get(bundle, 0.0) + watts

    for lane, d in (("B1", "thumb"), ("B2", "index"), ("B3", "middle"), ("B4", "ring"), ("B5", "little")):
        names = joint_names(d)
        current = [sum(amps[j] for j in names[k:]) for k in range(4)]
        add("palm", current[0]**2 * (4 * p["pole_ohm"] + 2 * p["wire_ohm_per_m"] * wire[f"{lane}-S0"] / 1000), lane)
        for k, node in enumerate(["palm"] + ["b:" + n for n in names[:3]]):
            length = wire[f"{lane}-S{k+1}"] / 1000
            add(node, current[k]**2 * (2 * p["wire_ohm_per_m"] * length + p["tap_ohm"]), lane)
        tether += current[0]**2 * 2 * p["wire_ohm_per_m"] * 0.5
    return heat, bundles, tether


def powers(net, data, tau, T):
    p, q = net.p, [0.0] * len(T)
    if tau is None:                                           # power removed
        return q
    if tau.keys() != net.motor.keys() or not all(map(math.isfinite, tau.values())):
        raise ValueError("expected one finite torque per drive")
    amps = {}
    for j, t in tau.items():
        w = net.index["w:" + j]
        cu = copper_W(p, t, T[w])
        q[w] += cu
        q[net.index[net.motor[j]]] += p["P_idle_W"]
        amps[j] = (cu + p["P_idle_W"]) / m.F["bus_V"]
    for node, watts in wiring(p, data, amps)[0].items():
        q[net.index[node]] += watts
    return q


def steady(net, data, tau):
    T = [net.p["ambient_C"] + 10.0] * len(net.names)
    for _ in range(200):
        M, b = net.matrix(T)
        new = solve(M, [x + y for x, y in zip(b, powers(net, data, tau, T))])
        if max(new) > 1000:
            break
        change = max(abs(x - y) for x, y in zip(new, T))
        T = [0.3 * y + 0.7 * x for x, y in zip(new, T)]
        if change < 1e-5:
            return T
    return [math.inf] * len(net.names)


def step(net, data, T, tau, dt):
    M, b = net.matrix(T)
    q = powers(net, data, tau, T)
    for i, C in enumerate(net.C):
        M[i][i] += C / dt
        b[i] += q[i] + C / dt * T[i]
    return [min(x, 2000.0) for x in solve(M, b)]


def run(net, data, T, tau, duration, dt_min=0.5, dt_max=15.0, growth=0.08):
    """Implicit Euler from T. Yields every state, the step growing after the load change."""
    done = 0.0
    while done < duration - 1e-9:
        dt = min(max(dt_min, growth * done), dt_max, duration - done)
        T = step(net, data, T, tau, dt)
        done += dt
        yield T


def hot(net, T):
    """Hottest rise: winding, motor case or link, outer surface, palm core."""
    Ta = net.p["ambient_C"]
    pick = lambda test: max(T[i] for n, i in net.index.items() if test(n)) - Ta
    outer = {i for i, *_ in net.sinks}
    return (pick(lambda n: n.startswith("w:")), pick(lambda n: n.startswith(("b:", "base:"))),
            max(T[i] for i in outer) - Ta, pick(lambda n: n == "palm"))


def session(p, cover, data, holds, **step_options):
    """Branch from one warm state, including a control with identical step boundaries."""
    net = Hand(p, cover, data)
    idle = torques(data, "idle")
    warm = [p["ambient_C"]] * len(net.names)
    for warm in run(net, data, warm, idle, IDLE_S, **step_options):
        pass
    result = {"warm": hot(net, warm)}
    for name, tau in holds.items():
        state = warm
        peak = result["warm"]
        trace = {}
        for label, duration, load in (("hold", HOLD_S, tau), ("after", AFTER_S, idle)):
            for state in run(net, data, state, load, duration, **step_options):
                peak = tuple(map(max, peak, hot(net, state)))
            trace[label] = hot(net, state)
        trace["peak"] = peak
        result[name] = trace
    return result


def evaluate(data):
    """A few paired endpoints isolate idle draw, contact load and torque-to-heat uncertainty."""
    idle = torques(data, "idle")
    gravity = torques(data, "neutral")
    index = torques(data, "pinch_index")
    result = {}
    for cover in COVERS:
        settled = {}
        for watts in U["P_idle_W"][:3]:
            net = Hand({**nominal(), "P_idle_W": watts}, cover, data)
            settled[str(watts)] = hot(net, steady(net, data, idle))
        net = Hand(nominal(), cover, data)
        settled["neutral_gravity"] = hot(net, steady(net, data, gravity))
        holds = {"idle": idle, "no_contact": torques(data, "pinch_index", 0.0), "index": index}
        holds.update({d: torques(data, "pinch_" + d) for d in DIGITS[1:-1]})
        row = dict(settled=settled, nominal=session(nominal(), cover, data, holds))
        for name, end in (("less_loss", 2), ("more_loss", 0)):
            params = {**nominal(), **{k: U[k][end] for k in ("Km2_Nm2_per_W", "eta_hold")}}
            row[name] = session(params, cover, data, {"index": index})["index"]["peak"]
        if cover in ("seam", "pearl"):
            key = "gap_textile_mm" if cover == "seam" else "gap_silicone_mm"
            row["gap_mm"] = {}
            for gap in U[key][:3]:
                net = Hand({**nominal(), key: gap}, cover, data)
                row["gap_mm"][str(gap)] = hot(net, steady(net, data, idle))
        row["adverse"] = session(corner(), cover, data, {"index": index})["index"]["peak"]
        result[cover] = row
    return result


def shown(value):
    if not math.isfinite(value):
        raise ValueError("thermal solve did not converge")
    return f">{CAP_K}" if value > CAP_K else f"{value:.1f}"


def compact(result):
    """Keep machine-readable rises in the same censored range as the report."""
    if isinstance(result, dict):
        return {key: compact(value) for key, value in result.items()}
    if not all(map(math.isfinite, result)):
        raise ValueError("non-finite thermal result")
    if max(result) > CAP_K:
        return [shown(v) if v > CAP_K else None for v in result]
    return [round(v, 3) for v in result]


def chart(results):
    """One scale for both glove models and both temperature channels."""
    rows = [(name, gap, vals) for name in ("seam", "pearl")
            for gap, vals in results[name]["gap_mm"].items()]
    scale = 405 / max(max(vals[0], vals[2]) for _, _, vals in rows)
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="730" height="379" viewBox="0 0 730 379" '
           'font-family="sans-serif" font-size="14" fill="#1e293b" role="img">',
           '<title>Glove air gaps and steady idle temperature rise above ambient</title>',
           '<rect width="730" height="379" fill="white"/>',
           '<text x="18" y="26" font-size="17" font-weight="bold">Steady idle · modelled rise in K</text>',
           '<text x="712" y="26" text-anchor="end">0.40 W per drive · zero torque</text>',
           '<text x="18" y="52">Glove and gap</text>',
           '<text x="186" y="52" fill="#a63e16">Winding</text>',
           '<text x="280" y="52" fill="#036988">Outer surface</text>']
    for i, (name, gap, values) in enumerate(rows):
        y = 66 + 51 * i
        if i == 3:
            svg.append('<path d="M18,211 H710" stroke="#cbd5e1"/>')
        svg.append(f'<text x="18" y="{y+20}">{name.title()} · {gap} mm</text>')
        for j, (v, color) in enumerate(((values[0], "#a63e16"), (values[2], "#036988"))):
            top, width = y + j * 18, scale * v
            svg.append(f'<rect x="186" y="{top}" width="{width:.2f}" height="13" fill="{color}"/>'
                       f'<text x="{194+width:.2f}" y="{top+12}" fill="{color}">{shown(v)}</text>')
    return "\n".join(svg + ["</svg>", ""])


def report(data, results):
    _, evidence = data
    idle, timeline, pinches = [], [], []
    for c, row in results.items():
        steady_rise, traces = row["settled"], row["nominal"]
        low, mid, high = (steady_rise[str(w)] for w in U["P_idle_W"][:3])
        gravity = steady_rise["neutral_gravity"]
        idle.append([NAMES[c], *map(shown, (low[0], mid[0], high[0], mid[2], gravity[0]))])
        index = traces["index"]
        timeline.append([NAMES[c], *map(shown, (traces["warm"][0], traces["idle"]["hold"][0],
                        traces["no_contact"]["hold"][0], index["hold"][0], index["hold"][2],
                        index["after"][0], index["after"][2]))])
    idle_table = m.table(["Build", "0.10 W", "0.40 W", "0.96 W", "Outer at 0.40 W",
                          "Gravity at 0.40 W"], idle)
    time_table = m.table(["Build", "600 s", "630 s idle", "630 s gravity", "630 s grip",
                          "Outer at grip", "930 s", "Outer at 930 s"], timeline)
    work = results["working"]
    peaks = work["nominal"]
    for pose in PINCHES:
        digit = pose.removeprefix("pinch_")
        tau = torques(data, pose)
        joint = max(tau, key=tau.get)
        gap = evidence["surface"][pose]["exact_gap_mm"]
        pinches.append([digit.title(), f"{gap:.4f}", joint.replace("_", " "), f"{tau[joint]:.4f}",
                        shown(peaks[digit]["hold"][0])])
    cases = m.table(["Partner", "Gap, mm", "Highest demand", "N·m", "Working at 630 s, K"], pinches)
    extra = peaks["index"]["hold"][0] - peaks["no_contact"]["hold"][0]
    blocks = evidence["pickup"]["blocks_g"]
    wrap = evidence["pickup"]["cylinder_32g"]
    gaps = [abs(r["unpowered_approach_gap_mm"]) for r in blocks.values()]
    seam = list(results["seam"]["gap_mm"].values())
    return f"""# HAND20 R120 L8 heat check

**Keep the first fit stationary, supported, unloaded and disconnected from power.** At room temperature the model adds no electrical heat in this state. Check fit, gaps, wire clearance and room for probes. Leave pickup and power-loss trials on hold. In the 95 g and 105 g block simulations the unpowered approaches struck drive and yoke hardware and overlapped the index fingertip tap reference by {gaps[0]:.3f} and {gaps[1]:.3f} mm. A zero heat input says nothing about mechanical clearance.

## How much does idle matter?

All values are modelled rises in K above 25 °C. One kelvin of rise adds one degree Celsius. The first three columns show the hottest winding at steady zero torque for assumed idle losses per drive. Across 20 drives these give 2, 8 and 19.2 W before wiring. The last column adds neutral gravity at each joint’s worst wrist angle.

{idle_table}

A cool cover can hide a hotter winding. Increasing the assumed Seam gap from 0.2 to 1.5 mm raises the winding by {shown(seam[-1][0]-seam[0][0])} K while the outside falls by {shown(seam[0][2]-seam[-1][2])} K. Neither fitted gap is known.

![Glove air gap sensitivity at steady idle](slim_chart.svg)

## What changes during a grip?

Start with {IDLE_S} s of supported idle at 0.40 W per drive. For {HOLD_S} s either continue idle, support the hand’s weight in the index pinch pose or add a hypothetical 2 N normal force at each opposing pad. The grip branch then returns to powered idle for {AFTER_S} s. Entries show the hottest winding unless marked outer. These times are comparisons only.

{time_table}

On Working, contact adds {shown(extra)} K over the same pose under gravity alone. Varying only the assumed motor constant squared and holding efficiency moves the peak winding rise from {shown(work['less_loss'][0])} K to {shown(work['more_loss'][0])} K. The {CAP_K} K reporting cutoff has no physical significance. No duty or temperature limit follows from these estimates.

{cases}

All four registered endpoints have an unloaded gap. Little uses lateral opposition. The 2 N calculation uses bare gravity and the two CAD witnesses for each pair. The same demands isolate heat transfer across builds. They omit motion losses, object insulation, cover forces and added cover weight in the torque calculation.

The nominal Working block replays peaked at {blocks['95']['peak_Nm']:.5f} and {blocks['105']['peak_Nm']:.5f} N·m. The 32 g cylinder reached {wrap['peak_Nm']:.3f} N·m with {wrap['structural_contacts']} structural contacts. These summaries cannot supply a heating history for each drive.

## Before live hand tests

1. Weigh the assembly and measure fitted thickness and air gaps. Compare [passive cooling](BENCH.md) bare, covered and with contact patches blocked. Use inert substitutes until material and storage limits are known.
2. Confirm drive, board, connector and material limits, sensor location, accuracy, lag, fault response and independent shutdown. No internal temperature or tactile channel is assumed. Resolve the unpowered interference separately.
3. In a separately reviewed single-drive fixture, measure disabled and enabled idle input, then synchronise torque, speed, supply voltage and current, phase current and temperature through load and recovery. Validate winding temperature against case and ambient. Measure board, harness, connector and outer hot spots separately.

[Neutral geometry and masses](slim_exposed_results.md) · [Assumptions and reproduction](README.md)
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    parser.add_argument("--proof", type=Path, help="save the compact numeric comparison")
    args = parser.parse_args()
    data = load_anchors()
    results = evaluate(data)
    for name, text in (("slim_results.md", report(data, results)), ("slim_chart.svg", chart(results))):
        path = HERE / name
        if args.write:
            path.write_text(text, encoding="utf8")
        elif path.read_text(encoding="utf8") != text:
            raise SystemExit(f"{name} changed, review the inputs and rerun with --write")
    if args.proof:
        proof = dict(scope="Sensitivity only. Power, duty, touch and load ratings held.",
                     evidence_sha256=EVIDENCE_SHA256, columns_K=["winding", "case_or_link", "outer", "palm"],
                     seconds=[IDLE_S, HOLD_S, AFTER_S], inputs="slim_anchors.json",
                     ambient_C=nominal()["ambient_C"], comparison_force_N=2.0,
                     power_approved=False, measured=False, pickup_used_as_load=False,
                     power_W_per_drive=U["P_idle_W"][:3], hold_control="same index pose, zero contact",
                     loss_endpoints=["Km2_Nm2_per_W", "eta_hold"],
                     cutoff="Above 75 K other channels are withheld. No physical limit inferred.",
                     results=compact(results))
        args.proof.write_text(json.dumps(proof, indent=1, allow_nan=False) + "\n", encoding="utf8")
    print("Thermal comparison written." if args.write else "Thermal comparison matches the saved report.")


if __name__ == "__main__":
    main()
