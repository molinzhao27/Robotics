"""Check both prototype boards with kicad-cli 9 and an independent file reader.

python3 -I check.py [--cli "kicad-cli"] [--faults] [--report results.json]
Reads the original study in the parent folder when present. Changes no project file.
"""
import argparse, csv, hashlib, json, math, re, shlex, shutil, subprocess, sys, tempfile
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ROLES = ("SUPPLY", "RETURN", "LINE1", "LINE2")
STUDY_SHA = "2c20a1d8e578b14cb271ed676b58e8719658b0f118d6dd24e034ed402878d743"
# Hirose DF57 catalogue 2018.6 p4, 4 positions. Transcribed here, not read from the footprint.
PITCH, SIG_W, SIG_H, SPAN, TAB_W, TAB_H, TAB_GAP, C_MIN, OPEN_MIN = 1.2, .6, .85, 3.75, .7, .8, .8, 4.9, 1.2
TOKEN = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)')


def read(path):
    stack = [[]]
    for text, paren, atom in TOKEN.findall(path.read_text(encoding="utf8")):
        if paren == "(":
            stack.append([])
        elif paren == ")":
            node = stack.pop()
            stack[-1].append(node)
        else:
            stack[-1].append(atom or text)
    return stack[0][0]


def kids(node, key):
    return [n for n in node if isinstance(n, list) and n and n[0] == key]


def one(node, key):
    found = kids(node, key)
    assert len(found) == 1, f"expected one {key}, got {len(found)}"
    return found[0][1:]


def nums(values):
    return tuple(float(v) for v in values)


def near(a, b, tol=1e-4):
    return len(a) == len(b) and all(math.isclose(x, y, abs_tol=tol) for x, y in zip(a, b))


def board(path):
    root = read(path)
    parts = {}
    for f in kids(root, "footprint"):
        x, y, *r = nums(one(f, "at"))
        r = r[0] if r else 0.
        ref = next(p[2] for p in kids(f, "property") if p[1] == "Reference")
        fields = {p[1]: p[2] for p in kids(f, "property")}
        pads = []
        for p in kids(f, "pad"):
            px, py = nums(one(p, "at")[:2])
            c, s = math.cos(math.radians(r)), math.sin(math.radians(r))
            net = kids(p, "net")
            pads.append(dict(num=p[1], kind=p[2], local=(px, py), at=(x+px*c+py*s, y-px*s+py*c),
                             size=nums(one(p, "size")), layers=set(one(p, "layers")), net=net[0][2] if net else ""))
        assert ref not in parts, f"duplicate {ref}"
        parts[ref] = dict(at=(x, y), rot=r % 360, name=f[1], fields=fields, pads=pads, node=f,
                          locked=kids(f, "locked") == [["locked", "yes"]],
                          attr=set(kids(f, "attr")[0][1:]) if kids(f, "attr") else set())
    return root, parts


def netmap(parts):
    return {(ref, p["num"]): p["net"] for ref, f in parts.items() for p in f["pads"] if p["num"]}


def keepouts(f):
    """Rule areas by name. The board file stores their outlines in board coordinates."""
    c, s = math.cos(math.radians(f["rot"])), math.sin(math.radians(f["rot"]))
    found = {}
    for z in kids(f["node"], "zone"):
        pts = [nums(q[1:]) for q in one(one_node(z, "polygon"), "pts")]
        pts = [(x-f["at"][0], y-f["at"][1]) for x, y in pts]
        layers = set((kids(z, "layers") or kids(z, "layer"))[0][1:])
        found[one(z, "name")[0]] = (layers, [(x*c-y*s, x*s+y*c) for x, y in pts], {k[0]: k[1] for k in one(z, "keepout")})
    return found


def geometry(root):
    """Everything KiCad's own rules cannot know about: datums, lands, flags, scope."""
    tree, parts = board(root / "interposer/interposer.kicad_pcb")
    edge, = [g for g in kids(tree, "gr_rect") if one(g, "layer") == ["Edge.Cuts"]]
    assert near(nums(one(edge, "start")) + nums(one(edge, "end")), (77, 61, 123, 91)), "outline moved"
    assert near(nums(one(one_node(tree, "general"), "thickness")), (1.2,)), "thickness"
    assert set(parts) == {f"J{n}" for n in range(1, 11)} | {f"H{n}" for n in range(1, 5)}
    nets = netmap(parts)
    for n in range(1, 11):
        f, bus = parts[f"J{n}"], (n-1) % 5 + 1
        assert near(f["at"], (100 + 8*bus - 24, 87.5 if n < 6 else 64.5)), f"J{n} moved"
        assert f["rot"] == (0 if n < 6 else 180) and f["locked"], f"J{n} rotation or lock"
        assert f["attr"] == {"smd"} and f["fields"]["MPN"] == "DF57H-4P-1.2V(21)", f"J{n} flags"
        assert [nets[f"J{n}", str(k+1)] for k in range(4)] == [f"B{bus}_{r}" for r in ROLES], f"J{n} nets"
        pads = {p["num"]: p for p in f["pads"]}
        assert len(f["pads"]) == 6 and all({"F.Cu", "F.Mask", "F.Paste"} == p["layers"] for p in f["pads"]), f"J{n} layers"
        sig = [pads[str(k+1)] for k in range(4)]
        assert all(near(p["size"], (SIG_W, SIG_H)) for p in sig)
        assert all(near((b["local"][0]-a["local"][0], b["local"][1]-a["local"][1]), (PITCH, 0)) for a, b in zip(sig, sig[1:]))
        inner = sig[0]["local"][1] + SIG_H/2
        for tab, s, side in ((pads["MP1"], sig[0], -1), (pads["MP2"], sig[3], 1)):
            assert near(tab["size"], (TAB_W, TAB_H))
            assert near((tab["local"][1] + TAB_H/2 - inner,), (SPAN,)), "tab span"
            assert near((side*(tab["local"][0]-s["local"][0]) - TAB_W/2,), (TAB_GAP,)), "tab gap"
            assert tab["net"].startswith("unconnected-")
        layers, pts, rule = keepouts(f)["DF57_no_conductor"]
        xs, ys = zip(*pts)
        assert layers == {"F.Cu"} and near((min(ys),), (inner,)) and max(ys)-min(ys) >= OPEN_MIN and max(xs)-min(xs) >= C_MIN - 1e-6
        assert {rule[k] for k in ("tracks", "vias", "copperpour")} == {"not_allowed"}
    for n, xy in enumerate(((80, 81), (80, 71), (120, 81), (120, 71)), 1):
        f = parts[f"H{n}"]
        p, = f["pads"]
        assert near(f["at"], xy) and f["locked"] and p["kind"] == "np_thru_hole" and near(p["size"], (2.4, 2.4))
        layers, pts, rule = keepouts(f)["M2_hardware"]
        assert layers in ({"F.Cu", "B.Cu"}, {"F&B.Cu"}) and {rule[k] for k in ("tracks", "vias", "copperpour")} == {"not_allowed"}
        # Closest edge of the polygon, not its corners
        r = min(abs(a[0]*b[1]-a[1]*b[0]) / math.dist(a, b) for a, b in zip(pts, pts[1:]+pts[:1]))
        assert r >= 2.5 - 1e-3, "hardware area too small"
    length = defaultdict(float)
    codes = {n[1]: n[2] for n in kids(tree, "net")}
    for s in kids(tree, "segment"):
        length[codes[one(s, "net")[0]]] += math.dist(nums(one(s, "start")), nums(one(s, "end")))
    _, tap = board(root / "tap/tap.kicad_pcb")
    t = netmap(tap)
    for k, role in enumerate(ROLES, 1):
        assert t["W1", str(k)] == t["W2", str(k)] == t[f"JP{k}", "1"] == role
        assert t[f"JP{k}", "2"] == t[f"W{k+2}", "1"] == f"TAIL{k}", "tail must stay behind an open bridge"
    assert len(set(t.values())) == 8 and all("F.Paste" not in p["layers"] for f in tap.values() for p in f["pads"])
    ttree = read(root / "tap/tap.kicad_pcb")
    tedge, = [g for g in kids(ttree, "gr_rect") if one(g, "layer") == ["Edge.Cuts"]]
    a, b = nums(one(tedge, "start")), nums(one(tedge, "end"))
    corner = math.dist(a, b) / 2
    assert corner < 7.0 and near(nums(one(one_node(ttree, "general"), "thickness")), (.4,)), "tap envelope"
    return {"tap_corner_radius_mm": round(corner, 3),
            "data_track_mm": {n: round(v, 2) for n, v in sorted(length.items()) if "LINE" in n}}, parts


def one_node(node, key):
    return kids(node, key)[0]


def study(folder, parts):
    """Additive check against the untouched placement study."""
    if not (folder / "interposer.kicad_pcb").exists():
        return "not present beside this folder"
    sha = hashlib.sha256((folder / "interposer.kicad_pcb").read_bytes()).hexdigest()
    old = read(folder / "interposer.kicad_pcb")
    nets = netmap(parts)
    for f in kids(old, "footprint"):
        ref = next(t[2] for t in kids(f, "fp_text") if t[1] == "reference")
        x, y, r = nums(one(f, "at"))
        assert near((x, y), parts[ref]["at"]) and r == parts[ref]["rot"], f"{ref} differs from study"
        old_pads = sorted((p[1] if p[1] else "", *nums(one(p, "at")[:2]), *nums(one(p, "size"))) for p in kids(f, "pad"))
        new_pads = sorted((p["num"] if p["num"].isdigit() else "", *p["local"], *p["size"]) for p in parts[ref]["pads"])
        assert len(old_pads) == len(new_pads) and all(a[0] == b[0] and near(a[1:], b[1:]) for a, b in zip(old_pads, new_pads)), f"{ref} pads"
    with (folder / "nets.csv").open(encoding="utf8") as fh:
        rows = list(csv.DictReader(fh))
    want = {(r[e+"_ref"], r[e+"_pin"]): r["net"] for r in rows for e in ("in", "out")}
    assert len(rows) == 20 and want == {k: v for k, v in nets.items() if k[1].isdigit()}, "nets.csv mismatch"
    return {"interposer_sha256_unchanged": sha == STUDY_SHA, "positions": 14, "nets": len(rows), "pins": len(want)}


def bom(root):
    with (root / "bom.csv").open(encoding="utf8") as fh:
        rows = list(csv.DictReader(fh))
    row, = [r for r in rows if r["refs"] == "J1-J10"]
    assert row["part"] == "DF57H-4P-1.2V(21)" and row["qty"] == "10"
    assert {"H1-H4", "W1-W6", "JP1-JP4"} <= {r["refs"] for r in rows}
    return len(rows)


def native(root, cli, out):
    """Run every KiCad job in parallel and return counts by type."""
    def run(*args):
        r = subprocess.run([*cli, *map(str, args)], capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, r.stderr[-400:]

    def erc(name):
        p = out / f"{name}-erc.json"
        run("sch", "erc", "--severity-all", "--format", "json", "-o", p, root/name/f"{name}.kicad_sch")
        d = json.loads(p.read_text())
        return dict(Counter(v["type"] for s in d["sheets"] for v in s["violations"]))

    def drc(name):
        p = out / f"{name}-drc.json"
        run("pcb", "drc", "--severity-all", "--schematic-parity", "--all-track-errors", "--format", "json",
            "--units", "mm", "-o", p, root/name/f"{name}.kicad_pcb")
        d = json.loads(p.read_text())
        return {"kicad": d["kicad_version"], **{k: dict(Counter(v["type"] for v in d[k]))
                for k in ("violations", "unconnected_items", "schematic_parity")}}

    def netlist(name):
        p = out / f"{name}.xml"
        run("sch", "export", "netlist", "--format", "kicadxml", "-o", p, root/name/f"{name}.kicad_sch")
        got = {(n.get("ref"), n.get("pin")): net.get("name") for net in ET.parse(p).iter("net") for n in net.iter("node")}
        return got == netmap(board(root/name/f"{name}.kicad_pcb")[1])

    def placed(name):
        p = out / f"{name}.csv"
        run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--smd-only", "-o", p, root/name/f"{name}.kicad_pcb")
        with p.open() as fh:
            return sorted(r["Ref"] for r in csv.DictReader(fh))

    def listed(name):
        p = out / f"{name}-bom.csv"
        run("sch", "export", "bom", "--fields", "Reference,MPN", "--labels", "Reference,MPN", "-o", p, root/name/f"{name}.kicad_sch")
        with p.open() as fh:
            return sorted((r["Reference"], r["MPN"]) for r in csv.DictReader(fh))

    with ThreadPoolExecutor(4) as pool:
        jobs = {(n, f.__name__): pool.submit(f, n) for n in ("interposer", "tap") for f in (erc, drc, netlist, placed, listed)}
        got = {k: v.result() for k, v in jobs.items()}
    return {n: {k: v for (m, k), v in got.items() if m == n} for n in ("interposer", "tap")}


def problems(root, cli, out):
    """Names of every failed gate. Empty means clean."""
    bad = []
    try:
        geometry(root)
    except (AssertionError, KeyError, ValueError) as e:
        bad.append(f"geometry: {e}")
    for name, r in native(root, cli, out).items():
        bad += [f"{name} ERC {k}" for k in r["erc"]]
        bad += [f"{name} DRC {k}" for g in ("violations", "unconnected_items", "schematic_parity") for k in r["drc"][g]]
        if not r["netlist"]:
            bad.append(f"{name} netlist differs from board")
    return bad


def sub(path, pattern, new, root, count=1):
    p = root / path
    text, n = re.subn(pattern, new, p.read_text(encoding="utf8"), count=count, flags=re.S)
    assert n, f"fault pattern not found: {pattern}"
    p.write_text(text, encoding="utf8")


def add(path, item):
    return lambda r: sub(path, r"\)\s*\Z", item + "\n)\n", r)


def faults(cli):
    """Break a private copy in known ways. Every fault must be caught."""
    pcb, sch = "interposer/interposer.kicad_pcb", "interposer/interposer.kicad_sch"
    seg = '(segment (start {}) (end {}) (width 0.6) (layer "{}") (net 0))'
    cases = {
        "schematic label swapped": lambda r: sub(sch, r'global_label "B1_LINE1"', 'global_label "B1_LINE2"', r),
        "one data track removed": lambda r: sub(pcb, r'\(segment\s+\(start 90\.2 73\.7\).*?\n\t\)', "", r),
        "track in connector no-copper area": add(pcb, seg.format("98.5 87", "101.5 87", "F.Cu")),
        "track under screw hardware": add(pcb, seg.format("78.2 83", "78.2 79", "B.Cu")),
        "connector moved 0.1 mm": lambda r: sub(pcb, r"\(at 100 87\.5\)", "(at 100.1 87.5)", r),
        "paste removed from one pad": lambda r: sub(pcb, r'(\(pad "1" smd rect.*?"F\.Mask") "F\.Paste"', r"\1", r),
        "tail bridge shorted": add("tap/tap.kicad_pcb", seg.format("96.7 97.05", "98 97.05", "F.Cu")),
    }

    def run(item):
        name, change = item
        with tempfile.TemporaryDirectory() as d:
            root = Path(d) / "p"
            shutil.copytree(ROOT, root, ignore=shutil.ignore_patterns("*.lck", "*.kicad_prl", "review"))
            change(root)
            return name, problems(root, cli, Path(d))

    with ThreadPoolExecutor(2) as pool:
        result = dict(pool.map(run, cases.items()))
    missed = [k for k, v in result.items() if not v]
    assert not missed, f"faults not caught: {missed}"
    return result


if __name__ == "__main__":
    if not __debug__:
        sys.exit("Run without -O")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cli", default="kicad-cli", type=shlex.split)
    ap.add_argument("--study", type=Path, default=ROOT.parent)
    ap.add_argument("--faults", action="store_true")
    ap.add_argument("--report", type=Path)
    a = ap.parse_args()
    facts, placed_parts = geometry(ROOT)
    report = {"geometry": facts, "study": study(a.study, placed_parts), "bom_rows": bom(ROOT)}
    with tempfile.TemporaryDirectory() as tmp:
        report["native"] = native(ROOT, a.cli, Path(tmp))
    n = report["native"]
    clean = all(not r["erc"] and not any(r["drc"][k] for k in ("violations", "unconnected_items", "schematic_parity"))
                and r["netlist"] for r in n.values())
    js = [f"J{i}" for i in range(1, 11)]
    assert n["interposer"]["placed"] == sorted(js) and n["tap"]["placed"] == [], "placement list"
    assert n["interposer"]["listed"] == sorted((j, "DF57H-4P-1.2V(21)") for j in js) and n["tap"]["listed"] == [], "BOM list"
    if a.faults:
        report["faults_caught"] = faults(a.cli)
    report["clean"] = clean
    report["sha256"] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in sorted(ROOT.rglob("*")) if re.search(r"kicad_|lib-table$", p.name) and p.is_file()
                        and p.suffix != ".kicad_prl"}
    text = json.dumps(report, indent=1)
    if a.report:
        a.report.write_text(text + "\n", encoding="utf8")
    print(text)
    sys.exit(not clean)
