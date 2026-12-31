"""Build the offline viewer for the 416-part HAND20 with -120 degree roll and 8 degree lift.

    python viewer/working.py HAND working-hand.html

HAND supplies the pinned neutral manifest and all 416 STL files. The profile, solved wire bank,
individual hinges, route evidence and viewer-only Round OK endpoints must agree before packing.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [p for p in (str(HERE), str(ROOT)) if p not in sys.path]


def _load(name, path):                               # by path, since hands/hand20 has a build.py too
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


V = _load("hand20_viewer_build", HERE / "build.py")
Rejected = V.Rejected
NOTES = HERE / "notes-working.json"
TITLES = {"thumb_ip_pad": "Thumb pad", **{f"plate_{d}_dip_cup": "Fingertip cup" for d in ("index", "middle", "ring", "little")}}

# Always on the Pose panel, under the player. The clearances hold only while every joint keeps exact time.
STUDY = "Synchronized CAD study. Cable fit under review. No powered certification."

# Text of the shared page that is not true here -> what this page has instead. Each must be found exactly once.
SWAPS = (
    ("<title>HAND20</title>", "<meta http-equiv='Content-Security-Policy' content=\"default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; font-src data:; img-src data: blob:; connect-src 'none'; base-uri 'none'; form-action 'none'\"><title>HAND20 · −120° / 8° lift</title>"),
    # A two-word name on one line, and a phone sheet that leaves room for the hand.
    ("</style>", "@media (min-width:761px) and (min-height:521px){#title{max-width:none}h1{font-size:48px;white-space:nowrap}}"
                 "@media (max-width:760px){.sheet #plain,[data-replay].sheet #line{display:none}}"
                 "@media (max-width:760px) and (min-height:521px){body:not(.sheet) #status{display:block;left:12px;"
                 "right:12px;max-width:none;bottom:calc(100px + env(safe-area-inset-bottom));text-align:center;"
                 "font-size:clamp(11px,3.2vw,13px);padding:4px;color:#abb6b9}}"
                 "@media (max-height:520px) and (min-width:600px){body:not(.sheet) #status{display:block;right:auto;"
                 "left:var(--edge);max-width:132px;bottom:62px;text-align:left;font-size:11px;line-height:1.35}}"
                 "#hint{bottom:78px}#layer-row{justify-content:center}</style>"),
    # On a small screen the hand starts below (or, held sideways, beside) the words that are really there.
    ("app.panel === 'joint' ? 170 : 104, b: innerHeight * .52 + 8", "app.panel === 'joint' ? 170 : Math.max(104, $('title').getBoundingClientRect().bottom + 8), b: innerHeight * .52 + 8"),
    ("t: $('shown').hidden ? 116 : 168, b: 196", "t: Math.max($('shown').hidden ? 116 : 168, $('title').getBoundingClientRect().bottom + 8), b: 196"),
    # The camera's usual limit of 1600 is too near for a 320 px phone with the sheet open.
    ("  stage.camera.setViewOffset(w, h, frameShift.x", "  if (!lens) stage.controls.maxDistance = 2400\n  stage.camera.setViewOffset(w, h, frameShift.x"),
    ("if (shallow()) return { l: 30,", "if (shallow()) return { l: app.panel ? $('title').getBoundingClientRect().right + 10 : 30,"),
    ('<p id="hint">Drag to turn. Click any part.</p>',
     '<p id="hint">Drag to orbit · Right-drag to pan · Scroll to zoom</p>'),
    ('aria-label="HAND20 in 3D.', 'aria-label="HAND20 working hand in 3D.'),
    ('<div id="looks" role="group" aria-label="Cover">', '<div id="looks" role="group" aria-label="Cover" hidden>'),
    ('<button data-view="nails">Nails</button>', '<button data-view="nails">Fingertips</button>'),
    ('<button data-view="profile">Nail profile</button>', '<button data-view="profile" hidden>Tip profile</button>'),
    ('aria-label="Nail" hidden', 'aria-label="Fingertip" hidden'),
    ('hidden>Rigid hand · wiring and covers hidden</p>', 'hidden>Synchronized CAD study</p>'),
    ("nails: [-18, 28]", "nails: [158, 16]"),                    # the soft side of the tips, not their backs
    ("const LOOKS = [...COVER_IDS, 'bare']", "const LOOKS = ['bare']"),
    # The cups are on, so a finger needs the same 2.2 mm to its own base as under Plate.
    ("plateOn = () => app.look === 'mechanical'", "plateOn = () => true"),
    ("' for the Plate cover'", "' with the fingertip cups on'"),
    ("With Plate fitted, the pad and tip cover are drawn", "The thumb pad and fingertip cup are drawn"),
    ("Audited with Plate fitted. Wire gaps", "All 416 parts follow the recorded joint timing. Wire gaps"),
    ("play, scrub, prev, next),\n", f"play, scrub, prev, next),\n    make('p', {{ id: 'motion-study', className: 'minor', textContent: '{STUDY}' }}),\n"),
    ("Thumb pad to tip cover, closest", "Thumb pad to fingertip cup, closest"),
    ("'Wired mechanism · covers hidden'", "'Synchronized CAD study'"),
    ("    ['Covers packed', packedCovers, SPEC.draft ? 'Draft build — final covers pending' : 'All three covers included'],\n", ""),
    ("cover: ['Cover', b => COVER_IDS.includes(b.group)]", "cover: ['Soft tips', b => b.process === 'cast']"),
    ("    if (key === 'cover' && app.look === 'bare') continue\n", ""),
    ("show(system === 'cover' && app.look === 'bare' ? 'all' : system)", "show(system)"),
)


def swapped(html: str) -> str:
    for old, new in SWAPS:
        if html.count(old) != 1:
            raise Rejected(f"the shared page changed: {html.count(old)} of {old!r}, expected 1")
        html = html.replace(old, new)
    return html


import r120l8 as audit
import working_geometry as exact
from tools.white_finish.role_map import ALL_WARM_WHITE, EXISTING_FINGERTIP_WHITE, STRUCTURAL_WARM_WHITE


def notes(motion, identity):
    own = json.loads(NOTES.read_text())
    n = len(motion["paths"])
    own["stack"] = json.loads((HERE/"notes-slim.json").read_text())["stack"]
    from slim.architecture import motion_guard as G
    folded = G.plate_pose({"little_mcp":95, "little_pip":110, "little_dip":80})
    own["risks"].append(dict(id="curl", title="The fingertip cups limit folding", view="screws",
        joints=["little_spread","little_mcp","little_pip","little_dip"],
        body="With the little knuckle at 95°, the joint screen limits the middle and end joints "
             f"to about {folded['little_pip']:.0f}° and {folded['little_dip']:.0f}° to protect the space around the drive."))
    own["facts"] = [
        ["Mount", "−120°", "physical thumb roll with 8° lift"],
        ["Parts", "416", "391 rigid bodies and components plus 25 cable bundles"],
        ["Joints", "20", "one drive per joint"],
        ["Staged moves", str(n), "44 native routes and 12 display paths, each available in either direction" if n else "No motion approval"],
        ["Source", identity["manifest"][:10], "neutral mesh manifest, wire bank " + identity["wires"][:8]],
    ]
    return own


def fixed_feed(points, *, step=2.6, sag=.002):
    """Display the fixed feed's analytic biarcs from electronics._arcs, without a CAD kernel."""
    from scipy.interpolate import CubicSpline

    u = np.r_[0., np.linalg.norm(np.diff(points,axis=0), axis=1).cumsum()]
    spline = CubicSpline(u, points)
    g = np.linspace(0, u[-1], max(4, int(np.ceil(u[-1]/step))+1))
    x, t = spline(g), spline(g, 1)
    t /= np.linalg.norm(t, axis=1)[:, None]
    path = [x[0]]
    for a, b, ta, tb in zip(x, x[1:], t, t[1:]):
        v = b-a
        k = 2*(1-ta@tb)
        h = v@(ta+tb)
        d = (v@v)/(h + np.sqrt(max(0., h*h+k*(v@v))))
        ca, cb = a+d*ta, b-d*tb
        mid, tm = .5*(ca+cb), cb-ca
        for p, tangent, q in ((a,ta,mid),(mid,tm/np.linalg.norm(tm),b)):
            chord = q-p
            along = chord@tangent
            off = chord-along*tangent
            size = np.linalg.norm(off)
            if size >= 1e-5:
                radius = (chord@chord)/(2*size)
                arc = 2*np.arctan2(size, along)
                count = max(1, int(np.ceil(arc*np.sqrt(radius/(8*sag)))))
                for angle in arc*np.arange(1,count)/count:
                    path.append(p + radius*np.sin(angle)*tangent + 2*radius*np.sin(angle*.5)**2*(off/size))
            path.append(q)
    return np.asarray(path)


def loom_surface(row, centers):
    """Tessellate the nominal jacket, omitting the guard's conservative collision allowance.

    Ten fixed cable sets use the CAD feed biarcs. The other fifteen contribute only dimensions
    here. Live rendering sweeps their solved G1 centerlines afresh at each displayed angle.
    """
    from slim.architecture import motion_guard as G
    from slim.wiring import routes
    if len(centers) != 4 or not np.isfinite(centers).all() or row["meta"]["wire_od_mm"] != routes.OD:
        raise Rejected("invalid wire bundle " + row["name"])
    sides = 12
    world = np.asarray(row["world_from_stl"])
    curve = G._moving_curve if row["meta"]["crosses"] else fixed_feed
    output = []
    for strand in centers:
        path = curve(strand)
        if not np.isfinite(path).all():
            raise Rejected("invalid wire path " + row["name"])
        v, f = G._tube([path], .5*routes.OD*np.cos(np.pi/sides), sides)
        # The guard's distance check is two-sided. Here both caps face outward.
        caps = f[-2*(sides-2):-(sides-2)]
        caps[:] = caps[:, ::-1].copy()
        output.append(((v-world[:3,3]) @ world[:3,:3])[f])
    return np.concatenate(output)


def pack(manifest, poses, motion, identity):
    from slim import profile as sk
    from slim.wiring import shapes

    kinematics = V.pack_skeleton(sk, poses, exact=True) | dict(motion=motion)
    rows = manifest["parts"]
    looms = shapes.world()
    for p in rows:
        if p["name"] in looms:
            p["soup"] = loom_surface(p, looms[p["name"]])
            p["color"], p["finish"] = "#223438", "flex"
        else:
            p["soup"], p["finish"] = exact.read_rigid(p), V.finish(p, "slim")
            if p["name"] in ALL_WARM_WHITE and p["color"] != "#E6E5E0":
                raise Rejected("unexpected structural or pad finish "+p["name"])
            if p["name"] in EXISTING_FINGERTIP_WHITE:
                p["color"], p["finish"] = "#E6E5E0", "soft"
    V.stack_roles(rows, sk)
    for p in rows:
        if p["name"] in EXISTING_FINGERTIP_WHITE and p["name"] != "thumb_ip_pad":
            p["group"] = "finger"  # Keep the four cups separate from moving arms during role detection.
    layers = {"mechanism": rows}
    tests = dict(poses)
    seen = {tuple(q[k] for k in sk.JOINTS) for q in poses.values()}
    for row in motion["samples"]:
        if 0 < row["s"] < 1 and tuple(row["q"]) not in seen and len(tests) < len(poses) + 16:
            tests[f"{row['start']}>{row['end']}@{row['s']}"] = dict(zip(sk.JOINTS, row["q"]))
            seen.add(tuple(row["q"]))
    rig, wires, live = V.wire_rig_data(sk, ROOT, layers, motion, verified_poses=tests)
    if rig is None or len(live) != 15 or set(live) != {p["name"] for p in rows if p["meta"].get("crosses")}:
        raise Rejected("the 15 moving wire bundles are not complete")
    if any(p["name"] not in live and V.bends(p, sk) for p in rows):
        raise Rejected("unregistered bending wire")
    bom = V.bill(layers, sk)
    for p in rows:
        if p["name"] in TITLES:
            bom[p["bom"]]["title"] = TITLES[p["name"]]
    budget = max(len(p["soup"]) for p in rows)
    meshes, parts, chunks = V.geometry(layers, sk, dict(mechanism=budget), {"mechanism": "neutral"}, live, codec=exact)
    if (len(parts) != 416 or sum(p["process"] == "buy" and p["group"] == "drive" for p in rows) != 20
            or {p["n"] for p in parts if p.get("ws")} != set(STRUCTURAL_WARM_WHITE)
            or {p["n"] for p in parts if p["c"] == "#E6E5E0"} != set(ALL_WARM_WHITE)
            or sum(p["n"] in looms and p["c"] == "#223438" for p in parts) != 25
            or any(m["source"]*3 != m["i"] for m in meshes)):
        raise Rejected("parts, triangles or material roles changed while packing")
    for part, original in zip(parts, rows, strict=True):
        if part["n"] != original["name"] or part["l"] != original["link"]:
            raise Rejected("changed mesh-to-link association")
        if original["name"] in looms:
            continue
        mesh = meshes[part["m"]]
        if (part["m"] < 0 or part["t"] != exact.matrix(np.asarray(original["body_from_stl"])) or
                mesh["source"] != original["triangles"] or
                mesh["corners_sha256"] != hashlib.sha256(original["soup"].astype("<f4").tobytes()).hexdigest()):
            raise Rejected("changed placement or corner stream for "+part["n"])
        part["stl_sha256"] = original["stl_sha256"]
    chunks["wirerig"] = wires
    spec = dict(schema="hand20.working_viewer.r120l8.v1", draft=False, profile="slim",
                mount=audit.MODEL, moves="audited" if motion["paths"] else "unavailable", wires={}, problems=[], skeleton=kinematics,
                meshes=meshes, parts=parts, bom=bom, covers={}, notes=notes(motion, identity),
                nails={}, section=None, size=V.measured(rows), wireRig=rig, source=identity)
    return spec, chunks


def page(spec, chunks):
    payloads = {"spec": V.inline(spec), **{"geo-"+k: v for k, v in chunks.items()}}
    pins = {k: hashlib.sha256(v.encode()).hexdigest() for k, v in payloads.items()}
    # Keep the ordinary viewer's path-reader contract intact. These four modules are
    # specific to the pinned working-hand export and the full-precision wire payload.
    scripts = tuple("working/"+s if s in {"app.js","rules.js","mesh.js","wires.js"} else s for s in V.SCRIPTS)
    html = swapped(V.page(spec, chunks, scripts=scripts))
    token = "const expectedPayloads = null"
    if html.count(token) != 1:
        raise Rejected("missing integrity check")
    return html.replace(token, "const expectedPayloads = "+V.inline(pins))


def build(hand: Path, out: Path) -> dict:
    try:
        manifest = audit.load_scene(hand)
        poses, motion, identity = audit.approved(manifest)
        spec, chunks = pack(manifest, poses, motion, identity)
        html = page(spec, chunks)
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, AttributeError) as exc:
        raise Rejected(f"working hand verification failed ({type(exc).__name__}): {exc}") from exc
    if out.suffix.lower() != ".html":
        raise Rejected("expected an HTML output file")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html, encoding="utf-8")
    return dict(file=out.name, bytes=len(html.encode()), sha256=hashlib.sha256(html.encode()).hexdigest(),
                parts=len(spec["parts"]), meshes=len(spec["meshes"]), wire_bundles=25, moving_bundles=15,
                source=identity, poses=list(poses), checked_paths=[p["id"] for p in motion["paths"]])


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("hand", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args(argv)
    try:
        print(json.dumps(build(a.hand, a.out), indent=1))
    except Rejected as error:
        p.exit(1, f"working-hand viewer: {error}\n")


if __name__ == "__main__":
    main()
