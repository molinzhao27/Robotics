"""Build the offline replay page from recorded trials and the hand export they were run on.

    python -m slim.simulation.replay_viewer.build --manifest <export/manifest.json> \
        --trial "Ball, thumb pad=<trial>.replay.json" --out <replay.html> [--preview] [--date 2026-12-30]

Without --preview every trial must be on the list in pins.json. A run from one of
the grasp searches needs the summary and effort file it was saved with beside it.
"""
from __future__ import annotations

import argparse
import base64
from datetime import date
import html
import json
from pathlib import Path
import re
import sys
import zlib

import fast_simplification
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from .. import grasp, replay, rig as rigs
from . import adopt, contract, records
from .contract import GRIP, Refused, need

HERE = Path(__file__).resolve().parent
VIEWER = HERE.parents[2] / "viewer"   # Mesh packing, font and three.js are shared with the main viewer, unedited.

DIGITS = ("index", "middle", "ring", "little", "thumb")
JOINTS = dict(dip="end joint", ip="end joint", pip="middle joint", mcp="knuckle", spread="spread joint",
              cmc="base joint", opposition="opposition joint")
ROLES = dict(soft_elastomer_pad="Soft pad, meant to grip", intended_rigid_tip="Hard fingertip, meant to grip",
             clearance_hood="Cover, must not carry load", nail="Nail, must not carry load",
             backing_or_hardware="Motor or bracket, must not touch", shell="Shell, must not carry load",
             screw="Screw, must not touch", other_hard_part="Bare metal, must not carry load",
             unknown_material="Unknown material, not accepted")


CHECKS = dict(lifted="height", unsupported="staying off its support", weight_balance="carrying its weight", opposed="pushing from both sides", slip="movement in the hand", rotation="turning in the hand",
              hand_clear="keeping the hand clear of the stand and itself")


def plain(name: str) -> str:
    """A readable part name. The CAD name is always shown beside it."""
    words = name.removeprefix("plate_").removeprefix("drive_").split("_")
    if words[0] not in DIGITS or len(words) < 3:
        return " ".join(words).capitalize()
    digit, joint, rest = words[0].capitalize(), words[1], "_".join(words[2:])
    if rest in ("stator", "rotor"):
        return f"{digit} {JOINTS.get(joint, joint)} motor"
    if joint in ("dip", "ip"):
        end = dict(cup="fingertip pad", pad="pad", tip="fingertip", nail="nail", shell="hood", back="fingertip backing").get(rest)
        if end:
            return f"{digit} {end}"
    return f"{digit} {JOINTS.get(joint, joint)} {rest.replace('_', ' ')}"


def size_words(trial) -> str:
    s = [2 * x for x in trial["size_mm"]]
    shape = trial["shape"]
    what = (f"{s[0]:g} mm ball" if shape == "sphere" else f"{s[0]:g} mm cylinder, {s[1]:g} mm long" if shape == "cylinder"
            else f"{s[0]:g} × {s[1]:g} × {s[2]:g} mm block")
    return f"{what}, {trial['mass_g']:g} g" + (", upright at the start" if shape == "box" and s[2] == max(s) else "")


def reasons(doc) -> list[dict]:
    """The recorded no-go reasons in plain words, each with its time. None may be dropped."""
    w = doc["verdict"]["whole_pickup"]
    seen, move, out, used = w["full_sequence_contacts"], w["prelift_kinematics"], [], set()
    score = doc["verdict"]["historical_lift_only"]["score"]
    for tag in w["no_go_reasons"]:
        kind = re.split(r"[(:]", tag)[0]
        used.add(kind)
        rows = [(k, v) for k, v in seen["parts"].items() if v["bucket"] == kind]
        if rows:
            for k, v in rows:
                share = v["lift_hold_impulse_fraction"]
                out.append(dict(t=v["first_s"], n=k, text=f"{plain(k)} touched the object, up to {v['peak_normal_N']:.2f} N"
                                + (f", and carried {share:.0%} of the push after the lift began" if share >= .005 else " before the lift")))
        elif kind == "prelift_excessive_rotation":
            out.append(dict(t=None, text=f"The object tipped {move['prelift_max_rotation_deg']:.0f}° before the lift. The limit is 25°"))
        elif kind == "prelift_excessive_displacement":
            out.append(dict(t=None, text=f"The object moved {move['prelift_max_displacement_mm']:.1f} mm before the lift. The limit is 10 mm"))
        elif kind == "prelift_early_drop":
            out.append(dict(t=None, text=f"Its centre sank {-move['prelift_z_delta_mm']:.1f} mm before the lift"))
        elif kind == "historical_sim_failed":
            out.append(dict(t=score["first_drop_s"] or None, text=("It fell out of the hand" if score["first_drop_s"] and score["end_lift_mm"] < 40 else "The lift was not good enough") + ". It failed on " + ", ".join(CHECKS.get(x, x.replace("_", " ")) for x in score["failed"].split())))
        elif kind == "hand_fixture_contact":
            hit = seen["hand_fixture_contacts"][0]
            out.append(dict(t=hit["first_s"], text=f"The hand touched the {hit['fixture']}, up to {hit['peak_normal_N']:.2f} N"))
        elif kind == "hand_self_contact":
            hit = seen["hand_self_contacts"][0]
            out.append(dict(t=hit["first_s"], text="The hand touched itself"))
        elif kind.startswith("working_"):
            x = tag[len(kind) + 1:-1]
            out.append(dict(t=None, text=dict(working_thumb_base=f"The thumb base joint went to {x}°. The limit for this hand is 60°", working_finger_curl=f"A finger curled to {x} mm from its own motor. The limit is 2.2 mm",
                                              working_wire_touch=f"A wire part touched something: {x}", working_not_only_pads="Hard fingertips helped to hold it. Only the soft pads may",
                                              working_safety_contact="The tool counted a contact that must not happen").get(kind, tag)))
        elif kind == "persistent_support_during_hold":
            if (score["first_drop_s"] or 0) > grasp.HOLD:
                out.append(dict(t=None, text=f"Back on the stand or table for {move['persistent_support_during_hold_s']:.2f} s of the hold"))
                continue
            out.append(dict(t=grasp.HOLD, text=f"Still resting on its support for {move['persistent_support_during_hold_s']:.2f} s of the hold"))
        else:
            out.append(dict(t=None, text=tag))   # New rule in the recorder. Shown raw rather than hidden.
    return out


def verdict(doc) -> dict:
    w, score = doc["verdict"]["whole_pickup"], doc["verdict"]["historical_lift_only"]["score"]
    clean = w["whole_pickup_class"] in contract.CLEAN
    if clean:
        head = "Clean in this run"
        line = {"clean_whole_pickup_full_soft": "Only soft pads touched the object, at every solver step.",
                "clean_whole_pickup_hybrid": "Only soft pads and hard fingertips touched the object, at every solver step.",
                "clean_whole_pickup_rigid_tip_only": "Only hard fingertips touched the object, at every solver step."}[w["whole_pickup_class"]]
    elif score["retained"]:
        head, line = "Lifted, but not a clean grip", "It stayed in the hand. It gets no credit as a grip, because:"
    elif score["end_lift_mm"] < 40:
        head, line = "Dropped", "It gets no credit as a grip, because:"
    else:
        head, line = "Not held", "It gets no credit as a grip, because:"
    move, asides = w["prelift_kinematics"], []
    if clean and not move:
        asides.append("The recording does not say how far it tipped before the lift.")
    elif clean:   # Allowed, but worth seeing beside a clean verdict.
        asides.append(f"It turned {move['prelift_max_rotation_deg']:.0f}° before the lift. The limit is 25°.")
        if move["early_loss_before_raise"]:
            asides.append(f"Its support first stopped carrying it at {move['support_lost_first_s']:.2f} s, before the lift began.")
    return dict(clean=clean, asides=asides, peak=score["peak_torque_Nm"], held=score["retained"], head=head, line=line, reasons=reasons(doc), raw=w["whole_pickup_class"],
                lift=score["end_lift_mm"], slip=score["max_slip_mm"], cap_s=score["at_cap_s"], older=w["false_clean_prevented"])


def effort_strip(top) -> list | None:
    """The highest value in each 10 solver steps, so no peak is lost."""
    return None if top is None else np.maximum.reduceat(top, np.arange(0, len(top), 10)).round(4).tolist()


def pack_trial(label, doc, placed, slide, final, why) -> dict:
    cfg, surf = doc["simulation_config"], doc["verdict"]["historical_lift_only"].get("contact_surface_audit", {}).get("parts", {})
    links = sorted(placed[0], key=list(placed[0]).index)
    rows = []
    for f, where, s in zip(doc["frames"], placed, slide, strict=True):
        frame = np.array([where[k] for k in links])
        quat = Rotation.from_matrix(frame[:, :3, :3]).as_quat(scalar_first=False)
        rows.append(dict(
            s=f["step"], t=f["t_s"], p=f["phase"], L=np.c_[frame[:, :3, 3].round(3), quat.round(6)].ravel().tolist(),
            o=f["object_pos_mm"] + [*f["object_quat_wxyz"][1:], f["object_quat_wxyz"][0]], lift=f["lift_mm"], move=f["slip_mm"],
            tau=f["peak_torque_Nm"], cap=f["at_cap"], N=f["normal_total_N"], sup=f["support_N"],
            c=[dict(n=c["part"], N=c["normal_N"], f=c["friction_world_N"], d=c["max_depth_mm"], at=c["pos_world_mm"],
                    u=c["normal_world"], s=s[c["part"]]) for c in f["contacts"]],
            fix=[[plain(h["hand_geom"].split("_", 2)[-1].removeprefix("soft_")) if h["hand_geom"].startswith("cad_") else h["hand_geom"],
                  h["fixture"], h["normal_N"]] for h in f["hand_fixture_contacts"]],
            self=[[h["body_a"], h["body_b"], h["depth_mm"]] for h in f["hand_self_contacts"]]))
    seen = doc["verdict"]["whole_pickup"]["full_sequence_contacts"]["parts"]
    parts = {k: dict(name=plain(k), body=v["body"], material=v["material"], role=ROLES[v["bucket"]], grip=v["bucket"] in GRIP,
                     first=v["first_s"], last=v["last_s"], s=v["duration_s"], peak=v["peak_normal_N"], off=surf.get(k, {}).get("max_gap_mm"), mu=contract.friction(cfg, v["bucket"]))
             for k, v in seen.items()}
    t, p = doc["trial"], doc["simulation_config"]["phases"]
    return dict(label=label, creep=contract.creep(doc, slide), what=size_words(t), shape=t["shape"], size=t["size_mm"], mass=t["mass_g"], stand=t["stand_mm"], case=t["case"],
                final=final, why=why, derived=doc.get("derived", []), adopted=doc.get("adopted_from"), missing=doc.get("missing", []), note=doc.get("note"), sets=doc.get("sets"), wires=doc.get("wire_check"),
                tilt=doc.get("wrist_tilt_deg"), repeats=doc.get("repeats"), offset=doc.get("offset_mm"), effort=effort_strip(doc.get("effort")), verdict=verdict(doc), parts=parts, mu=cfg["mu"], soft_mu=cfg["soft_mu"], cap=cfg["torque_cap_Nm"],
                dt=cfg["dt_s"], steps=round(cfg["duration_s"] / cfg["dt_s"]), stride=cfg["stride_steps"], links=links, end=cfg["duration_s"],
                modes=[k for k, on in (("fingers limp", cfg["unpowered"]), ("released on purpose", cfg["release"]),
                                       ("shaken", cfg["shake_mps2"])) if on],
                phases=[["Settle", *p["settle"]], ["Approach", *p["approach"]], ["Close", *p["close"]], ["Squeeze", *p["preload"]],
                        ["Lift", *p["raise_stage"]], ["Hold", *p["hold"]]], frames=rows)


def _hull(v):
    h = ConvexHull(v)
    tri = v[h.simplices]
    flip = np.einsum("ij,ij->i", np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), h.equations[:, :3]) < 0
    tri[flip] = tri[flip][:, ::-1]
    return tri


def outline(v):
    """A lighter convex piece for drawing, from the true corners furthest out in evenly spread directions."""
    n = 28 if np.ptp(v, axis=0).max() < 8 else 110
    k = np.arange(n) + .5
    z, turn = 1 - 2 * k / n, k * np.pi * (1 + 5 ** .5)
    r = np.sqrt(1 - z * z)
    ways = np.r_[np.c_[r * np.cos(turn), r * np.sin(turn), z], np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1).T]
    keep = np.unique(np.argmax(v @ ways.T, axis=0))
    return _hull(v[keep]) if len(keep) > 3 and np.linalg.matrix_rank(v[keep] - v[keep[0]], tol=1e-3) == 3 else _hull(v)


def budget(extents) -> int:
    """Triangles to draw a part with that never touches the object. Screws get few, covers get many."""
    size = np.linalg.norm(extents)
    return 60 if size < 8 else 260 if size < 20 else 900 if size < 45 else 4000


def geometry(hand, touching):
    """The collision pieces, and the CAD surface. Exact for each part that touches, thinned and joined for the others."""
    sys.path.insert(0, str(VIEWER))
    try:
        from mesh import pack
    finally:
        sys.path.pop(0)
    raw, meshes, rest, look = b"", [], {}, {}

    def add(soup, budget, crease, **row):
        nonlocal raw
        data, info = pack(soup, budget, crease)
        meshes.append(dict(row, **{k: info[k] for k in ("v", "i", "lo", "step")}, at=len(raw)))
        raw += data

    for name, (link, pieces) in hand.pieces.items():
        if name in touching:
            add(np.concatenate([_hull(v) for v in pieces]), 10**9, 12, part=name, link=link, kind="slab")
            tri = replay.load_mesh(hand.data, hand.parts[name]).triangles
            add(np.asarray(tri), 10**9, 30, part=name, link=link, kind="cad", color=hand.parts[name]["color"])
            continue
        rest.setdefault(link, []).extend(outline(v) for v in pieces)
    for link, soups in rest.items():
        add(np.concatenate(soups), 10**9, 25, link=link, kind="rest")
    for name, part in hand.parts.items():
        if name not in touching:
            mesh = replay.load_mesh(hand.data, part)
            v, f, most = np.asarray(mesh.vertices), np.asarray(mesh.faces), budget(mesh.extents)
            if len(f) > most:   # Brisker than the main viewer's thinning, which stops early on these small parts.
                v, f = fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32), target_count=most, agg=5)
            look.setdefault((part["body"], part["color"]), []).append(v[f])
    for (link, color), soups in look.items():
        add(np.concatenate(soups), 10**9, 30, link=link, kind="look", color=color)
    return raw, meshes


def chunk(data: bytes) -> str:
    return base64.b64encode(zlib.compress(data, 9)).decode()


def inline(value) -> str:
    return json.dumps(value, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


def page(spec, chunks) -> str:
    font = base64.b64encode((VIEWER / "vendor/instrument-sans.woff2").read_bytes()).decode()
    licences = "\n\n".join(f"{t}\n\n{(VIEWER / 'vendor' / f).read_text().strip()}" for t, f in (
        ("three.js and OrbitControls", "LICENSE-three.txt"), ("Instrument Sans", "LICENSE-instrument-sans.txt")))
    fields = dict(
        STYLE=(HERE / "src/style.css").read_text().replace("FONT_DATA", font), LICENCES=html.escape(licences),
        SPEC=inline(spec), THREE=(VIEWER / "vendor/three.min.js").read_text(),
        CHUNKS="\n".join(f'<script type="text/plain" id="{k}">{v}</script>' for k, v in chunks.items()),
        CODE='(()=>{"use strict";\n' + (VIEWER / "src/mesh.js").read_text() + (HERE / "src/app.js").read_text() + "\n})()")
    for name in ("THREE", "CODE"):
        need(not re.search(r"</script|<!--", fields[name], re.I), f"{name} would close its script tag")
    return re.sub(r"\{\{(\w+)\}\}", lambda m: fields[m[1]], (HERE / "src/index.html").read_text())


def read(path, sha, hand, evidence=None) -> dict:
    """The trial in v0.2 layout. The search layouts are accepted only beside their own summary, the later ones only beside their tables."""
    doc = json.loads(Path(path).read_text())
    need(not {"adopted_from", "derived", "repeats", "effort", "missing", "sets", "note", "grip", "wire_check"} & set(doc), "the file marks itself as already converted")
    if doc.get("schema") == records.SIDE or "oblique_ball_handoff" in doc:
        return records.read(doc, sha, hand, evidence)
    if doc.get("schema") not in adopt.SCHEMAS:
        return doc
    side, effort, hashes = adopt.companions(path, sha)
    return dict(adopt.adopt(doc, sha, side, hand, effort), companions=hashes)


def build(manifest, trials, out, *, preview=False, pins=None, made=None, banner="", stamp="", evidence=None, wires=()) -> dict:
    """trials is [(label, path)], at most twelve, all run on the export in `manifest`. A label "Group > Run" puts the run under a group."""
    need(1 <= len(trials) <= 12, "give one to twelve trials")
    grouped = [">" in label for label, _ in trials]
    need(all(grouped) or not any(grouped), "put every trial in a group, or none")
    need(len({label for label, _ in trials}) == len(trials), "two trials share a label")
    need(preview or not (banner or stamp), "only a preview page can carry its own banner")
    pins = pins or json.loads((HERE / "pins.json").read_text())
    hand, rows, report = contract.Hand(rigs.load("slim"), manifest), [], {}
    evidence = evidence and records.Evidence(evidence)
    sets, checks = records.tables(evidence) if evidence else {}, [json.loads(Path(w).read_text()) for w in wires]
    for label, path in trials:
        sha = contract.digest(path)
        try:
            doc = read(path, sha, hand, evidence)
            doc["sets"] = sets.get(doc.get("grip"))
            found = [w for r in checks if (w := records.wires(r, sha, hand))]
            need(len(found) <= 1, "two wire reports describe it")
            if found:
                doc["wire_check"] = found[0]
            if w := doc.get("wire_check"):
                need(w["outcome"] == doc["verdict"]["whole_pickup"]["whole_pickup_class"] and w["frames"] == len(doc["frames"]), "the wire report has another outcome")
                need(not w["wrong"], "its moving wires touched something, and the page has no words for that yet")
            placed, errors = contract.check(doc, hand)
            final, why = contract.status(doc, sha, pins)
            need(final or preview, "not a final trial, " + "; ".join(why))
        except Refused as e:
            raise Refused(f"{label}: {e}") from None
        except (KeyError, TypeError, IndexError) as e:
            raise Refused(f"{label}: the file does not have the expected contents ({type(e).__name__}: {e})") from None
        group, _, name = map(str.strip, label.rpartition(">"))
        rows.append(pack_trial(name, doc, placed, contract.sliding(doc, placed), final, why))
        rows[-1]["sha"] = dict(replay=sha, **{k: v for k in contract.PIN_KEYS if (v := doc["provenance"]["sha256"].get(k))},
                               **doc.get("companions", {}), **doc["provenance"].get("recorded_source", {}))
        rows[-1].update(errors=errors, group=group)
        report[label] = dict(final=final, preview_reasons=why, replay_sha256=sha, frames=len(doc["frames"]),
                             contacts=sum(len(f["contacts"]) for f in doc["frames"]), recorded_class=rows[-1]["verdict"]["raw"], errors=errors, sources=rows[-1]["sha"])
    raw, meshes = geometry(hand, {n for r in rows for n in r["parts"]})
    final = all(r["final"] for r in rows)
    spec = dict(schema="hand20.slim.replay_page.v1", final=final, made=f"{made.day} {made:%B %Y}" if made else "", banner=banner, stamp=stamp, glb=hand.glb, wires=len(hand.parts) - len(hand.pieces), pieces=sum(len(v) for _, v in hand.pieces.values()),
                parts=len(hand.parts), solid=len(hand.pieces), meshes=meshes,
                trials=[{k: v for k, v in r.items() if k != "frames"} for r in rows])
    text = page(spec, dict(mesh=chunk(raw), frames=chunk(json.dumps([r["frames"] for r in rows], separators=(",", ":")).encode())))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")
    return dict(file=out.name, bytes=len(text.encode()), sha256=contract.digest(out), final=final, manifest_sha256=hand.sha, shapes_from_glb_sha256=hand.glb,
                collision_pieces=spec["pieces"], triangles=sum(m["i"] for m in meshes) // 3, trials=report)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True, help="manifest.json of the exact hand export the trials used")
    ap.add_argument("--trial", action="append", required=True, metavar="LABEL=FILE", help="up to twelve, in page order. 'Group > Run=FILE' groups them")
    ap.add_argument("--evidence", type=Path, help="folder holding the files named in evidence.json")
    ap.add_argument("--wires", type=Path, action="append", default=[], help="a report of the wires check, matched to each run by its hash")
    ap.add_argument("--preview", action="store_true", help="accept trials that are not final. The page then says so everywhere")
    ap.add_argument("--date", type=date.fromisoformat, help="shown on the page, as YYYY-MM-DD")
    ap.add_argument("--banner", default="", help="what this preview is, in place of 'Preview on old data'")
    ap.add_argument("--stamp", default="", help="the short form shown on the picture")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    trials = [tuple(x.split("=", 1)) for x in a.trial]
    if any(len(x) != 2 for x in trials):
        ap.error("--trial needs LABEL=FILE")
    try:
        print(json.dumps(build(a.manifest, trials, a.out, preview=a.preview, made=a.date, banner=a.banner, stamp=a.stamp, evidence=a.evidence, wires=a.wires), indent=1))
    except (Refused, ValueError, OSError) as e:
        sys.exit(f"refused: {e}")


if __name__ == "__main__":
    main()
