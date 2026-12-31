"""Read the later recordings of the working hand, which keep less than a trace does, together with the tables they belong to.

`evidence.json` names every file by its place under one folder and its SHA-256. Nothing else is read, and a changed
file is refused. Each recording must match its own summary, its row in the test tables, the hand export, its grasp and
its start position. What a recording leaves out stays None, and the page says so. It is never filled in from another run.
"""
from __future__ import annotations

import csv
from hashlib import sha256
import io
import json
from pathlib import Path

import numpy as np

from .. import audit, grasp
from ..rig import CONTACT, SERVO
from . import adopt, contract
from .contract import GRIP, need

NAMED = json.loads((contract.HERE / "evidence.json").read_text())
SIDE = "hand20.side_wires233.offline_replay_30fps.v1"
NEWER, FIRST, SIDEBALL = "eq_du0.0_dd0.0_sqA", "fixed_dd+1.2_bi55_bm30", "M4_side231"
OBLIQUE, WIRED = "oblique236/oblique_ball_summary.json", "snapshots/side-wires233/out/side_wires233_full_wire_reports.json"
TWINS = "snapshots/oblique-wires236/out/"   # The newer grip was run again for the wire check.
SIDE_SUMMARY = "snapshots/side-wires233/out/side_wires233_summary.json"
COMPARE = "snapshots/compare236/out/compare236_summary.json"
FRESH, FRESH_FIRST, OLDER, NEAR = (f"snapshots/{x}.csv" for x in (
    "ball232/out/holdout231_new", "ball232/out/holdout231_baseline", "ball232/out/prior_blind32_new", "compare236/out/ball232_on_pm1_2mm_24"))
SIDE_NEAR, SIDE_SAME, SIDE_FAR = (f"snapshots/{x}.csv" for x in (
    "side231/out/side231_paired_holdout24", "compare236/out/m4_on_pm1_2mm_8oct_mu025", "friction238/out/m4_wide32_true_mu025"))
AXES = ("up", "along", "depth")


class Evidence:
    def __init__(self, root):
        self.root, self._raw = Path(root), {}

    def raw(self, name) -> bytes:
        if name not in self._raw:
            data = (self.root / name).read_bytes()
            need(sha256(data).hexdigest() == NAMED[name], f"{name} is not the file named in evidence.json")
            self._raw[name] = data
        return self._raw[name]

    def json(self, name):
        return json.loads(self.raw(name))

    def rows(self, name, who=None) -> dict:
        """One row per case, for one grip."""
        rows = [r for r in csv.DictReader(io.StringIO(self.raw(name).decode())) if who is None or who in (r.get("candidate"), r.get("controller"))]
        out = {r["case"]: r for r in rows}
        need(rows and len(out) == len(rows), f"{name} repeats a case or has none for {who}")
        return out


def yes(row) -> bool:
    x = row["clean_working_416"] if "clean_working_416" in row else row["clean_416"]
    need(x in ("True", "False"), "a table row has no verdict")
    return x == "True"


def reach(row) -> float:
    return max(abs(float(row[k])) for k in AXES)


def count(rows, within) -> str:
    need(all(reach(r) <= within for r in rows.values()), f"a start position is more than {within} mm off")
    return f"{sum(map(yes, rows.values()))} of {len(rows)}"


def placed_alike(a, b) -> bool:
    return a.keys() == b.keys() and all(float(a[c][k]) == float(b[c][k]) for c in a for k in AXES)


def friction_of(rows, column="mu") -> float:
    mu = {float(r[column]) for r in rows.values()}
    need(len(mu) == 1, "a table mixes frictions")
    return mu.pop()


def tables(ev) -> dict:
    """How often each grip came out clean, per set of start positions. Sets are never added together."""
    new, first, older, near = ev.rows(FRESH, NEWER), ev.rows(FRESH_FIRST, FIRST), ev.rows(OLDER, NEWER), ev.rows(NEAR, "ball232_eq_sqA")
    need(placed_alike(new, first), "the two grips were not given the same start positions")
    said = ev.json(OBLIQUE)["prior_ball232_reference"]
    slash = lambda x: x.replace("/", " of ")
    got = count(new, 2.2), count(first, 2.2), count(older, 2.2), count(near, 1.2)
    need((slash(said["holdout32_new"]), slash(said["holdout32_baseline_grip224"]), slash(said["prior_blind32_new"])) == got[:3], "the summary and the tables count differently")
    need(friction_of(near) == CONTACT["sliding_friction"], "the 1.2 mm set used another friction")
    ball = lambda a, b, order: dict(heads=[a, b], short=dict(count=got[order], what="fresh starts"), note=f"Clean runs in simulation, all at friction {CONTACT['sliding_friction']}. The older set is a repeat, not new evidence.",
                             rows=[[what, *(cells if order == 0 else cells[::-1])] for what, cells in (
                                 ("Fresh set, ±2.2 mm each way", got[:2]), ("Older set, ±2.2 mm each way", (got[2], slash(said["prior_blind32_baseline_grip224"]))), ("Within ±1.2 mm each way", (got[3], "not run")))])
    side, same, far = ev.rows(SIDE_NEAR, SIDEBALL), ev.rows(SIDE_SAME, SIDEBALL), ev.rows(SIDE_FAR, SIDEBALL)
    need(placed_alike(far, new) and placed_alike(side, near), "the two grips were not given the same start positions")
    # The table of 24 does not state its friction. Eight of its runs were repeated at a stated one and gave every number again.
    need(len(same) == 8 and all(float(r[k]) == float(side[c][k]) for c, r in same.items() for k in ("end_lift_mm", "max_slip_mm", "peak_torque_Nm", *AXES)), "the friction of the 24 side runs is not shown by their repeats")
    need(friction_of(same) == friction_of(far, "effective_mu") == friction_of(near), "the two grips were compared at different frictions")
    wide, hits = count(far, 2.2), sum(int(r["fixture_hits"]) > 0 for r in far.values() if not yes(r))
    side_table = dict(heads=["This grip", "40 mm, 18° grip"], short=dict(count=wide, what="fresh starts"), rows=[["Fresh set, ±2.2 mm each way", wide, got[0]], ["Within ±1.2 mm each way", count(side, 1.2), got[3]]],
                      note=f"Clean runs in simulation, at friction {friction_of(far, 'effective_mu')} and from the same start positions. In {hits} of this grip's {len(far) - sum(map(yes, far.values()))} failures the hand hit the stand. Ball size, wrist tilt and finger moves all differ, so tilt alone does not explain the gap.")
    return {NEWER: ball("This grip", "First grip", 0), FIRST: ball("This grip", "Newer grip", 1), SIDEBALL: side_table}


def wires(report, sha, hand) -> dict | None:
    """One run's moving-wire check, from a report that names the replay by hash."""
    r = next((r for r in report["runs"].values() if r.get("replay_sha256") == sha), None)
    return r and wire_words(report, r, hand)


def wire_words(report, r, hand) -> dict:
    need(report["manifest_sha256"] == hand.sha and report["wires"] == 100, "the wire report is about another hand")
    need(r["between_frames"]["clear"] == r["between_frames"]["legs"] == r["frames"] - 1 or r["wrong"], "the wire report leaves a stretch open")
    least, drawn = {k: v["mm"] for k, v in r["least"].items()}, [t for t in r["own_tap"].values() if "at_deg" in t]
    need(len(drawn) == len(r["artifacts"]) and all(t["at_the_solved_nodes_mm"] == 0 for t in drawn), "the wire report has a drawing flaw the page has no words for yet")
    return dict(frames=r["frames"], outcome=r["outcome_as_recorded"], wrong=r["wrong"], flaws=len(drawn), flaw=max((t["drawn_into_it_mm"] for t in drawn), default=0.), object=least["wire_to_object"], tap=least["tap_or_board_to_object"], stand=least.get("wire_to_stand"))


def twin(doc, case, ev) -> tuple:
    """The report of the repeat run, once that run is shown to move exactly like this recording in every frame."""
    listed, report = ev.json(TWINS + "oblique_wires236_summary.json"), ev.json(TWINS + "oblique_wires236_full_wire_reports.json")
    kept = listed["retained_30fps_replays"][case]
    other = ev.json(TWINS + kept["file"])
    need(NAMED[TWINS + kept["file"]] == kept["sha256"] and other["fingerprint_sha256"] == listed["recipe_fingerprint_sha256"] == doc["oblique_ball_handoff"]["fingerprint_sha256"]
         and other["trial"] == doc["trial"] and other["tilt_x_deg"] == doc["tilt_x_deg"], "the wire check used another grasp")
    keys = "step", "t_s", "phase", "q_deg", "palm_pos_mm", "palm_quat_wxyz", "object_pos_mm", "object_quat_wxyz", "support_N"
    need([[f[k] for k in keys] for f in other["frames"]] == [[f[k] for k in keys] for f in doc["frames"]], "the wire check used another run")
    return report, report["runs"][case]


def same(score, row, what):
    for a, b in (("end_lift_mm",) * 2, ("max_slip_mm",) * 2, ("peak_torque_Nm",) * 2):
        need(score[a] == float(row[b]), f"its {a} is not the one in {what}")


def moved(offset) -> str:
    return f"The hand came in {np.linalg.norm(offset):.1f} mm off its planned place."


def oblique(doc, sha, name, hand, ev) -> dict:
    """The newer 40 mm ball grip. Shape as in a ball search, plus a handoff block."""
    side, note, case = ev.json(OBLIQUE), doc["oblique_ball_handoff"], doc["verdict"]["score"]["case"]
    need(note["schema"] == side["schema"] and side["replays"].get(case) == Path(name).name, "the summary lists another file for this case")
    claims = [x["disclaimer"] for x in (note, side)]
    need(all(c["analysis_only_simulation"] is c["no_certification"] is c["no_bench_or_hardware_claim"] is True and c["eligible_or_publishable"] is False for c in claims), "it claims more than a simulation")
    had, p = side["verified_inputs"], note["provenance"]
    need(p["working_manifest_sha256"] == had["working_manifest_sha256"] == hand.sha and p["skeleton_sha256"] == had["skeleton_sha256"] == hand.skeleton
         and p["wire_stamp"] == had["wire_stamp"] and had["wire_stamp"] in doc["calibration_key"], "it was run on another hand export")
    need(note["case"] == case and note["candidate_id"] == side["candidate_id"] == doc["candidate"] == NEWER and note["fingerprint_sha256"] == side["fingerprint_sha256"], "it belongs to another grasp or case")
    rows = [r for r in side["results"] if (r["candidate"], r["case"]) == (NEWER, case)]
    need(len(rows) == 1, "the summary has no single row for this run")
    row, score, off = rows[0], doc["verdict"]["score"], note["fixture"]["offset_mm"]
    same(score, row, "the summary")
    need(all(row[k] == v for k, v in note["outcome"].items() if k in row) and row["whole_pickup_class"] == doc["verdict"]["whole_pickup"]["whole_pickup_class"], "its handoff note and the summary disagree")
    fix, t = note["fixture"], doc["trial"]
    need((fix["radius_mm"], fix["mass_g"], fix["stand_mm"], fix["tilt_x_deg"], fix["base_center_mm"]) == (t["size_mm"][0], t["mass_g"], t["stand_mm"], doc["tilt_x_deg"], t["center_mm"]), "its handoff note describes another setup")
    stated = ev.json(COMPARE)["results"]["nominal"]["ball232_mu025"]
    need(stated["mu"] == CONTACT["sliding_friction"], "this grip was tested at another friction")
    if case != "nominal":
        listed, before = ev.rows(FRESH, NEWER)[case], ev.rows(FRESH_FIRST, FIRST)[case]
        same(score, listed, "the test table")
        need(yes(listed) == row["clean_working_416"] and all(float(listed[k]) == off[k] for k in AXES), "it is not the start position in the test table")
        words = f"Start {case} of the fresh set. {moved(list(off.values()))} " + ("The first grip dropped this same start." if before["sim_retained"] == "False" and yes(listed) else "The first grip dropped it too." if before["sim_retained"] == "False" else "")
    else:
        need(not any(off.values()), "a planned start was moved")
        same(score, stated, "the repeat that states its friction")
        words = "The planned start, not one of the counted ones."
    offset = [off["depth"], off["along"], off["up"]]
    won = dict(replay_sha256=sha, fingerprint_sha256=note["fingerprint_sha256"], candidate_id=note["candidate_id"], offset_mm=offset)
    stand_in = dict(publishable=False, qualification=doc["qualification"], manifest_sha256=hand.sha, geometry_id=t["geometry_id"], run=won)
    out = adopt.adopt(doc, sha, stand_in, hand, row=row)
    need(row["pad_force_screen_2N_5N_ok"] is True, "a pad was pushed harder than its limit, and the page has no words for that yet")
    out.update(adopted_from=f"{doc['schema']} by tools.working_grip.oblique_ball", grip=NEWER, note=words.strip(), wire_check=wire_words(*twin(doc, case, ev), hand),
               derived=["Its summary lists this file, grasp, hand export and case, and its row and the test table give the same lift, movement and torque."
                        if case != "nominal" else "Its summary lists this file, grasp and hand export, and its row gives the same lift, movement and torque.",
                        "Friction, torque limit and solver step are the simulation defaults, not values stored in the replay.",
                        "Contact directions were not stored. On a ball they follow exactly from the contact point.",
                        "The wires were checked on a repeat that has the same joints, wrist, ball and support in every frame.",
                        "Torque was kept only as the highest of the run. Movement in the hand is counted from the last recorded frame before the lift, up to 18 ms early."])
    return out


def sideways(doc, sha, name, hand, ev) -> dict:
    """The 36 mm side ball grip. Its frames hold the push of each part, not friction, depth or the stand's share."""
    side, case, p, score = ev.json(SIDE_SUMMARY), doc["case"], doc["provenance"], doc["verdict"]["score"]
    listed = side["offline_30fps_replays"].get(case, {})
    need(listed.get("sha256") == sha and listed["file"] == Path(name).name and case == score["case"], "the summary lists another file for this case")
    need(doc["controller_id"] == SIDEBALL and p["working_manifest_sha256"] == side["working_manifest_sha256"] == hand.sha and p["skeleton_sha256"] == hand.skeleton
         and all(p[k] == side[k] for k in ("wire_stamp", "motion_inventory_sha256", "recipe_fingerprint_sha256", "source_commit")), "it was run on another hand export")
    where = ev.rows("snapshots/side-wires233/out/side_wires233_holdout24.csv")[case]
    off = {k: float(where[k]) for k in AXES}
    trial = dict(doc["trial"])
    # The start position is stored inside the grasp here. Taking it out must give the grasp's own hash.
    base = dict(trial, center_mm=np.round(np.array(trial["center_mm"]) + [off["up"], -off["along"], off["depth"]], 3).tolist())
    need(adopt._hash(dict(trial=base, thumb_delay_s=doc["thumb_close_delay_s"])) == p["recipe_fingerprint_sha256"], "the grasp or start position does not match its fingerprint")
    compared = ev.json(COMPARE)
    need(compared["manifest_sha256"] == hand.sha, "the friction repeats used another hand export")
    if case == "nominal":
        rerun = compared["results"]["nominal"]["m4_mu025"]
        need(not any(off.values()), "a planned start was moved")
        words = "The planned start, not one of the counted ones."
    else:
        rerun, row = ev.rows(SIDE_SAME, SIDEBALL)[case], ev.rows(SIDE_NEAR, SIDEBALL)[case]
        same(score, row, "the test table")
        need(yes(row) and row["pad_struct_ok"] == row["cmc_60_ok"] == row["curl_rule_2_2mm_ok"] == "True" and all(float(row[k]) == off[k] for k in AXES), "it is not that start position, or it broke a limit")
        words = f"Start {case} of the 24. {moved(list(off.values()))}"
    same(score, rerun, "the repeat that states its friction")   # The recording does not state one.
    clean = dict(clean_416=True, retained=True, safety_fail=False, pad_struct_ok=True, forb_peak_N=0., fixture_hits=0, self_hits=0)
    need(all(str(rerun[k]) == str(v) for k, v in clean.items()) and doc["verdict"]["whole_pickup"] == dict(whole_pickup_class=contract.CLEAN[0]) and doc["verdict"]["retained"] is score["retained"] is True,
         "only a clean run can be shown from this layout, since it keeps no reasons")
    need(trial["shape"] == "sphere" and trial["geometry_id"] == hand.rig.geometry_id(), "it was run on another hand geometry or object")
    need(abs(score["mean_up_N"] - score["weight_N"]) < .01 * score["weight_N"] and abs(score["weight_N"] - trial["mass_g"] * 9.81e-3) < 1e-4, "the solver's own upward force does not match the weight")
    first = doc["frames"][0]
    adopt.starts(trial, first, *adopt.level(trial, 0.))
    wrist, frames, seen, r = grasp.stage_rotation(grasp.Trial(**trial)), [], {}, trial["size_mm"][0]
    for f in doc["frames"]:
        palm, thing, at = contract.matrix(f["palm_pos_mm"], f["palm_quat_wxyz"]), np.array(f["object_pos_mm"]), f"at {f['t_s']} s"
        need(np.abs(palm[:3, :3] - wrist).max() < 1e-3, f"the wrist turns {at}, but it is on straight slides")
        need(not f["hand_fixture_contacts"] and not f["hand_self_contacts"], f"the hand touches itself or the stand {at}, and the tables say it did not")
        links, rows = {k: palm @ t for k, t in hand.rig.sk.frames(hand.rig.named(np.array(f["q_deg"]))).items()}, []
        for c in f["contacts"]:
            part = hand.parts.get(c["part"])
            need(part is not None and part["body"] == c["body"], f"unknown part {c['part']} {at}")
            t = links[c["body"]]
            world = t[:3, :3] @ c["pos_local_mm"] + t[:3, 3]
            n = np.array(c["normal_world"])
            need(abs(np.linalg.norm(n) - 1) < 2e-3 and n @ (thing - world) > .998 * np.linalg.norm(thing - world), f"{c['part']} {at} does not push square on the ball")
            rows.append(dict(c, material=part["material"], approved_soft=c["bucket"] == GRIP[0], pos_world_mm=world.tolist(), friction_world_N=None, max_depth_mm=None))
            s = seen.setdefault(c["part"], dict(body=c["body"], material=part["material"], bucket=c["bucket"], peak_normal_N=0., first_s=f["t_s"], last_s=0., duration_s=None))
            s.update(peak_normal_N=max(s["peak_normal_N"], c["normal_N"]), last_s=f["t_s"])
        need(all(c["bucket"] == GRIP[0] == audit.classify_contact_part(c["part"], c["material"]) for c in rows), f"something other than a soft pad touches the ball {at}")
        frames.append(dict(f, contacts=rows, lift_mm=round(f["object_pos_mm"][2] - first["object_pos_mm"][2], 3), support_N=None, normal_total_N=sum(c["normal_N"] for c in rows),
                           at_cap=f["peak_torque_Nm"] >= SERVO["torque_cap_Nm"] - 1e-5))
    need(max(s["peak_normal_N"] for s in seen.values()) <= float(rerun["max_pad_N"]) + .06, "a pad pushes harder than its table says")
    need(max(f["peak_torque_Nm"] for f in frames) <= score["peak_torque_Nm"] + 2e-5, "a frame has more torque than the run")
    whole = dict(whole_pickup_class=contract.CLEAN[0], no_go_reasons=[], prelift_kinematics=None, false_clean_prevented=False,
                 full_sequence_contacts=dict(parts=seen, hand_fixture_contacts=[], hand_self_contacts=[]))
    report = ev.json(WIRED)
    return dict(adopt.layout(trial, hand, frames, whole, score, mu=float(rerun["mu"])), adopted_from=f"{doc['schema']} by tools.working_grip.side_ball", wrist_tilt_deg=0.,
                missing=["friction", "depth", "support"], grip=SIDEBALL, note=words, offset_mm=[off["depth"], off["along"], off["up"]], wire_check=wire_words(report, report["runs"][case], hand),
                derived=["Its summary names this exact file, grasp, hand export and case.",
                         f"The recording does not state its friction. A repeat at {rerun['mu']} gave the same lift, movement and torque to every digit kept, so that is the friction shown.",
                         "Friction force, contact depth, the stand's share and tipping before the lift were not recorded. The part list comes from the recorded frames. That only soft pads touched, at every step, is the test tool's own finding.",
                         "Contact points were stored on the hand part and are placed here with the recorded joint angles."])


def read(doc, sha, hand, ev) -> dict:
    need(ev is not None, "this layout can only be read beside its tables, give --evidence")
    name = next((k for k, v in NAMED.items() if v == sha), None)
    need(name is not None, "evidence.json does not name this file")
    return (sideways if doc.get("schema") == SIDE else oblique)(doc, sha, name, hand, ev)
