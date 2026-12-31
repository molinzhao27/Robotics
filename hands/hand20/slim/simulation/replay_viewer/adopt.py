"""Read runs from the grasp searches, and traces of tools.working_grip, as the v0.2 layout the page checks. No recorded number changes.

Those recorders keep less than v0.2 does. A run is accepted only with the
summary in its folder that names its exact hash, and with the 1000 Hz effort
file that summary names, if any. What these imply is worked out here and listed
in `derived`. What they do not imply stays None.
"""
from __future__ import annotations

import gzip
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .. import grasp
from ..rig import CONTACT, SERVO
from ..trial_replay.recorder import SCHEMA as V2
from . import contract
from .contract import need

CARD = ("hand20.slim.card_balance_replay.v0.1", "hand20.slim.short_card_replay.v0.1")
BALL = "hand20.slim.ball_oblique_replay.v0.1"
SCHEMAS = (*CARD, BALL)
EFFORT = ("hand20.slim.trial_effort_sidecar.v0.1", "hand20.slim.effort_sidecar_1000hz.v0.1")
FPS, STRIDE, DT = 30, 33, .001
STEPS = round(grasp.END / DT)


def _hash(row) -> str:
    return sha256(json.dumps(row, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def fingerprints(doc) -> list[str]:
    """The search's own hash of a grasp, so a summary cannot be paired with another one."""
    if doc["schema"] == BALL:
        row = dict(trial=grasp.dump(grasp.Trial(**doc["trial"])), th_lead=round(doc["th_lead"], 4))
        out = [_hash(dict(row, tilt_x_deg=round(doc["tilt_x_deg"], 3), early_power=round(doc["early_power"], 4)))]
        if doc["tilt_x_deg"] == 0 and doc["early_power"] == 1:   # A control keeps the hash of its older search, which had neither.
            out.append(_hash(row))
        return out
    spec = doc["spec"]
    return [_hash(dict(trial=grasp.dump(grasp.Trial(**spec["trial"])),
                      r=np.asarray(spec["r_world_from_palm"]).round(6).tolist(), app=np.asarray(spec["approach_axis_world"]).round(6).tolist(),
                      w=np.asarray(spec["wrist_arrived_world_mm"]).round(3).tolist(), yaw=round(spec["yaw_deg"], 2),
                      ff=round(spec["f_finger_touch"], 4), ft=round(spec["f_thumb_touch"], 4), us=round(spec["sync_u_target"], 3)))]


def entry(side, sha):
    """The part of a summary that describes the replay with this hash."""
    if isinstance(side, dict):
        if side.get("replay_sha256") == sha:
            return side
        side = list(side.values())
    return next((e for x in side if (e := entry(x, sha))), None) if isinstance(side, list) else None


def companions(path, sha) -> tuple[dict, dict | None, dict]:
    """The summary beside a run that names its hash, its effort file, and the hashes of both."""
    sides = [p for p in sorted(Path(path).parent.glob("*summary*.json")) if sha in p.read_text()]
    need(len(sides) == 1, f"{len(sides)} summaries beside it name its hash, expected one")
    side = json.loads(sides[0].read_text())
    won, hashes = entry(side, sha), dict(summary=contract.digest(sides[0]))
    need(won is not None, "the summary does not describe it")
    name, want = (next((won[k] for k in won if k.startswith("effort_sidecar") and k.endswith(end)), None) for end in ("_file", "_sha256"))
    if name is None:
        return side, None, hashes
    file = Path(path).parent / Path(name).name
    need(file.is_file() and contract.digest(file) == want, "its effort file is missing or is not the one the summary names")
    raw = file.read_bytes()
    return side, json.loads(gzip.decompress(raw) if file.suffix == ".gz" else raw), dict(hashes, effort=want)


def gate(row, whole, score) -> dict:
    """The working-hand tool's own verdict. It is stricter than the pickup check, so its extra reasons are added."""
    need(row["sim_retained"] == score["retained"] and abs(row["end_lift_mm"] - score["end_lift_mm"]) < 1e-9
         and row["clean_whole_pickup_full_soft"] == whole["clean_whole_pickup_full_soft"], "the tool's row belongs to another run")
    why = []
    if not row["within_60deg_cmc"]:
        why.append(f"working_thumb_base({max(row['max_cmd_thumb_cmc_deg'], row['max_actual_thumb_cmc_deg']):g})")
    if not row["curl_rule_2_2mm_ok"]:
        why.append(f"working_finger_curl({min(row['cmd_min_curl_gap_mm'], row['actual_min_curl_gap_mm']):g})")
    for key, what in (("motion_min_loom", "the object"), ("wire_table_min", "the table"), ("wire_stand_min", "the stand")):
        if row[f"{key}_mm"] == "" and key == "wire_stand_min":   # The block stands on the table.
            continue
        if row[f"{key}_mm"] <= 0:
            why.append(f"working_wire_touch({row[f'{key}_part']} and {what})")
    clean = whole["whole_pickup_class"] in contract.CLEAN
    if clean and not whole["clean_whole_pickup_full_soft"]:
        why.append("working_not_only_pads()")
    if clean and row["safety_contact_failure"]:
        why.append("working_safety_contact()")
    need(row["clean_working_416"] == (clean and not why), "the tool's verdict does not follow from its row")
    return dict(whole, no_go_reasons=[*whole["no_go_reasons"], *why], whole_pickup_class="rejected_working_limit" if clean and why else whole["whole_pickup_class"]) if why else whole


def push(trial, p) -> tuple[np.ndarray, float]:
    """Direction of a hand contact at p, in the object's frame, and how far p is outside the surface."""
    if trial["shape"] == "sphere":
        r = float(np.linalg.norm(p))
        return -p / r, r - trial["size_mm"][0]
    gap = np.abs(p) - np.array(trial["size_mm"], float)
    k = int(np.argmax(gap))
    n = np.zeros(3)
    n[k] = -np.sign(p[k])
    return n, float(gap[k])


def torque(effort, doc, sha, hand) -> np.ndarray:
    """Highest joint torque at every solver step, once the effort file is shown to be this run's."""
    score, own = doc["verdict"]["score"], effort.get("schema") == EFFORT[0]
    need(effort.get("schema") in EFFORT and effort["publishable"] is False, "unknown effort file")
    if own:
        p, series = effort["provenance"], effort["series"]
        need(p["replay_sha256"] == sha and p["manifest_sha256"] == hand.sha and p["skeleton_sha256"] == hand.skeleton, "the effort file belongs to another run or hand")
        need(effort["actuators"]["joint_names"] == list(hand.rig.sk.JOINTS), "the effort file has another joint order")
        t, top = series["t_s"], np.abs(np.array(series["torque_Nm"], float)).max(axis=1)
    else:
        need(effort["calibration_key"] == doc["calibration_key"] and effort["candidate"] == doc["candidate"] and effort["case"] == score["case"], "the effort file belongs to another run")
        t, top = effort["t_s"], np.array(effort["max_abs_torque_step_Nm"], float)
        base = list(hand.rig.sk.JOINTS).index("thumb_cmc")
        need(max(abs(effort["thumb_cmc_actual_deg"][f["step"]] - f["q_deg"][base]) for f in doc["frames"]) < 2e-3, "the effort file is out of step with the frames")
    need(len(t) == len(top) == STEPS and np.abs(np.array(t) - np.arange(STEPS) * DT).max() < 1e-6, "the effort file misses solver steps")
    need(abs(top.max() - score["peak_torque_Nm"]) < 2e-5, "the effort file has another peak torque")
    return top


def level(trial, tilt_deg) -> tuple:
    """Wrist direction, where it arrives and the way it comes in, for a grasp on straight slides."""
    wrist = Rotation.from_euler("x", tilt_deg, degrees=True).as_matrix() @ grasp.stage_rotation(grasp.Trial(**trial))
    return wrist, np.array([0., 0., trial["stand_mm"] + trial["size_mm"][-1]]) - wrist @ np.array(trial["center_mm"]), wrist[:, 2]


def starts(trial, first, wrist, arrived, axis):
    rest = np.array([0., 0., trial["stand_mm"] + trial["size_mm"][-1]])
    need(first["object_quat_wxyz"] == [1., 0., 0., 0.] and np.abs(rest - first["object_pos_mm"]).max() < 1e-3, "the object does not start upright on its support")
    start = contract.matrix(first["palm_pos_mm"], first["palm_quat_wxyz"])
    need(np.abs(start[:3, :3] - wrist).max() < 1e-5 and np.abs(start[:3, 3] - arrived - grasp.APPROACH * 1e3 * axis).max() < .5, "the wrist does not start where the grasp says")


def layout(trial, hand, frames, whole, score, *, mu=CONTACT["sliding_friction"], recorded=None) -> dict:
    """The parts of v0.2 that are the same for every converted run."""
    phases = dict(settle=[0., grasp.START], approach=[grasp.START, grasp.CLOSE], close=[grasp.CLOSE, grasp.PRELOAD],
                  preload=[grasp.PRELOAD, grasp.RAISE], raise_stage=[grasp.RAISE, grasp.HOLD], hold=[grasp.HOLD, grasp.END], release=None)
    return dict(
        schema=V2, qualification="simulation_replay_only", publishable=False, controller_or_hardware_claim=False,
        collision_model="mujoco_convex_slab_approximation", units=contract.UNITS, frames_convention=dict(world="Z-up right-handed mm"),
        provenance=dict(rig=hand.rig.name, geometry_id=trial["geometry_id"], variant=hand.data["variant"], part_count=len(hand.parts),
                        provisional=False, manifest_sha256=hand.sha, skeleton_sha256=hand.skeleton, sha256=dict(manifest_json=hand.sha), recorded_source=recorded or {}),
        trial=dict({k: trial[k] for k in ("name", "shape", "size_mm", "mass_g", "digits", "across", "stand_mm")}, case=score["case"]),
        commanded=dict(joint_names=list(hand.rig.sk.JOINTS)), frames=frames,
        verdict=dict(whole_pickup=whole, historical_lift_only=dict(score=score)),
        simulation_config=dict(fps=FPS, dt_s=DT, stride_steps=STRIDE, frame_count=len(frames), duration_s=grasp.END, torque_cap_Nm=SERVO["torque_cap_Nm"],
                               mu=mu, soft_mu=None, unpowered=False, release=False, shake_mps2=0., phases=phases))


def adopt(doc, sha, side, hand, effort=None, row=None) -> dict:
    """The run in v0.2 layout, once its summary is shown to describe this exact file, grasp and hand. `row` is its checked table row, see records.py."""
    need(doc.get("schema") in SCHEMAS, "unknown layout")
    ball, rig, won = doc["schema"] == BALL, hand.rig, entry(side, sha)
    need(won is not None, "the summary describes another replay file")
    need(doc["publishable"] is side["publishable"] is False and "non_publishable" in side["qualification"], "it claims to be publishable")
    spec = doc if ball else doc["spec"]
    trial, whole, score = spec["trial"], doc["verdict"]["whole_pickup"], doc["verdict"]["score"]
    named = side.get("manifest_sha256") or side.get("plate_manifest_sha256") or side.get("manifest_info", {}).get("manifest_sha256") or side.get("plate_manifest_sha256_16")
    need(isinstance(named, str) and len(named) in (16, 64) and hand.sha.startswith(named), "the summary names another hand export")
    need(side["geometry_id"] == trial["geometry_id"] == rig.geometry_id(), "it was run on another hand geometry")
    need(won["fingerprint_sha256"] in fingerprints(doc) and won["candidate_id"] == (doc["candidate"] if ball else spec["name"]), "the grasp does not match its fingerprint")
    need(trial["shape"] in ("sphere", "box") and trial["mass_g"] == score["mass_g"], "it holds an unexpected object")
    working = "row" in won   # A trace of tools.working_grip. Only that may show a run that failed.
    need(score["retained"] or working or row, "it was not held, and it is not a trace of tools.working_grip")
    need(abs(score["weight_N"] - trial["mass_g"] * 9.81e-3) < 1e-4 and (not score["retained"] or abs(score["mean_up_N"] - score["weight_N"]) < .01 * score["weight_N"]),
         "the solver's own upward force does not match the weight")
    if working:
        need(side["analysis_only_simulation"] is True and side["controller_or_hardware_claim"] is False and side["skeleton_sha256"] == hand.skeleton
             and won["case"] == score["case"] == won["row"]["case"], "the trace belongs to another run, or claims more than a simulation")
        drift = [k for k in contract.NEEDED if side["source_sha256"].get(k) != contract.digest(contract.SIM / contract.SOURCES[k])]
        need(not drift, "collision, friction or part roles have changed since it was run: " + ", ".join(drift))
        row = won["row"]
    if row:
        whole = gate(row, whole, score)
    seen = whole["full_sequence_contacts"]
    # These lists cover every solver step. Only a trace carries them per frame, so elsewhere they must be empty.
    for key, tag, names in (("hand_fixture_contacts", "hand_fixture_contact", ("hand_geom", "fixture")), ("hand_self_contacts", "hand_self_contact", ("geom_a", "geom_b"))) if working else ():
        need(bool(seen[key]) == any(x.startswith(tag) for x in whole["no_go_reasons"]), "the verdict leaves out a contact of the hand with itself, the stand or the table")
        need({frozenset(c[k] for k in names) for f in doc["frames"] for c in f[key]} <= {frozenset(c.get(k) for k in names) for c in seen[key]}, "a frame shows a hand contact that the full-rate record does not have")
    need(working or not seen["hand_fixture_contacts"] and not seen["hand_self_contacts"], "the hand touched itself or the table, and the frames do not say when")
    top = torque(effort, doc, sha, hand) if effort else None

    first = doc["frames"][0]
    if ball:
        wrist, arrived, axis = level(trial, spec["tilt_x_deg"])
    else:
        wrist, arrived, axis = np.array(spec["r_world_from_palm"]), np.array(spec["wrist_arrived_world_mm"]), np.array(spec["approach_axis_world"])
    arrived = arrived - np.array(won.get("offset_mm", (0., 0., 0.)))   # The hand is moved, the object always starts in one place.
    starts(trial, first, wrist, arrived, axis)
    still = [f for f in doc["frames"] if f["t_s"] <= grasp.RAISE][-1]
    held, after, frames = np.subtract(still["object_pos_mm"], still["palm_pos_mm"]), next(f for f in doc["frames"] if f["t_s"] >= grasp.RAISE), []
    for f in doc["frames"]:
        palm, thing = contract.matrix(f["palm_pos_mm"], f["palm_quat_wxyz"]), contract.matrix(f["object_pos_mm"], f["object_quat_wxyz"])
        need(np.abs(palm[:3, :3] - wrist).max() < 1e-3, f"the wrist turns at {f['t_s']} s, but it is on straight slides")
        links = {k: palm @ t for k, t in rig.sk.frames(rig.named(np.array(f["q_deg"]))).items()}
        rows = []
        for c in f["contacts"]:
            world, t = np.array(c["pos_world_mm"]), links[c["body"]]
            n, gap = push(trial, thing[:3, :3].T @ (world - thing[:3, 3]))
            n = np.array(c["normal_world"]) if working else thing[:3, :3] @ n
            # Exact on a ball. On a block the solver's own direction is usually within 2 degrees of the face.
            # Recorded friction is square to it, so a wrong face or an edge contact shows up here.
            need(abs(gap) < c["max_depth_mm"] + .05 and abs(n @ c["friction_world_N"]) < .02 * c["normal_N"] + 2e-4, f"{c['part']} at {f['t_s']} s does not push square on the surface")
            rows.append(dict(c, approved_soft=c["bucket"] == contract.GRIP[0], normal_world=n.tolist(),
                             pos_local_mm=c["pos_local_mm"] if working else (t[:3, :3].T @ (world - t[:3, 3])).tolist()))
        moved = f["slip_mm"] if working else np.linalg.norm(np.subtract(f["object_pos_mm"], f["palm_pos_mm"]) - held) if f["t_s"] >= grasp.RAISE else 0.
        tau = None if top is None else float(top[f["step"]])
        frames.append(dict(f, contacts=rows, lift_mm=round(f["object_pos_mm"][2] - first["object_pos_mm"][2], 3), slip_mm=round(float(moved), 3),
                           peak_torque_Nm=tau, at_cap=None if tau is None else tau >= SERVO["torque_cap_Nm"] - 1e-5,
                           normal_total_N=sum(c["normal_N"] for c in rows), hand_fixture_contacts=f["hand_fixture_contacts"] if working else [],
                           hand_self_contacts=f["hand_self_contacts"] if working else []))
    recorded = dict(side["source_sha256"], tool_summary=side["tool_summary_sha256"]) if working else effort["provenance"].get("source_sha256", {}) if effort and "provenance" in effort else {}
    derived = [
        "tools.working_grip chose the grasp, the case and the result. The run was repeated to record it, and gave every number in the tool's own table.",
        "Friction, torque limit and solver step are the simulation defaults, not values stored in the replay.",
        f"Contact directions and torque were read from the solver. The tool's summary names this hand and its {len(side['source_sha256'])} source files were hashed."] if working else [
        "Its summary names this exact replay, grasp and hand export." + (" So does its 1000 Hz effort file, or it matches the frames step by step." if effort else ""),
        "Friction, torque limit and solver step are the simulation defaults, not values stored in the replay.",
        "Contact directions were not stored. " + ("On a ball they follow exactly from the contact point." if ball else "Arrows use the block's flat faces, which can be a degree or two off."),
        "Lift and slide come from the recorded poses. Movement in the hand is counted from the last recorded frame before the lift, up to 18 ms early."]
    if doc.get("qualification", "").startswith("historic") and "interim" in side["qualification"]:
        derived.append("The replay's own header still carries an older study's label. Its summary and effort file name the export used here.")
    return dict(
        layout(trial, hand, frames, whole, score, recorded=recorded), adopted_from=doc["schema"] + (" by tools.working_grip" if working else ""), derived=derived,
        wrist_tilt_deg=float(spec["tilt_x_deg"] if ball else spec["tilt_deg"]), repeats=repeats(won), exact=working, effort=top, offset_mm=won.get("offset_mm"),
        # The solver counts from the instant the lift begins. That falls between two frames, so this is how far off the count can be.
        slack_mm=0. if working else float(np.linalg.norm(np.subtract(after["object_pos_mm"], after["palm_pos_mm"]) - held)), grip=doc["candidate"] if ball and working else None)


def repeats(won) -> dict | None:
    """How often the same grasp came out clean from start positions kept back until it was fixed."""
    if won.get("blind_total"):
        return dict(clean=won["blind_clean"], total=won["blind_total"], locked=True)
    split = won.get("sealed_heldout_12_split")
    if split:
        return dict(clean=split["clean_soft"], total=split["total"])
    for clean, total in (("sealed_heldout_12_clean_soft", "sealed_heldout_12_total"), ("held_out_clean_bounded_soft", "held_out_total"), ("held_out_clean_soft", "held_out_total")):
        if clean in won:
            return dict(clean=won[clean], total=won[total])
    return None
