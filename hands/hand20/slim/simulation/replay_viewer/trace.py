"""Record the runs shown on the page for the 416-part working hand.

    python -m slim.simulation.replay_viewer.trace --run <tools.working_grip --out folder> \
        --manifest <working/manifest.json> --expected-manifest-sha256 <64 hex> --out <new folder>

`tools.working_grip` decides the grasps, the cases and the results, but writes
only one table row per case. This repeats three of its cases with its own locked
grasps and simulators, recording on: both nominal runs, and the ball it dropped.
Each repeat must give every number of the tool's own row, or nothing is written.
The simulators keep no contact directions and no hand-to-stand contacts per frame,
so those are read from the solver after each step, which changes nothing in it.
Run it on the machine the tool ran on. No drop in the run means no third file.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import platform
import sys
from unittest import mock

import mujoco
import numpy as np

from slim.architecture.motion_guard import profile_sha
from tools import working_grip as tool
from tools.working_grip.replay import require_contact_list
from .. import audit, grasp, inertia, replay, rig as rigs
from ..rig import MM
from ..search.ball_oblique import search as ball
from ..search.card_balance import search as block
from . import adopt, contract
from .contract import Refused, need

HAND20 = contract.SIM.parents[1]
KIND = "working_416_engineering_diagnostic_non_publishable"
SOURCES = dict({k: contract.SIM / f for k, f in contract.SOURCES.items()},
               working_grip_locked_py=HAND20 / "tools/working_grip/locked.py", working_grip_manifest_py=HAND20 / "tools/working_grip/manifest.py",
               working_grip_replay_py=HAND20 / "tools/working_grip/replay.py", ball_oblique_search_py=contract.SIM / "search/ball_oblique/search.py",
               card_balance_search_py=contract.SIM / "search/card_balance/search.py", card_oblique_search_py=contract.SIM / "search/card_oblique/search.py",
               inertia_py=contract.SIM / "inertia.py", trace_py=Path(__file__).resolve())


class Watch:
    """Takes the place of `mujoco` inside a simulator. Every call goes through as it is, and each step is then read."""

    def __init__(self, rig):
        self.joints, self.frames, self.torque, self.thumb, self.held = rig.sk.JOINTS, {}, [], [], None

    def __getattr__(self, name):
        return getattr(mujoco, name)

    def mj_step(self, m, d):
        self.thumb.append(float(np.rad2deg(d.qpos[m.joint("thumb_cmc").qposadr[0]])))
        mujoco.mj_step(m, d)
        i, dt = len(self.torque), m.opt.timestep
        self.torque.append(float(np.abs(d.actuator_force[:len(self.joints)]).max()))
        apart = (d.xpos[m.body("object").id] - d.xpos[m.body("palm").id]) / MM
        if self.held is None and i * dt >= grasp.RAISE - 1e-9:
            self.held = apart.copy()
        if i % adopt.STRIDE == 0 or i == round(grasp.END / dt) - 1:
            self.frames[i] = dict(self.contacts(m, d), slip_mm=0. if self.held is None else round(float(np.linalg.norm(apart - self.held)), 3), peak_torque_Nm=round(self.torque[-1], 5))

    @staticmethod
    def contacts(m, d) -> dict:
        thing, supports, force = m.geom("object").id, {m.geom(g).id for g in range(m.ngeom) if m.geom(g).name in ("table", "stand")}, np.zeros(6)
        parts, fixture, own = {}, [], []
        for k, c in enumerate(d.contact):
            a, b = int(c.geom1), int(c.geom2)
            mujoco.mj_contactForce(m, d, k, force)
            push, depth = float(force[0]), max(0., -float(c.dist) / MM)
            if thing in (a, b):
                other = b if a == thing else a
                if other in supports or push <= 1e-4:   # The simulators' own threshold.
                    continue
                name, link = m.geom(other).name, m.geom_bodyid[other]
                row = parts.setdefault(audit.part_of(name) if name.startswith("cad_") else name, [0., np.zeros(3), np.zeros(3)])
                row[0] += push
                row[1] += push * c.frame[:3] * (1 if b == thing else -1)
                row[2] += push * (d.xmat[link].reshape(3, 3).T @ (c.pos - d.xpos[link])) / MM
            elif a in supports or b in supports:
                hand, fix = (b, a) if a in supports else (a, b)
                fixture.append(dict(hand_geom=m.geom(hand).name, fixture=m.geom(fix).name, normal_N=round(push, 4), depth_mm=round(depth, 4)))
            else:
                own.append(dict(geom_a=m.geom(a).name, geom_b=m.geom(b).name, body_a=m.body(m.geom_bodyid[a]).name, body_b=m.body(m.geom_bodyid[b]).name,
                                depth_mm=round(depth, 4), normal_N=round(push, 4)))
        return dict(parts={k: dict(normal_N=round(f, 4), normal_world=(n / np.linalg.norm(n)).round(4).tolist(), pos_local_mm=(p / f).round(3).tolist()) for k, (f, n, p) in parts.items()},
                    hand_fixture_contacts=fixture, hand_self_contacts=own)

    def complete(self, frames) -> list:
        """The simulator's frames with what was read added. Both must hold the same contacts and forces."""
        out = []
        for f in frames:
            seen = dict(self.frames[f["step"]])
            parts = seen.pop("parts")
            need({c["part"]: c["normal_N"] for c in f["contacts"]} == {k: v["normal_N"] for k, v in parts.items()}, f"the contacts read at {f['t_s']} s are not the simulator's own")
            out.append(dict(f, **seen, contacts=[dict(c, **parts[c["part"]]) for c in f["contacts"]]))
        return out


def table(path) -> dict:
    with open(path, newline="", encoding="utf-8") as f:
        return {r["case"]: r for r in csv.DictReader(f)}


def typed(row) -> dict:
    out = {}
    for k, v in row.items():
        try:
            out[k] = {"True": True, "False": False}[v] if v in ("True", "False") else float(v)
        except ValueError:
            out[k] = v
    return out


def dropped(rows, failed) -> str | None:
    """The first case the tool lists as failed in which the ball really fell. A tilt or slip miss does not count."""
    return next((c for c in failed if rows[c]["sim_retained"] == rows[c]["mere_lift_40mm"] == "False"), None)


def same(got, row, what):
    """Every number of a repeat against the tool's own table, as written there."""
    off = [f"{k} {got[k]} is not {row.get(k)}" for k in got if str(got[k]) != row.get(k)]
    need(not off, f"{what}: the repeat differs from the tool's row, so the trace is not that run ({'; '.join(off[:4])})")


def block_row(score, whole) -> dict:
    """The columns both block simulators work out, named as in the tool's table."""
    seen, move = whole["full_sequence_contacts"], whole["prelift_kinematics"]
    bad = sum(float(seen["buckets"].get(k, {}).get("peak_normal_N", 0.0)) for k in ("clearance_hood", "backing_or_hardware", "nail", "other_hard_part"))
    fixture, own = (len(require_contact_list(seen, k)) for k in ("hand_fixture_contacts", "hand_self_contacts"))
    return dict({k: score[k] for k in ("end_lift_mm", "max_slip_mm", "max_rotation_deg", "peak_torque_Nm", "end_normal_N")},
                sim_retained=score["retained"], clean_whole_pickup_full_soft=whole["clean_whole_pickup_full_soft"], no_go_reasons="; ".join(whole["no_go_reasons"]),
                prelift_rot_deg=move["prelift_max_rotation_deg"], prelift_disp_mm=move["prelift_max_displacement_mm"], fixture_hits=fixture, self_hits=own,
                forb_peak_N=round(bad, 4), safety_contact_failure=bad > 1e-4 or fixture > 0 or own > 0,
                soft_impulse_frac=seen["buckets"].get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0))


def record(run, manifest, want, out, *, stamp=None) -> dict:
    run, out = Path(run), Path(out)
    need(not out.exists() or not any(out.iterdir()), "the output folder must be new or empty")
    side_file = run / "working_grip_summary.json"
    side, locked = json.loads(side_file.read_text()), tool.verify_locked_integrity()
    need(side["schema"] == tool.SCHEMA and side["analysis_only_simulation"] is True and side["eligible_or_publishable"] is False
         and side["controller_or_hardware_claim"] is False, "it is not an analysis-only run of tools.working_grip")
    need(side["locked_hashes"] == locked, "the tool ran other grasps or cases than this checkout holds")
    need(side["manifest_sha256"] == want, "the tool ran on another hand export")
    need(side["mujoco_version"] == mujoco.__version__, f"the tool ran on MuJoCo {side['mujoco_version']}, this is {mujoco.__version__}")
    rig = rigs.load("slim")
    data, pieces, _, proof = tool.load_verified_working_416(rig, manifest, expected_manifest_sha256=want, expected_wire_stamp=stamp)
    need(side["geometry_id"] == rig.geometry_id(), "the tool ran on another hand geometry")
    kit = rig, inertia.resolve(rig, data), data
    use = dict(cad=replay.contacts(rig, pieces), solids=audit.Solids(data))
    rows = dict(ball=table(run / "replay_ball_cases.csv"), block=table(run / "replay_block_cases.csv"))
    fell = dropped(rows["ball"], side["ball_replay"]["failed_cases"])
    moves, docs = dict(tool.BLIND32_BALL_GRIP224), []

    for case in ("nominal", *([fell] if fell else [])):
        spec, off = tool.build_locked_ball_spec(), moves.get(case)
        with mock.patch.object(ball, "mj", Watch(rig)) as watch:
            row, doc, effort = ball.simulate_oblique_ball(*kit, spec, **use, off_kw=off, case_label=case, record_frames=True, record_effort_1000hz=True,
                                                          calibration_key=want, qualification=KIND)
        same(row, rows["ball"][case], f"ball {case}")
        doc["frames"] = watch.complete(doc["frames"])
        docs.append(("ball", case, ball.world_offset_vec_mm(off).tolist(), ball.spec_fingerprint(spec), locked["ball_recipe_sha256"], doc, effort))
    spec = tool.build_locked_block_spec()
    with mock.patch.object(block, "mj", Watch(rig)) as watch:   # The tool's own block simulator records no frames. This one has the same scene and moves.
        score, whole, _, rec = block.simulate_balanced(*kit, spec, **use, case_label="nominal", record_frames=True)
    same(block_row(score, whole), rows["block"]["nominal"], "block nominal")
    docs.append(("block", "nominal", [0., 0., 0.], block.balanced_fingerprint(spec), locked["block_recipe_sha256"],
                 dict(schema=adopt.CARD[0], qualification=KIND, calibration_key=want, publishable=False, candidate=spec.oblique.name, spec=block._bs_to_dict(spec),
                      verdict=dict(score=score, whole_pickup=whole), frames=watch.complete(rec["frames"])),
                 dict(schema=adopt.EFFORT[1], qualification=KIND, calibration_key=want, publishable=False, candidate=spec.oblique.name, case="nominal", dt_s=adopt.DT,
                      t_s=[round(i * adopt.DT, 4) for i in range(len(watch.torque))], max_abs_torque_step_Nm=[round(x, 5) for x in watch.torque], thumb_cmc_actual_deg=[round(x, 3) for x in watch.thumb])))

    out.mkdir(parents=True, exist_ok=True)

    def save(name, doc):
        (out / name).write_text(json.dumps(doc, allow_nan=False) + "\n", encoding="utf-8")
        return name, contract.digest(out / name)

    runs = []
    for thing, case, off, fingerprint, recipe, doc, effort in docs:
        name, sha = save(f"{thing}_{case}.replay.json", doc)
        entry = dict(object=thing, case=case, kind="nominal" if case == "nominal" else "dropped", candidate_id=side[f"{thing}_replay"]["candidate_id"],
                     fingerprint_sha256=fingerprint, locked_recipe_sha256=recipe, offset_mm=off, row=typed(rows[thing][case]),
                     blind_clean=side[f"{thing}_replay"]["blind_clean"], blind_total=side[f"{thing}_replay"]["blind_total"], replay_file=name, replay_sha256=sha)
        entry["effort_sidecar_file"], entry["effort_sidecar_sha256"] = save(f"{thing}_{case}.effort.json", effort)
        runs.append(entry)
    summary = dict(schema="hand20.slim.replay_viewer.trace.v0.1", qualification=KIND, publishable=False, analysis_only_simulation=True, controller_or_hardware_claim=False,
                   manifest_sha256=want, skeleton_sha256=profile_sha(), geometry_id=rig.geometry_id(), wire_stamp=proof["parents"].get("wire_stamp"),
                   tool_mode=side["mode"], tool_summary_sha256=contract.digest(side_file), mujoco_version=mujoco.__version__, machine=platform.machine(), source_sha256={k: contract.digest(p) for k, p in SOURCES.items()}, runs=runs)
    save("trace_summary.json", summary)
    return dict(files=[r["replay_file"] for r in runs], dropped=fell or "none in this run", manifest_sha256=want)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True, help="the --out folder of tools.working_grip, --mode full")
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--expected-manifest-sha256", required=True)
    ap.add_argument("--expected-wire-stamp")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    try:
        print(json.dumps(record(a.run, a.manifest, a.expected_manifest_sha256, a.out, stamp=a.expected_wire_stamp), indent=1))
    except (Refused, ValueError, OSError) as e:
        sys.exit(f"refused: {e}")


if __name__ == "__main__":
    main()
