"""Generate a motion.json strictly from motion_guard-verified staged waypoints.

Choose `--guard working` for the working hand, or `--guard plate` for a Plate or bare study.

Revision-agnostic: makes no hardcoded assumptions about which transitions are
clear or refused. Fails closed on stale waypoints, refused transitions, or
mismatched skeleton/inventory unless `--allow-unqualified-kinematic` is passed
(which still fails closed on stale/tampered waypoints and explicitly tags
refused transitions as `unqualified_kinematic_only`).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import guard_bridge  # noqa: E402


def build_staged_motion(
    project_root: Path,
    sequence: list[tuple[str, str]],
    *,
    fps: int = 30,
    seg_sec: float = 1.15,
    hold_sec: float = 0.50,
    lead_sec: float = 0.30,
    fan: str = "slim",
    allow_kinematic_unqualified: bool = False,
    guard: str = "plate",
) -> dict:
    if str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))
    P, _, G, source = guard_bridge.load_named_guard(guard, project_root)
    joints = list(P.JOINTS)
    pin, allow = source.pinned(), source.allowlist()
    module = "tools.working_hand.motion" if guard == "working" else "slim.architecture.motion_guard"
    source_label = f"{module}.staged_move (motion_allowlist.json + slim.reach)"
    t = float(lead_sec)
    moves, segments_meta, transitions_meta = [], [], []
    start_q = None
    any_unqualified = False

    for idx, (src, dst) in enumerate(sequence):
        row = guard_bridge.resolve_clip_transition(
            src,
            dst,
            fan=fan,
            project_root=project_root,
            allow_kinematic_unqualified=allow_kinematic_unqualified,
            guard=guard,
        )
        wps = row["waypoints"]
        if start_q is None:
            start_q = dict(zip(joints, map(float, wps[0]["q_deg"]), strict=True))
        assured = row.get("working_assured", False) if guard == "working" else row.get("plate_assured", False)
        if not assured:
            any_unqualified = True
        transitions_meta.append({
            "path_id": row["id"],
            "verdict": row["guard"]["verdict"],
            "cause": row["guard"]["cause"],
            "waypoints_sha256": row["guard"]["waypoints_sha256"],
            "qualification_status": row["qualification_status"],
            "working_assured": bool(row.get("working_assured", False)),
            "plate_assured": bool(row.get("plate_assured", False)),
        })
        for w0, w1 in zip(wps, wps[1:]):
            q0 = [float(v) for v in w0["q_deg"]]
            q1 = [float(v) for v in w1["q_deg"]]
            max_dq = max(abs(b - a) for a, b in zip(q0, q1))
            dt = round(max(0.45, seg_sec * max(0.55, min(1.35, max_dq / 55.0))), 2)
            t_start, t_end = round(t, 3), round(t + dt, 3)
            moves.append({
                "start": t_start,
                "end": t_end,
                "deg": dict(zip(joints, q1, strict=True)),
                "waypoint_from": w0["name"],
                "waypoint_to": w1["name"],
                "path_id": row["id"],
                "qualification_status": row["qualification_status"],
            })
            segments_meta.append({
                "path_id": row["id"],
                "from": w0["name"],
                "to": w1["name"],
                "t": [t_start, t_end],
                "qualification_status": row["qualification_status"],
            })
            t = t_end
        if idx < len(sequence) - 1:
            t = round(t + hold_sec, 3)

    total_sec = round(t + lead_sec, 2)
    if any_unqualified:
        boundary = "unqualified_kinematic_study_contains_refused_transitions"
    elif guard == "working":
        boundary = "working_416_allowlist_clear_waypoints"
    else:
        boundary = "plate_allowlist_clear_waypoints_bare_visual_playback_only"
    return {
        "name": "Staged guarded transitions: " + " -> ".join([sequence[0][0], *(d for _, d in sequence)]),
        "guard": guard,
        "source": source_label,
        "skeleton_sha256": G.profile_sha(),
        "inventory_sha256": guard_bridge._sha(pin),
        "allowlist_schema": allow["schema"],
        "qualification_boundary": boundary,
        "all_transitions_working_clear": (guard == "working" and not any_unqualified),
        "all_transitions_plate_clear": (guard == "plate" and not any_unqualified),
        "motor_approval": False,
        "fan": fan,
        "fps": fps,
        "seconds": total_sec,
        "start": start_q,
        "transitions": transitions_meta,
        "moves": moves,
        "segments": segments_meta,
        "note": (
            "Simulated kinematic waypoint playback only; sampled nominal geometry check, "
            "NOT a time law, physical contact/strain proof, or motor command."
        ),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--project", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument(
        "--poses",
        nargs="+",
        default=["open", "pinch_index", "open", "fist", "open"],
        help="ordered pose sequence (each adjacent pair verified via motion_guard)",
    )
    p.add_argument("--fps", type=int, default=30)
    p.add_argument(
        "--guard",
        choices=guard_bridge.GUARDS,
        required=True,
        help="which audited allowlist to bind (plate=slim.architecture.motion_guard, working=tools.working_hand.motion)",
    )
    p.add_argument(
        "--allow-unqualified-kinematic",
        action="store_true",
        help="explicitly opt in to kinematic-only study of refused (non-stale) transitions",
    )
    a = p.parse_args()
    seq = list(zip(a.poses, a.poses[1:]))
    plan = build_staged_motion(
        a.project,
        seq,
        fps=a.fps,
        allow_kinematic_unqualified=a.allow_unqualified_kinematic,
        guard=a.guard,
    )
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(plan, indent=1) + "\n")
    print(
        f"STAGED_MOTION [{a.guard}] {len(plan['moves'])} waypoint segments, {plan['seconds']} s "
        f"({round(plan['seconds']*plan['fps'])} frames), working_clear={plan['all_transitions_working_clear']}, "
        f"plate_clear={plan['all_transitions_plate_clear']} -> {a.out.name}"
    )


if __name__ == "__main__":
    main()
