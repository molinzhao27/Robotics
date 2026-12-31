#!/usr/bin/env python3
"""Check the signed R120 L8 display pose and index contact on the 416-part rigid tips.

This is a local FCL measurement. No motor, load, pressure or contact authorization.
The failed thumb-late geometry is a negative control and is never played.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import fcl
import numpy as np
import trimesh


INDEX_LINKS = ("index_dip", "index_pip")
THUMB_LINKS = ("thumb_ip", "thumb_mcp")
REQUIRED_PARTS = ("plate_index_dip_cup", "thumb_ip_pad", "thumb_ip_blade", "index_dip_tip")
DEFAULT_FIXTURES = Path(__file__).resolve().parent / "fixtures"


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _profile_skeleton_sha256(P) -> str:
    return _sha256_bytes(json.dumps(P.CONFIG, sort_keys=True).encode("utf-8"))


def validate_manifest(
    export_dir: Path,
    P,
    *,
    expected_manifest_sha256: str | None = None,
) -> tuple[dict, str]:
    """Fail-closed validation of the working-hand neutral export manifest."""
    mf_path = export_dir / "manifest.json"
    if not mf_path.is_file():
        raise FileNotFoundError(f"missing manifest.json in {export_dir}")
    raw = mf_path.read_bytes()
    actual_sha = _sha256_bytes(raw)
    if expected_manifest_sha256 is not None and actual_sha != expected_manifest_sha256:
        raise ValueError(
            f"manifest.json sha256 mismatch: got {actual_sha}, expected {expected_manifest_sha256}"
        )
    manifest = json.loads(raw.decode("utf-8"))
    if manifest.get("variant") != "working":
        raise ValueError(f"expected variant='working', got {manifest.get('variant')!r}")
    if manifest.get("pose") != "neutral":
        raise ValueError(f"expected pose='neutral', got {manifest.get('pose')!r}")
    if manifest.get("diagnostic") is not False:
        raise ValueError("refusing diagnostic export")
    if manifest.get("errors") != []:
        raise ValueError(f"refusing export with errors: {manifest.get('errors')}")
    expected_skel = _profile_skeleton_sha256(P)
    if manifest.get("skeleton_sha256") != expected_skel:
        raise ValueError(
            f"manifest skeleton_sha256 {manifest.get('skeleton_sha256')!r} != active profile {expected_skel!r}"
        )
    parts = manifest.get("parts") or []
    names = [r.get("name") for r in parts]
    if len(parts) != 416 or len(set(names)) != 416:
        raise ValueError(f"expected 416 unique parts in working export, got {len(parts)}")
    missing_req = [n for n in REQUIRED_PARTS if n not in set(names)]
    if missing_req:
        raise ValueError(f"manifest missing required tip parts: {missing_req}")
    return manifest, actual_sha


def validate_pose_json(path: Path, P, *, key_candidates=("q_deg", "joint_degrees")) -> tuple[dict[str, float], str]:
    """Load and fail-closed validate a 20-joint pose JSON against active slim.profile."""
    if not path.is_file():
        raise FileNotFoundError(f"missing pose file: {path}")
    raw = path.read_bytes()
    from tools.working_program.common import read
    doc = read(path)
    expected_skel = _profile_skeleton_sha256(P)
    if "skeleton_sha256" in doc and doc["skeleton_sha256"] != expected_skel:
        raise ValueError(
            f"{path.name}: skeleton_sha256 {doc['skeleton_sha256']!r} != active profile {expected_skel!r}"
        )
    q_raw = None
    for k in key_candidates:
        if isinstance(doc.get(k), dict):
            q_raw = doc[k]
            break
    if q_raw is None:
        raise ValueError(f"{path.name}: missing joint map ({key_candidates})")
    want = set(P.JOINTS)
    got = set(q_raw.keys())
    if got != want:
        missing = sorted(want - got)
        extra = sorted(got - want)
        raise ValueError(f"{path.name}: joint set mismatch (missing={missing[:5]}, extra={extra[:5]})")
    q: dict[str, float] = {}
    for j in P.JOINTS:
        if type(q_raw[j]) not in (float, int):
            raise ValueError(f"{path.name}: non-numeric angle for {j}")
        val = float(q_raw[j])
        if not math.isfinite(val):
            raise ValueError(f"{path.name}: non-finite angle for {j}")
        q[j] = val
    P.pose(q, check_limits=True)
    return q, _sha256_bytes(raw)


def load_local_meshes(export_dir: Path, manifest: dict, neutral_frames: dict):
    """Load all rigid STLs on INDEX_LINKS and THUMB_LINKS in link-local mm; verify STL sha256 & neutral bounds."""
    meshes = {}
    max_bound_err = 0.0
    for row in manifest["parts"]:
        link = row["link"]
        if link not in (*INDEX_LINKS, *THUMB_LINKS) or row.get("pose_mode") != "rigid":
            continue
        stl_path = export_dir / row["stl"]
        if not stl_path.resolve().is_relative_to(export_dir.resolve()):
            raise ValueError("unsafe STL path")
        if not stl_path.is_file():
            raise FileNotFoundError(f"missing STL on disk for {row['name']}: {row['stl']}")
        actual_stl_sha = _sha256_bytes(stl_path.read_bytes())
        expected_stl_sha = row.get("stl_sha256")
        if not expected_stl_sha or actual_stl_sha != expected_stl_sha:
            raise ValueError(
                f"STL sha256 mismatch for {row['name']}: got {actual_stl_sha}, expected {expected_stl_sha}"
            )
        m = trimesh.load(stl_path, force="mesh")
        v = np.asarray(m.vertices, dtype=float)
        f = np.asarray(m.faces, dtype=np.int64)
        vn = np.asarray(m.vertex_normals, dtype=float)
        if len(v) == 0 or len(f) == 0:
            raise ValueError(f"empty mesh for {row['name']}")
        T = neutral_frames[link]
        w = v @ T[:3, :3].T + T[:3, 3]
        b_exp = np.asarray(row["bounds_mm"], dtype=float)
        err = float(np.abs(np.vstack([w.min(0), w.max(0)]) - b_exp).max())
        max_bound_err = max(max_bound_err, err)
        if not np.isfinite(err) or not np.isfinite(vn).all() or err > 0.05:
            raise ValueError(f"{row['name']} neutral STL bounds mismatch ({err:.4f} mm)")
        bvh = fcl.BVHModel()
        bvh.beginModel(len(v), len(f))
        bvh.addSubModel(v, f)
        bvh.endModel()
        meshes[row["name"]] = {
            "name": row["name"],
            "link": link,
            "material": row.get("material", ""),
            "process": row.get("process", ""),
            "stl_sha256": actual_stl_sha,
            "v": v,
            "f": f,
            "vn": vn,
            "bvh": bvh,
        }
    missing_req = [n for n in REQUIRED_PARTS if n not in meshes]
    if missing_req:
        raise ValueError(f"required tip meshes were not loaded as rigid local bodies: {missing_req}")
    return meshes, max_bound_err


def _fcl_tf(T: np.ndarray) -> fcl.Transform:
    return fcl.Transform(T[:3, :3], T[:3, 3])


def _nearest_normal_and_local(entry: dict, T: np.ndarray, pt_world: np.ndarray):
    """Express world nearest point in link-local mm and retrieve outward unit normal at closest vertex."""
    R = T[:3, :3]
    t = T[:3, 3]
    pt_local = (pt_world - t) @ R
    d2 = np.sum((entry["v"] - pt_local) ** 2, axis=1)
    idx = int(np.argmin(d2))
    n_local = entry["vn"][idx]
    n_norm = float(np.linalg.norm(n_local))
    if n_norm > 1e-12:
        n_local = n_local / n_norm
    n_world = R @ n_local
    return pt_local, n_local, n_world


def pair_distance(entry_a: dict, Ta: np.ndarray, entry_b: dict, Tb: np.ndarray) -> dict:
    """Exact FCL triangle-mesh distance & penetration check between two rigid bodies."""
    oa = fcl.CollisionObject(entry_a["bvh"], _fcl_tf(Ta))
    ob = fcl.CollisionObject(entry_b["bvh"], _fcl_tf(Tb))

    creq = fcl.CollisionRequest(enable_contact=True, num_max_contacts=8)
    cres = fcl.CollisionResult()
    n_contacts = fcl.collide(oa, ob, creq, cres)
    if n_contacts > 0 and not cres.contacts:
        raise ValueError("collision without a contact witness")
    if n_contacts > 0:
        deepest = max(cres.contacts, key=lambda c: float(c.penetration_depth))
        pen = float(deepest.penetration_depth)
        if not math.isfinite(pen):
            raise ValueError("invalid triangle witness")
        pt_w = np.asarray(deepest.pos, dtype=float)
        la, _, na_w = _nearest_normal_and_local(entry_a, Ta, pt_w)
        lb, _, nb_w = _nearest_normal_and_local(entry_b, Tb, pt_w)
        return {
            "part_a": entry_a["name"],
            "link_a": entry_a["link"],
            "part_b": entry_b["name"],
            "link_b": entry_b["link"],
            "colliding": True,
            "fcl_distance_mm": round(-pen, 4),
            "penetration_depth_mm": round(pen, 4),
            "point_a_world_mm": [round(float(x), 3) for x in pt_w],
            "point_b_world_mm": [round(float(x), 3) for x in pt_w],
            "point_a_local_mm": [round(float(x), 3) for x in la],
            "point_b_local_mm": [round(float(x), 3) for x in lb],
            "normal_a_world": [round(float(x), 4) for x in na_w],
            "normal_b_world": [round(float(x), 4) for x in nb_w],
            "normal_dot": round(float(np.dot(na_w, nb_w)), 4),
            "normal_convention": "outward_vertex_normal_at_nearest_mesh_vertex",
        }

    dreq = fcl.DistanceRequest(enable_nearest_points=True, enable_signed_distance=False)
    dres = fcl.DistanceResult()
    dist = float(fcl.distance(oa, ob, dreq, dres))
    if not math.isfinite(dist) or dist < 0.:
        raise ValueError("invalid distance for a separated pair")
    pa_w = np.asarray(dres.nearest_points[0], dtype=float)
    pb_w = np.asarray(dres.nearest_points[1], dtype=float)
    la, _, na_w = _nearest_normal_and_local(entry_a, Ta, pa_w)
    lb, _, nb_w = _nearest_normal_and_local(entry_b, Tb, pb_w)
    return {
        "part_a": entry_a["name"],
        "link_a": entry_a["link"],
        "part_b": entry_b["name"],
        "link_b": entry_b["link"],
        "colliding": False,
        "fcl_distance_mm": round(dist, 4),
        "penetration_depth_mm": 0.0,
        "point_a_world_mm": [round(float(x), 3) for x in pa_w],
        "point_b_world_mm": [round(float(x), 3) for x in pb_w],
        "point_a_local_mm": [round(float(x), 3) for x in la],
        "point_b_local_mm": [round(float(x), 3) for x in lb],
        "normal_a_world": [round(float(x), 4) for x in na_w],
        "normal_b_world": [round(float(x), 4) for x in nb_w],
        "normal_dot": round(float(np.dot(na_w, nb_w)), 4),
        "normal_convention": "outward_vertex_normal_at_nearest_mesh_vertex",
    }


def evaluate_pose(P, meshes: dict, q: dict) -> dict:
    F = P.frames(q)
    idx_parts = sorted(k for k, v in meshes.items() if v["link"] in INDEX_LINKS)
    thm_parts = sorted(k for k, v in meshes.items() if v["link"] in THUMB_LINKS)

    rows = []
    for a in idx_parts:
        for b in thm_parts:
            ea, eb = meshes[a], meshes[b]
            rows.append(pair_distance(ea, F[ea["link"]], eb, F[eb["link"]]))
    rows.sort(key=lambda r: r["fcl_distance_mm"])

    by_pair = {(r["part_a"], r["part_b"]): r for r in rows}
    pad_pair = by_pair[("plate_index_dip_cup", "thumb_ip_pad")]
    non_pad = [r for r in rows if not (r["part_a"] == "plate_index_dip_cup" and r["part_b"] == "thumb_ip_pad")]
    cup_vs_thumb = [r for r in rows if r["part_a"] == "plate_index_dip_cup" and r["part_b"] != "thumb_ip_pad"]
    pad_vs_index = [r for r in rows if r["part_b"] == "thumb_ip_pad" and r["part_a"] != "plate_index_dip_cup"]

    return {
        "index_parts_checked": len(idx_parts),
        "thumb_parts_checked": len(thm_parts),
        "total_local_pairs": len(rows),
        "non_pad_collisions": sum(r["colliding"] for r in non_pad),
        "profile_warnings": list(P.motion_warnings(q, margin_mm=0.4)),
        "target_pads": pad_pair,
        "cup_vs_thumb_ip_blade": by_pair["plate_index_dip_cup", "thumb_ip_blade"],
        "cup_vs_thumb_non_pad_top5": cup_vs_thumb[:5],
        "thumb_pad_vs_index_non_cup_top5": pad_vs_index[:5],
        "tightest_non_pad_pair": non_pad[0],
        "all_non_pad_under_2mm": [r for r in non_pad if r["fcl_distance_mm"] < 2.0],
        "all_pairs_top12": rows[:12],
    }


def fixtures(data, witness):
    """Construct both fixtures from verified program data, never from a seed or a fit."""
    from verification.working_envelope import binding as B
    from tools.working_program.common import read

    source = B.provenance(data)
    sealed = read(B.PROOF / "release.json")["evidence"]
    result = {}
    for name, leg, receipt, key in (
        ("pinch_index", B.CONTACT, "active.contacts.json", "q_deg"),
        ("round_ok", B.display.TERMINAL, "active.display.json", "joint_degrees"),
    ):
        route = data["routes"]["open>" + name]
        node = read(B.PROOF / receipt)["checks"][leg]
        if (node["q1"] != data["positions"][name] or node["q1"] != route["waypoints_deg"][-1]
                or node["identifier"] != route["legs"][-1]["evidence"] or not node["passed"]):
            raise ValueError("unregistered tip pose " + name)
        result[name] = {
            "schema": "hand20.thumbaudit.fixture.v3",
            "name": name,
            "mount": source["mount"],
            "variant": source["variant"],
            "parts": source["parts"],
            "parent_manifest_sha256": source["working_manifest_sha256"],
            "skeleton_sha256": source["skeleton_sha256"],
            "profile_file_sha256": source["profile_file_sha256"],
            "release_sha256": source["release_sha256"],
            "program_sha256": source["program_sha256"],
            "scene_sha256": source["scene_sha256"],
            "motion_method_sha256": source["motion_method_sha256"],
            "receipt": receipt,
            "receipt_sha256": sealed[receipt],
            "terminal_leg": leg,
            "terminal_id": node["identifier"],
            "signed_stress_percent": [-10, 10],
            "use": "viewer only" if name == "round_ok" else "registered index pinch geometry",
            "physical_release": False,
            "motor_approval": False,
            "load_qualified": False,
            key: node["q1"],
        }
    result["round_ok"].update(
        strict_contact_released=False,
        thumb_pitch_deg=witness["thumb"]["pitch_deg"],
        pitch_upper_limit_deg=witness["limits_deg"]["pitch"][1],
        entry_legs=B.display.EXTRA,
        retired_leg=B.FAILED,
        retired_leg_status="blocked at -10 percent, stage 2, index cup and thumb pad",
        negative_receipt_sha256=sealed["active.viewer.json"],
        pose_receipt_sha256=sealed["round_ok.json"],
    )
    return result


def bound_pose(path, P, expected):
    from tools.working_program.common import digest, encoded, read
    q, sha = validate_pose_json(path, P)
    if encoded(read(path)) != encoded(expected) or sha != digest(path):
        raise ValueError(f"{path.name}: not the exact sealed {expected['name']} fixture")
    return q, sha


def run_audit(project: Path, working_export: Path,
              index_pose=DEFAULT_FIXTURES / "fit_index.json",
              round_pose=DEFAULT_FIXTURES / "round_ok_pose.json", *,
              expected_manifest_sha256=None):
    project = Path(project).resolve()
    if str(project) not in sys.path:
        sys.path.insert(0, str(project))
    from slim import profile as P
    from verification.working_envelope import binding as B
    from tools.working_program.common import read, digest

    if project != B.ROOT or Path(__file__).resolve().parents[2] != project:
        raise ValueError("mixed HAND20 project roots")
    manifest, manifest_sha = validate_manifest(
        working_export, P, expected_manifest_sha256=expected_manifest_sha256
    )
    if manifest_sha != B.WORKING["manifest.json"]:
        raise ValueError("not the registered R120 L8 manifest")
    data, negative, witness = B.load()
    expected = fixtures(data, witness)
    index, index_sha = bound_pose(index_pose, P, expected["pinch_index"])
    display, round_sha = bound_pose(round_pose, P, expected["round_ok"])
    meshes, err = load_local_meshes(working_export, manifest, P.frames("neutral"))
    cases = {name: evaluate_pose(P, meshes, q) for name, q in (
        ("pinch_index", index), ("round_ok", display), ("thumb_late_control", negative)
    )}
    checks = {"neutral_stl_bounds_ok": err < 0.05}
    for name in ("pinch_index", "round_ok"):
        doc = expected[name]
        item = read(B.PROOF / doc["receipt"])["checks"][doc["terminal_leg"]]
        measured = item["synchronized"]["legs"][0]["tight"]
        case = cases[name]
        for group, key in (("pads", "target_pads"), ("rigid", "tightest_non_pad_pair")):
            point, saved = case[key], measured[group]
            checks[name + "_" + group + "_matches_checkpoint"] = (
                not point["colliding"] and saved["t"] == 1.
                and [point["part_a"], point["part_b"]] == saved["pair"]
                and point["fcl_distance_mm"] == saved["gap_mm"]
            )
        checks[name + "_non_pad_clear"] = (case["non_pad_collisions"] == 0 and
                                            case["tightest_non_pad_pair"]["fcl_distance_mm"] > 1.5)
        checks[name + "_profile_clear"] = not case["profile_warnings"]
    checks["display_gap_matches_witness"] = (
        abs(cases["round_ok"]["target_pads"]["fcl_distance_mm"] - witness["mesh_gap_mm"]) <= .00005
    )
    checks["thumb_late_collision_caught"] = (
        cases["thumb_late_control"]["target_pads"]["colliding"]
        and cases["thumb_late_control"]["non_pad_collisions"] == 0
    )
    checks["all_passed"] = all(checks.values())
    return {
        "schema": "hand20.thumbaudit.report.v3",
        "mount": B.TITLE, "scope": "local_rigid_tips_only",
        "physical_release": False, "motor_approval": False,
        "round_ok_display_only": True, "strict_round_ok_contact": False,
        "wires_audited": False, "intra_bundle_audited": False,
        "links_checked": {"index": list(INDEX_LINKS), "thumb": list(THUMB_LINKS)},
        "skeleton_sha256": manifest["skeleton_sha256"], "parent_manifest_sha256": manifest_sha,
        "inputs": {"program_sha256": B.provenance(data)["program_sha256"],
                   "release_sha256": B.RELEASE, "scene_sha256": data["scene"],
                   "motion_method_sha256": data["method"], "audit_sha256": digest(__file__),
                   "binding_sha256": digest(B.__file__),
                   "index_fixture_sha256": index_sha, "round_fixture_sha256": round_sha},
        "neutral_stl_bounds_max_err_mm": round(err, 7),
        "negative_control": {"leg": B.FAILED, "stress_percent": -10, "stage": 2,
                             "stage_fraction": 1., "source": "active.viewer.json",
                             "playable": False, "verdict": "blocked"},
        "caveats": (
            "Undeformed triangle meshes. Normals at nearby vertices are descriptive only. "
            "Contact depths are FCL triangle witnesses, not solid overlap bounds. "
            "No path, wiring, pressure, grip or load qualification."
        ),
        "regression_checks": checks, "cases": cases,
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--project", type=Path, default=Path(__file__).resolve().parents[2])
    p.add_argument("--working-export", type=Path, required=True)
    p.add_argument("--index-pose", "--astra-pose", type=Path, default=DEFAULT_FIXTURES / "fit_index.json")
    p.add_argument("--round-pose", "--thumb244-pose", type=Path, default=DEFAULT_FIXTURES / "round_ok_pose.json")
    p.add_argument("--expected-manifest-sha256")
    p.add_argument("--out-proof", type=Path, required=True)
    a = p.parse_args(argv)
    report = run_audit(a.project, a.working_export, a.index_pose, a.round_pose,
                       expected_manifest_sha256=a.expected_manifest_sha256)
    from tools.working_program.common import write
    write(a.out_proof / "thumbaudit_report.json", report)
    print(json.dumps({"scope": report["scope"], "checks": report["regression_checks"],
                      "pad_gap_mm": {k: v["target_pads"]["fcl_distance_mm"]
                                     for k, v in report["cases"].items()}}, indent=2))
    if not report["regression_checks"]["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
