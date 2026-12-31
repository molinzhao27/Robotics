"""Neutral CAD, mass, surface and wire inputs for the R120 L8 thermal comparison.

Run slim_exposed.py to check the geometry note. The full input audit and
original manifests are needed only when rebuilding with slim_inputs.py.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import model as m
import slim_case as sc

HERE = Path(__file__).resolve().parent
HAND = HERE.parents[1]
ANCHORS = HERE / "slim_exposed_anchors.json"
RESULTS = HERE / "slim_exposed_results.md"
VARIANTS = ("bare", "working", "plate")
SPECS = {"bare": ("mechanism", 412, 627), "working": ("working", 416, 631),
         "plate": ("mechanical", 443, 658), "seam": ("balanced", 431, 1930),
         "pearl": ("organic", 419, 634)}
SOURCES = ("slim/wiring/summary.json", "slim/architecture/motion_guard.py",
           "slim/reach/results/waypoints.json", "slim/reach/results/contacts.json",
           "slim/loads/ledger.py", "slim/loads/variants.py", "slim/simulation/assumptions.json",
           "verification/skin_material/audit.py", "verification/skin_material/materials.json",
           "engineering/thermal/model.py", "engineering/thermal/assumptions.json",
           "engineering/thermal/slim_assumptions.json")
if str(HAND) not in sys.path:
    sys.path.insert(0, str(HAND))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, allow_nan=False).encode()).hexdigest()


def sources():
    from slim.architecture import motion_sources

    table = motion_sources.table(HAND)
    extra = {path: sha(HAND / path) for path in SOURCES}
    wire = read(HAND / "slim/wiring/summary.json")
    config = read(HAND / "slim/architecture/profile.json")
    thumb = config["digits"]["thumb"]
    require((thumb["roll"], thumb["seat_cant_deg"]) == (-120, 8) and len(table) == 41
            and wire["stamp"] == "0ba8aacb2a20a409"
            and wire["sources"] == dict(profile_sha256=table["slim/architecture/profile.json"],
                                        skeleton_sha256=digest(config), palm_sha256=table["slim/palm.py"]),
            "expected the R120 L8 neutral profile and wire bank")
    for key, value in wire["solver"]["algorithm_hashes"].items():
        require(table["slim/wiring/" + key.removesuffix("_sha256") + ".py"] == value,
                "wire algorithm differs from the solved bank")
    return table, extra, wire


def load_anchors(anchors=None, evidence=None):
    evidence = sc.read_evidence() if evidence is None else evidence
    an = read(ANCHORS) if anchors is None else anchors
    table, extra, wire = sources()
    require(digest(an) == evidence["neutral_digest"] and an["production_sources"] == table
            and an["sources"] == extra and an["wiring_stamp"] == wire["stamp"] == evidence["wire_stamp"]
            and an["skeleton_digest"] == wire["sources"]["skeleton_sha256"],
            "thermal geometry, sources or wire inputs changed")
    return (an,)


def _stl_area_mm2(path):
    import numpy as np

    data = np.fromfile(path, dtype=np.uint8)
    n = int(data[80:84].view("<u4")[0])
    require(len(data) == 84 + 50 * n and n > 0, f"invalid binary STL {path.name}")
    tri = data[84:].reshape(n, 50)[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(float)
    return float(np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum() / 2)


def _cover(name, folder, extra, bare_g, dense, skeleton):
    from verification.skin_material import audit_from_manifest

    if name in ("plate", "working"):
        keys = {j: f"{d}:{i}" for d in sc.DIGITS for i, j in enumerate(sc.joint_names(d))}
        footprints = {}
        for part in extra:
            key = "palm" if part["link"] == "palm" else keys[part["link"]]
            area = _stl_area_mm2(folder / part["stl"])
            footprints[key] = round(footprints.get(key, 0) + area / 2, 1)
        if name == "working":
            return dict(footprint_mm2=footprints, wall_mm=1.0, mass_g=round(dense[name] - bare_g, 4))
    # Only the increment is applicable. The material study's own base is independent.
    audit = audit_from_manifest(name, folder / "manifest.json", expected_skeleton_sha256=skeleton)
    require(audit.part_count == len(extra) and {p.name for p in audit.parts} == {p["name"] for p in extra},
            f"incomplete {name} material accounting")
    bounds = list(audit.cover_incremental_mass_g_range)
    skin = dict(mass_g_range=bounds, mass_g=round(sum(bounds) / 2, 3))
    if name == "plate":
        return dict(skin, footprint_mm2=footprints, wall_mm=1.25)
    category = {"seam": "hollow_textile_shell", "pearl": "hollow_elastomer_composite_shell"}[name]
    area = round(audit.one_sided_skin_area_cm2 * 100, 1)
    volume = audit.by_category_mm3[category]
    require(area > 0 and volume > 0 and sum(p.category == category for p in audit.parts) == 1,
            f"invalid {name} shell")
    return dict(skin, area_mm2=area, shell_mm3=volume, wall_mm=round(volume / area, 6))


def refresh(folders):
    """Verify every mesh. Use the existing load ledger for dense masses and link assignments."""
    from slim import profile as P
    from slim.loads import ledger, variants
    from slim.wiring import shapes

    table, extra_sources, wire = sources()
    shapes._data()
    skeleton = ledger.skeleton_hash()
    require(skeleton == wire["sources"]["skeleton_sha256"] and shapes.stamp() == wire["stamp"],
            "profile or wire bank mismatch")
    exports, dense, covers = {}, {}, {}
    for name, (variant, count, solids) in SPECS.items():
        root = folders[name]
        manifest = root / "manifest.json"
        raw = read(manifest)
        parts = {r["name"]: r for r in raw["parts"]}
        require(raw["schema"] == "hand20.export.v1" and raw["variant"] == variant
                and raw["profile"] == "slim" and raw["pose"] == "neutral" and raw["units"] == "mm"
                and not any(raw["joint_degrees"].values()) and raw["skeleton_sha256"] == skeleton
                and raw["diagnostic"] is False and raw["errors"] == [] and raw["step_readback"]["solids"] == solids
                and len(raw["parts"]) == len(parts) == count, f"wrong {name} neutral export")
        exports[name] = dict(parts=count, step_solids=solids, manifest_sha256=sha(manifest),
                             step_sha256=sha(root / "assembly.step"))
        for r in parts.values():
            require(sha(root / r["stl"]) == r["stl_sha256"], f"changed {name} mesh {r['name']}")
        if name == "bare":
            base = parts
            frames_raw = raw["world_from_body"]
            ledger.check_header(raw)
            frames = P.frames()
            for p in base.values():
                ledger.check_part(p, frames)
            ledger.check_stations(base, raw["modules"])
            model = ledger.build(raw["parts"], {}, True)
            require(model.massed_parts == 357 and len(model.skipped) == 55, "unexpected reference count")
            bare_g = sum(model.groups.values())
            dense[name] = round(bare_g, 4)
            continue
        changed = {k for k in base if base[k] != parts.get(k)}
        screws = {f"palm_guard_{i}_screw" for i in range(1, 5)}
        require(base.keys() <= parts.keys() and changed == (screws if name == "plate" else set())
                and raw["world_from_body"] == frames_raw, f"{name} has a different mechanism")
        added = [p for k, p in parts.items() if k not in base]
        if name in VARIANTS:
            dense[name] = variants._rigid_variant_wrist_dense(raw)["neutral"]["mass_g"]
        if name == "working":
            cups = {r["name"]: r for r in added}
            proof = read(root / "working_hand.json")
            exports[name]["proof_sha256"] = sha(root / "working_hand.json")
            require(set(cups) == {f"plate_{d}_dip_cup" for d in P.FINGERS}
                    and proof["manifest_sha256"] == exports[name]["manifest_sha256"]
                    and proof["proof"]["identical_to_bare"] == 412 and proof["proof"]["identical_to_plate"] == 4
                    and proof["proof"]["altered"] == proof["proof"]["removed"] == 0, "Working proof mismatch")
        if name == "plate":
            require(raw["sources_sha256"] == table and all(parts[k] == v for k, v in cups.items())
                    and all(parts[k]["meta"]["replaces"] == base[k]["sku"] for k in screws)
                    and proof["parents"] == dict(bare_manifest_sha256=exports["bare"]["manifest_sha256"],
                    plate_manifest_sha256=exports[name]["manifest_sha256"], skeleton_sha256=skeleton,
                    wire_stamp=wire["stamp"], sources_table_sha256=digest(table)), "Plate parent mismatch")
            screw_g = sum(ledger.grams(parts[k])[0] - ledger.grams(base[k])[0] for k in screws)
            tpu = [r for r in added if "TPU" in r["material"]]
            plate_detail = dict(screw_delta_g=round(screw_g, 4), tpu_mm3=round(sum(r["volume_mm3"] for r in tpu), 4),
                                tpu_g_cm3=variants._skin_density(tpu[0]["material"]))
        covers[name] = _cover(name, root, added, bare_g, dense, skeleton)

    mass, area, drives, spans = {}, {}, {}, {}
    for k, p in base.items():
        meta, link = p["meta"], p["link"]
        if meta.get("role") == "loom":
            spans[meta["span"]] = meta["drawn_length_mm"]
        if k in model.skipped:
            continue
        by_material = mass.setdefault(link, {})
        mat = p["material"]
        by_material[mat] = by_material.get(mat, 0) + ledger.grams(p)[0]
        area[link] = area.get(link, 0) + _stl_area_mm2(folders["bare"] / p["stl"])
        if meta.get("role") == "stator":
            drives[meta["joint"]] = link
            require(meta["mass_g"] == 23.59, "stator mass assumption changed")
    require(set(spans) == {f"B{i}-S{k}" for i in range(1, 6) for k in range(5)}
            and all(len(v) == 4 and min(v) > 0 for v in spans.values()), "incomplete loom")
    require(drives == {j.name: j.parent for j in P.joints()}, "stator placement changed")
    segments = {}
    for d in sc.DIGITS:
        a, b, *_ = sc.joint_names(d)
        lengths = [math.dist(frames[a][:3, 3], frames[b][:3, 3]), *P.lengths(d)]
        segments[d] = [round(float(x), 3) for x in lengths]
    return dict(schema="hand20.thermal.neutral.v2", production_sources=table, sources=extra_sources,
                exports=exports, skeleton_digest=skeleton, wiring_stamp=wire["stamp"],
                dense_g=dense, plate_detail=plate_detail, covers=covers, drive_parent_link=drives,
                mass_g={k: {m: round(g, 4) for m, g in masses.items()} for k, masses in mass.items()},
                stl_area_mm2={k: round(v, 1) for k, v in area.items()}, segment_mm=segments,
                wire_mm={k: round(sum(v) / 4, 3) for k, v in spans.items()},
                wire_total_mm=round(sum(map(sum, spans.values())), 2)), model


def report(an):
    dense, skin = an["dense_g"], an["covers"]
    detail = an["plate_detail"]
    rows = []
    for key, e in an["exports"].items():
        c = skin.get(key, {})
        interval = c.get("mass_g_range")
        added = "—" if not c else (f"{interval[0]:.2f}–{interval[1]:.2f}" if interval else f"{c['mass_g']:.4f}")
        rows.append([sc.NAMES[key], e["step_solids"], f"{dense[key]:.4f}" if key in dense else "—",
                     added, f"{c['area_mm2']/100:.2f}" if "area_mm2" in c else "—",
                     f"{c['wall_mm']:.3f}" if "wall_mm" in c else "—"])
    summary = m.table(["Build", "STEP solids", "Dense total, g", "Cover increment, g",
                       "Glove area, cm²", "Wall proxy, mm"], rows)
    return f"""# R120 L8 neutral inputs

[Heat comparison and first fit](slim_results.md) · [Neutral data](slim_exposed_anchors.json)

{summary}

The dense totals use the load ledger. It counts 357 bare parts including 20 drives and excludes 55 connector, tap and loom references. Working adds four cast cups. Plate adds 31 parts and replaces four screws (+{detail['screw_delta_g']:.4f} g). Its {detail['tpu_mm3']:.2f} mm³ of TPU use {detail['tpu_g_cm3']:.2f} g/cm³. None of these masses were weighed.

Cover increments are separate estimates relative to Bare. Plate and the two gloves use the midpoints of the material estimates for thermal calculations. The Plate interval already includes the screw change. Do not add the interval to the dense Plate total. Seam and Pearl fit over the bare mechanism without the four cups. Seam includes five pads. Pearl shares its shell volume between the liner and silicone.

Glove area is half the closed mesh area. Dividing shell volume by that area gives an equivalent wall. Actual compressed thickness and air gaps are unknown. Working uses a silicone approximation for an undecided elastomer. Plate uses a PETG approximation for mixed materials. Neither wall proxy is a measurement.

The five bundles contain 100 drawn conductors totalling {an['wire_total_mm']/1000:.5f} m. Each of 25 spans uses the mean of four lengths. The model estimates wire losses from assumed drive power at 24 V. The connection arrangement and resistance remain unconfirmed.
"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    text = report(load_anchors()[0])
    if args.write:
        RESULTS.write_text(text, encoding="utf8")
    else:
        require(RESULTS.read_text(encoding="utf8") == text, "neutral input note changed")
        print("Neutral input note matches.")
