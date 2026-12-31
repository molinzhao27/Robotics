"""Read the standalone R120 L8 416 viewer without running its JavaScript.

The sibling contract records the reviewed builder's source, pose and route
registrations. Its section digests cover the actual data behind those labels.
The page's own three playback receipts are checked separately. Neither a
marker in the HTML nor a self-resealed payload authenticates a release.
"""
from __future__ import annotations

import hashlib
import json
import re
from html.parser import HTMLParser
from pathlib import Path

from common import sha256

DATA = {"spec": "application/json", "geo-mechanism": "text/plain", "geo-wirerig": "text/plain"}
IDENTITY = {"schema": "hand20.working_viewer.r120l8.v1", "mount": "HAND20_R120_L8",
            "profile": "slim", "draft": False, "moves": "audited", "covers": {}, "wires": {}, "problems": []}
SUMMARY = {"total": 56, "staged_pass": 56, "native": 44, "display": 12,
           "direct_total": 44, "direct_pass": 34, "direct_fail": 10}
CONTRACT = Path(__file__).with_suffix(".json")


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def unique(items):
    result = dict(items)
    require(len(result) == len(items), "duplicate JSON key")
    return result


def invalid_number(value):
    raise ValueError("non-finite viewer data")


def canonical(value):
    # This is also the builder's exact_sha256 serialization for waypoints.
    return json.dumps(value, sort_keys=True, allow_nan=False).encode()


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Payloads(HTMLParser):
    """Collect only real, unambiguous data scripts in the active document."""
    inert = {"template", "textarea", "title", "noscript", "iframe", "xmp", "plaintext", "noembed", "noframes"}

    def __init__(self):
        super().__init__(convert_charrefs=False)
        self.data = {}
        self.scripts = []
        self.blocked = []
        self.current = None

    def handle_starttag(self, tag, attrs):
        if tag in self.inert:
            self.blocked.append(tag)
        if tag != "script":
            require(not any(k == "id" and v in DATA for k, v in attrs), "shadowed viewer data id")
            return
        fields = dict(attrs)
        require(not self.blocked and len(fields) == len(attrs), "ambiguous or inactive viewer script")
        key = fields.get("id")
        if key is not None:
            require(not self.scripts, "viewer data follows executable code")
            require(key in DATA and fields == {"id": key, "type": DATA[key]} and key not in self.data,
                    "wrong or repeated viewer data script")
            self.data[key] = ""
        else:
            require(not attrs, "unexpected viewer script attributes")
            self.scripts.append("")
        self.current = key or "app"

    def handle_startendtag(self, tag, attrs):
        require(tag != "script", "self-closing viewer script")
        super().handle_startendtag(tag, attrs)

    def handle_data(self, data):
        if self.current == "app":
            self.scripts[-1] += data
        elif self.current is not None:
            self.data[self.current] += data

    def handle_endtag(self, tag):
        if tag == "script":
            self.current = None
        elif tag in self.inert:
            require(self.blocked and self.blocked.pop() == tag, "ambiguous inactive markup")

    def read(self, html):
        self.feed(html)
        self.close()
        require(self.current is None and self.data.keys() == DATA.keys(), "missing viewer data script")
        require(len(self.scripts) == 2 and all(self.scripts), "missing offline viewer runtime")
        return json.loads(self.data["spec"], object_pairs_hook=unique, parse_constant=invalid_number)

    def receipts(self):
        # The offline reader itself refuses a reserialized spec unless this
        # declaration changes as well. Read it only from the executable script.
        client = self.scripts[-1]
        matches = re.findall(r"^const expectedPayloads = (\{[^\n]+\})$", client, re.M)
        require(len(matches) == 1, "missing or ambiguous playback receipts")
        expected = json.loads(matches[0], object_pairs_hook=unique)
        require(expected == {key: digest(text.encode()) for key, text in self.data.items()},
                "playback receipts do not match embedded data")
        return {k: expected[k] for k in DATA if k != "spec"}

    def runtime(self):
        # A copy of the data and the declaration alone cannot play a route.
        # Bind the two reviewed executable scripts separately from their data.
        engine, player = self.scripts
        player = re.sub(r"^const expectedPayloads = \{[^\n]+\}$", "const expectedPayloads = {}", player, flags=re.M)
        return {"engine": digest(engine.encode()), "player": digest(player.encode())}


def sections(spec):
    """Pin geometry, routing, samples and safety disclosures independently of page formatting."""
    sk = spec["skeleton"]
    motion = sk["motion"]
    items = {k: spec[k] for k in ("parts", "meshes", "wireRig", "notes")}
    items.update(poses=sk["poses"], kinematics={k: v for k, v in sk.items() if k not in ("poses", "motion")},
                 guards=[p["guard"] for p in motion["paths"]], samples=motion["samples"])
    return {name: digest(canonical(value)) for name, value in items.items()}


def check_sections(spec, contract):
    actual = sections(spec)
    require(actual.keys() == contract["sections"].keys(), "wrong set of reviewed viewer sections")
    for name, stamp in actual.items():
        require(contract["sections"][name] == stamp, f"changed viewer {name}")


def check_motion(sk, source, contract):
    joints = [j["name"] for j in sk["joints"]]
    poses, motion = sk["poses"], sk["motion"]
    require(len(set(joints)) == len(joints) == 20 and list(poses) == contract["poses"]
            and all(set(q) == set(joints) for q in poses.values()), "wrong 20-axis pose table")
    paths = motion["paths"]
    require(motion["schema"] == "hand20.r120l8.paths.v1" and canonical(motion["summary"]) == canonical(SUMMARY)
            and len(motion["samples"]) == 922 and [p["id"] for p in paths] == contract["checked_paths"],
            "wrong motion registration or sample count")
    for i, path in enumerate(paths):
        start, end, guard, points = (path[k] for k in ("start", "end", "guard", "waypoints"))
        label = path["id"]
        native = i < SUMMARY["native"]
        receipt = ("allowlist_sha256" if native else "display_sha256" if end == "round_ok"
                   else "visual_sweeps" if label == "neutral>open" else "program_sha256")
        require(label == start + ">" + end and path["fan"] == ("personal" if start.endswith("+fan") else "slim")
                and guard.get("native_id") == (label.replace("pinch_", "contact_") if native else None)
                and guard["verdict"] == "clear" and guard["parts"] == 416 and guard["motor_approval"] is False
                and guard["scene_sha256"] == source["scene"] and guard["method_sha256"] == source["method"]
                and guard["program_sha256"] == source["program_sha256"] and guard["wire_stamp"] == source["wires"]
                and guard["receipt_sha256"] == source[receipt], f"wrong route or guard for {label}")
        require(len(guard["legs"]) == len(guard["leg_samples"]) == len(guard["pad_permission"]) == len(points) - 1
                and len(points) >= 2 and guard["exact_sha256"] == digest(canonical(points))
                and points[0]["s"] == 0 and points[-1]["s"] == 1
                and all(a["s"] < b["s"] for a, b in zip(points, points[1:]))
                and all(len(w["q"]) == 20 for w in points), f"wrong guarded waypoints for {label}")
        for endpoint, point in ((start, points[0]), (end, points[-1])):
            require(point["name"] == endpoint and
                    (endpoint not in poses or point["q"] == [poses[endpoint][j] for j in joints]),
                    f"pose mismatch on {label}")


def verified_poses(path: Path, root: Path, config: dict) -> tuple[str, ...]:
    """Validate the approved page and bind any companion files present in this delivery."""
    require(config.get("profile", "slim") == "slim" and not path.is_symlink(), "wrong profile or symlink")
    html = path.read_text(encoding="utf-8")
    require('"g":"transmission"' not in html, "shows the baseline hand")
    contract = json.loads(CONTRACT.read_text(encoding="utf-8"), object_pairs_hook=unique)
    page = Payloads()
    try:
        spec = page.read(html)
        require(canonical({k: spec[k] for k in IDENTITY}) == canonical(IDENTITY), "wrong working viewer identity")
        source = spec["source"]
        require(canonical(source) == canonical(contract["source"]), "stale or mismatched 416 source")
        parts, meshes, rig = spec["parts"], spec["meshes"], spec["wireRig"]
        require(len(parts) == len({p["n"] for p in parts}) == 416 and all(p["y"] == "mechanism" for p in parts)
                and len(meshes) == 317 and len(rig["bundles"]) == 15 and rig["curve"] == "g1-midpoint-v1",
                "wrong parts, meshes or live wire rig")
        check_motion(spec["skeleton"], source, contract)
        check_sections(spec, contract)
        require(page.receipts() == contract["geometry"], "changed geometry payloads")
        require(page.runtime() == contract["runtime"], "changed playback runtime")
    except (AttributeError, IndexError, KeyError, TypeError, RecursionError, OverflowError, AssertionError) as exc:
        raise ValueError("malformed viewer data") from exc

    variants = root / config.get("variants", "dist/slim")
    folder = root / config.get("working_hand", {}).get("folder", "dist/slim/working")
    for file, key in ((folder / "manifest.json", "manifest"), (folder / "working_hand.json", "parent_receipt"),
                      (variants / "mechanism/manifest.json", "bare_parent"),
                      (variants / "mechanical/manifest.json", "plate_parent"),
                      (path.parent / "motion_inventory.json", "inventory_sha256"),
                      (path.parent / "motion_allowlist.json", "allowlist_sha256")):
        if file.exists() or file.is_symlink():
            require(file.is_file() and not file.is_symlink() and sha256(file) == source[key],
                    f"viewer disagrees with {file.relative_to(root).as_posix()}")
    return tuple(spec["skeleton"]["poses"])
