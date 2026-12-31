"""Compare the actual packed routes, timings and sample angles with the released program."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import r120l8 as R
from tools.working_program import reader, pins


def check(page):
    require = R.require
    manifest = R.receipt(R.CHECKS/"release.json", R.PROGRAM_RELEASE)
    raw = R.receipt(R.CHECKS/"program256.json", R.PROGRAM)
    require(pins.MANIFEST_SHA256 == R.PROGRAM_RELEASE and pins.PROGRAM_SHA256 == R.fingerprint(raw),
            "different program")
    for key in ("reader.py", "sweep.py", "graph.py", "common.py"):
        R.file_bytes(Path(reader.__file__).parent/key, manifest["software"][key])
    player = reader.Program(raw)
    data = page.read_bytes()
    header = b'<script type="application/json" id="spec">'
    require(data.count(header) == 1, "missing or repeated spec")
    payload = data.split(header)[1].split(b"</script>",1)[0]
    spec = json.loads(payload)
    source, sk = spec["source"], spec["skeleton"]
    motion = sk["motion"]
    require(source["program_sha256"] == R.PROGRAM and source["release"] == R.RELEASE
            and source["scene"] == R.SCENE and source["method"] == R.METHOD
            and source["motor_approval"] is False and source["physical_release"] is False
            and spec["moves"] == "audited" and len(spec["parts"]) == 416 and not spec["covers"],
            "foreign viewer")
    require(sk["poses"] == R.endpoints() and all(p == player.pose(name)["q_deg"]
            for name,p in sk["poses"].items()), "foreign preset")
    names = [j["name"] for j in sk["joints"]]
    all_routes = player.paths()
    require(names == list(R.P.JOINTS) and all_routes == [p["id"] for p in motion["paths"]]
            and len(all_routes) == 56, "different order or missing route")
    directions = {}
    knots = legs = holds = 0
    for route in motion["paths"]:
        a,b,fan = route["start"],route["end"],route["fan"]
        for start,end,rev in ((a,b,False),(b,a,True)):
            out = player.path(start,end,fan=fan)
            require(out["id"] == start+">"+end and out["reversed"] == rev and out["stress_percent"]==0
                    and out["motor_approval"] is False and out["physical_release"] is False, "different mode")
            points = route["waypoints"][::-1] if rev else route["waypoints"]
            guard = route["guard"]
            permissions = guard["pad_permission"]
            ids = guard["legs"]
            require((permissions[::-1] if rev else permissions) == out["pad_permission_per_segment"]
                    and (ids[::-1] if rev else ids) == [raw["edges"][leg]["identifier"]
                        for leg in out["checked_parent_leg"]], "different segment evidence")
            legs += len(ids)
            for original,expected in zip(points,out["waypoints"],strict=True):
                s = 1.-original["s"] if rev else original["s"]
                if rev and guard.get("native_id"):
                    s = round(s,5)
                require(s == expected["s"] and original["q"] == [expected["q_deg"][n] for n in names],
                        "different waypoint or clock")
                knots += 1
            if b=="round_ok":
                require(points[1]["name"] == "ready_ok" and points[1]["q"][16:] ==
                        route["waypoints"][-1]["q"][16:], "missing thumb hold")
                holds += 1
            directions[start,end,fan] = out
    maximum = 0.
    sampled = set()
    for sample in motion["samples"]:
        key = (sample["start"],sample["end"],sample["fan"])
        expected = reader.sample(directions[key],sample["s"])
        maximum = max(maximum,max(abs(sample["q"][i]-expected[n]) for i,n in enumerate(names)))
        sampled.add(key)
    require(len(directions)==112 and sampled==set(directions) and maximum < 1.e-10 and holds==8,
            "different interior samples or directions")
    return dict(schema="hand20.viewer.replay.v1", html_sha256=hashlib.sha256(data).hexdigest(),
                program_sha256=R.PROGRAM, release_sha256=R.PROGRAM_RELEASE,
                reader_sha256=manifest["software"]["reader.py"], model=R.MODEL,
                routes=len(all_routes), native=44, display=12, directions=len(directions), waypoints=knots,
                legs=legs, samples=len(motion["samples"]), maximum_error_deg=maximum, thumb_holds=holds,
                synchronized=True, motor_approval=False, physical_release=False)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("page", type=Path)
    print(json.dumps(check(parser.parse_args().page),indent=2))
