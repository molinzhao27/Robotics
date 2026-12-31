"""Combine checks captured from the same HTML file, Chrome version and model."""
from pathlib import Path
import hashlib
import json
import shutil
import sys

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def read(p):
    return json.loads(p.read_bytes())

def require(test, msg):
    if not test:
        raise ValueError(msg)

def combine(page, dst, stages):
    require(stages and all(directory.resolve() != dst.resolve() for directory in stages), "Use separate output folders")
    dst.mkdir(exist_ok=True, parents=True)
    original = dst / "desktop.json"
    first = read(original if original.exists() else stages[0] / "browser.json")
    require(digest(page) == first["html_sha256"] and first["external_requests"] == 0,
            "Initial browser proof does not describe this page")
    common = ("html_sha256", "source", "chrome", "colors", "parity", "external_requests")
    screens, files, tests, paths, sessions = {}, {}, [], [], []
    if original.exists():
        # Keep the startup image if a preliminary desktop check was already recorded.
        screens = {s["png"]: s for s in first["screens"]}
        require(set(screens) == {"desktop-round-ok.png"}, "Missing initial full-size desktop proof")
        shot = screens["desktop-round-ok.png"]
        require(shot["gl2"] and shot["visible"] == 416 and shot["wireReady"] and not shot["overlap"]
                and shot["pose"] == "round_ok" and digest(dst / shot["png"]) == shot["sha256"],
                "Initial desktop screenshot changed")
        tests = first["checks"].copy()
        sessions.append({"stage": first["stage"], "frame_control": False, "checks": len(tests)})
    for directory in stages:
        proof = read(directory / "browser.json")
        require(all(proof[k] == first[k] for k in common), "Chrome runs differ")
        require({"no browser errors", "single local file and zero network requests"} <= set(proof["checks"]),
                "Incomplete browser run")
        if "paths" in proof:
            require(not paths or paths == proof["paths"], "Different route readbacks")
            paths = proof["paths"]
        sessions.append(dict(stage=proof.get("stage", "all"),frame_control=proof.get("frame_control", False),
                             checks=len(proof["checks"])))
        for name in proof["checks"]:
            if name not in tests:
                tests.append(name)
        for s in proof["screens"]:
            name = s["png"]
            require(Path(name).name == name and name.endswith(".png") and s["sha256"] == digest(directory / name),
                    "Screenshot differs from the browser record")
            require(not s["overlap"] and s["visible"] == 416 and s["wireReady"] and s["gl2"] and not s["scroll"],
                    "Viewport verification failed")
            if name in screens:
                require(name == "desktop-round-ok.png" and s["pose"] == "round_ok", "Unexpected duplicate")
                continue
            screens[name] = s
            files[name] = directory / name
    required = {"desktop-round-ok.png","desktop-staged.png","desktop-reverse.png","phone-round-ok.png",
                "phone-preset.png","phone-stage.png","small-phone.png","landscape.png"}
    require(required <= screens.keys(), "Incomplete viewport set")
    require(len(set(paths)) == len(paths) == 56 and
            {"drag orbits","right drag pans","wheel zooms","desktop resets orbit, pan and zoom",
             "one finger orbits","pinch zooms","two fingers pan","phone resets orbit, pan and zoom",
             "phone preset selects exact stored endpoint","phone play starts","phone play pauses",
             "phone plays the approved approach","Round OK animated rewind",
             "every route played forward, reversed and restored",
             "changed waypoints, missing route and invalid time refused"} <= set(tests), "Missing test results")
    require(screens["desktop-staged.png"]["replay"] == "open>round_ok"
            and screens["desktop-staged.png"]["progress"] == .9
            and screens["desktop-reverse.png"]["replay"] == "round_ok>open"
            and screens["phone-stage.png"]["replay"] == "open>round_ok"
            and screens["phone-stage.png"]["progress"] == .95, "Missing staged views")
    for name, path in files.items():
        shutil.copyfile(path, dst / name)
        require(digest(dst / name) == screens[name]["sha256"], "Transfer error")
    joined = {k:first[k] for k in common}
    joined.update(sessions=sessions,checks=tests,screens=list(screens.values()),paths=paths)
    (dst / "browser.json").write_text(json.dumps(joined,indent=2) + "\n")
    print(f"{len(tests)} unique checks, {len(screens)} screenshots, {len(paths)} routes")

if __name__ == "__main__":
    if len(sys.argv) < 4:
        raise SystemExit("Usage: verify_browser.py PAGE DESTINATION CHROME_RESULTS [MORE_RESULTS ...]")
    page,dst,*runs = map(Path,sys.argv[1:])
    combine(page,dst,runs)
