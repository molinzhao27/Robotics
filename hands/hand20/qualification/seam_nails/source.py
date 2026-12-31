"""Load the locked Seam glove and its five nails, and refuse anything else.

The lock below is the pair of exports (neutral and hero) named in REVISION. Ask whether
another neutral export still matches it, or move the lock to a new pair, from hands/hand20:

python -m qualification.seam_nails.source EXPORT
python -m qualification.seam_nails.source EXPORT --hero HERO_EXPORT --lock NAME

Everything is returned in the fingertip's own frame: x across the finger, y
towards the tip, z out of the back of the finger. Lengths are in mm.
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

import numpy as np
import trimesh

DIGITS = ("thumb", "index", "middle", "ring", "little")      # left to right, right hand seen from the back
LETTER = dict(zip(DIGITS, "TIMRL"))
PROVISIONAL = "PROVISIONAL. Not a released design. Not printed, cut or tried yet."
UNPOWERED = "UNPOWERED USE ONLY. Glove off the robot hand, power not involved."
REVISION = "final-seam232"
MANIFEST_SHA = {
    "neutral": "f31e220ccb38278ffad98ca3fa81f6b3bf47ceba1afdf62498fbe1282d67f7ef",
    "hero": "9ccd87af7c3871bf8b0200a3f40da99affbfaf6481eaee60a08c0a156abfef7c",
}
GLOVE_SHA = "18e7a160dd88fd6fd46623bed8a0ab0dd74272afcbb6642568d9c220e2573c31"
NAIL_SHA = {
    "thumb": "a449e841241c166a3d750bb32aaad00e67386d246032e50367cdfbf2ab1144bb",
    "index": "2c3d8b16bd8046f1116625b20abc71cf508433fddff75d62c2bfa49ca47637a4",
    "middle": "273a1048e16234209f131b11e48b04225610b1887cfb05a7132e37fce3845582",
    "ring": "8e08d9492455484ee09b98d50787c87eae35207d88522a425118e90c44ceb8d9",
    "little": "0455ca027fa50de9905a086e11dc02c74a7abb51a59e2cc0e66aff12b612e45d",
}


def sha256(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def link(digit: str) -> str:
    return f"{digit}_{'ip' if digit == 'thumb' else 'dip'}"


LOCKED = ("balanced_glove", *(f"balanced_{d}_nail" for d in DIGITS))


def _want():
    return {"balanced_glove": GLOVE_SHA, **{f"balanced_{d}_nail": NAIL_SHA[d] for d in DIGITS}}


class Export:
    """One posed export folder (manifest.json, stl/, reference/)."""

    def __init__(self, folder, locked=True):
        self.folder = Path(folder)
        self.manifest = json.loads((self.folder / "manifest.json").read_text())
        self.parts = {p["name"]: p for p in self.manifest["parts"]}
        self.locked = locked
        if locked and self.manifest.get("pose") == "hero":
            # The manifest names the hash of every part, so its own hash locks them all.
            if sha256(self.folder / "manifest.json") != MANIFEST_SHA["hero"]:
                raise ValueError("this hero export is not the locked one. It must come from the same glove as the neutral export.")
            for n in LOCKED:
                self._check(n, self.parts[n]["stl_sha256"])
        elif locked:
            for n, want in _want().items():
                self._check(n, want)

    def _check(self, name, want):
        got = sha256(self.folder / self.parts[name]["stl"])
        if got != want:
            raise ValueError(f"{name}: file {got[:12]} is not the locked {want[:12]}. "
                             "The glove changed, so the kit must be made again. See README, When to make the kit again.")

    def world(self, name) -> trimesh.Trimesh:
        """Mesh in the hand frame, checked against the bounds in the manifest."""
        p = self.parts[name]
        m = trimesh.load(self.folder / p["stl"], force="mesh")
        m.merge_vertices()
        m.apply_transform(np.array(self.manifest["world_from_body"][p["body"]]) @ np.array(p["body_from_stl"]))
        if not np.allclose(m.bounds, p["bounds_mm"], atol=.05):
            raise ValueError(f"{name}: posed bounds disagree with the manifest")
        return m

    def local(self, name, digit) -> trimesh.Trimesh:
        m = self.world(name)
        m.apply_transform(np.linalg.inv(np.array(self.manifest["world_from_body"][link(digit)])))
        return m

    def nail(self, digit):
        return self.local(f"balanced_{digit}_nail", digit)

    def glove(self, digit):
        return self.local("balanced_glove", digit)


def changed(folder) -> dict:
    """Parts of an export whose file differs from the lock, with the new hash."""
    ex, want = Export(folder, locked=False), _want()
    if ex.manifest["pose"] != "neutral":
        raise ValueError("the lock is for the neutral pose")
    got = {n: sha256(ex.folder / ex.parts[n]["stl"]) for n in want}
    return {n: h for n, h in got.items() if h != want[n]}


def relocked(text, neutral, hero, name) -> str:
    """This file's text with the lock moved to a new pair of exports."""
    pair = {"neutral": Export(neutral, locked=False), "hero": Export(hero, locked=False)}
    for pose, ex in pair.items():
        m = ex.manifest
        if (m["pose"], m["variant"], m["diagnostic"]) != (pose, "balanced", False):
            raise ValueError(f"not a final {pose} export of the balanced glove")
        for n in LOCKED:
            ex._check(n, ex.parts[n]["stl_sha256"])
    if pair["neutral"].manifest["skeleton_sha256"] != pair["hero"].manifest["skeleton_sha256"]:
        raise ValueError("the two exports have different skeletons")
    got = {n: pair["neutral"].parts[n]["stl_sha256"] for n in LOCKED}
    new = {"REVISION": name, "MANIFEST_SHA": {k: sha256(e.folder / "manifest.json") for k, e in pair.items()},
           "GLOVE_SHA": got["balanced_glove"], "NAIL_SHA": {d: got[f"balanced_{d}_nail"] for d in DIGITS}}
    for key, value in new.items():
        line = f"{key} = " + json.dumps(value, indent=4).replace('"\n}', '",\n}')
        text, n = re.subn(rf"(?m)^{key} = (?:\{{[^}}]*\}}|.*)$", lambda _: line, text)
        if n != 1:
            raise ValueError(f"{key} not found once")
    return text


if __name__ == "__main__":
    import argparse
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("export")
    a.add_argument("--hero")
    a.add_argument("--lock", metavar="NAME", help="rewrite the lock in this file")
    a = a.parse_args()
    if a.lock:
        if not a.hero:
            raise SystemExit("--lock needs --hero")
        me = Path(__file__)
        me.write_text(relocked(me.read_text(), a.export, a.hero, a.lock))
        print("LOCKED to", a.lock)
        raise SystemExit(0)
    new = changed(a.export)
    print("SAME: the kit still belongs to this export." if not new else "CHANGED: make the kit again. New hashes:")
    for name, value in new.items():
        print(f"  {name} {value}")
    raise SystemExit(1 if new else 0)
