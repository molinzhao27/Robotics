"""Read the Pearl skin and nails, and refuse any that are not the locked ones.

`lock.json` holds the file hashes of one neutral and one hero export and the commit they came
from. The skeleton hash is no help here: it stayed the same while nails and fingertips changed.
`current.py` tells whether a kit still fits a later Pearl.
"""
from __future__ import annotations

import json
from pathlib import Path

from qualification.seam_nails import source as seam
from qualification.seam_nails.source import DIGITS, LETTER, link, sha256  # noqa: F401

SKIN = "organic_skin"
LOCK = Path(__file__).with_name("lock.json")
STAMP = "PROVISIONAL. Unpowered trial only"
WANT = {"schema": "hand20.export.v1", "variant": "organic", "profile": "slim", "units": "mm", "diagnostic": False}


def nail_name(digit):
    return f"organic_nail_{digit}"


NAMES = (SKIN, *map(nail_name, DIGITS))


class Export(seam.Export):
    """One Pearl export in one pose, the whole hand or the cover alone."""

    def __init__(self, folder, pose):
        super().__init__(folder, locked=False)
        for key, want in {**WANT, "pose": pose}.items():
            if self.manifest.get(key) != want:
                raise ValueError(f"export has {key} {self.manifest.get(key)!r}, this kit needs {want!r}")
        if self.manifest.get("errors"):
            raise ValueError("the export lists errors")
        for d in DIGITS:
            if (self.parts[nail_name(d)]["meta"].get("digit"), self.parts[nail_name(d)]["meta"].get("pose")) != (d, pose):
                raise ValueError(f"{nail_name(d)} is labelled for another finger or pose")
        self.hashes = {n: sha256(self.folder / self.parts[n]["stl"]) for n in NAMES}
        sums = self.folder / "SHA256SUMS"               # only whole-hand exports carry one
        if sums.exists():
            listed = {line.split(None, 1)[1].strip().lstrip("*").removeprefix("./"): line.split()[0]
                      for line in sums.read_text().splitlines() if line.strip()}
            for n, h in self.hashes.items():
                if listed.get(self.parts[n]["stl"]) != h:
                    raise ValueError(f"{n} does not match the export's SHA256SUMS")

    def nail(self, digit):
        return self.local(nail_name(digit), digit)

    def glove(self, digit):
        return self.local(SKIN, digit)


def pair(neutral, hero):
    a, b = Export(neutral, "neutral"), Export(hero, "hero")
    if a.manifest["skeleton_sha256"] != b.manifest["skeleton_sha256"]:
        raise ValueError("the two exports are not the same hand")
    return a, b


def write_lock(revision, neutral, hero, path=LOCK):
    a, b = pair(neutral, hero)
    path.write_text(json.dumps({"revision": revision, "skeleton_sha256": a.manifest["skeleton_sha256"],
                                "neutral": a.hashes, "hero": b.hashes}, indent=1) + "\n")


def changed(neutral, hero, path=LOCK) -> dict:
    """{pose: {part: new hash}} for every file that is not the locked one."""
    lock = json.loads(path.read_text())
    return {e.manifest["pose"]: {n: h for n, h in e.hashes.items() if h != lock[e.manifest["pose"]][n]} for e in pair(neutral, hero)}


def locked_pair(neutral, hero, path=LOCK):
    """Both exports and the lock, or an error that says what to do."""
    new = {f"{pose} {n}" for pose, q in changed(neutral, hero, path).items() for n in q}
    if new:
        raise ValueError(f"not the locked Pearl files. Run qualification.pearl_nails.current, then see README, When to make the kit again: {', '.join(sorted(new))}")
    return (*pair(neutral, hero), json.loads(path.read_text()))

