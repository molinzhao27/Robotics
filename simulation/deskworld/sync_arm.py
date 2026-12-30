"""Freeze a copy of the arm into arm/ so its live design files can keep changing.

    uv run python sync_arm.py            # copies ../deskarm, variant "talon"

Refuses the copy unless the model compiles and its fingertip agrees with the arm's own math.
"""

import hashlib
import json
import os
import shutil
import sys
from datetime import datetime
from pathlib import Path
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
SOURCE, ARM, NEXT = HERE.parent / "deskarm", HERE / "arm", HERE / "arm.next"
VARIANT = "talon"


def copy():
    shutil.rmtree(NEXT, ignore_errors=True)
    (NEXT / "deskarm").mkdir(parents=True)
    for name in ("__init__", "geometry", "settings"):
        shutil.copy2(SOURCE / f"deskarm/{name}.py", NEXT / "deskarm")
    xml = SOURCE / VARIANT / "sim/deskarm.xml"
    files = [xml] + [
        (xml.parent / m.get("file")).resolve()
        for m in ET.parse(xml).getroot().find("asset").findall("mesh")
        if m.get("file")
    ]
    for f in files:
        to = NEXT / VARIANT / f.relative_to((SOURCE / VARIANT).resolve())
        to.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(f, to)


def digest(root):
    h = hashlib.sha256()
    for f in sorted(root.rglob("*")):
        if f.suffix in (".py", ".xml", ".stl"):
            h.update(str(f.relative_to(root)).encode() + f.read_bytes())
    return h.hexdigest()[:12]


def verify(root):
    """Worst distance in mm between the model's fingertip and the arm's own math."""
    os.environ["DESKARM_VARIANT"] = VARIANT
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(root))
    import mujoco as mj
    import numpy as np
    from deskarm.geometry import HIGH, LOW, tcp

    m = mj.MjModel.from_xml_path(str(root / VARIANT / "sim/deskarm.xml"))
    d = mj.MjData(m)
    worst = 0.0
    for q in np.random.default_rng(0).uniform(LOW, HIGH, (200, 6)):
        d.qpos[:6] = q
        mj.mj_kinematics(m, d)
        worst = max(worst, float(np.linalg.norm(d.site("tcp").xpos * 1000 - tcp(q))))
    return worst


if __name__ == "__main__":
    copy()
    worst = verify(NEXT)
    if worst > 0.1:
        raise SystemExit(f"Fingertip differs from the arm's math by {worst:.2f} mm. Kept the old copy.")
    stamp = dict(
        arm=digest(NEXT),
        variant=VARIANT,
        tip_error_mm=round(worst, 4),
        copied=datetime.now().isoformat(timespec="seconds"),
    )
    (NEXT / "stamp.json").write_text(json.dumps(stamp, indent=2) + "\n")
    shutil.rmtree(ARM, ignore_errors=True)
    NEXT.rename(ARM)
    print(stamp)
