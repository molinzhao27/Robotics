"""Freeze a copy of the arm into arm/ so its live design files can keep changing.

    uv run python sync_arm.py --check    # test the saved snapshot against Deskarm
    uv run python sync_arm.py            # refresh from ../../arms/deskarm

Refuses the copy unless the model compiles and its fingertip agrees with the arm's own math.
"""

import argparse
import hashlib
import json
import os
import shutil
import sys
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "arms" / "deskarm"
ARM = HERE / "arm"
VARIANT = "talon"


def copy(target):
    (target / "deskarm").mkdir(parents=True)
    for name in ("__init__", "geometry", "settings"):
        shutil.copy2(SOURCE / f"deskarm/{name}.py", target / "deskarm")
    xml = SOURCE / VARIANT / "sim/deskarm.xml"
    files = [xml] + [
        (xml.parent / m.get("file")).resolve()
        for m in ET.parse(xml).getroot().find("asset").findall("mesh")
        if m.get("file")
    ]
    for f in files:
        to = target / VARIANT / f.relative_to((SOURCE / VARIANT).resolve())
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


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--check", action="store_true", help="check the frozen arm without updating it")
    args = cli.parse_args()
    with TemporaryDirectory(dir=HERE, prefix=".arm-") as tmp:
        target = Path(tmp) / "snapshot"
        copy(target)
        revision = digest(target)
        if args.check:
            stamp = json.loads((ARM / "stamp.json").read_text())
            if (stamp["variant"] != VARIANT or stamp["arm"] != revision
                    or digest(ARM) != revision):
                raise SystemExit("Arm snapshot differs from Deskarm. Review before refreshing.")
        worst = verify(ARM if args.check else target)
        if worst > 0.1:
            raise SystemExit(f"Fingertip differs by {worst:.2f} mm. Kept the old copy.")
        if args.check:
            print(f"{VARIANT} {revision} matches Deskarm. Max tip error {worst:.4f} mm.")
            return
        stamp = dict(
            arm=revision,
            variant=VARIANT,
            tip_error_mm=round(worst, 4),
            copied=datetime.now().isoformat(timespec="seconds"),
        )
        (target / "stamp.json").write_text(json.dumps(stamp, indent=2) + "\n")
        previous = Path(tmp) / "previous"
        if ARM.exists():
            ARM.rename(previous)
        try:
            target.rename(ARM)
        except OSError:
            if previous.exists():
                previous.rename(ARM)
            raise
        print(stamp)


if __name__ == "__main__":
    main()
