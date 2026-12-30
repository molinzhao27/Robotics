"""Record a free-block demonstration for playback or printed-mesh checks."""

from __future__ import annotations

import json

from deskarm.demo import path
from deskarm.geometry import ROOT, translate
from deskarm.grasp import Grasp
from deskarm.plant import Plant, Task
from deskarm.settings import PERIOD
from deskarm.train import Policy

TRIAL = Task((190.0, -65.0), (190.0, 65.0), 0.18)


def frames(*, grasp=Grasp(), policy_file=ROOT / "sim/tabletop.npz", stride=2):
    """At 50 Hz, retain every tick for geometry checks or every second tick for video."""
    if stride not in (1, 2):
        raise ValueError("expected frame stride 1 or 2")
    plant = Plant(audit=True)
    policy = Policy.load(policy_file)
    plant.reset(TRIAL)
    parts = json.loads((ROOT / "sim/parts.json").read_text())
    names = sorted({part["body"] for part in parts} | {"block"})
    parts.append(
        dict(
            name="workpiece",
            body="block",
            file="print/stl/20_block.stl",
            pose=translate(z=-12.0).tolist(),
            color="ebebe7",
        )
    )
    poses = []
    for tick, (phase, target) in enumerate(path(TRIAL, grasp)):
        plant.tick(policy(*target))
        if tick % stride:
            continue
        transforms = {}
        for body in names:
            state = plant.d.body(body)
            mat = translate(*(state.xpos * 1000))
            mat[:3, :3] = state.xmat.reshape(3, 3)
            transforms[body] = mat.round(8).tolist()
        poses.append(
            dict(
                phase=phase,
                bodies=transforms,
                gap=round(plant.width, 2),
                tcp=plant.tcp.round(2).tolist(),
            )
        )
    result = plant.metrics()
    if not result["success"]:
        raise ValueError(result)
    return dict(
        parts=parts,
        poses=poses,
        rate=1 / (stride * PERIOD),
        start=TRIAL.start,
        goal=TRIAL.goal,
        metrics=result,
    )


if __name__ == "__main__":
    data = frames()
    print(len(data["poses"]), "samples", data["metrics"])
    (ROOT / ".work").mkdir(exist_ok=True)
    (ROOT / ".work/motion.json").write_text(json.dumps(data))
