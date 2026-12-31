"""Recover the selected spread from the installed personal targets."""
from pathlib import Path
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G
from .common import digest, read, require
FAN_TABLE = "7ce19f4faa92df6ddd9b91268e42c5bac0ea00b10a9ddee12a14324cd5c18280"


def fan_pose(name, q, idle=None):
    path = Path(P.__file__).parent/"reach/personal_targets.json"
    require(digest(path) == FAN_TABLE, "spread source")
    t = read(path)["fan"]["spread" if name=="open" else "rest"]
    want = {}
    for j in P.joints()[:16:4]:
        if j.digit != idle:
            a = t[j.digit]-P.CONFIG["digits"][j.digit]["fan"]
            want[j.name] = float(np.clip(a,*j.limits))
    for k in range(40,-1,-1):
        result = q | {n:round(v*k/40.,2) for n,v in want.items()}
        if not (P.motion_warnings(result) or G.plate_warnings(result)) and min(P.finger_gaps(result).values()) >= .56:
            return result
    raise ValueError("no spread clearance for "+name)


