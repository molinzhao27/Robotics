"""Numbers that decide the model design.

    uv run python -m deskworld.measure aim      # how far off a key the fingertip may land
    uv run python -m deskworld.measure pixels   # how big a key looks, now and from cameras.json
    uv run python -m deskworld.measure rate     # simulation and rendering speed
"""

from __future__ import annotations

import json
import sys
import time

import numpy as np

from .check import OUT, random_layout, runs, save, shared, spread
from .scene import CAMERAS, PITCH, look_at
from .skills import play, press_key

AIM_MM = (0, 2, 4, 5, 6, 7, 8, 10)
INNER = "wertyuiosdfghjklxcvbnm"  # keys with a neighbour on every side


def aim(seed):
    rng = np.random.default_rng([21, seed])
    w = shared()
    can, start, _ = random_layout(rng, w)
    inner = [k for k in can if k in INNER]
    rows = []
    for r in AIM_MM:
        k, a = str(rng.choice(inner)), rng.uniform(0, 2 * np.pi)
        w.reset(start)
        got = play(w, press_key(w, k, aim=(r * np.cos(a), r * np.sin(a))))
        if got["why"] != "out of reach or blocked":
            rows.append((r, got["got"] == [k]))
    return rows


def views():
    """scene.CAMERAS plus whatever cameras.py last recommended."""
    out = {f"now: {n}": c for n, c in CAMERAS.items()}
    found = OUT / "cameras.json"
    if found.exists():
        for n, c in json.loads(found.read_text())["best"].items():
            out[n] = (c["eye"], c["target"], c["fovy"])
    return out


def key_pixels(seed):
    """Pixels between key centres, along a row and between rows, for each camera."""
    rng = np.random.default_rng([22, seed])
    w = shared()
    can, _, _ = random_layout(rng, w)
    axes = w.d.body("mac").xmat.reshape(3, 3)[:, :2].T * PITCH
    rows = []
    for name, (eye, target, fovy) in views().items():
        view = look_at(eye, target)["xyaxes"].reshape(2, 3)
        back = np.cross(*view)

        def flat(p, eye=eye, view=view, back=back, fovy=fovy):
            v = p - np.array(eye)
            return view @ v / -(back @ v) / (2 * np.tan(np.radians(fovy) / 2))

        for k in can:
            p = w.key_xyz(k) / 1000
            rows.append((name, min(np.linalg.norm(flat(p + a) - flat(p)) for a in axes)))
    return rows


def rate(seed):
    """Seconds of simulation per second, without and with two 224 px pictures per 0.1 s."""
    rng = np.random.default_rng([23, seed])
    w = shared()
    can, start, _ = random_layout(rng, w)
    next(runs(w, rng, start))
    out = []
    for cameras in ((), tuple(CAMERAS)[:2]):
        ticks = 0

        def hook(w, cameras=cameras):
            nonlocal ticks
            ticks += 1
            if ticks % 5 == 0:
                for c in cameras:
                    w.image(c)

        for c in cameras:
            w.image(c)
        began, clock = w.d.time, time.time()
        while time.time() - clock < 10:
            play(w, press_key(w, str(rng.choice(can))), hook)
        out.append((w.d.time - began) / (time.time() - clock))
    w.close()
    return out


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    if what == "aim":
        rows = [r for x in spread(aim, range(100), workers) for r in x]
        said = "fingertip aimed this many mm off the key's centre in a random direction, ideal motors"
        out = {r: [sum(ok for q, ok in rows if q == r), sum(q == r for q, _ in rows)]
               for r in AIM_MM}
    elif what == "pixels":
        rows = [r for x in spread(key_pixels, range(60), workers) for r in x]
        said = ("pixels between neighbouring keys, the tighter direction, over random typeable "
                "laptop placements, for a square picture of this many pixels")
        out = {}
        for c in views():
            low, mid = np.quantile([v for n, v in rows if n == c], [0.05, 0.5])
            out[c] = {str(px): dict(median=round(float(mid * px), 1),
                                    worst_5_percent=round(float(low * px), 1))
                      for px in (224, 480, 720, 1080)}
    elif what == "rate":
        rows = np.array(spread(rate, range(workers), workers))
        said = f"times real time while typing, {workers} processes at once, planning included"
        out = dict(per_process=dict(simulation=round(float(rows[:, 0].mean()), 1),
                                    with_two_224px_cameras_at_10_hz=round(float(rows[:, 1].mean()), 1)),
                   all_processes=rows.sum(0).round(1).tolist())
    else:
        sys.exit(__doc__)
    print(json.dumps(out, indent=1))
    save(f"measure_{what}", said, result=out)


if __name__ == "__main__":
    main()
