"""Film the scripts typing a word and then moving the cup. Needs ffmpeg.

    uv run python -m deskworld.film hello      # writes out/demo.mp4 and out/hero.png
"""

import subprocess
import sys

import numpy as np
from PIL import Image

from .check import OUT
from .scene import Layout, Obj
from .skills import move, play, type_text
from .world import World

W, H, INSET = 960, 640, 216
DESK = Layout(mac_xy=(0.300, 0.060), mac_yaw=np.radians(-25), objects=(
    Obj("cup", "cup", (0.150, -0.200)), Obj("cube", "cube", (0.420, -0.230), yaw=0.4)))
GOAL = (300, -220)


def main():
    text = sys.argv[1] if len(sys.argv) > 1 else "hello"
    OUT.mkdir(exist_ok=True)
    film = OUT / "demo.mp4"
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
         f"{W}x{H}", "-r", "25", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
         "-movflags", "+faststart", str(film)], stdin=subprocess.PIPE)
    ticks, strokes = 0, 0

    def hook(w):
        nonlocal ticks, strokes
        ticks += 1
        presses = sum(e == "down" for _, _, e in w.log)
        if presses > strokes == 1:  # the second key going down
            Image.fromarray(w.image("hero", 1500, 1000)).save(OUT / "hero.png")
        strokes = presses
        if ticks % 2 == 0:
            frame = w.image("hero", W, H).copy()
            frame[-INSET - 8 : -8, -INSET - 8 : -8] = w.image("front", INSET, INSET)
            ff.stdin.write(np.ascontiguousarray(frame).tobytes())

    w = World(DESK)
    typed = play(w, type_text(w, text), hook)
    moved = play(w, move(w, "cup", GOAL), hook)
    w.close()
    ff.stdin.close()
    if ff.wait():
        sys.exit("ffmpeg failed")
    print(typed["typed"], typed["ok"], moved, film)


if __name__ == "__main__":
    main()
