"""Recreate an example webcam frame by rendering a tagged block and mat in MuJoCo."""

from __future__ import annotations

import cv2
import mujoco as mj
import numpy as np

from deskarm.geometry import ROOT, inverse
from deskarm.plant import Plant, Task
from deskarm.vision import BOARD_SIDE, CENTRES, DICTIONARY, MARK, TAG_SIDE, detect, localize

KNOWN = Task((190.0, -65.0), (190.0, 65.0), 0.18)
LENS = (180.0, 0.0, 550.0)


def picture():
    plant = Plant()
    ready = inverse(32.0, 198.0, 74.0, width=20.0)
    plant.reset(KNOWN, ready)
    m, d = plant.m, plant.d
    # The dedicated calibration image uses the stated close-up lens position.
    # The scene's normal overview camera is farther away to show the full reach.
    m.cam("overhead").pos[:] = np.asarray(LENS) * 0.001
    mj.mj_forward(m, d)
    m.site("target").rgba[-1] = 0
    m.vis.global_.offwidth = 1600
    m.vis.global_.offheight = 1200
    white = [0.95, 0.95, 0.93, 1]
    black = [0.006, 0.006, 0.006, 1]
    teal = [0.04, 0.27, 0.26, 1]
    with mj.Renderer(m, width=1600, height=1200, max_geom=1400) as renderer:
        renderer.update_scene(d, camera="overhead")
        scene = renderer.scene

        def plate(xy, z, depth, width, rgba, angle=0.0, h=0.02):
            geom = scene.geoms[scene.ngeom]
            t = np.cos(angle)
            s = np.sin(angle)
            rotation = np.array([[t, -s, 0], [s, t, 0], [0, 0, 1.0]])
            mj.mjv_initGeom(
                geom,
                mj.mjtGeom.mjGEOM_BOX,
                0.0005 * np.array([depth, width, h]),
                np.array([*xy, z]) * 0.001,
                rotation.ravel(),
                np.array(rgba, dtype=np.float32),
            )
            geom.specular = 0.0
            scene.ngeom += 1

        def tag(centre, z, i, side, angle=0.0):
            binary = cv2.aruco.generateImageMarker(DICTIONARY, i, 6)
            t = np.cos(angle)
            s = np.sin(angle)
            rot = np.array([[t, -s], [s, t]])
            cell = side / 6
            plate(centre, z, side, side, black, angle)
            for row, col in np.argwhere(binary == 255):
                pos = centre + rot @ ((2.5 - np.array([row, col])) * cell)
                plate(pos, z + 0.07, cell + 0.015, cell + 0.015, white, angle)

        plate([187, 0], 0.04, 194, 264, white)
        for i, centre in CENTRES.items():
            tag(centre, 0.13, i, BOARD_SIDE)
        for side in (-1, 1):
            for k in (-1, 1):
                plate([185 + 30 * k, 57 * side], 0.11, 0.34, 62, teal)
                plate([185, 57 * side + 31 * k], 0.11, 60, 0.34, teal)
            plate([190, 65 * side], 0.13, 8, 0.5, teal)
            plate([190, 65 * side], 0.13, 0.5, 8, teal)
        z = plant.block[2] + 12.07
        plate(plant.block[:2], z, 22, 22, white, KNOWN.yaw)
        tag(plant.block[:2], z + 0.06, MARK, TAG_SIDE, KNOWN.yaw)
        return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)


def main():
    image = picture()
    out = ROOT / "docs/images/overhead.png"
    out.parent.mkdir(exist_ok=True, parents=True)
    if not cv2.imwrite(str(out), image):
        raise OSError(out)
    position, angle, err = localize(detect(image), LENS)
    diff = np.linalg.norm(position - KNOWN.start)
    print(
        f"mat max {err:.3f} mm, tag centre {position}, position error {diff:.3f} mm, angle {np.degrees(angle):.2f} degrees"
    )
    if diff > 1.0 or abs(KNOWN.yaw - angle) > 0.04:
        raise ValueError("synthetic camera test failed")


if __name__ == "__main__":
    main()
