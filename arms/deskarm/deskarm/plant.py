"""MuJoCo plant. No hardware imports or network access in any simulation path."""

from __future__ import annotations

import time
from contextlib import contextmanager
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from .geometry import HIGH, LOW, gap
from .settings import HOME, PERIOD, SPEED, SUBSTEPS, XML


@dataclass(frozen=True)
class Task:
    start: tuple[float, float] = (195.0, -60.0)
    goal: tuple[float, float] = (190.0, 72.0)
    yaw: float = 0.0
    mass_g: float = 7.0
    friction: float = 1.15


def sample(rng):
    """A pick and a drop in different halves of a modest, uncluttered desk patch."""
    s = rng.choice([-1.0, 1.0])
    return Task(
        (rng.uniform(162, 211), s * rng.uniform(34, 88)),
        (rng.uniform(162, 211), -s * rng.uniform(34, 88)),
        rng.uniform(-0.35, 0.35),
        rng.uniform(6, 18),
        rng.uniform(0.68, 1.25),
    )


class Plant:
    def __init__(self, *, audit=False):
        self.audit = audit
        self.m = mj.MjModel.from_xml_path(str(XML))
        self.d = mj.MjData(self.m)
        self.block_id = self.m.body("block").id
        self.geoms = {i: self.m.geom(i).name for i in range(self.m.ngeom)}
        self.reset()

    def reset(self, task=Task(), q=HOME):
        self.task = task
        self.setpoint = np.array(q, dtype=float)
        m, d = self.m, self.d
        # A homogeneous cube. Updating m before reset keeps inertial constants consistent.
        mass = task.mass_g / 1000.0
        m.body_mass[self.block_id] = mass
        m.body_inertia[self.block_id, :] = mass * 0.024**2 / 6
        m.site("target").pos[:2] = np.array(task.goal) / 1000
        for side in ("left", "right"):
            m.geom(side + "_pad").friction[0] = task.friction
        mj.mj_setConst(m, d)
        mj.mj_resetDataKeyframe(m, d, 0)
        d.qpos[:6] = q
        d.qpos[6:8] = np.array(task.start) / 1000
        d.qpos[9:] = [np.cos(task.yaw / 2), 0, 0, np.sin(task.yaw / 2)]
        d.ctrl[:] = q
        mj.mj_forward(m, d)
        self.peak = np.zeros(6)
        self.tick_peak = np.zeros(6)
        self.highest = self.block[2]
        self.incidents = set()
        self.held = False

    @property
    def tcp(self):
        return self.d.site("tcp").xpos * 1000

    @property
    def width(self):
        return gap(self.d.qpos[5])

    @property
    def block(self):
        return self.d.qpos[6:9] * 1000

    def contacts(self):
        touches = set()
        for c in self.d.contact:
            a, b = self.geoms[c.geom1], self.geoms[c.geom2]
            if "block" in (a, b):
                other = b if a == "block" else a
                if other in ("left_pad", "right_pad"):
                    touches.add(other)
                elif other != "table":
                    self.incidents.add(f"block/{other}")
            else:
                self.incidents.add("/".join(sorted((a, b))))
        return touches

    def tick(self, command):
        """50 Hz bounded position commands with model-based gravity feed-forward."""
        q = np.asarray(command, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("expected six finite joint setpoints")
        m, d = self.m, self.d
        step = SPEED * PERIOD
        self.setpoint += np.clip(np.clip(q, LOW, HIGH) - self.setpoint, -step, step)
        d.ctrl[:] = np.clip(self.setpoint + d.qfrc_bias[:6] / m.actuator_gainprm[:, 0], LOW, HIGH)
        self.tick_peak = np.zeros(6)
        if self.audit:
            # Capture brief contact events between control ticks as well.
            for _ in range(SUBSTEPS):
                mj.mj_step(m, d)
                self.tick_peak = np.maximum(self.tick_peak, np.abs(d.actuator_force))
                self.peak = np.maximum(self.peak, self.tick_peak)
                self.contacts()
        else:
            mj.mj_step(m, d, nstep=SUBSTEPS)
        mj.mj_forward(m, d)
        if not np.isfinite(d.qpos).all():
            raise FloatingPointError("non-finite simulation state")
        self.tick_peak = np.maximum(self.tick_peak, np.abs(d.actuator_force))
        self.peak = np.maximum(self.peak, self.tick_peak)
        touch = self.contacts()
        if hasattr(self, "block_id"):
            self.highest = max(self.highest, self.block[2])
            self.held |= len(touch) == 2 and self.block[2] > 35
        return touch

    def metrics(self):
        pos = self.block
        err = np.linalg.norm(pos[:2] - self.task.goal)
        stable = (
            abs(pos[2] - 12) < 1
            and np.linalg.norm(self.d.qvel[6:9]) < 0.01
            and np.linalg.norm(self.d.qvel[9:12]) < 0.35
        )
        released = self.width > 29 and self.tcp[2] > 40 and not self.contacts()
        ok = bool(
            self.held
            and self.highest >= 45
            and err < 10
            and stable
            and released
            and not self.incidents
        )
        return dict(
            success=ok,
            held=bool(self.held),
            max_height_mm=round(self.highest, 2),
            error_mm=round(float(err), 3),
            incidents=sorted(self.incidents),
            peak_nm=self.peak.round(3).tolist(),
        )


@contextmanager
def playback(plant, enabled):
    """Viewer is optional. macOS requires mjpython for GLFW's event loop."""
    if not enabled:
        yield lambda: None
        return
    import mujoco.viewer as viewer

    with viewer.launch_passive(plant.m, plant.d) as v:
        v.cam.lookat[:] = [0.085, 0, 0.13]
        v.cam.distance = 0.62
        v.cam.azimuth = 119
        v.cam.elevation = -24
        next_frame = time.monotonic()

        def sync():
            nonlocal next_frame
            if not v.is_running():
                raise SystemExit
            v.sync()
            next_frame += PERIOD
            time.sleep(max(0, next_frame - time.monotonic()))

        yield sync
