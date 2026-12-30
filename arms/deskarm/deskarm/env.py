"""Gymnasium interface to the same six-channel contact simulation as deskarm.demo."""

from __future__ import annotations

import gymnasium as gym
import mujoco as mj
import numpy as np

from .plant import Plant, sample
from .settings import PERIOD, SPEED


class DeskArmEnv(gym.Env):
    """Actions are normalized joint-target velocities. SI observations, including width."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": round(1 / PERIOD)}

    def __init__(self, task="transfer", max_steps=600, render_mode=None):
        super().__init__()
        if (
            task not in ("reach", "transfer")
            or render_mode not in (None, "rgb_array")
            or max_steps < 1
        ):
            raise ValueError("invalid task, render mode or horizon")
        self.task = task
        self.max_steps = max_steps
        self.render_mode = render_mode
        self._renderer = None
        self.plant = Plant()
        self.action_space = gym.spaces.Box(-1.0, 1.0, (6,), dtype=np.float32)

        # Soft joint limits can overshoot, so observations need more headroom
        # than commands. The free object can fall or leave the desk.
        def box(low, high, n):
            return gym.spaces.Box(low, high, (n,), dtype=np.float32)

        self.observation_space = gym.spaces.Dict(
            {
                "joints": box(-np.pi, np.pi, 6),
                "velocity": box(-500.0, 500.0, 6),
                "setpoint": box(-np.pi, np.pi, 6),
                "tcp": box(-1.0, 1.0, 3),
                "width": box(-0.05, 0.1, 1),
                "object": box(-100.0, 100.0, 7),
                "object_velocity": box(-1e5, 1e5, 6),
                "goal": box(-1.0, 1.0, 3),
                "touch": box(0.0, 1.0, 2),
                "lifted": box(0.0, 1.0, 1),
            }
        )

    def _obs(self):
        p = self.plant
        touch = p.contacts()
        fields = dict(
            joints=p.d.qpos[:6],
            velocity=p.d.qvel[:6],
            setpoint=p.setpoint,
            tcp=p.tcp * 0.001,
            width=[p.width * 0.001],
            object=p.d.qpos[6:13],
            object_velocity=p.d.qvel[6:12],
            goal=self.goal,
            touch=["left_pad" in touch, "right_pad" in touch],
            lifted=[p.held],
        )
        return {k: np.array(v, dtype=np.float32) for k, v in fields.items()}

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        t = (options or {}).get("scene")
        if t is None:
            t = sample(self.np_random)
        self.plant.reset(t)
        self.steps = 0
        height = 12.0 if self.task == "transfer" else self.np_random.uniform(40, 76)
        self.goal = np.array([*t.goal, height]) * 0.001
        self.plant.m.site("target").pos[2] = 0.00016 if self.task == "transfer" else self.goal[2]
        mj.mj_forward(self.plant.m, self.plant.d)
        self.previous = self._potential()
        return self._obs(), {"is_success": False}

    def _potential(self):
        p = self.plant
        if self.task == "reach":
            return -12 * np.linalg.norm(p.tcp * 0.001 - self.goal)
        grasp = np.linalg.norm(p.tcp - p.block)
        distance = np.linalg.norm(p.block * 0.001 - self.goal)
        approach = np.exp(-grasp / 50)
        if p.held:
            approach = 1.0
        return (
            approach
            + 0.6 * len(p.contacts()) * (not p.held)
            + 2.0 * p.held
            - 12 * distance
            + 0.5 * np.clip((p.highest - 12) / 33, 0, 1)
        )

    def action_for(self, q):
        return np.clip((q - self.plant.setpoint) / (PERIOD * SPEED), -1, 1).astype(np.float32)

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError("action must be a finite six-vector in [-1,1]")
        p = self.plant
        p.tick(p.setpoint + action * PERIOD * SPEED)
        self.steps += 1
        info = p.metrics()
        if self.task == "reach":
            distance = np.linalg.norm(p.tcp * 0.001 - self.goal)
            success = distance < 0.005 and np.linalg.norm(p.d.qvel[:5]) < 0.2 and not p.incidents
        else:
            success = info["success"]
        info["is_success"] = bool(success)
        del info["success"]
        crash = bool(p.incidents) or p.block[2] < 0
        potential = self._potential()
        reward = float(
            potential
            - self.previous
            - 0.0005
            - 0.0003 * (action @ action)
            + 5 * success
            - 3 * crash
        )
        self.previous = potential
        ended = bool(crash or success)
        return self._obs(), reward, ended, self.steps >= self.max_steps and not ended, info

    def render(self):
        if self.render_mode != "rgb_array":
            return None
        if self._renderer is None:
            self._renderer = mj.Renderer(self.plant.m, height=480, width=640)
        self._renderer.update_scene(self.plant.d, camera="desk")
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
