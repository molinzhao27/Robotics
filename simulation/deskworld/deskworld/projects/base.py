"""Shared contract for multi-project hand simulations in Deskworld."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]


@dataclass
class JointSpec:
    name: str
    label: str
    group: str
    min: float
    max: float
    unit: str = "deg"
    body: str = ""


@dataclass
class CameraPreset:
    name: str
    label: str
    pos: tuple[float, float, float]
    target: tuple[float, float, float]


@dataclass
class OptionSpec:
    key: str
    label: str
    value: bool


@dataclass
class ProjectInfo:
    id: str
    name: str
    subtitle: str
    kind: str  # "desk" or "hand"


class HandWorld:
    """Base simulation world for interactive hand models in Deskworld."""

    project_id: str = ""
    visible_groups: tuple[int, ...] = (0, 1, 2)
    period: float = 0.02

    m: mj.MjModel
    d: mj.MjData
    names: list[str]
    joints: list[JointSpec]
    poses: dict[str, list[float]]
    default_pose: str
    cameras: list[CameraPreset]
    options: list[OptionSpec]
    extent: list[list[float]]
    center: list[float]
    setpoint: np.ndarray
    target: np.ndarray
    speed: np.ndarray
    warnings: list[str]
    renderers: dict

    def _init_sim(
        self,
        m: mj.MjModel,
        joints: list[JointSpec],
        poses: dict[str, list[float]],
        default_pose: str,
        cameras: list[CameraPreset],
        extent: list[list[float]],
        center: list[float],
        options: list[OptionSpec] | None = None,
        speed: float | np.ndarray = 220.0,
    ) -> None:
        if getattr(self, "renderers", None):
            self.close()
        else:
            self.renderers = {}

        self.m = m
        self.d = mj.MjData(m)
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.joints = list(joints)
        self.poses = {k: [float(v) for v in vals] for k, vals in poses.items()}
        self.default_pose = default_pose
        self.cameras = list(cameras)
        self.options = list(options) if options is not None else []
        self.extent = [[float(x) for x in p] for p in extent]
        self.center = [float(x) for x in center]

        n = len(self.joints)
        if np.ndim(speed) == 0:
            self.speed = np.full(n, float(speed), dtype=float)
        else:
            arr = np.asarray(speed, dtype=float)
            if arr.shape != (n,):
                raise ValueError(f"speed length {arr.shape} != joint count {n}")
            self.speed = arr.copy()

        self.setpoint = np.zeros(n, dtype=float)
        self.target = np.zeros(n, dtype=float)
        self.warnings = []

        # Map each UI JointSpec to its MuJoCo qpos address and actuator index when 1:1.
        self._jnt_ids: list[int] = []
        self._jnt_qposadr: list[int] = []
        self._act_ids: list[int] = []

        joint_to_act: dict[int, int] = {}
        for a in range(m.nu):
            if m.actuator_trntype[a] == mj.mjtTrn.mjTRN_JOINT:
                jid = int(m.actuator_trnid[a, 0])
                joint_to_act.setdefault(jid, a)

        for i, j in enumerate(self.joints):
            jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, j.name)
            self._jnt_ids.append(jid)
            self._jnt_qposadr.append(int(m.jnt_qposadr[jid]) if jid >= 0 else -1)

            aid = joint_to_act.get(jid, -1) if jid >= 0 else -1
            if aid < 0:
                for cand in (j.name, f"{j.name}_act", f"{j.name}_target"):
                    c = mj.mj_name2id(m, mj.mjtObj.mjOBJ_ACTUATOR, cand)
                    if c >= 0:
                        aid = c
                        break
            if aid < 0 and m.nu == n:
                aid = i
            self._act_ids.append(aid)

    @staticmethod
    def _to_si(val: float, unit: str) -> float:
        if unit == "deg":
            return float(np.radians(val))
        if unit == "mm":
            return float(val) * 1e-3
        return float(val)

    @staticmethod
    def _from_si(val: float, unit: str) -> float:
        if unit == "deg":
            return float(np.degrees(val))
        if unit == "mm":
            return float(val) * 1e3
        return float(val)

    def reset(self, pose: str | None = None) -> None:
        name = pose or self.default_pose
        if name not in self.poses:
            raise ValueError(f"unknown pose {name!r}, available: {', '.join(self.poses)}")
        mj.mj_resetData(self.m, self.d)
        vals = self.clamp_target(np.array(self.poses[name], dtype=float))
        self.setpoint = vals.copy()
        self.target = vals.copy()
        self._apply_pose_immediate(vals)
        mj.mj_forward(self.m, self.d)
        self.update_warnings()

    def _apply_pose_immediate(self, vals: np.ndarray) -> None:
        for i, j in enumerate(self.joints):
            adr = self._jnt_qposadr[i]
            if adr >= 0:
                self.d.qpos[adr] = self._to_si(vals[i], j.unit)
        self.apply_ctrl(vals)

    def apply_ctrl(self, vals: np.ndarray) -> None:
        for i, j in enumerate(self.joints):
            aid = self._act_ids[i]
            if 0 <= aid < self.m.nu:
                self.d.ctrl[aid] = self._to_si(vals[i], j.unit)

    def clamp_target(self, vals: np.ndarray) -> np.ndarray:
        arr = np.asarray(vals, dtype=float)
        lo = np.array([j.min for j in self.joints], dtype=float)
        hi = np.array([j.max for j in self.joints], dtype=float)
        return np.clip(arr, lo, hi)

    def set_joint(self, i: int, value: float) -> None:
        if not 0 <= i < len(self.joints):
            raise ValueError(f"joint index {i} out of range 0..{len(self.joints) - 1}")
        nxt = self.target.copy()
        nxt[i] = float(value)
        self.target = self.clamp_target(nxt)

    def set_pose(self, name: str) -> None:
        if name not in self.poses:
            raise ValueError(f"unknown pose {name!r}, available: {', '.join(self.poses)}")
        self.target = self.clamp_target(np.array(self.poses[name], dtype=float))

    def set_option(self, key: str, value: bool) -> bool:
        val = bool(value)
        for opt in self.options:
            if opt.key == key:
                changed = opt.value != val
                opt.value = val
                return changed
        raise ValueError(f"unknown option {key!r}")

    def q_units(self) -> list[float]:
        out: list[float] = []
        for i, j in enumerate(self.joints):
            adr = self._jnt_qposadr[i]
            v = self._from_si(float(self.d.qpos[adr]), j.unit) if adr >= 0 else float(self.setpoint[i])
            out.append(round(v, 2))
        return out

    def cmd_units(self) -> list[float]:
        return [round(float(v), 2) for v in self.setpoint]

    def load_fraction(self) -> list[float]:
        n = self.m.nu
        if n == 0:
            return [0.0] * len(self.joints)
        forces = np.abs(self.d.actuator_force)
        caps = np.max(np.abs(self.m.actuator_forcerange), axis=1)
        caps = np.where(caps > 1e-9, caps, 1.0)
        fracs = np.clip(forces / caps, 0.0, 1.0)
        if any(0 <= aid < n for aid in self._act_ids):
            return [
                round(float(fracs[aid]), 3) if 0 <= aid < n else 0.0
                for aid in self._act_ids
            ]
        return [round(float(x), 3) for x in fracs]

    def tick(self) -> None:
        step = self.speed * self.period
        diff = self.target - self.setpoint
        self.setpoint = self.setpoint + np.clip(diff, -step, step)
        self.apply_ctrl(self.setpoint)
        substeps = max(1, round(self.period / self.m.opt.timestep))
        for _ in range(substeps):
            mj.mj_step(self.m, self.d)
        self.update_warnings()

    def update_warnings(self) -> None:
        pass

    def is_geom_visible(self, g: int) -> bool:
        return int(self.m.geom_group[g]) in self.visible_groups

    def body_kind(self, b: int) -> str:
        return "desk" if b == 0 else "arm"

    def scene_extras(self) -> dict:
        return {
            "poses": list(self.poses.keys()),
            "cameras": [
                {
                    "name": c.name,
                    "label": c.label,
                    "pos": [float(x) for x in c.pos],
                    "target": [float(x) for x in c.target],
                }
                for c in self.cameras
            ],
            "options": [
                {"key": o.key, "label": o.label, "value": bool(o.value)}
                for o in self.options
            ],
            "extent": [[float(x) for x in p] for p in self.extent],
            "center": [float(x) for x in self.center],
        }

    def image(self, camera: str | int = -1, width: int = 224, height: int = 224) -> np.ndarray:
        size = (height, width)
        if size not in self.renderers:
            self.renderers[size] = mj.Renderer(self.m, height, width)
        r = self.renderers[size]
        r.update_scene(self.d, camera)
        return r.render()

    def close(self) -> None:
        for r in self.renderers.values():
            r.close()
        self.renderers = {}
