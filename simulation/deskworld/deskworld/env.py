"""The desk as a Gymnasium environment: ten small tool moves a second, camera pictures back.

    env = Desk(task="press")
    obs, info = env.reset(seed=1)
    obs, reward, done, cut, info = env.step(env.action_space.sample())

`obs` holds only what the real arm would have. Everything the simulator knows and a robot wouldn't
is in `info["labels"]`, for read-out heads and scoring. Pictures cost most of the time, so
`Desk(images=False)` leaves them out and `env.frames()` renders them only when asked.
"""

from __future__ import annotations

import io
from collections import deque

import gymnasium as gym
import mujoco as mj
import numpy as np
from gymnasium.spaces import Box, Dict, Discrete
from PIL import Image, ImageFilter

from . import randomize
from .scene import CAMERAS, KEYS, KINDS, Cup, look_at
from .world import (
    CAP,
    GAP_MAX,
    GAP_MIN,
    KP,
    PERIOD,
    SPEED,
    STEP_TICKS,
    World,
    joints,
    point,
    pose_of,
)

LIMIT = np.array([25.0, 25.0, 25.0, 8.0, 8.0, 12.0])  # mm, mm, mm, deg, deg, mm per 0.1 s
TASKS = ("press", "move", "play")
MAX_STEPS = {"press": 150, "move": 300, "play": 200}
KEY_NAMES, KIND_NAMES = tuple(KEYS), tuple(KINDS)
NO_KEY, NO_OBJECT = len(KEY_NAMES), len(KIND_NAMES)
CONTACTS = ("key", "mac", "lid", "desk", "arm")  # what the arm touched, in labels["contact"]
FRAME, VIEW = 960, 224  # the camera's square picture and what the model gets, in pixels
ENCODER = np.radians(0.24)  # one step of the servos' position reading
FORGET = 5.0  # s after which a keystroke is old news
SHOWN = np.array([1, 1, 1, 0, 0, 0], np.uint8)  # drawn shapes, not the hidden contact shapes
NOISE = np.random.default_rng(0).normal(size=(2 * VIEW, 2 * VIEW, 3)).astype(np.float32)


class WornWorld(World):
    """A World whose motors lag, have slop, run slow and sit slightly off their marks.

    `setpoint` stays what the controller asked for, so skills and policies can't see the faults.
    """

    def load(self, layout):
        super().load(layout)
        view = self.m.vis  # buffers no bigger than FRAME needs; the defaults cost 100 MB more
        view.global_.offwidth = view.global_.offheight = FRAME
        view.quality.shadowsize = 2048
        self.spare = mj.MjData(self.m)  # for trying poses without touching the real state
        self.set_motors()

    def set_motors(self, offset_deg=(0,) * 6, backlash_deg=(0,) * 6, delay_ticks=0,
                   strength=(1,) * 6, speed=(1,) * 6):
        self.error, self.slop = np.radians(offset_deg), np.radians(backlash_deg)
        self.delay, self.speed = delay_ticks, np.array(speed, float)
        if not hasattr(self, "rated"):
            self.rated = self.m.actuator_biasprm.copy()
        k = np.array(strength, float)
        self.m.actuator_gainprm[:, 0] = KP * k
        self.m.actuator_biasprm[:, 1:3] = self.rated[:, 1:3] * k[:, None]
        self.m.actuator_forcerange[:] = np.outer(CAP * k, [-1, 1])

    def reset(self, q=None, offset=None):
        super().reset(q, self.error if offset is None else offset)
        self.late = deque([self.setpoint.copy()] * self.delay)
        self.motor, self.output = self.setpoint.copy(), self.setpoint.copy()

    def motors(self):
        """The faults between the setpoint and the simulated motor."""
        self.late.append(self.setpoint.copy())
        slow = SPEED * PERIOD * self.speed
        self.motor = self.motor + np.clip(self.late.popleft() - self.motor, -slow, slow)
        # The output shaft only moves once the gears have taken up their slop.
        self.output = np.clip(self.output, self.motor - self.slop / 2, self.motor + self.slop / 2)
        return self.output

    @property
    def encoders(self):
        """Joint angles as the servos report them: in steps, and blind to the constant error."""
        return np.round((self.d.qpos[:6] - self.offset) / ENCODER) * ENCODER


def project(camera, points):
    """Desk mm -> (u, v) as fractions of the picture from its top left. NaN behind the lens."""
    eye, target, fovy = camera
    axes = look_at(eye, target)["xyaxes"].reshape(2, 3)
    v = np.atleast_2d(np.asarray(points, float)) / 1000 - eye
    x, y, back = v @ axes[0], v @ axes[1], v @ np.cross(axes[0], axes[1])
    depth = np.where(back < -0.01, -back, np.nan) * 2 * np.tan(np.radians(fovy) / 2)
    return np.stack([0.5 + x / depth, 0.5 - y / depth], -1)


def spoil(pixels, fx, blur, noise, at):
    """What a cheap webcam does to a clean picture, as JPEG bytes."""
    gain = fx["exposure"] * np.array([fx["red"], 1, fx["blue"]])
    table = np.arange(256)[:, None] * gain
    # Like a real camera, ease into white instead of cutting off.
    table = np.where(table > 200, 200 + 55 * (1 - np.exp((200 - table) / 55)), table)
    table = table.astype(np.uint8)
    img = Image.fromarray(pixels).point(table.T.ravel().tolist())
    if blur > 0.2:
        img = img.filter(ImageFilter.GaussianBlur(blur))
    if noise > 0:
        grain = NOISE[at[0] : at[0] + VIEW, at[1] : at[1] + VIEW] * noise
        img = Image.fromarray(np.clip(np.asarray(img) + grain + 0.5, 0, 255).astype(np.uint8))
    out = io.BytesIO()
    img.save(out, "JPEG", quality=fx["jpeg"])
    return out.getvalue()


def decode(jpeg):
    return np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB"))


class Desk(gym.Env):
    """task: press, move, play or mix. level: 0 = the plain desk, 1 = fully randomized.
    held: parts of randomize.HELD to draw from what training never sees."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 10}

    def __init__(self, task="press", level=1.0, held=(), images=True, max_steps=None,
                 render_mode=None):
        if task not in (*TASKS, "mix"):
            raise ValueError(f"task must be one of {TASKS} or mix")
        self.tasks = TASKS if task == "mix" else (task,)
        self.level, self.held, self.with_images = level, tuple(held), images
        self.limit, self.render_mode = max_steps, render_mode
        self.cameras, self.world = tuple(CAMERAS), None
        n = len(self.cameras)
        box = lambda low, high, *shape: Box(low, high, shape, np.float32)  # noqa: E731
        spaces = dict(
            joints=box(-4, 4, 6), command=box(-4, 4, 6), pose=box(-700, 700, 6),
            load=box(0, 2, 6), last_key=Discrete(NO_KEY + 1), key_age=box(0, FORGET, 1),
            crop=box(0, 1, n, 2), goal_task=Discrete(len(TASKS)), goal_key=Discrete(NO_KEY + 1),
            goal_object=Discrete(NO_OBJECT + 1), goal_xy=box(-700, 700, 2),
            goal_uv=box(-1, 2, n, 2))
        if images:
            for name in self.cameras:
                spaces[name] = spaces[f"{name}_tip"] = Box(0, 255, (VIEW, VIEW, 3), np.uint8)
        self.observation_space = Dict(spaces)
        self.action_space = Box(-1, 1, (6,), np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        self.task = self.tasks[rng.choice(len(self.tasks))]
        for _ in range(100):
            layout, look = randomize.sample(rng, self.level, self.held, self.task)
            self.close()
            self.world = w = WornWorld(layout)
            randomize.apply(w, look)
            w.reset()
            goal = randomize.pick_goal(w, self.task, rng)
            start = randomize.pick_start(w, rng) if self.in_view(goal) else None
            if start is not None:
                break
        else:
            raise RuntimeError("no desk with a reachable goal in 100 tries")
        self.look, self.goal = look, goal
        w.reset(start)
        for _ in range(10):  # let the objects settle
            w.tick(start)
        w.bumps = set()
        mj.mj_forward(w.m, w.d)
        self.pose, self.steps = pose_of(w.setpoint), 0
        self.rest = {o.name: self.centre(o.name)[2] for o in layout.objects}
        self.lifted, self.touched, self.bad = False, set(), set()
        self.jpegs = None
        self.fixed = self.fixed_labels()
        return self.observe(), self.inform(True)

    def in_view(self, goal):
        """Is there a goal that some camera could see? The arm may be in the way, the laptop's
        screen may not: a hidden key or cup can't be learned from pictures."""
        if goal is None:
            return False
        spots = []
        if "key" in goal:
            spots = [(self.world.key_xyz(goal["key"]), f"key:{goal['key']}")]
        if "xy" in goal:
            spots = [(self.centre(goal["object"]), goal["object"]), ([*goal["xy"], 1], "world")]
        return all(any(self.sees(c, xyz, self.world.m.body(b).id, through_arm=True)
                       for c in self.cameras) for xyz, b in spots)

    def step(self, action):
        w = self.world
        want = self.pose + np.clip(np.asarray(action, float), -1, 1) * LIMIT
        want[5] = np.clip(want[5], GAP_MIN, GAP_MAX)
        seen, w.bumps = w.bumps, set()
        try:
            w.step_pose(want)
            reachable = True
            # Fast joints can fall short of a big step. The next move starts from where they got to.
            got = pose_of(w.setpoint)
            self.pose = want if np.abs(got - want).max() < 0.02 else got
        except ValueError:
            reachable = False
            for _ in range(STEP_TICKS):
                w.tick(w.setpoint)
        self.touched, w.bumps = w.bumps, seen | w.bumps
        self.bad |= {b for b in self.touched if "/key:" not in b}
        mj.mj_forward(w.m, w.d)  # positions in step with the joints, for labels and pictures
        self.steps += 1
        self.jpegs = None
        info = self.inform(reachable)
        done = info["success"]
        cut = self.steps >= (self.limit or MAX_STEPS[self.task])
        return self.observe(), float(done), done, cut, info

    def action_for(self, pose):
        """The action that asks for an absolute tool pose, as far as one step may go."""
        return np.clip((np.asarray(pose, float) - self.pose) / LIMIT, -1, 1).astype(np.float32)

    # ---- what the robot knows

    def observe(self):
        w, g = self.world, self.goal
        q = w.encoders
        calibrated = self.look["calibration"]
        self.boxes = []
        for name in self.cameras:
            centre = np.nan_to_num(project(calibrated[name], point(q))[0], nan=0.5) * FRAME
            self.boxes.append(np.clip(np.round(centre - VIEW / 2), 0, FRAME - VIEW).astype(int))
        presses = [(t, k) for t, k, e in w.log if e == "down"]
        age = min(FORGET, w.d.time - presses[-1][0]) if presses else FORGET
        spot = np.array(g.get("xy", (0, 0)), float)
        uv = np.zeros((len(self.cameras), 2))
        if "xy" in g:
            uv = np.array([project(calibrated[n], [*spot, 0])[0] for n in self.cameras])
        f = lambda x: np.asarray(x, np.float32)  # noqa: E731
        obs = dict(
            joints=f(q), command=f(w.setpoint), pose=f(self.pose),
            load=f(np.minimum(w.load_fraction, 2)),
            last_key=np.int64(KEY_NAMES.index(presses[-1][1]) if presses else NO_KEY),
            key_age=f([age]), crop=f(np.array(self.boxes) / FRAME),
            goal_task=np.int64(TASKS.index(self.task)),
            goal_key=np.int64(KEY_NAMES.index(g["key"]) if "key" in g else NO_KEY),
            goal_object=np.int64(KIND_NAMES.index(w.layout.obj(g["object"]).kind)
                                 if "object" in g else NO_OBJECT),
            goal_xy=f(spot), goal_uv=f(np.clip(np.nan_to_num(uv, nan=-1), -1, 2)))
        if self.with_images:
            obs |= {k: decode(v) for k, v in self.frames().items()}
        return obs

    def frames(self):
        """This step's pictures as JPEG bytes: each camera's whole view and its tip crop."""
        if self.jpegs is None:
            self.jpegs = {}
            for i, name in enumerate(self.cameras):
                full, fx = self.world.image(name, FRAME, FRAME), self.look["image"][name]
                x, y = self.boxes[i]
                whole = np.asarray(Image.fromarray(full).resize((VIEW, VIEW), Image.BILINEAR))
                at = np.random.default_rng([self.look["seed"], self.steps, i]).integers(VIEW, size=4)
                # Shrinking the frame averages most of its blur and noise away.
                self.jpegs[name] = spoil(whole, fx, 0, fx["noise"] / 3, at[:2])
                self.jpegs[f"{name}_tip"] = spoil(full[y : y + VIEW, x : x + VIEW], fx,
                                                  fx["blur"], fx["noise"], at[2:])
        return self.jpegs

    # ---- what only the simulator knows

    def centre(self, name):
        """Middle of an object in desk mm. A cup's own origin is on its base."""
        o, b = self.world.layout.obj(name), self.world.d.body(name)
        shape = KINDS[o.kind]
        up = shape.height * o.scale / 2 if isinstance(shape, Cup) else 0
        return (b.xpos + b.xmat.reshape(3, 3)[:, 2] * up) * 1000

    def fixed_labels(self):
        w, s = self.world, self.world.layout
        return dict(key=w.key_xyz(self.goal["key"]) if "key" in self.goal else np.zeros(3),
                    mac=np.array([s.mac_xy[0] * 1000, s.mac_xy[1] * 1000, np.degrees(s.mac_yaw)]))

    def sees(self, camera, xyz, body, through_arm=False):
        """Is a desk point in the picture, with nothing in front of it but the thing itself?"""
        m, d, spot = self.world.m, self.world.d, self.world.layout.cameras[camera]
        uv = project(spot, xyz)[0]
        if not np.all((uv >= 0) & (uv <= 1)):
            return False
        eye = np.array(spot[0], float)
        ray = np.asarray(xyz) / 1000 - eye
        left, hit = np.linalg.norm(ray), np.zeros(1, np.int32)
        ray /= left
        while True:
            far = mj.mj_ray(m, d, eye, ray, SHOWN, 1, -1, hit)
            on_hand = m.geom_bodyid[hit[0]] == m.body("hand").id
            if on_hand and body == m.body("hand").id:
                return far > left - 0.012  # the fingertip itself, or the palm in front of it?
            if far < 0 or far > left - 0.004 or m.geom_bodyid[hit[0]] == body:
                return True
            if not (through_arm and m.body_rootid[m.geom_bodyid[hit[0]]] == m.body("base").id):
                return False
            eye, left = eye + ray * (far + 1e-4), left - far - 1e-4

    def labels(self):
        """Positions in desk mm and, as *_uv, as fractions of each camera's picture. Whatever this
        episode doesn't have is 0 and marked False in `exists`: the goal key, the goal object, then
        one per KIND_NAMES. `seen` is per camera: fingertip, goal key, goal object."""
        w, goal = self.world, self.goal
        spots = dict(tip=w.tcp, poke=w.poke, **self.fixed)
        mac = spots.pop("mac")
        everything = np.zeros((len(KIND_NAMES), 3))
        here = [o.kind for o in w.layout.objects]
        for o in w.layout.objects:
            everything[KIND_NAMES.index(o.kind)] = self.centre(o.name)
        name = goal.get("object")
        spots["object"] = self.centre(name) if name else np.zeros(3)
        out = dict(spots, objects=everything, mac=mac, joints=w.q)
        for k, xyz in spots.items():
            out[f"{k}_uv"] = np.nan_to_num(
                [project(w.layout.cameras[c], xyz)[0] for c in self.cameras], nan=-1)
        out["exists"] = np.array(["key" in goal, bool(name), *(k in here for k in KIND_NAMES)])
        bodies = dict(poke=w.m.body("hand").id,
                      key=w.m.body(f"key:{goal['key']}").id if "key" in goal else None,
                      object=w.m.body(name).id if name else None)
        out["seen"] = np.array([[b is not None and self.sees(c, spots[k], b)
                                 for k, b in bodies.items()] for c in self.cameras])
        parts = [b.split("/")[1] for b in self.touched]
        out["contact"] = np.array([
            any(p.startswith("key:") for p in parts),
            any(p.startswith("mac_") and p != "mac_lid" or p == "trackpad" for p in parts),
            any(p in ("mac_lid", "screen") for p in parts), "table" in parts, "arm" in parts])
        out["holding"] = np.array([bool(name) and len(w.touching(name)) == 2])
        return {k: np.asarray(v, bool if np.asarray(v).dtype == bool else np.float32)
                for k, v in out.items()}

    def typed(self):
        return [k for _, k, e in self.world.log if e == "down"]

    def success(self, holding):
        """Press: only the asked-for key went down, and is up again. Move: set down upright within
        15 mm and let go. Either way the arm never touched the laptop's body or the desk."""
        w, goal = self.world, self.goal
        if self.bad:
            return False
        if self.task == "press":
            return self.typed() == [goal["key"]] and not w.down
        if self.task == "play":
            return False
        name = goal["object"]
        at, body = self.centre(name), w.d.body(name)
        self.lifted |= bool(holding and at[2] > self.rest[name] + 15)
        round_ = w.layout.obj(name).kind in ("ball", "marker", "cube")
        return bool(np.hypot(*(at[:2] - goal["xy"])) < 15 and abs(at[2] - self.rest[name]) < 3
                    and (round_ or body.xmat[8] > 0.98) and not w.touching(name)
                    and np.linalg.norm(body.cvel[3:]) < 0.02)

    def inform(self, reachable):
        labels = self.labels()
        ok = self.success(labels["holding"][0])
        labels["success"] = np.array([ok])
        return dict(labels=labels, success=ok, reachable=reachable, typed=self.typed(),
                    lifted=self.lifted, bad_contact=sorted(self.bad))

    def render(self):
        return self.world.image("hero", 960, 720)

    def close(self):
        if self.world:
            self.world.close()
            self.world = None


__all__ = ["CONTACTS", "FRAME", "KEY_NAMES", "KIND_NAMES", "LIMIT", "NO_KEY", "TASKS", "VIEW",
           "Desk", "WornWorld", "decode", "joints", "project"]
