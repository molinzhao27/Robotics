"""Step the desk scene at 50 Hz and report what touched what. Simulation only.

Lengths are millimetres and angles degrees or radians as named. Everything that moves the arm goes
through `tick`, which limits joint speed the same way for people, agents and learned policies.
"""

from __future__ import annotations

from functools import cache

import mujoco as mj
import numpy as np
from deskarm.geometry import (  # the frozen arm
    ECC,
    GAP_MAX,
    GAP_MIN,
    HIGH,
    LOW,
    NAMES,
    POKE,
    ROUND_CENTRE,
    TIP,
    frames,
    gap,
    inverse,
    opening_angle,
)
from deskarm.settings import CAP, KP, PERIOD, SPEED, SUBSTEPS

from .scene import DECK_TOP, KEYS, TRAVEL, Layout, build

PRESSED, RELEASED = 0.55 * TRAVEL, 0.35 * TRAVEL
LAPTOP = ("mac_", "key:", "screen", "trackpad")
GRIP = (TIP, 0.0, 0.0)  # midway between the fingertips
POKE = tuple(POKE)  # the fixed fingertip, which presses keys
REST = (200.0, 0.0, 150.0)  # where the arm starts, mm
MAX_TILT = 60.0
DESIGN = LOW.copy(), HIGH.copy()  # what the real arm is meant to use. Recordings stay inside it
# As far as the servos themselves turn: 360 degrees, 240 for the roll. The claw from closed to
# where the hook meets the palm.
SERVO = (np.r_[np.radians([-180, -90, -180, -180, -120]), opening_angle(0.0)],
         np.r_[np.radians([180, 270, 180, 180, 120]), np.radians(95)])
STEP_TICKS = 5  # one learned action = 5 ticks = 0.1 s


def free_joints():
    """Let this whole program turn every joint as far as its servo goes, not just as designed.

    Changes the arm's own limits in place, so everything that reads them follows. After this only
    `hits` says where the arm meets itself.
    """
    LOW[:], HIGH[:] = SERVO


@cache
def bare():
    """The arm and desk alone, for `hits`: model, data, and the parts that always touch.

    The physics skips collisions between two parts that share a joint, so a forearm could fold
    through the upper arm. Here they count, except for shapes that overlap at the joint anyway.
    """
    m = build(Layout(mac=False, objects=()))
    m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_FILTERPARENT
    d, always = mj.MjData(m), set()
    fixed = m.body("base").id
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == fixed:
            always.add((m.geom("table").id, g))
            always.add((g, m.geom("table").id))
    for i in range(6):
        for v in np.linspace(DESIGN[0][i], DESIGN[1][i], 60):
            q = (DESIGN[0] + DESIGN[1]) / 2
            q[i] = v
            always |= touching_pairs(m, d, q)
    return m, d, always


def touching_pairs(m, d, q):
    d.qpos[:6] = q
    mj.mj_kinematics(m, d)
    mj.mj_collision(m, d)
    return {(int(c.geom1), int(c.geom2)) for c in d.contact if c.dist < 0}


def hits(q, desk=True):
    """Would the arm run into itself, or the desk, with its joints at q?"""
    m, d, always = bare()
    table = m.geom("table").id
    for a, b in touching_pairs(m, d, q) - always:
        # Two parts that share a joint are clear of each other wherever the design lets it turn.
        # That was measured on the real shapes; the simple ones here can overlap a little.
        a, b, on_desk = *sorted((m.geom_bodyid[a], m.geom_bodyid[b])), table in (a, b)
        i = m.body_jntadr[b]
        joined = m.body_parentid[b] == a and 0 <= i < 6
        if joined and DESIGN[0][i] - 1e-6 <= q[i] <= DESIGN[1][i] + 1e-6:
            continue
        if desk or not on_desk:
            return True
    return False


def point(q, tool=GRIP):
    """Where a tool point is, in desk mm, from joint angles alone."""
    return (frames(q)["hand"] @ [*tool, 1.0])[:3]


def middle(claw):
    """Halfway between the fingertips in the hand's frame. It moves as the hook swings."""
    f = frames([0, 0, 0, 0, 0, claw])
    x, y = ROUND_CENTRE
    hook = np.linalg.inv(f["hand"]) @ f["hook"] @ [x, y, 0, 1]
    return tuple((hook[:3] + [x, -y, 0]) / 2)


def tilt_of(q):
    """Degrees the tool leans outward from straight down."""
    return float(np.degrees(q[1] + q[2] + q[3]) + 90)


def pose_of(q):
    """Joint angles -> tool pose [x, y, z mm, tilt, roll deg, gap mm]. `joints` is the inverse."""
    return np.array([*point(q), tilt_of(q), np.degrees(q[4]), float(gap(q[5]))])


def joints(pose):
    """Tool pose -> joint angles, or ValueError if the arm can't get there."""
    x, y, z, tilt, roll, width = pose
    return solve(x, y, z, np.clip(width, GAP_MIN, GAP_MAX), roll, tilt)[0]


def solve(x, y, z, width=24.0, roll=0.0, tilt=None, tool=GRIP):
    """Joint angles that put a tool point at x, y, z (mm), or ValueError if the arm can't.

    tilt in degrees leans the tool outward. None picks the most upright angle that works.
    roll in degrees turns the claw about its own length. Returns (joints, tilt).
    """
    goal = np.array([x, y, z], float)
    if tilt is None:
        tilts = [0.0] + [s * t for t in np.arange(5, MAX_TILT + 1, 5) for s in (1, -1)]
    else:
        tilts = [float(tilt)]
    why = "out of reach"
    for t in tilts:
        aim = goal.copy()
        try:
            for _ in range(12):
                q = inverse(*aim, tilt=np.radians(t - 90), roll=np.radians(roll), width=width)
                miss = goal - point(q, tool)
                if np.abs(miss).max() < 0.005:
                    return q, t
                aim += miss
        except ValueError as e:
            why = str(e)
    raise ValueError(f"can't reach ({x:.0f}, {y:.0f}, {z:.0f}) mm: {why}")


class World:
    def __init__(self, layout=None):
        self.renderers = {}
        self.load(layout or Layout())
        self.reset()

    def load(self, layout):
        self.close()
        self.layout = layout
        self.m = m = build(layout)
        m.opt.noslip_iterations = 5  # without it, whatever the claw holds slowly creeps out
        if (LOW < DESIGN[0]).any():  # free_joints() was called
            m.jnt_range[:6] = m.actuator_ctrlrange[:6] = np.c_[LOW, HIGH]
        self.d = mj.MjData(m)
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.is_arm = m.geom_contype == 4
        self.key_adr = {k: m.joint(f"key:{k}").qposadr[0] for k in KEYS} if layout.mac else {}
        self.loose = {o.name: m.joint(o.name).qposadr[0] for o in layout.objects}
        self.offset = np.zeros(6)
        self.pull = {}  # object name -> desk point (mm) a person is dragging it to

    def reset(self, q=None, offset=None):
        """offset = constant joint error the controller does not know about (rad)."""
        mj.mj_resetData(self.m, self.d)
        self.offset = np.zeros(6) if offset is None else np.asarray(offset, float)
        start = solve(*REST)[0] if q is None else np.asarray(q, float)
        self.setpoint = start.copy()
        self.d.qpos[:6] = self.d.ctrl[:] = start + self.offset
        mj.mj_forward(self.m, self.d)
        self.pull = {}
        self.bumps = set()
        self.log = []  # (time, key, "down" | "up")
        self.down = set()
        self.peak = np.zeros(6)

    def rebuild(self, layout):
        """Swap in a new layout. The arm and every object that is still there stay as they are."""
        old_m, old_d, old_loose = self.m, self.d, self.loose
        offset, setpoint, pull = self.offset, self.setpoint, self.pull
        travel = {k: old_d.qpos[a] for k, a in self.key_adr.items()}
        self.load(layout)
        self.offset, self.setpoint = offset, setpoint
        self.pull = {n: p for n, p in pull.items() if n in self.loose}
        m, d = self.m, self.d
        for k, a in self.key_adr.items():
            d.qpos[a] = travel.get(k, 0.0)
        d.time = old_d.time
        d.qpos[:6], d.qvel[:6], d.ctrl[:] = old_d.qpos[:6], old_d.qvel[:6], old_d.ctrl
        for name in self.loose.keys() & old_loose.keys():
            a, b = self.loose[name], old_loose[name]
            d.qpos[a : a + 7] = old_d.qpos[b : b + 7]
            a, b = m.joint(name).dofadr[0], old_m.joint(name).dofadr[0]
            d.qvel[a : a + 6] = old_d.qvel[b : b + 6]
        mj.mj_forward(m, d)

    def put(self, name, pos, quat=(1, 0, 0, 0)):
        """Teleport an object. pos in metres."""
        a, v = self.loose[name], self.m.joint(name).dofadr[0]
        self.d.qpos[a : a + 7] = [*pos, *quat]
        self.d.qvel[v : v + 6] = 0
        mj.mj_forward(self.m, self.d)

    def move_mac(self, xy, yaw):
        """Slide the laptop. It is a fixed body, so no rebuild is needed."""
        b = self.m.body("mac").id
        self.m.body_pos[b, :2] = xy
        self.m.body_quat[b] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        mj.mj_forward(self.m, self.d)

    def pos(self, name):
        return self.d.body(name).xpos * 1000

    @property
    def q(self):
        """Measured joint angles (rad), including any hidden motor error."""
        return self.d.qpos[:6].copy()

    @property
    def tcp(self):
        return self.d.site("tcp").xpos * 1000

    @property
    def poke(self):
        return self.d.site("poke").xpos * 1000

    @property
    def width(self):
        """Gap between the fingertips, mm."""
        return float(gap(self.d.qpos[5]))

    @property
    def load_fraction(self):
        """How hard each motor is working, 1 = its simulated limit."""
        return np.abs(self.d.actuator_force) / CAP

    def key_xyz(self, key):
        """Centre of an unpressed keycap in desk mm."""
        x, y, *_ = KEYS[key]
        b = self.d.body("mac")
        return (b.xpos + b.xmat.reshape(3, 3) @ [x, y, DECK_TOP]) * 1000

    def tick(self, q):
        """Advance 1/50 s toward joint angles q, no faster than the motors allow."""
        m, d = self.m, self.d
        q = np.clip(np.asarray(q, float), LOW, HIGH)
        step = SPEED * PERIOD
        self.setpoint = self.setpoint + np.clip(q - self.setpoint, -step, step)
        d.ctrl[:] = np.clip(self.motors() + self.offset + d.qfrc_bias[:6] / KP, LOW, HIGH)
        for _ in range(SUBSTEPS):
            self.apply_pull()
            mj.mj_step(m, d)
            self.scan()
        self.peak = np.maximum(self.peak, np.abs(d.actuator_force))

    def motors(self):
        """Where the motors aim this tick. env.WornWorld makes them lag and slip."""
        return self.setpoint

    def step_pose(self, pose, hook=None):
        """Advance one 0.1 s action step to an absolute tool pose. This is the learned action rate."""
        start, end = self.setpoint.copy(), joints(pose)
        for i in range(1, STEP_TICKS + 1):
            self.tick(start + (end - start) * i / STEP_TICKS)
            if hook:
                hook(self)

    def apply_pull(self):
        """A person's hand: a soft spring that still respects collisions."""
        d = self.d
        d.xfrc_applied[:] = 0
        for name, goal in self.pull.items():
            b, v = self.m.body(name).id, self.m.joint(name).dofadr[0]
            mass = self.m.body_subtreemass[b]
            stretch = np.clip(np.asarray(goal) / 1000 - d.xpos[b], -0.05, 0.05)
            d.xfrc_applied[b, :3] = mass * (400 * stretch - 34 * d.qvel[v : v + 3] + [0, 0, 9.81])
            up = d.xmat[b].reshape(3, 3)[:, 2]
            spin = d.xmat[b].reshape(3, 3) @ d.qvel[v + 3 : v + 6]
            inertia = self.m.body_inertia[b].max()
            d.xfrc_applied[b, 3:] = inertia * (300 * np.cross(up, [0, 0, up[2] or 1]) - 30 * spin)

    def scan(self):
        for k, a in self.key_adr.items():
            travel = self.d.qpos[a]
            if k not in self.down and travel > PRESSED:
                self.down.add(k)
                self.log.append((round(self.d.time, 3), k, "down"))
            elif k in self.down and travel < RELEASED:
                self.down.discard(k)
                self.log.append((round(self.d.time, 3), k, "up"))
        for c in self.d.contact:
            a, b = c.geom1, c.geom2
            if self.is_arm[a] == self.is_arm[b]:
                if self.is_arm[a]:
                    self.bumps.add("arm/arm")
                continue
            arm, other = (self.names[a], self.names[b]) if self.is_arm[a] else (
                self.names[b], self.names[a])
            if other == "table" or other.startswith(LAPTOP):
                self.bumps.add(f"{arm}/{other}")

    def touching(self, name):
        """Which fingertips touch an object."""
        body, pads = self.m.body(name).id, set()
        for c in self.d.contact:
            for g, h in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if self.m.geom_bodyid[g] == body and self.names[h] in ("left_pad", "right_pad"):
                    pads.add(self.names[h])
        return pads

    def image(self, camera, width=224, height=224):
        size = (height, width)
        if size not in self.renderers:
            self.renderers[size] = mj.Renderer(self.m, height, width)
        r = self.renderers[size]
        r.update_scene(self.d, camera)
        return r.render()

    def close(self):
        for r in self.renderers.values():
            r.close()
        self.renderers = {}


__all__ = [
    "CAP", "ECC", "GAP_MAX", "GAP_MIN", "GRIP", "HIGH", "LOW", "NAMES", "PERIOD", "POKE", "REST",
    "SPEED", "STEP_TICKS", "Layout", "World", "free_joints", "gap", "hits", "joints", "middle", "opening_angle", "point", "pose_of", "solve", "tilt_of",
]
