"""Scripted experts: type on the laptop and move small objects. Simulation only.

Each skill is a generator. It yields the next absolute tool pose [x, y, z mm, tilt, roll deg, gap mm]
every 0.1 s, never further from the current command than one learned action may go, and returns a
result dict. Every step is worked out again from the simulator's current state, so a skill recovers
when a recorder adds noise to its actions.

The skills are told where things are. With see=True (the default, for training data) they also see
where the claw really is and cancel hidden motor error while hovering. see=False trusts the joint
encoders alone, which is how check.py finds out what motor error costs.
"""

from __future__ import annotations

import copy

import mujoco as mj
import numpy as np
from deskarm.geometry import ROUND_RADIUS, frames

from .scene import KEYS, KINDS, Cup
from .world import (
    CAP,
    GAP_MAX,
    HIGH,
    LOW,
    POKE,
    SPEED,
    TIP,
    gap,
    joints,
    opening_angle,
    pose_of,
    solve,
)

LIMIT = np.array([25, 25, 25, 8, 8, 12.0])  # one action: mm, deg, mm of gap
RATE = SPEED * 0.1 * 0.95  # what the motors can turn in one action, rad
PAD = (TIP, POKE[1], 0.0)  # centre of the fixed fingertip's round cap, which presses keys
EASY, HARD = 0.8, 0.95  # share of a motor's torque a pose may need: preferred, and at a pinch
WIDE = GAP_MAX - 2.0
DIG = 14.0  # how far past the keycap to look for a keystroke if the arm's height is wrong, mm
HOVER = 18.0  # fingertip above the keycaps while aiming, mm
UP = 40.0  # straight in and out of a grasp, mm
DEEP = 13.0  # how far below a cup's rim to pinch, mm
SQUEEZE = 3.0  # close this much further than the object is wide, mm. Round markers squirt out: 2
KEY_OF = {" ": "space", "\n": "return", "\t": "tab"}
TILTS = (0, 10, -10, 20, -20, 30, -30, 40, -40, 50, 60)


def play(w, skill, hook=None, offset=None):
    """Run a skill through World.step_pose. An offset resets the scene with that joint error (rad)."""
    if offset is not None:
        w.reset(offset=offset)
    try:
        while True:
            w.step_pose(next(skill), hook)
    except StopIteration as done:
        return done.value


class Ghost:
    """A copy of the scene for asking "would this touch anything?" without moving the real one."""

    def __init__(self, w):
        self.of, self.m = w.m, copy.copy(w.m)
        self.m.geom_margin[:] = 0.012
        self.d = mj.MjData(self.m)
        self.loose = w.loose
        names = np.array(w.names)
        body = self.m.geom_bodyid
        self.body = body
        self.arm = np.asarray(w.is_arm)
        self.flat = np.array([n == "table" or n.startswith(("key:", "mac_")) and n != "mac_lid"
                              for n in names])
        self.keys = np.array([n.startswith("key:") for n in names])
        self.tip = np.isin(names, ["right_pad", "right_bar_8", "right_bar_9"])

    @classmethod
    def now(cls, w):
        """The world's one ghost, brought up to date. The model is 50 MB, so it is not copied twice."""
        g = getattr(w, "ghost", None)
        if g is None or g.of is not w.m:
            g = w.ghost = cls(w)
        g.m.body_pos[:], g.m.body_quat[:] = w.m.body_pos, w.m.body_quat
        g.d.qpos[:] = w.d.qpos
        return g

    def carry(self, name, rel, q):
        """Put an object where a hand at q would hold it."""
        place, quat = frames(q)["hand"] @ rel, np.zeros(4)
        mj.mju_mat2Quat(quat, place[:3, :3].ravel())
        a = self.loose[name]
        self.d.qpos[a : a + 7] = [*place[:3, 3] / 1000, *quat]

    def clear(self, q, held=None, room=6.0, low=2.0, near=None, press=False):
        """True if the arm at q (and an object held at a hand-relative 4x4) keeps its distance.

        room = mm from the screen and other objects, low = mm from the desk and keyboard.
        near = an object the open claw may stand close to. press lets the fingertip touch keys.
        """
        d, m = self.d, self.m
        d.qpos[:6] = q
        mover = self.arm
        if held is not None:
            self.carry(*held, q)
            mover = mover | (self.body == m.body(held[0]).id)
        mj.mj_kinematics(m, d)
        mj.mj_collision(m, d)
        if not d.ncon:
            return True
        g, dist = d.contact.geom, d.contact.dist * 1000
        a, b = mover[g[:, 0]], mover[g[:, 1]]
        if np.any(self.arm[g[:, 0]] & self.arm[g[:, 1]] & (dist < 0)):
            return False
        other = np.where(a, g[:, 1], g[:, 0])
        mine = np.where(a, g[:, 0], g[:, 1])
        need = np.where(self.flat[other], low, room)
        if near:
            need[self.body[other] == m.body(near).id] = 1.0
        if press:
            need[self.keys[other] & self.tip[mine]] = -10
        return not np.any((a != b) & (dist < need))

    def light(self, q, most=EASY):
        """True if holding still here takes no more than this share of any motor's rated torque.

        Stretched right out, the shoulder is so close to its limit that a weak motor drops the arm.
        """
        m, d, torque = self.m, self.d, np.zeros(self.m.nv)
        d.qpos[:6], d.qvel[:] = q, 0
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_comVel(m, d)
        mj.mj_rne(m, d, 0, torque)
        return bool(np.all(np.abs(torque[:6]) < most * CAP))

    def edge(self, a, b, **kw):
        n = int(np.ceil(np.abs(b - a)[:5].max() / 0.03)) + 1
        return all(self.clear(a + (b - a) * t, **kw) for t in np.linspace(0, 1, n))


def via(q, z, r, tilt):
    """The same claw raised to height z and pulled in or out to radius r."""
    x, y, _, _, roll, width = pose_of(q)
    k = r / np.hypot(x, y) if r else 1.0
    return joints([x * k, y * k, z, tilt, roll, width])


def route(g, a, b, lean=50, think=True, **kw):
    """Joint waypoints from a to b that touch nothing, or None.

    Tries tidy moves first: straight there, then up, across and down. think allows a slower search.
    """
    for room in (6.0, 2.0):
        kw["room"] = room
        if g.clear(a, **kw) and g.clear(b, **kw):
            break
    else:
        return None
    if g.edge(a, b, **kw):
        return [b]
    ways = []
    for z in (80, 120, 160, 200, 250, 300, 350):
        for r in (None, 180, 240, 300):
            for tilt in (0, 25, 50):
                if tilt <= lean:
                    try:
                        path = [a, via(a, z, r, tilt), via(b, z, r, tilt), b]
                    except ValueError:
                        continue
                    ways.append((sum(np.abs((q - p) / SPEED).max()
                                     for p, q in zip(path, path[1:])), path))
    for _, path in sorted(ways, key=lambda v: v[0]):
        if all(g.edge(p, q, **kw) for p, q in zip(path, path[1:])):
            return path[1:]
    return search(g, a, b, lean, **kw) if think else None


def search(g, a, b, lean, tries=500, **kw):
    """RRT-connect over the five arm joints, then shortcuts. Seeded, so replays match."""
    rng = np.random.default_rng(0)
    trees = [[a], [b]], [[0], [0]]

    def grow(i, goal):
        nodes, back = trees[0][i], trees[1][i]
        k = int(np.argmin(np.abs(np.array(nodes) - goal)[:, :5].max(1)))
        while True:
            step = goal - nodes[k]
            far = np.abs(step[:5]).max()
            new = goal if far < 0.15 else nodes[k] + step * 0.15 / far
            if not g.edge(nodes[k], new, **kw):
                return k, False
            nodes.append(new)
            back.append(k)
            k = len(nodes) - 1
            if far < 0.15:
                return k, True

    for n in range(tries):
        spot = rng.uniform([90, -1.4, 20, -min(lean, 40), -80], [440, 1.4, 380, lean, 80])
        r, az, z, tilt, roll = spot
        try:
            goal = joints([r * np.cos(az), r * np.sin(az), z, tilt, roll, 24])
        except ValueError:
            continue
        goal[5] = a[5]
        i = n % 2
        k, _ = grow(i, goal)
        j, met = grow(1 - i, trees[0][i][k])
        if not met:
            continue
        halves = []
        for t, k in ((i, k), (1 - i, j)):
            line = [k]
            while line[-1]:
                line.append(trees[1][t][line[-1]])
            halves.append([trees[0][t][s] for s in line])
        path = halves[0][::-1] + halves[1][1:]
        if i:
            path = path[::-1]
        for _ in range(80):
            if len(path) < 3:
                break
            s, e = sorted(rng.choice(len(path), 2, replace=False))
            if e - s > 1 and g.edge(path[s], path[e], **kw):
                path = path[: s + 1] + path[e:]
        return path[1:]
    return None


class Hand:
    """Turns "be there" into a stream of small poses, each measured from the current command."""

    def __init__(self, w, see=True):
        self.w, self.see = w, see
        self.err = np.zeros(6)  # real joint angles minus commanded ones, once seen
        self.look()

    @property
    def q(self):
        return self.w.setpoint + self.err

    def step(self, q):
        """The pose one action nearer to joint angles q."""
        now = self.w.setpoint
        move = np.clip(np.asarray(q) - self.err, LOW, HIGH) - now
        move = move / max(1.0, np.abs(move / RATE).max())
        start = pose_of(now)
        for _ in range(40):
            pose = pose_of(now + move)
            if np.all(np.abs(pose - start) <= LIMIT * 0.98):
                break
            move = move * 0.9
        return pose

    def track(self, a, b, unit, joint, here, rate=1.0, stop=None):
        """Follow the straight line a-b, coming back to it whenever something pushes the arm off."""
        span = (b - a) / unit
        size, speed = max(np.abs(span).max(), 1e-6), 0.3
        for _ in range(250):
            s = np.clip(((here() - a) / unit) @ span / max(span @ span, 1e-9), 0, 1)
            left = (1 - s) * size
            s = min(1.0, s + min(speed * rate, max(0.5 * left, 0.15 * rate)) / size)
            speed = min(1.0, speed + 0.25)
            try:
                q = joint(a + (b - a) * s)
            except ValueError:
                q = joint(b)
            yield self.step(q)
            if stop and stop():
                return True
            if np.abs((here() - b) / unit).max() < 0.1:
                return False
        return False

    def go(self, path, **kw):
        """Through joint waypoints."""
        for q in path:
            if (yield from self.track(self.q, q, RATE, lambda v: v, lambda: self.q, **kw)):
                return True
        return False

    def line(self, q, **kw):
        """Straight to q in tool space."""
        return (yield from self.track(pose_of(self.q), pose_of(q), LIMIT, joints,
                                      lambda: pose_of(self.q), **kw))

    def settle(self, q=None, most=8, look=True):
        """Hold still until the arm and claw stop, then see how far the motors are off."""
        for i in range(most):
            yield self.step(self.q if q is None else q)
            if i and np.abs(self.w.d.qvel[:6]).max() < 0.02:
                break
        if look:
            self.look()

    def wait(self, most, stop):
        for _ in range(most):
            yield self.step(self.q)
            if stop():
                return True
        return False

    def look(self):
        if self.see and np.abs(self.w.d.qvel[:5]).max() < 0.05:
            self.err = np.r_[(self.w.q - self.w.setpoint)[:5], 0.0]


class Watch:
    """Collects contacts during one skill without losing the ones the world already had."""

    def __init__(self, w):
        self.w, self.old = w, w.bumps
        w.bumps = set()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.w.bumps = self.w.bumps | self.old


# Typing ---------------------------------------------------------------------------------------


def key_poses(w, g, key, now, aim=(0, 0), most=EASY):
    """Ways to press a key as (cost, hover joints, touch joints), in no particular order."""
    xyz = w.key_xyz(key) + [*aim, ROUND_RADIUS]
    tilt0, roll0 = pose_of(now)[3:5]
    for tilt in TILTS:
        for roll in range(-75, 76, 15):
            try:
                pair = [solve(*(xyz + [0, 0, dz]), WIDE, roll, tilt, PAD)[0] for dz in (HOVER, 0)]
                solve(*(xyz - [0, 0, DIG]), WIDE, roll, tilt, PAD)
            except ValueError:
                continue
            if not g.light(pair[0], most):
                continue
            room = next((r for r in (11, 6, 3) if all(
                g.clear(q, room=r, press=True) for q in pair)), None)
            if room:
                cost = (abs(tilt) + 0.15 * abs(roll) + 4 * (11 - room)
                        + 0.3 * abs(tilt - tilt0) + 0.1 * abs(roll - roll0))
                yield (cost, *pair)


def press_key(w, key, see=True, aim=(0, 0)):
    """Hover over a key, go down until the laptop reports a keystroke, come back up.

    aim shifts the target in desk mm, for measuring how accurate a press has to be.
    """
    if key not in KEYS:
        raise ValueError(f"no key called {key!r}")
    hand, began = Hand(w, see), len(w.log)

    def struck():
        return [k for _, k, e in w.log[began:] if e == "down"]

    last = 1e3

    def stop():
        """A keystroke, or the arm is stuck above where it was sent. Late motors are still moving."""
        nonlocal last
        high, before = pose_of(w.q - w.offset)[2], last
        last = high
        return struck() or (high - pose_of(w.setpoint)[2] > 4.0 and abs(before - high) < 0.4)

    with Watch(w):
        g = Ghost.now(w)
        ways = [v for most in (EASY, HARD) for v in sorted(
            key_poses(w, g, key, hand.q, aim, most), key=lambda v: v[0])[:6]]
        for _, hover, touch in ways:
            path = route(g, hand.q, hover, press=True)
            if path:
                break
        else:
            return dict(ok=False, why="out of reach or blocked", key=key, got=[], bumps=[])
        yield from hand.go(path)
        low = pose_of(touch) - [0, 0, DIG, 0, 0, 0]
        for _ in range(2):
            yield from hand.settle(hover)
            if not (yield from hand.line(touch, rate=0.25, stop=stop)):
                if not (yield from hand.line(joints(low), rate=0.08, stop=stop)):
                    yield from hand.wait(5, stop)  # late motors are still on their way down
            yield from hand.line(hover, rate=0.5)
            if struck():
                break
        got = struck()
        tips = ("right_pad/key:", "right_bar_8/key:", "right_bar_9/key:")
        bumps = sorted(b for b in w.bumps if not b.startswith(tips))
        why = "" if got == [key] and not bumps else "touched something" if got == [key] else (
            "wrong key" if got else "no keystroke")
        return dict(ok=not why, why=why, key=key, got=got, bumps=bumps)


def keys_for(text):
    keys = [KEY_OF.get(c, c) for c in text]
    for k in keys:
        if k not in KEYS:
            raise ValueError(f"can't type {k!r} with one finger")
    return keys


def type_text(w, text, see=True):
    """Press one key after another."""
    done = []
    for key in keys_for(text):
        done.append((yield from press_key(w, key, see)))
    return dict(ok=all(r["ok"] for r in done), typed=[k for r in done for k in r["got"]], keys=done)


# Moving things --------------------------------------------------------------------------------


def middle(width):
    """The point halfway across an object of this width, held against the fixed finger."""
    return (TIP, POKE[1] + ROUND_RADIUS + width / 2, 0.0)


def bearing(q):
    """Compass angle (rad) along which the claw closes, and how level that direction is."""
    v = frames(q)["hand"][:3, 1]
    return np.arctan2(v[1], v[0]), abs(v[2])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def aimed(spot, width, tilt, angle, tool):
    """Joints that put a tool point at spot with the claw closing along a compass angle."""
    roll = 0.0
    for _ in range(8):
        q = solve(*spot, width, roll, tilt, tool)[0]
        miss = np.degrees(wrap(angle - bearing(q)[0]))
        if abs(miss) < 0.3:
            return q
        if abs(roll) == 83 and abs(roll - miss) > 83:
            if abs(miss) < 14:  # the wrist stops short of a half turn; the object swivels to fit
                return q
            raise ValueError("wrist can't turn that far")
        roll = float(np.clip(roll - miss, -83, 83))
    raise ValueError("wrist angle did not settle")


def where(w, name):
    """An object's pose as a 4x4 in mm."""
    b, t = w.d.body(name), np.eye(4)
    t[:3, :3], t[:3, 3] = b.xmat.reshape(3, 3), b.xpos * 1000
    return t


def sizes(o):
    """(kind, width across the claw, height of the grip, rest height, open gap) in mm."""
    shape = KINDS[o.kind]
    if isinstance(shape, Cup):
        return "cup", shape.wall * 1000, shape.height * o.scale * 1000 - DEEP, 0.0, 28.0
    kind, size, _, _, rest = shape
    size, rest = np.array(size) * o.scale * 1000, rest * o.scale * 1000
    grip = {"box": rest + 3, "cylinder": rest + 8, "sphere": rest, "capsule": rest}[kind]
    width = 2 * size[0]
    return kind, width, max(grip, 6.5), rest, min(width + 16, WIDE)


def grips(w, name, tilt):
    """(point to pinch, compass angle to close along) choices for an object as it stands now."""
    kind, _, high, _, _ = sizes(w.layout.obj(name))
    t = where(w, name)
    at, turn = t[:3, 3], t[:3, :3]
    if kind == "cup":
        o = w.layout.obj(name)
        c = KINDS[o.kind]
        lean = (c.top_r - c.bottom_r) / c.height
        r = 1000 * (c.top_r * o.scale - c.wall / 2) - DEEP * lean
        for a in np.radians(np.arange(0, 360, 15)):
            spot = np.array([at[0] + r * np.cos(a), at[1] + r * np.sin(a), high])
            yield spot, a
            yield spot, a + np.pi
        return
    spot = np.array([at[0], at[1], high])
    if kind == "box":
        flat = [turn[:, i] for i in range(3) if abs(turn[2, i]) < 0.2]
        angles = [np.arctan2(v[1], v[0]) for v in flat]
    elif kind == "capsule":
        angles = [np.arctan2(turn[1, 2], turn[0, 2]) + np.pi / 2]
    else:
        angles = np.radians(np.arange(0, 180, 15))
    for a in angles:
        yield spot, a
        yield spot, a + np.pi


def above(q, tool, up):
    """The same grasp pulled straight back along the tool, for the way in and out."""
    pose = pose_of(q)
    return joints(pose - np.r_[up * frames(q)["hand"][:3, 0], 0, 0, 0])


def let_go(q, width, wide):
    """Joints to open the claw, centre it on the object and back out, as far as the arm can reach."""
    q = np.clip(q, LOW + 1e-6, HIGH - 1e-6)
    pose = pose_of(q)
    pinch = (frames(q)["hand"] @ [*middle(width), 1])[:3]
    # The claw first: if the arm moved with it, a late claw would shove the object along.
    loose = joints([*pose[:5], min(width + 6, wide)])
    try:
        opened = solve(*pinch, wide, pose[4], pose[3], middle(wide))[0]
    except ValueError:
        opened = joints([*pose[:5], wide])
    for up in (UP, 25, 10):
        try:
            return loose, opened, above(opened, None, up)
        except ValueError:
            continue
    return loose, opened, opened


def plan_move(w, g, name, goal, now, avoid=(), most=EASY):
    """Pick a grasp, a way of setting down and the routes between, or say why not.

    avoid lists the (tilt, roll) of grasps that have already failed.
    """
    kind, width, _, _, wide = sizes(w.layout.obj(name))
    here, tool = where(w, name), middle(width)
    shut_gap = max(2.0, width - (2 if kind == "capsule" else SQUEEZE))
    lean = 25 if kind == "cup" else 50
    why = "object out of reach"
    hard = []  # grasps whose way there needs a search
    rank = ["object out of reach", "no room to grasp it", "goal out of reach",
            "no room to set it down", "no clear path"]

    def arrive(plan):
        g.d.qpos[:] = w.d.qpos
        plan["path"] = route(g, now, np.r_[plan["into"][:5], now[5]])
        return plan["path"]

    def note(reason):
        nonlocal why
        why = max(why, reason, key=rank.index)

    for tilt in TILTS:
        ways = []
        for spot, angle in grips(w, name, tilt):
            try:
                shut = aimed(spot, shut_gap, tilt, angle, tool)
                roll = np.degrees(shut[4])
                wideq = solve(*spot, wide, roll, tilt, middle(wide))[0]
                into, lift = above(wideq, tool, UP), above(shut, tool, UP)
            except ValueError:
                continue
            if bearing(shut)[1] > 0.17 and kind != "sphere":
                continue
            if not g.light(lift, most) or (tilt, round(roll)) in avoid:
                continue
            held = sag(here, spot) if kind == "cup" else here
            ways.append((abs(roll), shut, wideq, into, lift, roll, held))
        ways.sort(key=lambda v: v[0])
        tried = 0
        for _, shut, wideq, into, lift, roll, held in ways:
            rel = np.linalg.inv(frames(shut)["hand"]) @ held
            g.d.qpos[:] = w.d.qpos
            if not all(g.clear(wideq + (into - wideq) * t, near=name, low=1.5)
                       for t in (0, 0.25, 0.5, 1)):
                note("no room to grasp it")
                continue
            if not g.clear(lift, held=(name, rel)):
                note("no room to grasp it")
                continue
            note("goal out of reach")
            sets = put_downs(g, w.layout.obj(name), rel, goal, tilt, roll, shut_gap, wide, width,
                             frames(shut)["hand"][:3, :3], most=most)
            if sets is None:
                continue
            if sets and kind == "cup":  # it may swing less than expected
                straight = np.linalg.inv(frames(shut)["hand"]) @ here
                if not put_downs(g, w.layout.obj(name), straight, goal, tilt, roll, shut_gap, wide,
                                 width, frames(shut)["hand"][:3, :3], most=most):
                    sets = []
            if not sets:
                note("no room to set it down")
                continue
            note("no clear path")
            plan = dict(into=into, wide=wideq, shut=shut, lift=lift, tilt=tilt, roll=roll, rel=rel)
            for _, high in sets[:2]:
                hard.append((plan, high))
                if route(g, lift, high, lean, think=False, held=(name, rel)) and arrive(plan):
                    return plan
            tried += 1
            if tried == 2:
                break
    for plan, high in hard[:: max(1, len(hard) // 3)][:3]:
        if route(g, plan["lift"], high, lean, held=(name, plan["rel"])) and arrive(plan):
            return plan
    return why


def sag(here, spot, degrees=30):
    """A cup held at one point of its rim swings until its weight is nearly under the pinch."""
    out = np.array([*(spot - here[:3, 3])[:2], 0.0])
    axis = np.cross([0, 0, -1.0], out / np.linalg.norm(out))
    turn, t = np.zeros(9), np.eye(4)
    quat = np.zeros(4)
    mj.mju_axisAngle2Quat(quat, axis, np.radians(degrees))
    mj.mju_quat2Mat(turn, quat)
    turn = turn.reshape(3, 3)
    t[:3, :3], t[:3, 3] = turn @ here[:3, :3], spot + turn @ (here[:3, 3] - spot)
    return t


def foot(o, rel, turn):
    """The point of a held object to aim at the goal, seen from the hand, and its height there.

    A cup hangs askew from a pinched rim. Set the low edge of its base down and it rocks upright.
    """
    shape = KINDS[o.kind]
    rest = sizes(o)[3]
    if isinstance(shape, Cup):
        base, r = np.zeros(3), shape.bottom_r * o.scale * 1000
    elif shape[0] == "cylinder":
        base, r = np.array([0, 0, -rest]), shape[1][0] * o.scale * 1000
    else:
        return rel[:3, 3], rest + 0.4
    up = (turn @ rel[:3, :3])[:, 2]
    lean = np.array([up[0], up[1], 0.0])
    sine = np.linalg.norm(lean)
    back = r * (up[2] - 1) * lean / max(sine, 1e-6)  # rocking upright carries it this far
    return (rel @ [*base, 1])[:3] + turn.T @ back, r * sine + 0.4


def put_downs(g, o, rel, goal, tilt, roll, shut_gap, wide, width, turn, room=6.0, most=EASY):
    """Poses (set down, above it) that stand the object on the goal. None if out of reach.

    rel is the object as the hand holds it, turn the hand's rotation when that was measured.
    """
    name = o.name
    point, height = foot(o, rel, turn)
    if tilt == 0:  # an upright tool can turn freely and the object stays level
        rolls = sorted({roll, *range(-75, 76, 15)}, key=lambda r: abs(r - roll))
    else:
        rolls = [roll]
    found, reached = [], False
    for r in rolls:
        try:
            down = solve(goal[0], goal[1], height, shut_gap, r, tilt, tuple(point))[0]
            high = above(down, None, UP)
            pinch = (frames(down)["hand"] @ [*middle(width), 1])[:3]
            opened = solve(*pinch, wide, r, tilt, middle(wide))[0]
            above(opened, None, UP)
        except ValueError:
            continue
        if not (g.light(down, most) and g.light(high, most)):
            continue
        reached = True
        if not all(g.clear(q, held=(name, rel), room=room) for q in (high, (down + high) / 2)):
            continue
        g.carry(name, rel, down)
        if g.clear(opened, near=name, low=1.0, room=room):
            found.append((down, high))
    return found if reached else None


def move(w, name, goal, see=True):
    """Pick an object up and set it down on goal (x, y in desk mm). One retry if it slips."""
    goal = np.asarray(goal, float)[:2]
    kind, width, _, rest, wide = sizes(w.layout.obj(name))
    hand, grip, avoid = Hand(w, see), False, []
    lifted, scraped, why = False, set(), ""
    b = w.m.body(name).id

    def lost():
        """True once neither finger touches it. Also notes the object hitting the laptop."""
        for c in w.d.contact:
            pair = {w.m.geom_bodyid[c.geom1], w.m.geom_bodyid[c.geom2]}
            if b in pair:
                scraped.update(n for n in (w.names[c.geom1], w.names[c.geom2])
                               if n.startswith(("mac_", "key:")))
        return not w.touching(name)

    with Watch(w):
        tries = 0
        for tries in (1, 2):
            g = Ghost.now(w)
            if kind in ("cup", "cylinder") and where(w, name)[2, 2] < 0.9:
                why = "it fell over"
                break
            for most in (EASY, HARD):
                plan = plan_move(w, g, name, goal, hand.q, avoid, most)
                if not isinstance(plan, str):
                    break
            if isinstance(plan, str):
                why = why or plan
                break
            why = "slipped"
            yield from hand.go(plan["path"])
            yield from hand.go([plan["into"]])
            yield from hand.settle(plan["into"])
            yield from hand.line(plan["wide"], rate=0.5)
            yield from hand.settle(plan["wide"], 3)
            yield from hand.line(plan["shut"], rate=0.4)
            yield from hand.settle(plan["shut"], 4, look=False)
            yield from hand.line(plan["lift"], rate=0.5)
            yield from hand.settle(plan["lift"], 4, look=False)
            up = where(w, name)[2, 3] - rest > UP / 2
            if up and len(w.touching(name)) == 2:
                lifted = True
                held = frames(hand.q)["hand"]
                rel = np.linalg.inv(held) @ where(w, name)
                g = Ghost.now(w)
                shut_gap = max(2.0, width - (2 if kind == "capsule" else SQUEEZE))
                for room in (6.0, 2.0):  # it never hangs quite as planned, so allow a closer pass
                    sets = put_downs(g, w.layout.obj(name), rel, goal, plan["tilt"], plan["roll"],
                                     shut_gap, wide, width, held[:3, :3], room, most) or []
                    if sets:
                        break
                lean = 25 if kind == "cup" else 50
                for down, high in sets[:4]:
                    path = route(g, hand.q, high, lean, held=(name, rel))
                    if path:
                        break
                else:
                    # Put it back where it came from instead of dropping it.
                    why, path, down = "no clear path once lifted", [], plan["shut"]
                    avoid.append((plan["tilt"], round(plan["roll"])))
                fell = yield from hand.go(path, stop=lost)
                if not fell:
                    yield from hand.settle(path[-1] if path else plan["lift"], 5, look=False)
                    fell = yield from hand.line(down, rate=0.35, stop=lost)
                if not fell:
                    yield from hand.settle(down, 4, look=False)
                    grip = why == "slipped"
            loose, opened, out = let_go(hand.q, width, wide)
            yield from hand.line(loose, rate=0.4)
            yield from hand.settle(loose, 3, look=False)
            yield from hand.line(opened, rate=0.4)
            yield from hand.settle(opened, 3, look=False)
            yield from hand.line(out, rate=0.6)
            yield from hand.settle(None, 6, look=False)
            if grip:
                break
        end = where(w, name)
        off = float(np.hypot(*(end[:2, 3] - goal)))
        if kind in ("cup", "cylinder"):
            upright = end[2, 2] > 0.98
        else:
            upright = kind != "box" or np.abs(end[2, :3]).max() > 0.98
        upright = bool(upright and abs(end[2, 3] - rest) < 3)
        freed = not w.touching(name)
        bumps = sorted(w.bumps) + sorted(f"{name}/{n}" for n in scraped)
        ok = bool(lifted and grip and upright and freed and off < 15 and not bumps)
        if ok:
            why = ""
        elif grip:
            why = ("touched something" if bumps else "not upright" if not upright
                   else "still in the claw" if not freed else "off target")
        return dict(ok=ok, why=why, lifted=lifted, upright=upright, released=freed,
                    error_mm=round(off, 1), bumps=bumps, tries=tries)


__all__ = ["LIMIT", "Ghost", "gap", "keys_for", "move", "opening_angle", "play", "press_key",
           "type_text"]
