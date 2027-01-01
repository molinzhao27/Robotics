"""Run the desk and hand projects in real time for a browser and coding agents. docs/CONTRACT.md is the interface.

    uv run python -m deskworld.live [--port 8777] [--project talon] [--open]

One thread owns the active world: it steps the physics and renders the cameras. Everything else
hands it work through `Sim.ask`.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import io
import itertools
import json
import socket
import struct
import threading
import time
import webbrowser
from collections import deque
from concurrent.futures import Future
from dataclasses import replace
from pathlib import Path
from queue import SimpleQueue

import mujoco as mj
import numpy as np
import uvicorn
from PIL import Image
from scipy.spatial import ConvexHull, QhullError
from starlette.applications import Starlette
from starlette.responses import JSONResponse, RedirectResponse, Response
from starlette.routing import Mount, Route, WebSocketRoute
from starlette.staticfiles import StaticFiles

from .meshpack import pack_bundle, pack_raw
from .projects import PROJECT_MAP, create_hand_world, list_projects
from .scene import (
    DESK_X,
    DESK_Y,
    KINDS,
    MAC_D,
    MAC_W,
    Cup,
    Layout,
    Obj,
    clears_base,
    on_laptop,
)
from .world import (
    HIGH,
    LOW,
    MAX_TILT,
    NAMES,
    PERIOD,
    REST,
    SPEED,
    World,
    free_joints,
    gap,
    hits,
    middle,
    opening_angle,
    point,
    solve,
    tilt_of,
)

try:
    from .world import fast_frames
except ImportError:
    from deskarm.geometry import frames as fast_frames

WEB = Path(__file__).resolve().parents[1] / "web"
FLOOR = 0.5  # mm a person's drag keeps between the arm and the desk
EDGE = np.array([*DESK_X, *DESK_Y]) * 1000 + [-1, 1, -1, 1]
PACE = 9.0  # mm per tick, the fastest a drag moves the claw
PICTURE = 1600, 1200  # every look is rendered at this size, then shrunk
IDLE = 60.0  # s after the last look before giving back the renderer's half gigabyte
MOST = 24  # loose objects; more than this and a tick gets slow
TEXT = {"space": " ", "return": "\n", "tab": "\t"}
CORNERS = np.array(list(itertools.product((-1, 1), repeat=3)))
WAYS = np.array([d for d in itertools.product((-1, 0, 1), repeat=3) if any(d)])
WAYS = WAYS / np.linalg.norm(WAYS, axis=1)[:, None]
TALON_LABELS = {"yaw": "Turn", "pitch": "Wrist"}
TALON_BODIES = ("turret", "upper", "fore", "wrist", "hand", "hook")
TALON_CAMERAS = [
    {"name": "home", "label": "Home", "pos": [0.96, -1.13, 0.92], "target": [0.21, -0.02, 0.15]},
    {"name": "front", "label": "Front", "pos": [0.32, -0.62, 0.52], "target": [0.30, 0.0, 0.03]},
    {"name": "side", "label": "Side", "pos": [0.86, -0.40, 0.58], "target": [0.28, 0.0, 0.04]},
]


class Busy(Exception):
    """Someone else has the arm. HTTP 409."""


def units(q):
    """Joint angles as people read them: five in degrees, then the gap in mm."""
    return [round(float(v), 2) for v in (*np.degrees(q[:5]), gap(q[5]))]


def in_step(a, b):
    """As far from a toward b as one tick allows with every joint arriving together."""
    return a + (b - a) / max(1, (np.abs(b - a) / (SPEED * PERIOD)).max())


def numbers(values, n):
    out = np.array(values, float)
    if out.shape != (n,) or not np.isfinite(out).all():
        raise ValueError(f"expected {n} numbers")
    return out


def footprint_of(kind):
    """Radius and height (m) of the space an object needs."""
    shape = KINDS[kind]
    if isinstance(shape, Cup):
        return shape.top_r + 0.03 * shape.handle, shape.height
    form, size, _, _, rest = shape
    if form == "box":
        return np.hypot(*size[:2]), 2 * rest
    return sum(size) if form == "capsule" else size[0], 2 * rest


def describe_geom(m, g, names):
    """JSON description of a single MuJoCo geom, in metres."""
    name, mat = names[g], m.geom_matid[g]
    form = mj.mjtGeom(m.geom_type[g]).name[7:].lower()
    out = dict(
        type=form,
        size=m.geom_size[g].tolist(),
        pos=m.geom_pos[g].tolist(),
        quat=m.geom_quat[g].tolist(),
        rgba=(m.geom_rgba[g] if mat < 0 else m.mat_rgba[mat]).round(4).tolist(),
    )
    if form == "mesh":
        out["mesh"] = int(m.geom_dataid[g])
    if name.startswith("key:"):
        out |= dict(key=name[4:], rgba=[0.094, 0.094, 0.102, 1])  # the legend's own background
    return out


class Sim(threading.Thread):
    def __init__(self, ops=None, project: str = "talon"):
        super().__init__(daemon=True)
        if project not in PROJECT_MAP:
            raise ValueError(f"unknown project {project!r}, only {', '.join(PROJECT_MAP)}")
        self.ops = ops
        self.project = project
        self.world = None
        self.hand = None
        self.meshes = []
        self.mesh_bundle = b""
        self._packed_mesh_ids = None
        self.n_json_clients = 0
        self.n_bin_clients = 0
        self.inbox = SimpleQueue()
        self.looks = deque()
        self.ready = threading.Event()
        self.quit = False
        self.changed = self.ended = lambda: None
        self.out = None  # (scene text, state text | None, state bytes | None), replaced whole
        self.memory = {}
        self.looked = 0.0
        self.version = int(time.time())  # new for every server, so browsers never reuse old meshes

    @property
    def active(self):
        return self.world if self.world is not None else self.hand

    # --- called from other threads

    def ask(self, work, look=False):
        """Run work() on the sim thread. Returns a Future. Looks wait until physics is on time."""
        future = Future()
        self.inbox.put((work, future, look))
        return future

    def begin(self, name, args):
        future = Future()
        self.ask(lambda: self.start_op(name, args, future))
        return future

    # --- the loop

    def _load_project(self, project_id: str):
        if project_id == "talon":
            self.world, self.hand = World(), None
            self.shape()
        else:
            self.world, self.hand = None, create_hand_world(project_id)
            self.parts = {}
        self.project = project_id
        self.meshes = pack_raw(self.active.m)
        self._packed_mesh_ids = None
        self.clean()
        self.publish()

    def select(self, project_id: str) -> str:
        """Switch to another project on the sim thread."""
        if project_id not in PROJECT_MAP:
            raise ValueError(f"unknown project {project_id!r}, only {', '.join(PROJECT_MAP)}")
        if project_id == self.project:
            return self.project
        if project_id == "talon":
            new_world, new_hand = World(), None
        else:
            new_world, new_hand = None, create_hand_world(project_id)
        if getattr(self, "op", None):
            self.end_op(error=Busy("switched project"))
        if self.active is not None:
            self.active.close()
        self.project = project_id
        self.world, self.hand = new_world, new_hand
        if self.world is not None:
            self.shape()
        else:
            self.parts = {}
        self.meshes = pack_raw(self.active.m)
        self._packed_mesh_ids = None
        self.clean()
        self.publish()
        return self.project

    def run(self):
        try:
            self._load_project(self.project)
            self.ready.set()
            due = time.perf_counter()
            for n in itertools.count(1):
                if self.quit:
                    break
                while not self.inbox.empty():
                    work, future, look = self.inbox.get()
                    self.looks.append((work, future)) if look else self.answer(work, future)
                self.step()
                if n * 3 // 5 != (n - 1) * 3 // 5:  # 30 of every 50 ticks
                    self.publish()
                due += PERIOD
                if self.looks and time.perf_counter() < due:
                    self.answer(*self.looks.popleft())
                    self.looked = time.perf_counter()
                elif self.active and self.active.renderers and time.perf_counter() > self.looked + IDLE:
                    self.active.close()
                late = time.perf_counter() - due
                if late < 0:
                    time.sleep(-late)
                elif late > 0.25:  # after a long stall carry on from here, don't race to catch up
                    due += late
        finally:
            self.ready.set()
            if getattr(self, "op", None):
                self.end_op(error=Busy("the simulator is stopping"))
            if self.active is not None:
                self.active.close()
            self.ended()

    def answer(self, work, future):
        if not future.set_running_or_notify_cancel():
            return
        try:
            future.set_result(work())
        except Exception as e:
            future.set_exception(e)

    def clean(self):
        """Nobody is touching anything and nothing has been typed."""
        self.op = None
        self.hands = {}  # "arm" or an object's name -> the browser holding it
        self.jog = {}  # joint index -> angle it is gliding to
        self.jogged = False  # a person asked for that, rather than `hold`
        self.goal = self.mac = None
        self.reach = True
        self.typed, self.seen = "", 0
        self.describe()

    def step(self):
        if self.world is None:
            self.hand.tick()
            return
        w = self.world
        if self.mac:
            self.move_mac(*self.mac)
            self.mac = None
        q = w.setpoint
        if self.op:
            q = self.step_op()
        elif self.goal is not None:
            q = self.follow()
        elif self.jog:
            q = self.step_jog()
        w.tick(q)
        for _, key, event in w.log[self.seen :]:
            if event == "down":
                self.typed = self.typed[:-1] if key == "delete" else (
                    self.typed + TEXT.get(key, key if len(key) == 1 else ""))[-400:]
        self.seen = len(w.log)
        fallen = {n for n, a in w.loose.items() if w.d.qpos[a + 2] < -0.05 and n not in w.pull}
        if fallen:
            self.keep(lambda o: o.name not in fallen)

    # --- agent ops

    def start_op(self, name, args, future):
        future.set_running_or_notify_cancel()
        if self.world is None:
            return future.set_exception(ValueError(f"ops are only available for 'talon', not {self.project!r}"))
        if self.op:
            return future.set_exception(Busy(f"already running {self.op['label']}"))
        if "arm" in self.hands or (self.jog and self.jogged):
            return future.set_exception(Busy("a person is moving the arm"))
        words = [f"{v:g}" if isinstance(v, float) else str(v) for v in args.values() if v is not None]
        try:
            steps = self.ops[name](self.world, self.memory, **args)
        except (TypeError, ValueError) as e:  # wrong or missing arguments
            return future.set_exception(ValueError(str(e)))
        self.jog = {}
        self.op = dict(label=f"{name} {', '.join(words)}".strip(), steps=steps, future=future)

    def step_op(self):
        try:
            return numbers(next(self.op["steps"]), 6)
        except StopIteration as e:
            self.end_op(e.value)
        except Exception as e:
            self.end_op(error=e)
        return self.world.setpoint

    def end_op(self, result=None, error=None):
        op, self.op = self.op, None
        op["steps"].close()
        if error:
            op["future"].set_exception(error)
        else:
            op["future"].set_result(result)

    def stop(self, why="stopped", only=None):
        """Cancel the op (or only the op with this future) and hold the arm where it is."""
        if self.op and only in (None, self.op["future"]):
            self.end_op(error=Busy(why))
            self.hold()
        elif only is None:
            self.hold()

    def hold(self):
        """Stay here. If something held the arm back, stop pushing on it but keep the grip."""
        self.goal, self.jog, self.jogged, self.reach = None, {}, False, True
        self.hands.pop("arm", None)
        if self.world is None:
            return
        q = self.world.q
        if np.abs(q - self.world.setpoint)[:5].max() > 0.15:
            self.jog = dict(enumerate(q[:5]))

    # --- a person's hands

    def hear(self, who, text):
        try:
            self.message(who, json.loads(text))
        except (KeyError, TypeError, ValueError) as e:
            print(f"ignored a bad message: {text[:200]} ({e!r})")

    def message(self, who, msg):
        kind = msg["t"]
        if kind == "select":
            self.select(msg["project"])
            return
        if kind == "reset":
            self.reset()
            return
        if kind == "pose":
            if self.hand is not None:
                self.hand.set_pose(msg["name"])
            return
        if kind == "option":
            if self.hand is not None and self.hand.set_option(msg["key"], bool(msg["value"])):
                self.describe()
                self.publish()
            return
        if kind == "joint":
            i, v = int(msg["i"]), float(numbers([msg["v"]], 1)[0])
            if self.world is not None:
                if not 0 <= i < 6:
                    raise ValueError("joints are numbered 0 to 5")
                v = opening_angle(np.clip(v, gap(LOW[5]), gap(HIGH[5]))) if i == 5 else np.radians(v)
                if self.op or self.goal is not None:
                    self.stop("a person took the arm")
                self.jog[i], self.jogged = float(np.clip(v, LOW[i], HIGH[i])), True
            else:
                if not 0 <= i < len(self.hand.joints):
                    raise ValueError(f"joints are numbered 0 to {len(self.hand.joints) - 1}")
                self.hand.set_joint(i, v)
            return
        if self.world is None:
            return
        w = self.world
        if kind == "arm":
            goal = numbers(msg["xyz"], 3)
            if self.op or self.goal is None:
                self.stop("a person took the arm")
                self.jog, self.pace, self.tool = {}, 0.0, middle(w.q[5])
                self.lean = tilt_of(w.setpoint)
            self.hands["arm"] = who
            self.goal, self.target = goal, None
        elif kind == "arm_end":
            if self.hands.get("arm") == who:
                self.hold()
        elif kind == "pull" and msg["name"] in w.loose:
            w.pull[msg["name"]] = numbers(msg["xyz"], 3)
            self.hands[msg["name"]] = who
        elif kind == "drop":
            w.pull.pop(msg["name"], None)
            self.hands.pop(msg["name"], None)
        elif kind == "mac":
            self.mac = numbers(msg["xy"], 2) / 1000, float(np.radians(numbers([msg["yaw"]], 1)[0]))
        elif kind == "add":
            self.add(msg["kind"], numbers(msg["xy"], 2) / 1000)
        elif kind == "remove" and msg["name"] in w.loose:
            self.keep(lambda o: o.name != msg["name"])

    def leave(self, who):
        """A browser went away in the middle of something."""
        for name in [n for n, owner in self.hands.items() if owner == who]:
            self.message(who, {"t": "arm_end"} if name == "arm" else {"t": "drop", "name": name})

    def step_jog(self):
        """Turn joints toward where a person set them, until the arm meets itself or the desk."""
        s = self.world.setpoint
        step = SPEED * PERIOD
        q = s.copy()
        for i, v in self.jog.items():
            q[i] += np.clip(v - s[i], -step[i], step[i])
        if (np.abs(q - s).max() < 1e-6 or self.lowest(q) < min(FLOOR, self.lowest(s))
                or (hits(q) and not hits(s))):
            self.jog = {}
            return s
        return q

    # --- dragging the claw

    def shape(self):
        """Outline of each moving arm part in its own frame, mm, to know what is lowest."""
        m, d = self.world.m, self.world.d
        parts, self.parts = fast_frames(self.world.q), {}
        for name in ("upper", "fore", "wrist", "hand", "hook"):
            points = []
            for g in np.flatnonzero((m.geom_bodyid == m.body(name).id) & self.world.is_arm):
                if m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
                    k = m.geom_dataid[g]
                    p = m.mesh_vert[m.mesh_vertadr[k] : m.mesh_vertadr[k] + m.mesh_vertnum[k]]
                else:
                    p = m.geom_aabb[g, :3] + m.geom_aabb[g, 3:] * CORNERS
                points.append(p @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
            points = np.vstack(points) * 1000
            if len(points) >= 4:
                try:
                    points = points[ConvexHull(points).vertices]
                except QhullError:
                    pass
            self.parts[name] = np.c_[points, np.ones(len(points))] @ np.linalg.inv(parts[name]).T

    def lowest(self, q):
        """Height (mm) of the lowest point over the desk. Beside the desk there is no floor."""
        f, low = fast_frames(q), np.inf
        for name, p in self.parts.items():
            x, y, z = f[name][:3] @ p.T
            over = (x > EDGE[0]) & (x < EDGE[1]) & (y > EDGE[2]) & (y < EDGE[3])
            low = min(low, z[over].min(initial=np.inf))
        return low

    def able(self, xyz, tilt):
        """Joint angles for a claw pose, or None if out of reach or closer to the desk than allowed."""
        s = self.world.setpoint
        if abs(tilt) > max(MAX_TILT, abs(tilt_of(s)) + 1e-6):
            return None
        try:
            q = solve(*xyz, roll=np.degrees(s[4]), tilt=tilt, tool=self.tool)[0]
        except ValueError:
            return None
        q[5] = s[5]
        return q if self.lowest(q) >= self.floor and not hits(q) else None

    def choose(self, xyz):
        """The pose for a goal that leans least from how the drag began: (xyz, tilt) or None."""
        s = self.world.setpoint
        for lean in sorted(np.arange(-120, 121, 2), key=abs):
            t = self.lean + lean
            if abs(t) > max(MAX_TILT, abs(self.lean)):
                continue
            try:
                q = solve(*xyz, roll=np.degrees(s[4]), tilt=t, tool=self.tool)[0]
            except ValueError:
                continue
            q[5] = s[5]
            up = xyz + [0, 0, max(0, FLOOR + 0.05 - self.lowest(q))]
            if self.able(up, t) is not None:
                return up, t
        return None

    def follow(self):
        """One tick toward the point a person is dragging the claw to, or as near as it can get.

        Moves around the arm's axis, not straight across it. When that is blocked by the edge of
        reach, it tries small steps in every direction and takes the one that ends up closest.
        """
        s = self.world.setpoint
        here, tilt = point(s, self.tool), tilt_of(s)
        self.floor = min(FLOOR, self.lowest(s)) - 1e-3
        if here[:2] @ [np.cos(s[0]), np.sin(s[0])] < 5:  # folded back over its own axis
            q = solve(*REST)[0]
            q[4:] = s[4:]
            return in_step(s, q)
        if self.target is None:
            goal = np.maximum(self.goal, [-np.inf, -np.inf, 0])
            found = self.choose(goal)
            self.reach = found is not None and bool(self.goal[2] >= -1)
            if not found:  # the arm turns only so far: aim for the nearest point in that direction
                turn, r = np.arctan2(goal[1], goal[0]), np.hypot(*goal[:2])
                side = np.clip(turn, LOW[0], HIGH[0])
                r = max(0, r * np.cos(turn - side))
                goal = np.array([r * np.cos(side), r * np.sin(side), goal[2]])
                found = self.choose(goal)
            self.sure = found is not None
            self.target = found or (goal, tilt)
            self.stride = 6.0
        goal, lean = self.target
        left = np.linalg.norm(goal - here)
        if self.stride < 0.2 or (left < 0.02 and abs(lean - tilt) < 0.05):
            return s
        r0, r1 = np.hypot(*here[:2]), np.hypot(*goal[:2])
        a0, a1 = np.arctan2(here[1], here[0]), np.arctan2(goal[1], goal[0])
        way = np.array([r1 - r0, a1 - a0, goal[2] - here[2]])
        length = np.linalg.norm(way * [1, max(r0, r1), 1])
        self.pace = min(self.pace + 1, PACE)

        def along(k, t):
            r, a, z = np.array([r0, a0, here[2]]) + k * way
            p = np.array([r * np.cos(a), r * np.sin(a), z])
            return self.able(p, t) if self.sure or np.linalg.norm(goal - p) < left else None

        for part in (1, 0.3):
            k = min(1, part * min(self.pace, 0.25 * length + 0.2) / max(length, 1e-9))
            turn = np.clip((lean - tilt) * k, -2, 2)
            for t in (tilt + turn, tilt, tilt + 2, tilt - 2):
                q = along(k, t)
                if q is not None:
                    return in_step(s, q)
        out = here / [r0, r0, 1] * [1, 1, 0]
        axes = np.array([out, [-out[1], out[0], 0], [0, 0, 1]])
        spots = here + self.stride * WAYS @ axes
        leans = (0, np.clip(lean - tilt, -1.5, 1.5)) if self.sure else (0, 1.5, -1.5)
        tries = [(np.linalg.norm(goal - p) + 0.001 * abs(t), t, i)
                 for i, p in enumerate(spots) for t in leans]
        if self.sure:
            tries += [(left - 0.02, leans[1], None)] if abs(lean - tilt) > 0.05 else []
        for far, t, i in sorted(tries, key=lambda x: x[0]):
            if far > left - 0.01:
                break
            q = self.able(here if i is None else spots[i], tilt + t)
            if q is not None:
                self.stride = min(6, self.stride * 2)
                return in_step(s, q)
        self.stride /= 2
        return s

    # --- things on the desk

    def move_mac(self, xy, yaw):
        """Slide the laptop as far as nothing is in its way."""
        w, old = self.world, self.world.layout
        allowed = max(self.squash(), 0.5)
        c, s = np.cos(yaw), np.sin(yaw)
        reach = np.abs([[c, -s], [s, c]]) @ [MAC_W / 2, MAC_D / 2]
        for spot in (xy, (xy[0], old.mac_xy[1]), (old.mac_xy[0], xy[1])):
            new = replace(old, mac_xy=tuple(map(float, spot)), mac_yaw=yaw)
            low, high = spot - reach, spot + reach
            if (low < [DESK_X[0], DESK_Y[0]]).any() or (high > [DESK_X[1], DESK_Y[1]]).any():
                continue
            if clears_base(new):
                w.move_mac(spot, yaw)
                if self.squash() <= allowed:
                    w.layout = new
                    return
        w.move_mac(old.mac_xy, old.mac_yaw)

    def squash(self):
        """How deep the laptop is inside the arm or a loose object, mm."""
        w, deep = self.world, 0.0
        for c in w.d.contact:
            mac = [w.names[g].startswith(("mac_", "key:")) for g in (c.geom1, c.geom2)]
            if any(mac) and not all(mac):
                deep = max(deep, -c.dist * 1000)
        return deep

    def add(self, kind, xy):
        w = self.world
        if kind not in KINDS:
            raise ValueError(f"no such thing as {kind!r}")
        spot = self.free_spot(kind, xy) if len(w.loose) < MOST else None
        if spot is None:
            return
        taken = {o.name for o in w.layout.objects}
        names = itertools.chain([kind], (f"{kind}{i}" for i in itertools.count(2)))
        name = next(n for n in names if n not in taken)
        self.rebuild(replace(w.layout, objects=(*w.layout.objects, Obj(name, kind, spot))))

    def free_spot(self, kind, xy):
        """Nearest place on the desk (m) with room for a new object, or None."""
        w = self.world
        radius, height = footprint_of(kind)
        radius += 0.003
        solid = (w.m.geom_contype > 0) & ~np.array(
            [n == "table" or n.startswith(("mac_", "key:")) for n in w.names])
        turn = w.d.geom_xmat[solid].reshape(-1, 3, 3)
        box = w.m.geom_aabb[solid]
        centre = w.d.geom_xpos[solid] + np.einsum("nij,nj->ni", turn, box[:, :3])
        half = np.einsum("nij,nj->ni", np.abs(turn), box[:, 3:])
        near = (centre - half)[:, 2] < height + 0.005
        low, high = (centre - half)[near, :2], (centre + half)[near, :2]
        x0, x1, y0, y1 = DESK_X[0] + radius, DESK_X[1] - radius, DESK_Y[0] + radius, DESK_Y[1] - radius
        grid = np.stack(np.meshgrid(np.arange(x0, x1, 0.01), np.arange(y0, y1, 0.01)), -1)
        spots = np.vstack([np.clip(xy, [x0, y0], [x1, y1]), grid.reshape(-1, 2)])
        for p in spots[np.argsort(np.linalg.norm(spots - xy, axis=1), kind="stable")]:
            away = np.linalg.norm(np.maximum(0, np.maximum(low - p, p - high)), axis=1)
            if (away > radius).all() and not on_laptop(w.layout, p, radius):
                return tuple(map(float, p))
        return None

    def keep(self, wanted):
        layout = self.world.layout
        self.rebuild(replace(layout, objects=tuple(filter(wanted, layout.objects))))

    def rebuild(self, layout):
        self.world.rebuild(layout)
        self.describe()

    def reset(self):
        if self.world is not None:
            self.stop("the desk was reset")
            self.world.load(Layout())
            self.world.reset()
            self.clean()
        else:
            self.hand.reset()
            self.publish()

    # --- what clients see

    def describe(self):
        """The scene message: every visible body and geom, in metres."""
        self.version += 1
        bodies, self.shown = [], []
        if self.world is not None:
            w, m = self.world, self.world.m
            for b in range(m.nbody):
                name = m.body(b).name
                geoms = [
                    describe_geom(m, g, w.names)
                    for g in np.flatnonzero(m.geom_bodyid == b)
                    if m.geom_group[g] <= 2
                ]
                if not geoms:
                    continue
                kind = (
                    "desk" if b == 0 else
                    "object" if name in w.loose else
                    "mac" if name in ("mac", "lid") or name.startswith("key:") else
                    "arm"
                )
                bodies.append(dict(name=name if b else "desk", kind=kind, geoms=geoms))
                self.shown.append(b)
            g = m.geom("screen").id
            screen = dict(
                body="lid",
                pos=m.geom_pos[g].tolist(),
                quat=m.geom_quat[g].tolist(),
                size=m.geom_size[g].tolist(),
            )
            limits = np.array([units(LOW), units(HIGH)]).T.tolist()
            joints = [
                dict(
                    name=n,
                    label=TALON_LABELS.get(n, n.capitalize()),
                    group="arm",
                    body=TALON_BODIES[i],
                    min=a,
                    max=b,
                    unit="deg" if i < 5 else "mm",
                )
                for i, (n, (a, b)) in enumerate(zip(NAMES, limits))
            ]
            payload = dict(
                t="scene",
                v=self.version,
                project=self.project,
                projects=list_projects(),
                capabilities=dict(desk=True, ik=True, objects=True, mac=True),
                bodies=bodies,
                joints=joints,
                poses=[],
                cameras=TALON_CAMERAS,
                options=[],
                extent=[
                    [-0.1, -0.03, 0.36],
                    [0.0, 0.0, 0.38],
                    [0.12, 0.27, 0.25],
                    [0.48, 0.27, 0.25],
                    [0.48, -0.07, 0.0],
                    [0.33, -0.22, 0.0],
                    [0.16, -0.22, 0.0],
                    [-0.038, -0.3, 0.0],
                ],
                center=[0.21, -0.02, 0.15],
                kinds=list(KINDS),
                screen=screen,
            )
        else:
            h, m = self.hand, self.hand.m
            for b in range(m.nbody):
                name = m.body(b).name
                geoms = [
                    describe_geom(m, g, h.names)
                    for g in np.flatnonzero(m.geom_bodyid == b)
                    if h.is_geom_visible(g)
                ]
                if not geoms:
                    continue
                kind = h.body_kind(b)
                body_name = name if name else (f"body_{b}" if b else "world")
                bodies.append(dict(name=body_name, kind=kind, geoms=geoms))
                self.shown.append(b)
            joints = [
                dict(
                    name=j.name,
                    label=j.label,
                    group=j.group,
                    body=j.body,
                    min=float(j.min),
                    max=float(j.max),
                    unit=j.unit,
                )
                for j in h.joints
            ]
            cameras = [
                dict(
                    name=c.name,
                    label=c.label,
                    pos=[float(x) for x in c.pos],
                    target=[float(x) for x in c.target],
                )
                for c in h.cameras
            ]
            options = [
                dict(key=o.key, label=o.label, value=o.value)
                for o in h.options
            ]
            payload = dict(
                t="scene",
                v=self.version,
                project=self.project,
                projects=list_projects(),
                capabilities=dict(desk=False, ik=False, objects=False, mac=False),
                bodies=bodies,
                joints=joints,
                poses=list(h.poses.keys()),
                cameras=cameras,
                options=options,
                extent=[[float(x) for x in p] for p in h.extent],
                center=[float(x) for x in h.center],
                kinds=[],
                screen=None,
            )
            extras = h.scene_extras()
            if extras:
                payload.update(extras)
        visible_mesh_ids = sorted({
            geom["mesh"]
            for body in bodies
            for geom in body["geoms"]
            if geom["type"] == "mesh"
        })
        visible_set = set(visible_mesh_ids)
        if self._packed_mesh_ids is None:
            self.mesh_bundle = pack_bundle(m, visible_mesh_ids, cache_key=self.project)
            self._packed_mesh_ids = visible_set
        elif not (visible_set <= self._packed_mesh_ids):
            all_ids = sorted(self._packed_mesh_ids | visible_set)
            self.mesh_bundle = pack_bundle(m, all_ids, cache_key=self.project)
            self._packed_mesh_ids = set(all_ids)
        self.scene = json.dumps(payload)

    def describe_geom(self, g):
        return describe_geom(self.active.m, g, self.active.names)

    def publish(self):
        build_json = self.n_json_clients > 0 or self.out is None
        build_bin = self.n_bin_clients > 0
        if not build_json and not build_bin:
            self.out = (self.scene, None, None)
            return
        if self.world is not None:
            w = self.world
            d = w.d
            q = w.q
            meta = dict(
                q=units(q),
                cmd=units(w.setpoint),
                tip=point(q, middle(q[5])).round(2).tolist(),
                load=w.load_fraction.round(3).tolist(),
                typed=self.typed,
                agent=self.op and self.op["label"],
                reach=self.reach,
                warn=[],
            )
        else:
            h = self.hand
            d = h.d
            meta = dict(
                q=[round(float(v), 2) for v in h.q_units()],
                cmd=[round(float(v), 2) for v in h.cmd_units()],
                tip=None,
                load=[round(float(v), 3) for v in h.load_fraction()],
                typed="",
                agent=None,
                reach=True,
                warn=list(h.warnings),
            )
        poses_arr = (
            np.hstack([d.xpos[self.shown], d.xquat[self.shown]])
            if self.shown
            else np.empty((0, 7))
        )
        state_json = None
        if build_json:
            state_json = json.dumps(
                dict(
                    t="state",
                    v=self.version,
                    p=poses_arr.ravel().round(5).tolist(),
                    **meta,
                ),
                separators=(",", ":"),
            )
        state_bin = None
        if build_bin:
            poses_f32 = poses_arr.astype("<f4").tobytes()
            meta_bytes = json.dumps(meta, separators=(",", ":")).encode("utf-8")
            state_bin = (
                struct.pack("<II", self.version, len(self.shown))
                + poses_f32
                + struct.pack("<I", len(meta_bytes))
                + meta_bytes
            )
        self.out = (self.scene, state_json, state_bin)
        self.changed()

    def api_state(self):
        if self.world is not None:
            from .ops import state

            return state(self.world)
        h = self.hand
        return {
            "project": self.project,
            "joints": [round(float(v), 2) for v in h.q_units()],
            "cmd": [round(float(v), 2) for v in h.cmd_units()],
            "load": [round(float(v), 3) for v in h.load_fraction()],
            "warnings": list(h.warnings),
        }

    # --- cameras

    def camera(self, name):
        if self.world is None:
            raise ValueError(f"cameras are only available for 'talon', not {self.project!r}")
        cameras = self.world.layout.cameras
        if name not in cameras:
            raise ValueError(f"no camera called {name!r}, only {', '.join(cameras)}")
        return self.world.m.camera(name).id

    def look(self, name):
        self.camera(name)
        return self.world.image(name, *PICTURE)

    def locate(self, name, u, v, z):
        """Follow the camera ray through a 4:3 picture position to a height. All mm."""
        c = self.camera(name)
        if not (0 <= u <= 1 and 0 <= v <= 1 and np.isfinite(z)):
            raise ValueError("u and v run from 0 to 1 from the picture's top left")
        eye, turn = self.world.d.cam_xpos[c] * 1000, self.world.d.cam_xmat[c].reshape(3, 3)
        half = np.tan(np.radians(self.world.m.cam_fovy[c]) / 2)
        ray = turn @ [(2 * u - 1) * half * 4 / 3, (1 - 2 * v) * half, -1]
        far = (z - eye[2]) / ray[2] if abs(ray[2]) > 1e-9 else -1
        if far <= 0:
            raise ValueError(f"that part of the picture never meets z={z:g}; it looks above it")
        return dict(zip("xyz", (eye + far * ray).round(2).tolist()))


# --- web ---------------------------------------------------------------------------------------


class Page(StaticFiles):
    """Static files that the browser re-checks every time, so an edited page is never stale."""

    def file_response(self, *args, **kw):
        response = super().file_response(*args, **kw)
        response.headers["Cache-Control"] = "no-cache"
        return response


def png(pixels, width):
    out = io.BytesIO()
    image = Image.fromarray(pixels)
    if width < image.width:
        image = image.resize((width, round(width * 3 / 4)), Image.Resampling.BOX)
    image.save(out, "PNG", compress_level=3)
    return out.getvalue()


def make_app(sim, url, browser):
    clients = set()  # one asyncio.Event per browser

    def wake():
        for event in clients:
            event.set()

    async def ask(work, look=False):
        return await asyncio.wrap_future(sim.ask(work, look))

    async def ws(socket):
        await socket.accept()
        use_bin = socket.query_params.get("fmt") == "bin"
        who, fresh = object(), asyncio.Event()
        if use_bin:
            sim.n_bin_clients += 1
        else:
            sim.n_json_clients += 1

        async def send():
            sent = None
            while True:
                await fresh.wait()
                fresh.clear()
                scene, state_json, state_bin = sim.out  # the newest, however long the last send took
                payload = state_bin if use_bin else state_json
                if payload is None:
                    continue
                if scene is not sent:
                    await socket.send_text(scene)
                    sent = scene
                if use_bin:
                    await socket.send_bytes(payload)
                else:
                    await socket.send_text(payload)

        clients.add(fresh)
        if (sim.out[2] if use_bin else sim.out[1]) is not None:
            fresh.set()
        sim.ask(sim.publish)
        sender = asyncio.create_task(send())
        try:
            async for text in socket.iter_text():
                sim.ask(lambda text=text: sim.hear(who, text))
        finally:
            clients.discard(fresh)
            if use_bin:
                sim.n_bin_clients -= 1
            else:
                sim.n_json_clients -= 1
            sim.ask(lambda: sim.leave(who))
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)

    async def meshes_bin(request):
        return Response(
            sim.mesh_bundle,
            media_type="application/octet-stream",
            headers={"Cache-Control": "max-age=86400"},
        )

    async def mesh(request):
        i = request.path_params["i"]
        meshes = sim.meshes
        if i >= len(meshes):
            return JSONResponse({"error": "no such mesh"}, 404)
        return Response(meshes[i], media_type="application/octet-stream",
                        headers={"Cache-Control": "max-age=86400"})

    async def redirect_personal(request):
        return RedirectResponse("/?project=personal", status_code=302)

    async def redirect_amazing(request):
        return RedirectResponse("/?project=amazing-hand", status_code=302)

    async def projects(request):
        return JSONResponse({"active": sim.project, "projects": list_projects()})

    async def select(request):
        body = await request.body()
        data = json.loads(body) if body else {}
        if not isinstance(data, dict) or "project" not in data:
            raise ValueError("the body must be a JSON object with 'project'")
        active = await ask(lambda: sim.select(data["project"]))
        return JSONResponse({"active": active})

    async def run_op(request):
        name = request.path_params["op"]
        if sim.ops is None:
            from .ops import OPS  # here, so the page works without it

            sim.ops = OPS
        if name not in sim.ops:
            raise ValueError(f"no op called {name!r}, only {', '.join(sim.ops)}")
        body = await request.body()
        args = json.loads(body) if body else {}
        if not isinstance(args, dict):
            raise ValueError("the body must be a JSON object of arguments")
        future = sim.begin(name, args)
        done, gone = asyncio.wrap_future(future), asyncio.create_task(request.receive())
        await asyncio.wait({done, gone}, return_when=asyncio.FIRST_COMPLETED)
        gone.cancel()
        if done.done():
            return JSONResponse(done.result())
        done.cancel()
        sim.ask(lambda: sim.stop(only=future))  # nobody is waiting for it any more
        return Response(status_code=499)

    async def state(request):
        return JSONResponse(await ask(sim.api_state))

    async def stop(request):
        await ask(sim.stop)
        return await state(request)

    async def reset(request):
        await ask(sim.reset)
        return await state(request)

    async def look(request):
        q = request.query_params
        width = int(np.clip(int(q.get("width", 960)), 64, 1600))
        pixels = await ask(lambda: sim.look(q.get("camera", "front")), look=True)
        return Response(await asyncio.to_thread(png, pixels, width), media_type="image/png")

    async def locate(request):
        q = request.query_params
        u, v, z = (float(q.get(k, d)) for k, d in (("u", 0.5), ("v", 0.5), ("z", 0)))
        return JSONResponse(await ask(lambda: sim.locate(q.get("camera", "front"), u, v, z)))

    def says(status):
        return lambda request, e: JSONResponse({"error": str(e) or repr(e)}, status)

    @contextlib.asynccontextmanager
    async def life(app):
        loop = asyncio.get_running_loop()
        sim.changed = lambda: loop.call_soon_threadsafe(wake)
        print(f"Desk at {url}", flush=True)
        if browser:
            webbrowser.open(url)
        yield
        sim.changed = lambda: None

    return Starlette(
        lifespan=life,
        routes=[
            WebSocketRoute("/ws", ws),
            Route("/meshes.bin", meshes_bin),
            Route("/mesh/{i:int}", mesh),
            Route("/hardware.html", redirect_personal),
            Route("/personal.html", redirect_personal),
            Route("/amazing.html", redirect_amazing),
            Route("/api/projects", projects),
            Route("/api/select", select, methods=["POST"]),
            Route("/api/state", state),
            Route("/api/look", look),
            Route("/api/locate", locate),
            Route("/api/stop", stop, methods=["POST"]),
            Route("/api/reset", reset, methods=["POST"]),
            Route("/api/{op}", run_op, methods=["POST"]),
            Mount("/", Page(directory=WEB, html=True, check_dir=False)),
        ],
        exception_handlers={ValueError: says(400), Busy: says(409), Exception: says(500)},
    )


def main(argv=None, ops=None):
    args = argparse.ArgumentParser(prog="deskworld.live", description=__doc__.splitlines()[0])
    args.add_argument("--port", type=int, default=8777)
    args.add_argument("--project", default="talon", choices=list(PROJECT_MAP),
                      help="initial project to load (default: talon)")
    args.add_argument("--open", action="store_true", help="open the page in the browser")
    args.add_argument("--design-limits", action="store_true",
                      help="stop each joint where the real arm's design does")
    args = args.parse_args(argv)
    if not args.design_limits:
        free_joints()
    sock = socket.socket()
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("127.0.0.1", args.port))
    except OSError:
        raise SystemExit(f"port {args.port} is taken; is the desk already running?") from None
    sim = Sim(ops, project=args.project)
    sim.start()
    sim.ready.wait()
    if sim.out is None:
        raise SystemExit("the simulator did not start")
    url = f"http://127.0.0.1:{sock.getsockname()[1]}"
    server = uvicorn.Server(uvicorn.Config(
        make_app(sim, url, args.open), log_level="warning", ws_per_message_deflate=False,
        timeout_graceful_shutdown=1))
    sim.ended = lambda: setattr(server, "should_exit", True)
    server.run(sockets=[sock])
    sim.quit = True
    sim.join(5)


if __name__ == "__main__":
    main()
