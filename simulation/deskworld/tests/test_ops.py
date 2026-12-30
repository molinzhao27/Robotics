"""What an agent can do, on a World with no server, then once through the server and MCP."""

import asyncio
import json
import os
import signal
import socket
import subprocess
import sys

import numpy as np
import pytest

from deskworld.ops import OPS, place, state
from deskworld.scene import KEYS, Layout, Obj
from deskworld.world import World, solve


@pytest.fixture(scope="module")
def w():
    world = World(Layout(mac=False, objects=()))
    yield world
    world.close()


def do(w, op, memory=None, **args):
    steps = OPS[op](w, {} if memory is None else memory, **args)
    for _ in range(50 * 90):  # simulated seconds, so a stuck op fails instead of hanging
        try:
            w.tick(next(steps))
        except StopIteration as done:
            json.dumps(done.value)
            return done.value
    raise AssertionError(f"{op} never finished")


def desk(w, *objects, mac=False, **layout):
    w.load(Layout(mac=mac, objects=objects, **layout))
    w.reset()


def test_go_to_30_points(w):
    desk(w)
    rng, misses = np.random.default_rng(1), []
    while len(misses) < 30:
        x, y, z = rng.uniform(100, 480), rng.uniform(-280, 280), rng.uniform(8, 250)
        try:
            solve(x, y, z)
        except ValueError:
            continue
        misses.append(do(w, "go", x=x, y=y, z=z)["miss_mm"])
    print("worst miss, mm:", max(misses))
    assert max(misses) < 1 and not w.bumps


@pytest.mark.parametrize("target", [
    dict(x=900, y=0, z=50), dict(x=0, y=-200, z=1), dict(x=300, y=0, z=0), dict(x=500, y=0, z=60, tilt=0),
    dict(x=300, y=0, z=60, roll=120), dict(x="left", y=0, z=60), dict(x=float("nan"), y=0, z=60)])
def test_go_refuses_before_moving(w, target):
    desk(w)
    with pytest.raises(ValueError):
        next(OPS["go"](w, {}, **target))


def test_go_stops_at_something_solid(w):
    desk(w, Obj("mug", "mug", (0.3, 0.0), mass=20.0))
    do(w, "go", x=300, y=-120, z=40)
    r = do(w, "go", x=300, y=120, z=40)
    assert not r["arrived"] and "in the way" in r["note"]
    assert w.load_fraction[:5].max() < 0.95  # it isn't still pushing


@pytest.mark.parametrize("kind,middle,wide", [("cube", 12, 24), ("ball", 14, 32), ("can", 25, 34)])
def test_carries_things(w, kind, middle, wide):
    rng, good, n = np.random.default_rng(3), 0, 10
    for _ in range(n):
        while True:  # both ends where the claw can hang straight down
            a, b = np.radians(rng.uniform(-60, 60, 2))
            start, end = (r * np.array([np.cos(t), np.sin(t)]) for r, t in
                          zip(rng.uniform(210, 430, 2), (a, b)))
            if abs(np.linalg.norm(end - start) - 150) < 15 and max(abs(start[1]), abs(end[1])) < 260:
                break
        yaw = rng.uniform(-45, 45) if kind == "cube" else 0
        desk(w, Obj("it", kind, tuple(start / 1000), np.radians(yaw)))
        roll = (np.degrees(np.arctan2(*start[::-1])) - yaw + 45) % 90 - 45
        do(w, "go", x=start[0], y=start[1], z=100, roll=roll)
        do(w, "grip", mm=48)
        do(w, "go", x=start[0], y=start[1], z=middle)
        held = do(w, "grip", mm=10)
        assert held["holding"] and abs(held["state"]["gap"] - wide) < 2
        do(w, "go", x=start[0], y=start[1], z=100)
        assert w.pos("it")[2] > 80
        do(w, "go", x=end[0], y=end[1], z=100)
        do(w, "go", x=end[0], y=end[1], z=middle)
        assert not do(w, "grip", mm=48)["holding"]
        do(w, "go", x=end[0], y=end[1], z=100)
        good += np.linalg.norm(w.pos("it")[:2] - end) < 6
    print(f"{kind}: {good}/{n}")
    assert good >= n - 1


def test_grip_on_nothing_is_not_holding(w):
    desk(w)
    assert not do(w, "grip", mm=5)["holding"]


def test_press_random_keys(w):
    desk(w, mac=True)
    rng, letters = np.random.default_rng(2), [k for k in KEYS if len(k) == 1]
    for key in rng.choice(letters, 12, replace=False):
        x, y, _ = w.key_xyz(key)
        r = do(w, "press", x=x, y=y)
        assert r["key"] == key and 9 < r["touched_z"] < 13, (key, r)
    x, y, _ = w.key_xyz("space")
    assert do(w, "press", x=x, y=y - 60)["key"] is None  # the trackpad


def placements(rng, n):
    """The laptop where the arm reaches it and the open screen isn't between them."""
    return [(rng.uniform((0.24, 0.0), (0.33, 0.10)), np.radians(rng.uniform(-40, 20))) for _ in range(n)]


def test_types_after_two_presses(w):
    desk(w, mac=True)
    rng, memory, good = np.random.default_rng(6), {}, 0
    for xy, yaw in placements(rng, 10):  # one memory throughout, so old presses must be dropped
        w.reset()
        w.move_mac(xy, yaw)
        for key in "a;":
            x, y, _ = w.key_xyz(key)
            do(w, "press", memory, x=x + rng.uniform(-6, 6), y=y + rng.uniform(-6, 6))
        r = do(w, "type", memory, text="\b\bhello world")
        good += r["state"]["typed"] == "hello world"
        if "note" in r:
            print(xy, np.degrees(yaw), r["note"])
    print(f"typed {good}/10")
    assert good >= 9


def test_type_refuses_and_notices_a_moved_laptop(w):
    desk(w, mac=True)
    with pytest.raises(ValueError, match="press two keys"):
        next(OPS["type"](w, {}, text="hi"))
    with pytest.raises(ValueError, match="H"):
        next(OPS["type"](w, {}, text="Hi"))
    memory = {}
    for key in "al":
        x, y, _ = w.key_xyz(key)
        do(w, "press", memory, x=x, y=y)
    w.move_mac((0.30, 0.10), 0.0)
    r = do(w, "type", memory, text="hi")
    assert r["sent"] == "" and "moved" in r["note"]


def test_fit_from_exact_presses():
    turn = np.radians(25)
    spin = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
    presses = [(*(spin @ np.array(KEYS[k][:2]) * 1000 + [300, 50]), k) for k in "qm"]
    assert np.allclose(place(presses), [300, 50, turn], atol=0.01)
    assert place(presses[:1]) is None


@pytest.fixture
def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    yield port
    pid = subprocess.run(["lsof", "-ti", f"tcp:{port}", "-sTCP:LISTEN"], capture_output=True, text=True)
    for p in pid.stdout.split():
        os.kill(int(p), signal.SIGTERM)


def test_shell_and_mcp(port):
    """The client starts the server by itself; MCP then drives the same arm."""
    from mcp import Client, StdioServerParameters, stdio_client

    env = dict(os.environ, DESKWORLD_PORT=str(port))
    shell = subprocess.run([sys.executable, "-m", "deskworld.client", "go", "250", "0", "120"],
                           env=env, capture_output=True, text=True, timeout=60)
    assert json.loads(shell.stdout)["arrived"], shell.stderr
    assert f":{port}" in shell.stderr

    async def drive():
        command = StdioServerParameters(command=sys.executable, args=["-m", "deskworld.mcp_server"], env=env)
        async with Client(stdio_client(command)) as c:
            views = await c.call_tool("look", {"cameras": ["front", "side"], "width": 320})
            assert [x.type for x in views.content] == ["text", "image"] * 2
            far = await c.call_tool("go", {"x": 900, "y": 0, "z": 50})
            assert far.is_error and "reaches" in far.content[0].text
            ran = await c.call_tool("run", {"code": "print(arm.grip(40)['state']['gap'])\narm.go(900, 0, 50)"})
            assert ran.content[0].text.startswith("40") and "line 2" in ran.content[0].text

    asyncio.run(asyncio.wait_for(drive(), 60))


def test_state_is_plain_json(w):
    desk(w)
    s = json.loads(json.dumps(state(w)))
    assert np.allclose(s["tip"], [200, 0, 150], atol=0.5) and len(s["joints"]) == len(s["load"]) == 6
