"""The live server, tested from outside through its real sockets."""

import io
import json
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import httpx
import numpy as np
import pytest
from PIL import Image
from websockets.sync.client import connect

from deskworld.scene import CAMERAS, KEYS, look_at

SERVER = """
import time
from deskworld import live

def nod(world, memory, ticks, by=0.2):
    if ticks > 9999:
        raise ValueError("too many ticks")
    start = world.setpoint.copy()
    memory["nods"] = memory.get("nods", 0) + 1
    for i in range(ticks):
        q = start.copy()
        q[0] += by * (i + 1) / ticks
        yield q
    return {"nods": memory["nods"]}

def clock(world, memory, seconds):
    seen = []
    for _ in range(int(seconds * 50)):
        seen.append(time.perf_counter())
        yield world.setpoint
    return {"seen": seen}

def keys(world, memory, text):
    for key in text.split():
        push = world.m.joint(f"key:{key}").dofadr[0]
        for force in (2, 0):
            world.d.qfrc_applied[push] = force
            for _ in range(5):
                yield world.setpoint
    return {}

def broken(world, memory):
    yield world.setpoint
    raise RuntimeError("a bug")

live.main(["--port", "0"], ops=dict(nod=nod, clock=clock, keys=keys, broken=broken))
"""


@pytest.fixture(scope="module")
def url():
    server = subprocess.Popen([sys.executable, "-c", SERVER], stdout=subprocess.PIPE, text=True,
                              cwd=Path(__file__).resolve().parents[1])
    killer = threading.Timer(60, server.kill)  # a server that never prints must not hang the tests
    killer.start()
    line = server.stdout.readline()
    killer.cancel()
    assert "http" in line, "the server did not start"
    yield line.split()[-1]
    server.terminate()
    assert server.wait(10) is not None


class Browser:
    """What the page would hold: the latest scene and state."""

    def __init__(self, url):
        self.ws = connect(url.replace("http", "ws") + "/ws", open_timeout=5, max_size=None, legacy=True)
        self.scene = self.state = None
        self.wait(lambda s: True)

    def send(self, t, **kw):
        self.ws.send(json.dumps({"t": t, **kw}))

    def read(self):
        m = json.loads(self.ws.recv(timeout=5))
        if m["t"] == "scene":
            self.scene, self.state = m, None  # the old state lists the old bodies
        else:
            assert m["v"] == self.scene["v"], "a state arrived before its scene"
            self.state = m

    def wait(self, test, seconds=6):
        end = time.time() + seconds
        while time.time() < end:
            self.read()
            if self.state and test(self.state):
                return self.state
        raise AssertionError(f"never happened; last state {({**self.state, 'p': '...'})}")

    def rest(self, seconds=1.0):
        end = time.time() + seconds
        while time.time() < end or not self.state:
            self.read()
        return self.state

    def still(self, seconds=8):
        """Wait until the arm stops, then give its state."""
        old, end = None, time.time() + seconds
        while time.time() < end:
            new = self.rest(0.25)["cmd"]
            if new == old:
                return self.state
            old = new
        raise AssertionError("the arm never settled")

    @property
    def names(self):
        return [b["name"] for b in self.scene["bodies"]]

    def pos(self, name):
        i = self.names.index(name)
        return np.array(self.state["p"][7 * i : 7 * i + 3]) * 1000


@pytest.fixture
def page(url):
    assert httpx.post(url + "/api/reset", timeout=5).status_code == 200
    b = Browser(url)
    yield b
    b.ws.close()


def post(url, op, **args):
    return httpx.post(f"{url}/api/{op}", json=args, timeout=20)


def later(url, op, **args):
    """Start an op in the background; join() gives the response."""
    out = []
    t = threading.Thread(target=lambda: out.append(post(url, op, **args)), daemon=True)
    t.start()

    def join():
        t.join(20)
        return out[0]

    return join


def test_scene_and_meshes(url, page):
    scene, state = page.scene, page.state
    assert len(state["p"]) == 7 * len(scene["bodies"])
    assert {b["kind"] for b in scene["bodies"]} == {"arm", "object", "mac", "desk"}
    geoms = [g for b in scene["bodies"] for g in b["geoms"]]
    assert sorted(g["key"] for g in geoms if "key" in g) == sorted(KEYS)
    assert [j["unit"] for j in scene["joints"]] == ["deg"] * 5 + ["mm"]
    assert all(j["min"] < v < j["max"] for j, v in zip(scene["joints"], state["q"]))
    ids = {g["mesh"] for g in geoms if g["type"] == "mesh"}
    assert ids
    with httpx.Client(timeout=5) as http:
        for i in ids:
            data = http.get(f"{url}/mesh/{i}?v={scene['v']}").content
            nv, ni = struct.unpack("<II", data[:8])
            assert len(data) == 8 + 12 * nv + 4 * ni and ni % 3 == 0
            assert np.frombuffer(data, "<u4", ni, 8 + 12 * nv).max() < nv
            assert np.abs(np.frombuffer(data, "<f4", 3 * nv, 8)).max() < 0.5  # metres
        assert http.get(f"{url}/mesh/9999").status_code == 404


def test_drag_the_claw(page):
    for goal in ([260, -150, 60], [330, 180, 220], [180, 60, 90]):
        page.send("arm", xyz=goal)
        s = page.still()
        assert s["reach"] and np.linalg.norm(np.array(s["tip"]) - goal) < 2
    page.send("arm_end")
    held = page.rest(0.5)["tip"]
    assert np.linalg.norm(np.array(page.rest(1)["tip"]) - held) < 0.5


def test_drag_out_of_reach_and_into_the_desk(page):
    page.send("arm", xyz=[900, 300, 200])
    s = page.still()
    x, y, z = s["tip"]
    assert not s["reach"]
    assert np.hypot(x, y) > 520 and abs(np.arctan2(y, x) - np.arctan2(300, 900)) < 0.05
    page.send("arm", xyz=[250, -160, -80])
    s = page.still()
    assert not s["reach"]
    assert np.linalg.norm(np.array(s["tip"][:2]) - [250, -160]) < 3 and 1 < s["tip"][2] < 8
    assert max(s["load"]) < 0.9, "pushing on the desk"
    page.send("arm", xyz=[250, -160, 80])
    assert page.wait(lambda s: s["reach"] and abs(s["tip"][2] - 80) < 2)
    page.send("arm_end")


def test_fast_drag_never_jumps(page):
    """A wild pointer: the command must stay within the motors' speed and off the desk."""
    old, worst = np.array(page.state["cmd"]), 0
    for i in range(120):
        a = i / 9
        page.send("arm", xyz=[300 + 500 * np.cos(a), 600 * np.sin(1.3 * a), 200 + 300 * np.sin(2 * a)])
        page.read()
        if page.state is None:  # it knocked something off the desk, so a new scene came first
            old = np.array(page.wait(lambda s: s)["cmd"])
            continue
        new = np.array(page.state["cmd"])
        worst, old = max(worst, np.abs(new - old)[:5].max()), new
        assert page.state["tip"][2] > 0
    page.send("arm_end")
    assert worst < 12  # degrees between two pictures; the fastest joint does 1.95 per tick


def test_joints(page):
    page.send("joint", i=0, v=30)
    page.send("joint", i=5, v=40)
    s = page.wait(lambda s: abs(s["q"][0] - 30) < 0.5 and abs(s["q"][5] - 40) < 0.5)
    assert s["reach"]
    page.send("joint", i=0, v=500)
    page.wait(lambda s: abs(s["cmd"][0] - page.scene["joints"][0]["max"]) < 0.1)
    page.send("joint", i=2, v=-179)  # would push the claw into the arm's own base
    s = page.still()
    assert -152 < s["cmd"][2] < -130
    page.send("reset")
    page.send("joint", i=1, v=12)  # would swing the arm through the desk
    s = page.still()
    assert s["cmd"][1] > 12.5 and s["tip"][2] > 0


def test_drag_an_object(page):
    page.send("pull", name="cube", xyz=[420, -200, 80])
    page.wait(lambda s: np.linalg.norm(page.pos("cube") - [420, -200, 80]) < 5)
    page.send("drop", name="cube")
    page.wait(lambda s: page.pos("cube")[2] < 13)
    assert np.linalg.norm(page.pos("cube")[:2] - [420, -200]) < 15


def test_add_remove_and_fall(page):
    for _ in range(3):
        page.send("add", kind="cube", xy=[330, -190])  # where the first cube already is
    page.send("add", kind="mug", xy=[0, 0])  # inside the arm's base
    page.send("add", kind="can", xy=[300, 60])  # on the laptop
    new = {"cube2", "cube3", "cube4", "mug", "can"}
    page.wait(lambda s: new <= set(page.names))
    before = {n: page.pos(n) for n in new}
    page.rest(1)
    for n in new:
        assert np.linalg.norm(page.pos(n) - before[n]) < 1.5, f"{n} was pushed out of something"
    page.send("remove", name="cube3")
    page.wait(lambda s: "cube3" not in page.names)
    page.send("pull", name="can", xyz=[600, -400, 60])
    page.wait(lambda s: page.pos("can")[1] < -390)
    page.send("drop", name="can")
    page.wait(lambda s: "can" not in page.names)
    assert {"cup", "cube", "cube2", "cube4", "mug"} <= set(page.names)


def test_a_browser_that_leaves_lets_go(url, page):
    other = Browser(url)
    other.send("pull", name="cube", xyz=[420, -200, 80])
    other.send("arm", xyz=[300, 100, 100])
    page.wait(lambda s: page.pos("cube")[2] > 70)
    other.ws.close()
    page.wait(lambda s: page.pos("cube")[2] < 13)
    assert post(url, "nod", ticks=5).status_code == 200


def test_move_the_laptop(page):
    page.send("mac", xy=[420, 90], yaw=-20)
    page.wait(lambda s: np.linalg.norm(page.pos("mac")[:2] - [420, 90]) < 0.1)
    page.send("mac", xy=[100, 90], yaw=-20)  # onto the clamp
    page.rest(0.3)
    assert page.pos("mac")[0] > 200
    page.send("mac", xy=[420, 90], yaw=0)
    page.send("add", kind="can", xy=[700, 90])
    page.wait(lambda s: "can" in page.names)
    assert np.linalg.norm(page.pos("mac")[:2] - [420, 90]) < 0.1, "the rebuild forgot the move"
    for x in range(420, 640, 10):
        page.send("mac", xy=[x, 90], yaw=0)
        page.rest(0.05)
    # The can stops it: half the laptop is 178 mm and the can's radius is 17.
    assert 490 < page.pos("mac")[0] <= 506
    assert np.linalg.norm(page.pos("can")[:2] - [700, 90]) < 2


def test_ops(url, page):
    first = post(url, "nod", ticks=20).json()["nods"]
    join = later(url, "nod", ticks=100, by=-0.3)
    page.wait(lambda s: s["agent"] == "nod 100, -0.3")
    busy = post(url, "nod", ticks=5)
    assert busy.status_code == 409 and "nod 100" in busy.json()["error"]
    done = join()
    assert done.status_code == 200 and done.json() == {"nods": first + 1}
    page.wait(lambda s: s["agent"] is None)
    for op, args in (("nod", {}), ("nod", {"ticks": 10**6}), ("nod", {"tick": 5}), ("fly", {})):
        bad = post(url, op, **args)
        assert bad.status_code == 400 and bad.json()["error"]
    assert httpx.post(url + "/api/nod", content="{", timeout=5).status_code == 400
    assert post(url, "broken").status_code == 500
    assert post(url, "nod", ticks=5).status_code == 200


def test_a_person_takes_over(url, page):
    for act in ({"t": "arm", "xyz": [250, 100, 120]}, {"t": "joint", "i": 0, "v": 10}):
        join = later(url, "nod", ticks=2000)
        page.wait(lambda s: s["agent"])
        page.send(**act)
        r = join()
        assert r.status_code == 409 and "person" in r.json()["error"]
        if act["t"] == "arm":
            assert post(url, "nod", ticks=5).status_code == 409  # still holding it
            page.send("arm_end")
        page.still()
        assert page.state["agent"] is None
        assert post(url, "nod", ticks=5).status_code == 200


def test_stop_and_hang_up(url, page):
    join = later(url, "nod", ticks=2000)
    page.wait(lambda s: s["agent"])
    assert httpx.post(url + "/api/stop", timeout=5).status_code == 200
    assert join().status_code == 409
    with pytest.raises(httpx.ReadTimeout):
        httpx.post(url + "/api/nod", json={"ticks": 2000}, timeout=0.5)
    page.wait(lambda s: s["agent"] is None)
    assert post(url, "nod", ticks=5).status_code == 200


def test_typed_text(url, page):
    assert post(url, "keys", text="shift h i space x delete return").status_code == 200
    page.wait(lambda s: s["typed"] == "hi \n")
    page.send("add", kind="ball", xy=[600, -100])
    page.wait(lambda s: "ball" in page.names)
    assert page.state["typed"] == "hi \n"
    page.send("reset")
    page.wait(lambda s: s["typed"] == "" and "ball" not in page.names)


@pytest.mark.parametrize("camera", CAMERAS)
def test_look_and_locate(url, page, camera):
    page.rest(0.3)
    picture = httpx.get(f"{url}/api/look?camera={camera}&width=1600", timeout=10)
    image = Image.open(io.BytesIO(picture.content))
    assert picture.headers["content-type"] == "image/png" and image.size == (1600, 1200)
    eye, target, fovy = CAMERAS[camera]
    right, up = look_at(eye, target)["xyaxes"].reshape(2, 3)
    half = np.tan(np.radians(fovy) / 2)

    def project(p):
        d = np.array(p) / 1000 - eye
        depth = d @ np.cross(up, right)
        return 0.5 + d @ right / depth / half * 3 / 8, 0.5 - d @ up / depth / half / 2

    for p in ([200, -150, 0], [420, -200, 0], [300, 60, 11.3], [500, 200, 40]):
        u, v = project(p)
        got = httpx.get(f"{url}/api/locate", params=dict(camera=camera, u=u, v=v, z=p[2]), timeout=5)
        miss = np.linalg.norm(np.array([got.json()[k] for k in "xyz"]) - p)
        assert miss < 0.1, f"{miss:.3f} mm"
    # The picture agrees with the maths: the top of the yellow cube is where it should be.
    u, v = project(page.pos("cube") + [0, 0, 12])
    r, g, b = image.convert("RGB").getpixel((round(u * 1600), round(v * 1200)))
    assert r > 1.8 * b and g > 1.3 * b, (r, g, b)


def test_bad_looks(url, page):
    for path in ("look?camera=nose", "look?width=wide", "locate?u=2", "locate?v=0.5&z=5000"):
        r = httpx.get(f"{url}/api/{path}", timeout=5)
        assert r.status_code == 400 and r.json()["error"], path
    page.ws.send("nonsense")
    page.send("arm", xyz=[1, 2])
    page.send("pull", name="ghost", xyz=[1, 2, 3])
    page.rest(0.2)
    assert httpx.get(url + "/api/state", timeout=5).json()["tip"]


def test_a_slow_browser_gets_the_newest_state(url, page):
    slow = socket.socket()
    slow.settimeout(5)
    slow.connect(("127.0.0.1", int(url.rsplit(":", 1)[1])))
    slow.sendall(b"GET /ws HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                 b"Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n")
    page.rest(10)  # it reads nothing for 10 s, 300 states or about 1.6 MB
    seen = post(url, "clock", seconds=1).json()["seen"]
    assert len(seen) / (seen[-1] - seen[0]) > 48
    slow.settimeout(0.02)
    waiting = 0
    try:
        while chunk := slow.recv(1 << 20):
            waiting += len(chunk)
    except TimeoutError:
        pass
    slow.close()
    print(f"\n{waiting // 1000} KB were waiting for a browser that slept 10 s")
    assert waiting < 1_000_000  # only what the network's own buffers hold


def test_holds_50_hz(url, page):
    """Two browsers and a camera asking for the largest picture again and again."""
    other = Browser(url)
    done, looks = threading.Event(), []

    def read(b):
        while not done.is_set():
            b.read()

    def look():
        while not done.is_set():
            looks.append(httpx.get(url + "/api/look?width=1600", timeout=10).status_code)

    threads = [threading.Thread(target=f, args=a) for f, a in ((read, (page,)), (read, (other,)), (look, ()))]
    for t in threads:
        t.start()
    seen = np.array(post(url, "clock", seconds=8).json()["seen"])
    done.set()
    for t in threads:
        t.join(10)
    other.ws.close()
    gaps = np.diff(seen) * 1000
    rate = len(gaps) / (seen[-1] - seen[0])
    print(f"\n{rate:.2f} Hz over 8 s with {len(looks)} looks; tick gap median {np.median(gaps):.1f}, "
          f"99% {np.percentile(gaps, 99):.0f}, worst {gaps.max():.0f} ms")
    assert set(looks) == {200} and len(looks) > 5
    assert abs(rate - 50) < 0.5
