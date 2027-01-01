"""Unit, meshpack, and live-server integration tests for Deskworld multi-project support."""

from __future__ import annotations

import json
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import httpx
import mujoco as mj
import numpy as np
import pytest
from websockets.sync.client import connect

from deskworld.meshpack import BUNDLE_MAGIC, pack_bundle
from deskworld.projects import PROJECT_MAP, create_hand_world
from deskworld.world import World

HAND_PROJECTS = ("hand20", "personal", "amazing-hand")
ALL_PROJECTS = ("talon", "hand20", "personal", "amazing-hand")

HAND_OPTIONS = {
    "hand20": ("collision", True, 1),
    "personal": ("bottle", True, 1),
    "amazing-hand": ("shells", False, -1),
}

# Non-default poses with clear joint motion from each project's default "rest" pose.
HAND_TEST_POSES = {
    "hand20": "fist",
    "personal": "fist",
    "amazing-hand": "fist",
}


def parse_msh2(data: bytes) -> dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Decode and validate an MSH2 binary mesh bundle."""
    assert len(data) >= 8, "MSH2 payload shorter than header"
    magic, count = struct.unpack_from("<II", data, 0)
    assert magic == BUNDLE_MAGIC, f"unexpected magic {magic:#x}"
    offset = 8
    out: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
    for _ in range(count):
        assert offset + 12 <= len(data), "truncated mesh entry header"
        mid, nv, ni = struct.unpack_from("<III", data, offset)
        offset += 12
        pos_bytes = 12 * nv
        norm_bytes = 12 * nv
        idx_bytes = 4 * ni
        assert offset + pos_bytes + norm_bytes + idx_bytes <= len(data), "truncated mesh body"
        pos = np.frombuffer(data, "<f4", 3 * nv, offset).reshape(nv, 3)
        offset += pos_bytes
        norm = np.frombuffer(data, "<f4", 3 * nv, offset).reshape(nv, 3)
        offset += norm_bytes
        idx = np.frombuffer(data, "<u4", ni, offset)
        offset += idx_bytes

        assert np.isfinite(pos).all(), f"non-finite positions in mesh {mid}"
        assert np.isfinite(norm).all(), f"non-finite normals in mesh {mid}"
        if nv > 0:
            lengths = np.linalg.norm(norm, axis=1)
            assert np.allclose(lengths, 1.0, atol=1e-3), f"non-unit normals in mesh {mid}"
        assert ni % 3 == 0, f"index count {ni} not divisible by 3 in mesh {mid}"
        if ni > 0:
            assert int(idx.max()) < nv, f"index out of bounds in mesh {mid}"
        out[mid] = (pos, norm, idx)

    assert offset == len(data), f"trailing {len(data) - offset} bytes in MSH2 bundle"
    return out


def visible_geom_count(world) -> int:
    return sum(1 for g in range(world.m.ngeom) if world.is_geom_visible(g))


def scene_mesh_ids(scene: dict) -> set[int]:
    return {
        g["mesh"]
        for b in scene["bodies"]
        for g in b["geoms"]
        if g["type"] == "mesh"
    }


def scene_geom_count(scene: dict) -> int:
    return sum(len(b["geoms"]) for b in scene["bodies"])


# ---------------------------------------------------------------------------
# 1. Unit tests for all 3 hand projects
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("pid", HAND_PROJECTS)
def test_hand_world_load_and_metadata(pid):
    t0 = time.perf_counter()
    w = create_hand_world(pid)
    elapsed = time.perf_counter() - t0
    try:
        assert elapsed < 5.0, f"{pid} took {elapsed:.2f}s to load"
        assert w.project_id == pid
        assert len(w.joints) > 0
        assert len(w.poses) > 0
        assert w.default_pose in w.poses
        assert len(w.cameras) > 0
        assert len(w.extent) > 0
        assert np.isfinite(np.asarray(w.extent, dtype=float)).all()
        assert len(w.center) == 3
        assert np.isfinite(np.asarray(w.center, dtype=float)).all()
        for j in w.joints:
            assert j.min < j.max
        for pname, vals in w.poses.items():
            assert len(vals) == len(w.joints), f"{pid} pose {pname} length mismatch"
            assert np.isfinite(vals).all(), f"{pid} pose {pname} non-finite"
    finally:
        w.close()


@pytest.mark.parametrize("pid", HAND_PROJECTS)
def test_hand_world_step_all_poses(pid):
    w = create_hand_world(pid)
    n = len(w.joints)
    try:
        for pname in w.poses:
            w.reset()
            w.set_pose(pname)
            for _ in range(50):
                w.tick()

            assert np.isfinite(w.d.qpos).all(), f"{pid}/{pname}: NaN/inf in qpos"
            assert np.isfinite(w.d.qvel).all(), f"{pid}/{pname}: NaN/inf in qvel"
            assert np.isfinite(w.d.xpos).all(), f"{pid}/{pname}: NaN/inf in xpos"
            assert np.isfinite(w.d.xquat).all(), f"{pid}/{pname}: NaN/inf in xquat"

            q = np.asarray(w.q_units(), dtype=float)
            cmd = np.asarray(w.cmd_units(), dtype=float)
            load = np.asarray(w.load_fraction(), dtype=float)
            assert q.shape == (n,) and np.isfinite(q).all()
            assert cmd.shape == (n,) and np.isfinite(cmd).all()
            assert load.shape == (n,) and np.isfinite(load).all()
            assert (load >= 0.0).all() and (load <= 1.0).all()

            # 50 ticks = 1.0 s at 220 deg/s slew reaches every clamped pose target.
            assert np.allclose(cmd, w.target, atol=1.0), (
                f"{pid}/{pname}: cmd did not reach target (max diff {np.abs(cmd - w.target).max():.2f})"
            )
            max_err = float(np.abs(q - cmd).max())
            assert max_err < 15.0, (
                f"{pid}/{pname}: tracking error too large ({max_err:.2f} deg)"
            )
    finally:
        w.close()


@pytest.mark.parametrize("pid", HAND_PROJECTS)
def test_hand_world_options_toggle(pid):
    key, toggle_val, expected_sign = HAND_OPTIONS[pid]
    w = create_hand_world(pid)
    try:
        opt = next(o for o in w.options if o.key == key)
        initial_val = opt.value
        assert initial_val is (not toggle_val)
        n_initial = visible_geom_count(w)

        assert w.set_option(key, toggle_val) is True
        n_toggled = visible_geom_count(w)
        assert (n_toggled - n_initial) * expected_sign > 0, (
            f"{pid}: option {key}={toggle_val} did not change visible geoms as expected "
            f"({n_initial} -> {n_toggled})"
        )
        # Re-applying the same value is a no-op.
        assert w.set_option(key, toggle_val) is False

        # Toggling back restores the original geom visibility.
        assert w.set_option(key, initial_val) is True
        assert visible_geom_count(w) == n_initial

        with pytest.raises(ValueError):
            w.set_option("nonexistent_option", True)
    finally:
        w.close()


def test_hand20_coupled_limit_warnings():
    w = create_hand_world("hand20")
    try:
        assert w.warnings == []

        names = [j.name for j in w.joints]
        i_opp = names.index("thumb_opposition")
        i_cmc = names.index("thumb_cmc")

        w.set_joint(i_opp, 45.0)
        w.set_joint(i_cmc, 0.0)
        for _ in range(30):
            w.tick()
        assert len(w.warnings) > 0, "expected coupled-limit warning for thumb_opposition=45, thumb_cmc=0"

        w.set_pose("rest")
        for _ in range(40):
            w.tick()
        assert w.warnings == [], f"warnings did not clear on rest: {w.warnings}"
    finally:
        w.close()


# ---------------------------------------------------------------------------
# 2. meshpack tests
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("pid", ("talon", "personal", "amazing-hand"))
def test_meshpack_bundle(pid):
    if pid == "talon":
        w = World()
        mesh_ids = sorted(
            {
                int(w.m.geom_dataid[g])
                for g in range(w.m.ngeom)
                if w.m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH and w.m.geom_group[g] <= 2
            }
        )
    else:
        w = create_hand_world(pid)
        mesh_ids = sorted(
            {
                int(w.m.geom_dataid[g])
                for g in range(w.m.ngeom)
                if w.m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH and w.is_geom_visible(g)
            }
        )

    try:
        assert len(mesh_ids) > 0
        payload = pack_bundle(w.m, mesh_ids, cache_key=pid)
        parsed = parse_msh2(payload)
        assert set(parsed.keys()) == set(mesh_ids)
        for mid in mesh_ids:
            pos, norm, idx = parsed[mid]
            assert len(pos) > 0 and len(idx) > 0
            assert pos.shape == norm.shape
    finally:
        w.close()


# ---------------------------------------------------------------------------
# 3. Live server integration tests
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def live_url():
    server = subprocess.Popen(
        [sys.executable, "-m", "deskworld.live", "--port", "0"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        cwd=Path(__file__).resolve().parents[1],
    )
    killer = threading.Timer(60, server.kill)
    killer.start()
    line = server.stdout.readline()
    killer.cancel()
    if "http" not in line:
        err = server.stderr.read() if server.stderr else ""
        server.kill()
        raise AssertionError(f"server did not start: stdout={line!r} stderr={err!r}")
    yield line.split()[-1]
    server.terminate()
    assert server.wait(10) is not None


class BinClient:
    """Binary WebSocket client (`/ws?fmt=bin`) tracking scene + binary state frames."""

    def __init__(self, url: str):
        ws_url = url.replace("http", "ws", 1) + "/ws?fmt=bin"
        self.ws = connect(ws_url, open_timeout=5, max_size=None, legacy=True)
        self.scene: dict | None = None
        self.poses: np.ndarray | None = None
        self.meta: dict | None = None
        self.version: int | None = None
        self.wait_state(lambda _m: True)

    def close(self) -> None:
        self.ws.close()

    def send(self, t: str, **kw) -> None:
        self.ws.send(json.dumps({"t": t, **kw}))

    def read(self, timeout: float = 5.0) -> str:
        raw = self.ws.recv(timeout=timeout)
        if isinstance(raw, str):
            msg = json.loads(raw)
            assert msg["t"] == "scene"
            self.scene = msg
            self.poses = None
            self.meta = None
            self.version = msg["v"]
            return "scene"

        assert isinstance(raw, bytes)
        assert self.scene is not None, "binary state arrived before scene"
        assert len(raw) >= 12
        v, n_bodies = struct.unpack_from("<II", raw, 0)
        assert v == self.scene["v"], f"state version {v} != scene version {self.scene['v']}"
        assert n_bodies == len(self.scene["bodies"])
        pose_bytes = 28 * n_bodies
        meta_off = 8 + pose_bytes
        assert meta_off + 4 <= len(raw)
        poses = np.frombuffer(raw, "<f4", 7 * n_bodies, 8).reshape(n_bodies, 7).copy()
        assert np.isfinite(poses).all(), "non-finite pose in binary state frame"
        (meta_len,) = struct.unpack_from("<I", raw, meta_off)
        assert meta_off + 4 + meta_len == len(raw)
        meta = json.loads(raw[meta_off + 4 :].decode("utf-8"))
        self.poses = poses
        self.meta = meta
        return "state"

    def wait_scene(self, pred, seconds: float = 10.0) -> dict:
        end = time.time() + seconds
        while time.time() < end:
            if self.scene is not None and pred(self.scene):
                if self.meta is not None:
                    return self.scene
            kind = self.read(timeout=max(0.5, end - time.time()))
            if kind == "state" and self.scene is not None and pred(self.scene):
                return self.scene
        raise AssertionError(
            f"timed out waiting for scene; last project={self.scene and self.scene.get('project')}"
        )

    def wait_state(self, pred, seconds: float = 6.0) -> dict:
        end = time.time() + seconds
        while time.time() < end:
            kind = self.read(timeout=max(0.5, end - time.time()))
            if kind == "state" and self.meta is not None and pred(self.meta):
                return self.meta
        raise AssertionError(f"timed out waiting for state; last meta={self.meta}")


def test_live_projects_redirects_and_binary_stream(live_url):
    with httpx.Client(timeout=5) as http:
        r = http.get(f"{live_url}/api/projects")
        assert r.status_code == 200
        body = r.json()
        assert body["active"] == "talon"
        assert [p["id"] for p in body["projects"]] == list(ALL_PROJECTS)
        assert set(PROJECT_MAP) == set(ALL_PROJECTS)

        for legacy_path, expected_loc in (
            ("/hardware.html", "/?project=personal"),
            ("/personal.html", "/?project=personal"),
            ("/amazing.html", "/?project=amazing-hand"),
        ):
            redir = http.get(f"{live_url}{legacy_path}", follow_redirects=False)
            assert redir.status_code == 302, f"{legacy_path} returned {redir.status_code}"
            assert redir.headers["location"] == expected_loc

    client = BinClient(live_url)
    try:
        scene = client.scene
        assert scene is not None
        assert scene["project"] == "talon"
        assert scene["capabilities"]["desk"] is True
        assert client.poses is not None and client.poses.shape == (len(scene["bodies"]), 7)
        assert client.meta is not None
        assert len(client.meta["q"]) == len(scene["joints"])

        with httpx.Client(timeout=5) as http:
            mb = http.get(f"{live_url}/meshes.bin?v={scene['v']}")
            assert mb.status_code == 200
            parsed = parse_msh2(mb.content)
            needed = scene_mesh_ids(scene)
            assert needed and needed <= set(parsed.keys())
    finally:
        client.close()


def test_live_project_switching_and_hand_controls(live_url):
    client = BinClient(live_url)
    try:
        with httpx.Client(timeout=10) as http:
            # Verify switching across all 4 projects:
            # talon -> hand20 (WS) -> personal (HTTP) -> amazing-hand (WS) -> talon (HTTP)
            transitions = [
                ("hand20", "ws"),
                ("personal", "http"),
                ("amazing-hand", "ws"),
            ]

            for pid, via in transitions:
                if via == "ws":
                    client.send("select", project=pid)
                else:
                    resp = http.post(f"{live_url}/api/select", json={"project": pid})
                    assert resp.status_code == 200
                    assert resp.json() == {"active": pid}

                scene = client.wait_scene(lambda s, pid=pid: s["project"] == pid, seconds=10.0)
                assert scene["project"] == pid
                assert scene["capabilities"] == {
                    "desk": False,
                    "ik": False,
                    "objects": False,
                    "mac": False,
                }
                assert len(scene["joints"]) > 0
                assert len(scene["poses"]) > 0
                assert len(scene["cameras"]) > 0
                assert http.get(f"{live_url}/api/projects").json()["active"] == pid

                # Validate MSH2 bundle for this project covers all scene mesh geoms.
                mb = http.get(f"{live_url}/meshes.bin?v={scene['v']}")
                assert mb.status_code == 200
                parsed = parse_msh2(mb.content)
                needed = scene_mesh_ids(scene)
                if pid != "hand20":
                    assert needed, f"expected mesh geoms for {pid}"
                assert needed <= set(parsed.keys())

                # Pose command moves joints cleanly.
                q0_before = np.asarray(client.meta["q"], dtype=float)
                pose_name = HAND_TEST_POSES[pid]
                assert pose_name in scene["poses"]
                client.send("pose", name=pose_name)
                meta_pose = client.wait_state(
                    lambda m, q0=q0_before: float(np.abs(np.asarray(m["q"]) - q0).max()) > 5.0,
                    seconds=5.0,
                )
                assert np.isfinite(meta_pose["q"]).all()

                # Single-joint command moves joint 0 cleanly toward target.
                j0 = scene["joints"][0]
                cur0 = float(client.meta["q"][0])
                span = j0["max"] - j0["min"]
                mid = 0.5 * (j0["min"] + j0["max"])
                target0 = j0["max"] - 0.15 * span if cur0 <= mid else j0["min"] + 0.15 * span
                client.send("joint", i=0, v=target0)
                meta_j0 = client.wait_state(
                    lambda m, c0=cur0, t0=target0: abs(m["q"][0] - t0) < abs(c0 - t0) - 3.0,
                    seconds=5.0,
                )
                assert np.isfinite(meta_j0["q"]).all()

                # Option toggle emits an updated scene with bumped version and changed geoms.
                opt_key, toggle_val, expected_sign = HAND_OPTIONS[pid]
                v_before = scene["v"]
                geoms_before = scene_geom_count(scene)
                client.send("option", key=opt_key, value=toggle_val)
                updated = client.wait_scene(
                    lambda s, vb=v_before, pid=pid: s["project"] == pid and s["v"] > vb,
                    seconds=5.0,
                )
                opt_entry = next(o for o in updated["options"] if o["key"] == opt_key)
                assert opt_entry["value"] is toggle_val
                geoms_after = scene_geom_count(updated)
                assert (geoms_after - geoms_before) * expected_sign > 0

                # Restore option so subsequent runs or inspection stay clean.
                v_mid = updated["v"]
                client.send("option", key=opt_key, value=not toggle_val)
                restored = client.wait_scene(
                    lambda s, vm=v_mid, pid=pid: s["project"] == pid and s["v"] > vm,
                    seconds=5.0,
                )
                assert scene_geom_count(restored) == geoms_before

            # Switch back to talon via HTTP and verify desk capabilities + /api/state tip.
            resp = http.post(f"{live_url}/api/select", json={"project": "talon"})
            assert resp.status_code == 200
            assert resp.json() == {"active": "talon"}
            talon_scene = client.wait_scene(lambda s: s["project"] == "talon", seconds=10.0)
            assert talon_scene["capabilities"]["desk"] is True

            st = http.get(f"{live_url}/api/state")
            assert st.status_code == 200
            state_json = st.json()
            assert "tip" in state_json and len(state_json["tip"]) == 3
            assert np.isfinite(state_json["tip"]).all()
    finally:
        client.close()
