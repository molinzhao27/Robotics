import json
import warnings

import mujoco as mj
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env

from deskworld import record
from deskworld.data import CHUNK, MOMENTS, Windows
from deskworld.env import FRAME, KEY_NAMES, LIMIT, TASKS, Desk, WornWorld, project
from deskworld.randomize import (
    HELD,
    HELD_HUE,
    MOVABLE,
    PATTERNS,
    RADIUS,
    RANGES,
    can_hold,
    can_press,
    footprint,
    on_desk,
    reserved,
    sample,
)
from deskworld.scene import Layout, clears_base, on_laptop
from deskworld.world import pose_of


def random_run(env, seed, steps=25):
    obs, info = env.reset(seed=seed)
    rng, out = np.random.default_rng(seed), [(obs, info)]
    for _ in range(steps):
        obs, _, _, _, info = env.step(rng.uniform(-1, 1, 6).astype(np.float32))
        out.append((obs, info))
    return out


def same(a, b):
    """Equal, but for the shade or two by which a graphics card may round one picture twice."""
    if a.dtype == np.uint8:
        off = np.abs(a.astype(int) - b)
        return off.mean() < 0.1 and np.quantile(off, 0.999) <= 8
    return np.array_equal(a, b)


def test_gymnasium_checker():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        warnings.filterwarnings("ignore", message=".*render.*")
        check_env(Desk("press", images=False), skip_render_check=True)


@pytest.mark.parametrize("task", TASKS)
def test_same_seed_same_everything(task):
    a, b = (random_run(Desk(task), 5, 8) for _ in range(2))
    for (o1, i1), (o2, i2) in zip(a, b):
        assert all(same(np.asarray(o1[k]), np.asarray(o2[k])) for k in o1)
        assert all(np.array_equal(i1["labels"][k], i2["labels"][k])
                   for k in i1["labels"])


def test_pictures_do_not_change_the_physics():
    a, b = random_run(Desk("play"), 3), random_run(Desk("play", images=False), 3)
    assert all(np.array_equal(x[1]["labels"]["joints"], y[1]["labels"]["joints"])
               for x, y in zip(a, b))


def test_unreachable_is_flagged_and_changes_nothing():
    env = Desk("play", images=False)
    env.reset(seed=0)
    for _ in range(40):
        before = env.pose.copy()
        _, _, _, _, info = env.step([1, 0, 1, 0, 0, 0])
        if not info["reachable"]:
            break
    assert not info["reachable"] and np.array_equal(env.pose, before)
    assert not env.step([np.nan] * 6)[4]["reachable"]


def test_a_step_moves_the_commanded_pose_by_the_action():
    env = Desk("play", level=0, images=False)
    env.reset(seed=1)
    before, action = env.pose.copy(), np.array([0.2, -0.2, 0.2, 0.1, 0.1, 0.1])
    env.step(action)
    assert np.allclose(pose_of(env.world.setpoint) - before, action * LIMIT, atol=0.03)


def test_observation_has_no_hidden_state():
    """Constant motor error must show up in the labels and not in what the encoders say."""
    w = WornWorld(Layout(objects=()))
    w.set_motors(offset_deg=[2, 0, 0, 0, 0, 0])
    w.reset()
    for _ in range(20):
        w.tick(w.setpoint)
    assert abs(np.degrees(w.q[0] - w.setpoint[0]) - 2) < 0.1
    assert abs(np.degrees(w.encoders[0] - w.setpoint[0])) < 0.3


def test_motor_faults_act_between_command_and_joint():
    def yaw_after(ticks, **faults):
        w = WornWorld(Layout(objects=()))
        w.set_motors(**faults)
        w.reset()
        goal = w.setpoint + [0.3, 0, 0, 0, 0, 0]
        for _ in range(ticks):
            w.tick(goal)
        return np.degrees(w.q[0])

    good = yaw_after(6)
    assert yaw_after(6, delay_ticks=3) < good - 2
    assert yaw_after(6, speed=[0.7] * 6) < good - 1
    assert abs(yaw_after(80) - yaw_after(80, backlash_deg=[1] * 6) - 0.5) < 0.05


def valid(s, task):
    assert on_desk(s) and clears_base(s)
    for i, o in enumerate(s.objects):
        r = RADIUS[o.kind] * o.scale
        assert not on_laptop(s, o.xy, r)
        assert np.hypot(*(footprint() - o.xy).T).min() > r
        for p in s.objects[:i]:
            assert np.hypot(o.xy[0] - p.xy[0], o.xy[1] - p.xy[1]) > r + RADIUS[p.kind] * p.scale
    if task == "move":
        assert any(o.kind in MOVABLE for o in s.objects)


def test_500_scenes_are_valid_and_training_never_draws_held_out_values():
    for i in range(500):
        rng, task = np.random.default_rng(i), TASKS[i % 3]
        held = HELD if i % 5 == 0 else ()
        s, look = sample(rng, 1.0, held, task)
        valid(s, task)
        assert reserved(*s.mac_xy, s.mac_yaw) == bool(held)
        assert look["pattern"] in PATTERNS["test" if held else "train"]
        values = dict(lid_deg=np.degrees(s.lid), light_azimuth=look["light"]["azimuth"])
        for name, x in values.items():
            low, high = RANGES[name][3]
            assert (low - 1e-4 <= x <= high + 1e-4) == bool(held), name
        for o in s.objects:
            low, high = RANGES["object_scale"][3]
            assert (low <= o.scale <= high) == bool(held)
            hue = __import__("colorsys").rgb_to_hsv(*o.rgba[:3])[0]
            assert (HELD_HUE[0] - 0.01 <= hue <= HELD_HUE[1] + 0.01) or not held


def test_built_scenes_start_clean_with_a_reachable_goal():
    for i in range(24):
        env = Desk(TASKS[i % 3], images=False)
        _, info = env.reset(seed=i)
        assert not info["bad_contact"] and not info["success"]
        lab = info["labels"]
        assert not lab["contact"].any()
        if env.task == "press":
            assert can_press(env.world, env.goal["key"])
        if env.task == "move":
            for spot in (lab["object"][:2], env.goal["xy"]):
                assert can_hold(env.world, env.world.layout.obj(env.goal["object"]).kind, spot)
        env.close()


def test_training_and_held_out_look_different():
    colours = []
    for held in ((), ("look",)):
        shots = []
        for seed in range(6):
            env = Desk("play", held=held)
            shots.append(env.reset(seed=seed)[0]["front"].astype(float))
            env.close()
        colours.append(shots)
    gaps = [np.abs(a - b).mean() for a, b in zip(*colours)]
    assert min(gaps) > 5
    for shot in colours[0] + colours[1]:
        assert 25 < shot.mean() < 215 and (shot > 252).mean() < 0.2


def test_labels_point_at_the_right_pixels():
    """Compare with a segmentation picture from MuJoCo's own renderer."""
    checked = 0
    for seed in range(8):
        env = Desk(TASKS[seed % 2], images=False)
        obs, info = env.reset(seed=seed)
        w, lab = env.world, info["labels"]
        w.m.vis.quality.offsamples = 0  # smoothed edges would blend the ids of two shapes
        with mj.Renderer(w.m, FRAME, FRAME) as r:
            r.enable_segmentation_rendering()
            for c, name in enumerate(env.cameras):
                r.update_scene(w.d, name)
                seg = r.render()
                spot, body = (("key", f"key:{env.goal['key']}") if env.task == "press"
                              else ("object", env.goal["object"]))
                for i, b in ((0, "hand"), (1 if env.task == "press" else 2, body)):
                    if not lab["seen"][c, i]:
                        continue
                    u = lab[f"{'poke' if i == 0 else spot}_uv"][c] * FRAME
                    x, y = np.clip(u.astype(int), 3, FRAME - 4)
                    patch = seg[y - 3 : y + 4, x - 3 : x + 4]
                    geoms = patch[..., 0][patch[..., 1] == mj.mjtObj.mjOBJ_GEOM]
                    assert w.m.body(b).id in w.m.geom_bodyid[geoms], (seed, name, b)
                    if i:  # not just somewhere on it: the middle
                        ys, xs = np.nonzero(np.isin(seg[..., 0], np.flatnonzero(
                            w.m.geom_bodyid == w.m.body(b).id)))
                        assert np.hypot(xs.mean() - x, ys.mean() - y) < 25
                    checked += 1
                # The tip crop is found from encoders and calibration, yet must contain the tip.
                x, y = (lab["poke_uv"][c] - obs["crop"][c]) * FRAME
                assert 40 < x < 184 and 40 < y < 184 or (lab["poke_uv"][c] < 0.12).any() or (
                    lab["poke_uv"][c] > 0.88).any()
        env.close()
    assert checked > 15


def test_project_matches_a_hand_calculation():
    # A camera 1 m above the desk with a 90 degree view shows 1 m to either side.
    uv = project(((0, -1e-9, 1.0), (0, 0, 0), 90.0), [[500, 0, 0], [0, 500, 0]])
    assert np.allclose(uv, [[0.75, 0.5], [0.5, 0.25]], atol=1e-3)


@pytest.fixture(scope="module")
def recording(tmp_path_factory):
    out = tmp_path_factory.mktemp("shards")
    run = dict(arm=record.STAMP["arm"], variant=record.STAMP["variant"], task="mix", level=1.0,
               held=[], seed=7)
    small = run | dict(episodes=4)
    with record.pool_of(3) as pool:  # the rest leave pictures out to save time
        jobs = [pool.submit(record.record_shard, out, 0, small)] + [
            pool.submit(record.record_shard, out, n, run | dict(episodes=14, pictures=False))
            for n in (1, 2)]
        [job.result() for job in jobs]
    return out


def test_replay_is_exact(recording):
    with record.pool_of(3) as pool:
        rows = [r for rs in pool.map(record.replay_shard, sorted(recording.glob("*.h5")))
                for r in rs]
    assert len(rows) >= 30 and not [r for r in rows if r[1]]


def test_windows_line_up(recording):
    data = Windows(recording, images=False)
    assert {e[3] for e in data.episodes} == set(TASKS)
    for i in np.random.default_rng(0).choice(len(data), 60):
        w, (episode, t) = data[i], data.index[i]
        g, steps = data.group(episode), data.episodes[episode][2]
        real = min(CHUNK, steps - t)
        assert w["action_mask"].sum() == real and not w["action"][real:].any()
        assert np.array_equal(w["moment_mask"], t + MOMENTS <= steps)
        assert np.array_equal(w["label_tip"][-1], g["labels/tip"][min(t + CHUNK, steps)])
        if t:
            assert np.array_equal(w["past_action"][-1], g["action"][t - 1])
        # action i takes state i to i+1: the commanded pose moves by it, where it was reachable.
        pose, ok = g["obs/pose"][:], g["reachable"][t]
        moved = (pose[t + 1] - pose[t]) / LIMIT
        if ok and np.abs(w["action"][0]).max() < 0.4 and 4 < pose[t][5] < 46:
            assert np.allclose(moved, w["action"][0], atol=0.02)
        if not ok:
            assert np.allclose(moved, 0)


def test_windows_have_pictures(recording):
    data = Windows(recording)
    data.index = data.index[data.index[:, 0] < 4]
    w = data[len(data) - 1]
    assert w["images"].shape == (5, 4, 224, 224, 3) and not w["moment_mask"][1:].all()
    assert np.array_equal(w["images"][-1], w["images"][-2])  # past the end the last one repeats


def test_a_shard_does_not_depend_on_when_it_is_made(recording, tmp_path):
    import h5py
    with h5py.File(recording / "shard-00000.h5") as f:
        run = json.loads(f.attrs["run"]) | dict(episodes=2)
        record.record_shard(tmp_path, 0, run)
        with h5py.File(tmp_path / "shard-00000.h5") as again:
            for name in again:
                assert np.array_equal(f[name]["action"][:], again[name]["action"][:])
                assert dict(f[name].attrs) == dict(again[name].attrs)


def test_keys_have_stable_numbers():
    assert len(KEY_NAMES) == 78 and KEY_NAMES[0] == "esc"
