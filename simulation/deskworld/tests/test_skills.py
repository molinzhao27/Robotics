"""The scripted experts, on the real physics."""

import numpy as np
import pytest

from deskworld.scene import Layout, Obj
from deskworld.skills import LIMIT, move, play, press_key, type_text
from deskworld.world import World, pose_of

SPOT = {"mac_xy": (0.30, 0.06), "mac_yaw": np.radians(-25)}


@pytest.fixture(scope="module")
def desk():
    w = World(Layout(**SPOT, objects=()))
    yield w
    w.close()


def test_types_within_the_step_limits(desk):
    desk.reset()
    skill = type_text(desk, "hi there")
    try:
        while True:
            pose = next(skill)
            assert np.all(np.abs(pose - pose_of(desk.setpoint)) <= LIMIT)
            desk.step_pose(pose)
    except StopIteration as done:
        result = done.value
    assert result["ok"], result
    assert result["typed"] == ["h", "i", "space", "t", "h", "e", "r", "e"]


def test_noise_on_the_actions_is_corrected(desk):
    desk.reset()
    rng, skill = np.random.default_rng(0), type_text(desk, "cat")
    try:
        while True:
            desk.step_pose(next(skill) + rng.normal(size=6) * [1.5, 1.5, 1.0, 0.5, 0.5, 0.5])
    except StopIteration as done:
        assert done.value["typed"] == ["c", "a", "t"], done.value


def test_a_big_hidden_error_is_noticed(desk):
    """The key log has to report mistakes, or every success rate is meaningless."""
    hidden = np.radians([4, 0, 0, 0, 0, 0])
    assert not play(desk, press_key(desk, "g", see=False), offset=hidden)["ok"]
    assert play(desk, press_key(desk, "g"), offset=hidden)["ok"]


def test_says_when_a_key_is_out_of_reach():
    w = World(Layout(mac_xy=(0.60, 0.0), objects=()))
    assert play(w, press_key(w, "p"))["why"] == "out of reach or blocked"
    w.close()


@pytest.mark.parametrize("kind", ["cube", "can", "cup", "ball", "marker"])
def test_moves(kind):
    w = World(Layout(**SPOT, objects=(Obj("it", kind, (0.150, -0.200)),)))
    result = play(w, move(w, "it", (300, -220)))
    w.close()
    assert result["ok"], result


def test_refuses_a_goal_inside_the_screen():
    w = World(Layout(objects=(Obj("it", "cube", (0.19, -0.18)),)))
    lid = w.d.geom("mac_lid").xpos * 1000
    result = play(w, move(w, "it", lid[:2]))
    w.close()
    assert not result["ok"] and not result["lifted"]
