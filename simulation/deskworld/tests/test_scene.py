"""Run after every arm sync: the desk, the keys and the contact log must still make sense."""

import mujoco as mj
import numpy as np
import pytest

from deskworld.ops import lowest
from deskworld.scene import KEYS, Layout, clears_base
from deskworld.world import DESIGN, GRIP, World, hits, joints, pose_of, solve


@pytest.fixture(scope="module")
def world():
    w = World(Layout())
    yield w
    w.close()


def test_macbook_has_78_keys():
    assert len(KEYS) == 78


def test_pose_and_joints_are_inverses():
    pose = np.array([240, 60, 120, 15, -20, 30.0])
    assert np.allclose(pose_of(joints(pose)), pose, atol=0.01)


def test_nothing_touches_at_rest(world):
    world.reset()
    for _ in range(25):
        world.tick(world.setpoint)
    assert not world.bumps and not world.log


def test_laptop_may_not_sit_on_the_clamp():
    assert clears_base(Layout())
    assert not clears_base(Layout(mac_xy=(0.1, 0.0)))


def test_the_open_screen_is_solid(world):
    """If the arm could pass through the lid unnoticed, every other number would mean nothing."""
    world.reset()
    world.move_mac((0.28, 0.0), np.radians(-90))
    for x in np.linspace(200, 445, 90):
        world.tick(joints([x, 0, 90, 0, 0, 24]))
    world.move_mac(world.layout.mac_xy, world.layout.mac_yaw)
    assert any("mac_lid" in b for b in world.bumps)


def test_fingertip_outline_matches_the_mesh():
    """A redesigned fingertip has to show up here, not as claws scraping the desk."""
    w = World()
    m, d = w.m, mj.MjData(w.m)
    pads = []
    for g in (m.geom("left_pad").id, m.geom("right_pad").id):
        k = m.geom_dataid[g]
        pads.append((g, m.mesh_vert[m.mesh_vertadr[k] :][: m.mesh_vertnum[k]]))
    checked = 0
    for x in (270, 330, 390):
        for tilt in (0, 15, 30):
            for roll in (-70, 0, 45):
                try:
                    q = solve(x, 0, 60, 30, roll, tilt, tool=GRIP)[0]
                except ValueError:
                    continue
                checked += 1
                d.qpos[:6] = q
                mj.mj_kinematics(m, d)
                low = min((d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min()
                          for g, v in pads) * 1000
                assert abs(lowest(q) - low) < 0.6, (x, tilt, roll)
    assert checked >= 12


def test_the_elbow_folds_as_far_as_designed_and_no_further():
    for degrees in np.arange(np.degrees(DESIGN[0][2]), -12, 0.25):
        assert not hits(np.radians([0, 90, degrees, 0, 0, 0])), degrees
    assert hits(np.radians([0, 90, -175, 0, 0, 0])) and hits(np.radians([0, 90, 170, 0, 0, 0]))
