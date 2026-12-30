"""Talon kinematics, direct drives and the spring-loaded MuJoCo keypad."""

import mujoco as mj
import numpy as np
import pytest

from deskarm.geometry import (
    EXAMPLE,
    GAP_MAX,
    GAP_MIN,
    HIGH,
    LOW,
    NAMES,
    POKE,
    ROUND_RADIUS,
    frames,
    gap,
    inverse,
    opening_angle,
    tcp,
)
from deskarm.keypad import SwitchRig, press
from deskarm.plant import Plant
from deskarm.reach import (
    OPEN,
    Z_GRIP,
    at,
    exercise,
    station,
    trajectory,
    transfer_lean,
)
from deskarm.settings import CAP, HOME, PERIOD, SPEED


@pytest.fixture(scope="module")
def plant():
    return Plant(audit=True)


def test_frame_equivalence(plant):
    rng = np.random.default_rng(102)
    for q in [HOME, EXAMPLE, LOW, HIGH, *rng.uniform(LOW, HIGH, size=(10, 6))]:
        plant.reset(q=q)
        for name, pose in frames(q).items():
            body = plant.d.body(name)
            np.testing.assert_allclose(1000 * body.xpos, pose[:3, 3], atol=2e-5)
            np.testing.assert_allclose(body.xmat.reshape(3, 3), pose[:3, :3], atol=1e-7)
        np.testing.assert_allclose(plant.tcp, tcp(q), atol=2e-5)


@pytest.mark.parametrize(
    "radius,height,bearing,width,offset,lean",
    [
        (130, 17.8, -70, 22.35, 0, -26),
        (300, 18, -60, 2, -7, 0),
        (350, 70, 45, 48, 7, 0),
        (400, 38, 0, 24, 0, 0),
        (450, 18, 70, 22.35, 0, 0),
        (500, 70, -70, 38.5, 0, 20),
    ],
)
def test_station_round_trip(radius, height, bearing, width, offset, lean):
    q = station(radius, height, bearing, width, offset, lean)
    angle, tilt = np.radians([bearing, lean])
    radial = np.array([np.cos(angle), np.sin(angle), 0])
    across = np.array([-np.sin(angle), np.cos(angle), 0])
    np.testing.assert_allclose(
        tcp(q), radius * radial + offset * across + [0, 0, height], atol=1e-8
    )
    hand = frames(q)["hand"]
    np.testing.assert_allclose(hand[:3, 1], across, atol=1e-9)
    np.testing.assert_allclose(hand[:3, 0], np.sin(tilt) * radial - [0, 0, np.cos(tilt)], atol=1e-9)
    assert gap(q[-1]) == pytest.approx(width)


def test_close_approach_frame():
    # The offset open claw yaws slightly past the target. The centered
    # pinch brings the closing axis back across the cube without rolling.
    q = station(80, Z_GRIP, -70, OPEN, -7, -26)
    yaw = np.radians(-70) + np.arctan2(-7, 80)
    np.testing.assert_allclose(tcp(q), [*at(80, -70, -7), Z_GRIP], atol=1e-8)
    np.testing.assert_allclose(frames(q)["hand"][:3, 1], [-np.sin(yaw), np.cos(yaw), 0])
    assert q[4] == 0


@pytest.mark.parametrize("outward", [False, True])
def test_nested_transfer(plant, outward):
    np.testing.assert_allclose(plant.m.opt.gravity, [0, 0, -9.81])
    assert plant.m.neq == 0

    def check_pose(phase, q, plant):
        assert np.all((q > LOW) & (q < HIGH))
        np.testing.assert_allclose(plant.setpoint, q, atol=1e-9)
        assert np.degrees(q[1:4].sum()) == pytest.approx(-116)

    result = exercise(plant, 80, -70, outward=outward, record=check_pose)
    assert result["success"] and result["held"], result
    assert result["lean_deg"] == -26 and result["transfer_station_mm"] == 300
    assert result["travel_mm"] == 70 and result["object_g"] == 7
    assert not result["incidents"] and not result["saturated_ticks"]
    assert result["lost_pad_ticks"] == 0 and result["min_carry_mm"] > 50
    assert result["min_margin_deg"] > 0
    np.testing.assert_allclose(plant.block[:2], at(80, -70) if outward else [300, 0], atol=3)


def test_lean_selection():
    assert transfer_lean(130) == -26
    assert transfer_lean(130, -25) == -25
    assert transfer_lean(130, 0) == 0
    assert transfer_lean(185) == transfer_lean(450) == 0
    assert transfer_lean(500, 20) == 20
    _, q = next(trajectory(130))
    assert np.degrees(q[1:4].sum()) == pytest.approx(-116)


def test_reject_unreachable_close_transfer():
    with pytest.raises(ValueError, match="shoulder"):
        next(trajectory(60))
    with pytest.raises(ValueError, match="shoulder"):
        next(trajectory(80, lean=0, outward=True))
    with pytest.raises(ValueError, match="elbow"):
        station(80, Z_GRIP, 0, 24, lean=0)
    with pytest.raises(ValueError, match="pitch"):
        next(trajectory(130, lean=-40))
    with pytest.raises(ValueError, match="yaw"):
        next(trajectory(80, bearing=-80))
    for radius in (0, -80, np.inf, np.nan):
        with pytest.raises(ValueError, match="Radius"):
            next(trajectory(radius))


def test_reject_infeasible(plant):
    for xyz in [(0, 0, 0), (500, 0, 100), (np.nan, 0, 10), (-300, 0, 14)]:
        with pytest.raises(ValueError):
            inverse(*xyz)
    for width in (GAP_MIN - 1, GAP_MAX + 1, np.inf):
        with pytest.raises(ValueError):
            inverse(300, 0, 70, width=width)
    for invalid in [[0] * 5, [np.nan] * 6, [0] * 7]:
        with pytest.raises(ValueError):
            plant.tick(invalid)


def test_direct_drives_and_limits(plant):
    m = plant.m
    assert m.nu == len(NAMES) == 6
    for i, name in enumerate(NAMES):
        assert m.actuator(name).id == m.joint(name).id == m.actuator_trnid[i, 0] == i
        assert m.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT
        assert m.actuator_gear[i, 0] == 1
    assert m.jnt_limited[:6].all()
    assert m.actuator_ctrllimited.all()
    assert m.actuator_forcelimited.all()
    np.testing.assert_allclose(m.jnt_range[:6], np.column_stack((LOW, HIGH)), atol=1e-9)
    np.testing.assert_allclose(m.actuator_ctrlrange, m.jnt_range[:6])
    np.testing.assert_allclose(m.actuator_forcerange, np.column_stack((-CAP, CAP)))

    for stop, direction in [(LOW, -1), (HIGH, 1)]:
        plant.reset()
        plant.tick(stop + direction)
        np.testing.assert_allclose(plant.setpoint, HOME + direction * SPEED * PERIOD)
        plant.reset(q=stop - direction * SPEED * PERIOD / 2)
        plant.tick(stop + direction)
        np.testing.assert_allclose(plant.setpoint, stop)


def test_fixed_tip_and_hook_gap(plant):
    fixed = (frames(HOME)["hand"] @ [*POKE, 1])[:3]
    for width in np.linspace(GAP_MIN, GAP_MAX, 32):
        q = HOME.copy()
        q[-1] = opening_angle(width)
        plant.reset(q=q)
        np.testing.assert_allclose(plant.d.site("poke").xpos * 1000, fixed, atol=2e-5)
        centers = plant.d.site("hook_tip").xpos - plant.d.site("fixed_tip").xpos
        assert 1000 * np.linalg.norm(centers) - 2 * ROUND_RADIUS == pytest.approx(width, abs=1e-6)
        assert plant.width == pytest.approx(width, abs=1e-6)


def test_keypad():
    rig = SwitchRig()
    mj.mj_resetDataKeyframe(rig.m, rig.d, 0)
    np.testing.assert_allclose(rig.d.ctrl, rig.setpoint, atol=1e-8)
    assert rig.width == pytest.approx(24.0, abs=1e-6)
    for key in range(1, 36):
        result = press(rig, key)
        assert result["success"], result
        assert result["touches"] == [key] and result["neighbor_mm"] == 0
        assert 1.5 <= result["max_travel_mm"][key - 1] < 2.0
        assert max(result["returned_mm"]) < 0.05
    for key in (0, 36):
        with pytest.raises(ValueError):
            press(rig, key)
