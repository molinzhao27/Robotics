"""Unit & geometry tests for slim.simulation.search.card_oblique."""
import numpy as np

from slim.simulation.search.card_oblique.search import (
    HELD_OUT_WORLD, TRAIN_WORLD_2MM, compute_level_wrist_orientation,
)


def test_level_wrist_orientation_gives_exact_zero_vertical_couple():
    p_ix = np.array([-18.0, 95.0, -75.0])
    p_th = np.array([-32.0, 82.0, -79.0])
    for tilt in (0.0, 15.0, 30.0):
        R, app = compute_level_wrist_orientation(p_ix, p_th, tilt_deg=tilt)
        # Orthonormal right-handed rotation
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)
        assert np.isclose(np.linalg.det(R), 1.0, atol=1e-9)
        assert np.isclose(np.linalg.norm(app), 1.0, atol=1e-9)
        # Opposing pinch vector maps strictly to world +X => exact zero vertical couple dZ == 0.0!
        dp_w = R @ (p_ix - p_th)
        assert dp_w[0] > 0.0
        assert abs(dp_w[1]) < 1e-9
        assert abs(dp_w[2]) < 1e-9


def test_train_and_heldout_world_offsets_are_disjoint():
    tr = {off for _, off in TRAIN_WORLD_2MM}
    ho = {off for _, off in HELD_OUT_WORLD}
    assert len(tr) == 6 and len(ho) == 6
    assert tr.isdisjoint(ho)


def test_tilt0_orthogonal_carriage_steps_without_singularity():
    import mujoco as mj
    from simulation.model import xml
    from slim.simulation import grasp, inertia, rig as rigs
    from slim.simulation.search.card_oblique.search import ObliqueSpec, build_oblique_scene

    rig = rigs.load("slim")
    inertials = inertia.resolve(rig, None)
    zeros = ((0.0, 0.0, 0.0, 0.0),) * 5
    base_tr = grasp.Trial(
        name="lateral", shape="box", size_mm=(5.0, 12.0, 45.0), mass_g=32.0,
        center_mm=(0.0, 0.0, 0.0), pre=zeros, grip=zeros, digits=("index", "thumb"),
        across=False, stand_mm=0.0, geometry_id=rig.geometry_id(),
    )
    p_ix = np.array([-18.0, 95.0, -75.0])
    p_th = np.array([-32.0, 82.0, -79.0])
    R, app = compute_level_wrist_orientation(p_ix, p_th, tilt_deg=0.0)
    spec = ObliqueSpec(
        name="unit_tilt0",
        trial=base_tr,
        r_world_from_palm=tuple(tuple(float(v) for v in row) for row in R),
        approach_axis_world=tuple(float(v) for v in app),
        wrist_arrived_world_mm=(0.0, 0.0, 140.0),
        tilt_deg=0.0,
        z_grab_mm=76.0,
    )
    m = mj.MjModel.from_xml_string(xml(build_oblique_scene(rig, inertials, spec)))
    d = mj.MjData(m)
    assert m.nu == 23
    for _ in range(10):
        mj.mj_step(m, d)
    assert not np.any(d.warning.number)
