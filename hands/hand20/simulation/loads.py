"""Ideal revolute-joint reactions. These are demands, never bearing ratings."""
import mujoco as mj
import numpy as np

from handcad import skeleton as sk


class Reactions:
    def __init__(self, model):
        self.j = np.array([model.joint(k).id for k in sk.JOINTS])
        self.b = model.jnt_bodyid[self.j]
        self.roots = model.body_rootid[self.b]

    def __call__(self, m, d):
        mj.mj_rnePostConstraint(m, d)
        # MuJoCo's c-frame has world axes and its origin at the tree COM.
        wrench = d.cfrc_int[self.b]
        f = wrench[:, 3:]
        offset = d.subtree_com[self.roots] - d.xanchor[self.j]
        moment = wrench[:, :3] + np.cross(offset, f)
        axis = d.xaxis[self.j]
        axial = (axis * f).sum(axis=1)
        radial = f - axial[:, None] * axis
        bending = moment - (axis * moment).sum(axis=1)[:, None] * axis
        return np.column_stack((np.abs(axial), np.linalg.norm(radial, axis=1),
                                np.linalg.norm(bending, axis=1)))

    def gravity_error(self, m, d):
        """Independent check at a stationary, contact-free pose under gravity."""
        expected = -m.body_subtreemass[self.b, None] * m.opt.gravity
        lever = d.subtree_com[self.b] - d.xanchor[self.j]
        cross = np.cross(lever, expected)
        tilt = np.linalg.norm(np.cross(d.xaxis[self.j], cross), axis=1)
        return float(np.abs(tilt - self(m, d)[:, 2]).max())
