"""Batched kinematics and conservative envelopes for the HAND20 reach study.

All lengths are mm. All public angles are degrees. Last axes are digit, joint,
coordinate unless explicitly flattened. No assembly, simulation or CAD imports.
"""
from __future__ import annotations

import hashlib
import importlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
DIGITS = ("index", "middle", "ring", "little", "thumb")
SOURCES = {
    "straight": "existing_mechanism_reachable",
    "spread": "measured_pose_skeleton",
    "rest": "measured_pose_skeleton",
    "curl": "measured_pose_skeleton",
    "fist": "existing_mechanism_reachable",
}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def personal_targets(path):
    """Retain only the numeric landmarks and flexion data used here."""
    data = json.loads(Path(path).read_text())
    landmarks = data["landmarks_mm"]
    ref = {}
    for pose, source in SOURCES.items():
        subset = landmarks[source][pose]
        ref[pose] = {
            "source": source,
            "tips": [subset[d]["TIP"] for d in DIGITS],
            "axes": [[subset[d].get(k) for k in (
                ("CMC", "MCP", "IP") if d == "thumb" else ("MCP", "PIP", "DIP")
            )] for d in DIGITS],
        }
    return {
        "schema": data["schema"],
        "source_sha256": sha(path),
        "order": DIGITS,
        "poses": ref,
        "curl_flex_deg": [data["pose_angles_deg"]["curl"][d][-3:] for d in DIGITS],
    }


def dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def norm(a):
    return np.sqrt(dot(a, a))


def unit(a):
    return a / np.maximum(norm(a), 1e-14)[..., None]


def angle(a, b):
    return np.rad2deg(np.arccos(np.clip(dot(a, b), -1., 1.)))


def normal(state, beta):
    """Normal on the round end, from the distal axis toward the palmar face."""
    r = np.deg2rad(beta)
    return np.cos(r) * state.distal + np.sin(r) * state.palmar


def vec_rotation(axis):
    k = np.zeros(axis.shape + (3,))
    k[..., 2, 1] = axis[..., 0]
    k[..., 0, 2] = axis[..., 1]
    k[..., 1, 0] = axis[..., 2]
    return k - k.swapaxes(-1, -2)


class Hand:
    def __init__(self, root, targets):
        self.root = Path(root).resolve()
        sys.path.insert(0, str(self.root))
        self.sk = sk = importlib.import_module("handcad.skeleton")
        if Path(sk.__file__).resolve() != self.root / "handcad" / "skeleton.py":
            raise ValueError("Incorrect skeleton import. Run each --root in a new process.")
        if sk.DIGITS != DIGITS or len(sk.JOINTS) != 20:
            raise ValueError("Expected the HAND20 five-by-four joint layout.")
        self.targets = targets
        if tuple(targets["order"]) != DIGITS:
            raise ValueError("Unexpected Personal digit order")
        self.ref = {k: np.array(v["tips"]) for k, v in targets["poses"].items()}
        self.limits = np.array([j.limits for j in sk.joints()], float).reshape(5, 4, 2)
        self.names = sk.JOINTS
        self.origins = np.array([j.origin for j in sk.joints()]).reshape(5, 4, 4, 4)
        self.axes = np.array([j.axis for j in sk.joints()]).reshape(5, 4, 3)
        self.K = vec_rotation(self.axes)
        self.K2 = self.K @ self.K
        self.lengths = np.array([sk.lengths(d) for d in DIGITS])
        self.named = {k: np.array([q[name] for name in self.names]).reshape(5, 4)
                      for k, q in sk.POSES.items()}
        neutral = sk.frames()
        self.clock = np.array([
            (neutral[j.parent] @ j.origin)[:3, :3].T @ sk.drive_frame(j.name)[:3, :3]
            for j in sk.joints()]).reshape(5, 4, 3, 3)
        self.contact = json.loads((self.root / "simulation/assumptions.json").read_text())["contact"]
        self.rad = np.array([self.contact["radius_mm"]] * 4 + [self.contact["thumb_radius_mm"]])
        self.iface = sk.CONFIG["interface"]
        self.tail = -self.iface["rear_keepout_x"][0]
        self.front = self.iface["head_limit_x"]
        self.half = self.iface["motor_length"] / 2
        self.r = self.iface["motor_diameter"] / 2
        self.head_r = self.iface["boss_diameter"] / 2
        self.ear_lo, self.ear_hi = self.iface["stator_ear_x"]
        self.bound_r = max(np.hypot(self.tail, self.r), np.hypot(self.front, self.head_r),
                           np.hypot(self.ear_hi, np.sqrt(2) * self.r))
        self.ij = np.triu_indices(20, 1)
        self.N = len(self.ij[0])
        self.seg_pairs = np.stack(self.ij, axis=-1)
        a, b = self.seg_pairs.T
        self.seg_pairs = self.seg_pairs[(a // 4 != b // 4) | (b - a > 1)]
        self.guard_pairs = np.array([(i, j) for i in range(20) for j in range(20)
                                     if i // 4 != j // 4 or j not in (i, i + 1)])
        self.travel = np.zeros((5, 4, 4))
        for j in range(4):
            for k in range(j):
                self.travel[:, j, k] = (
                    self.bound_r + norm(self.origins[:, k+1:j+1, :3, 3]).sum(axis=1)
                )

    def qmap(self, q):
        return self.sk.pose(dict(zip(self.names, np.ravel(q), strict=True)), check_limits=True)

    def fk(self, q):
        """Use the shared joint origins, signed axes and neutral output clocks."""
        rad = np.deg2rad(np.asarray(q).reshape((*np.shape(q)[:-2], 5, 4, 1, 1)))
        spins = np.eye(3) + self.K * np.sin(rad) + self.K2 * (1. - np.cos(rad))
        pos, rot = 0., np.eye(3)
        chain, drives, links = [], [], []
        for j in range(4):
            orig = self.origins[:, j]
            pos = pos + (rot @ orig[..., :3, 3:])[..., 0]
            basis = rot @ orig[..., :3, :3]
            rot = basis @ spins[..., j, :, :]
            chain.append(np.broadcast_to(pos, spins.shape[:-3] + (3,)))
            drives.append(np.broadcast_to(basis @ self.clock[:, j], rot.shape))
            links.append(rot)
        c = np.stack(chain, axis=-2)
        D = np.stack(drives, axis=-3)
        u, n = rot[..., 1], -rot[..., 2]
        tip = pos + u * self.lengths[:, -1:]
        pad = tip - u * self.rad[:, None]
        return SimpleNamespace(C=c, D=D, links=np.stack(links, axis=-3),
                               centres=c.reshape(c.shape[:-3]+(20, 3)),
                               motors=D.reshape(D.shape[:-4]+(20, 3, 3)),
                               distal=u, palmar=n, tip=tip, pad=pad)

    def check_fk(self, q):
        qmap = self.qmap(q)
        st = self.fk(q)
        sk = self.sk
        frames, tips = sk.frames(qmap), sk.tips(qmap)
        drives = np.array([sk.drive_frame(n, qmap) for n in self.names])
        return max(np.abs(st.tip - [tips[d] for d in DIGITS]).max(),
                   np.abs(st.centres - drives[:, :3, 3]).max(),
                   np.abs(st.motors - drives[:, :3, :3]).max(),
                   np.abs(st.links.reshape(20, 3, 3)
                          - [frames[n][:3, :3] for n in self.names]).max())

    def support(self, direction, basis):
        """Support relative to station centre of the full drive stack union.

        The rear cylinder includes the wiring reserve. The front cylinder
        encloses the boss, adapter and head allowance. The thin square prism
        encloses the ears at every stator clock angle.
        """
        x, y, z = np.moveaxis(np.einsum("...ij,...i->...j", basis, direction), -1, 0)
        radial = np.hypot(y, z)
        tube = np.maximum(x * self.half, -x * self.tail) + self.r * radial
        ears = np.maximum(x * self.ear_lo, x * self.ear_hi) + self.r * (abs(y) + abs(z))
        nose = np.maximum(x * self.half, x * self.front) + self.head_r * radial
        return np.maximum(np.maximum(tube, ears), nose)

    def gaps(self, state, pairs=None):
        """Guaranteed lower bounds from separating planes, for ALL station pairs.

        Positive is separated. A negative number is inconclusive and must
        not be read as penetration. Orient every axis from a toward b.
        """
        a, b = self.ij if pairs is None else pairs
        c = state.centres[..., b, :] - state.centres[..., a, :]
        R, S = state.motors[..., a, :, :], state.motors[..., b, :, :]
        x, y = R[..., 0], S[..., 0]
        v = dot(x, c)[..., None]
        w = dot(y, c)[..., None]
        directions = np.stack([c, x * np.where(v < 0, -1., 1.),
                               y * np.where(w < 0, -1., 1.), c - x * v, c - y * w], axis=-2)
        u = unit(directions)
        gap = dot(c[..., None, :], u) - self.support(u, R[..., None, :, :]) \
              - self.support(-u, S[..., None, :, :])
        return np.where(norm(directions) > 1e-10, gap, -np.inf).max(axis=-1)

    def segments(self, st):
        start = st.C.copy()
        # The thumb's opposition arm drops before spanning to its CMC.
        start[..., 4, 0, 2] = st.C[..., 4, 1, 2]
        end = np.concatenate([st.C[..., 1:, :], st.pad[..., None, :]], axis=-2)
        return start.reshape(st.centres.shape), end.reshape(st.centres.shape), np.repeat(self.rad, 4)

    def soft(self, st, seg_pairs=None, guard_pairs=None):
        """Three independent guards. Adjacent segments share a joint by design.

        1. Rounded digit segments, including all inter-digit contact.
        2. Every segment vs every drive except that segment's pivot(s).
        3. Bend-to-tip segments vs the central palm box.
        """
        p, q, r = self.segments(st)
        i, j = (self.seg_pairs if seg_pairs is None else seg_pairs).T
        sc = segment_distance(p[..., i, :], q[..., i, :], p[..., j, :], q[..., j, :]) - r[i] - r[j]
        a, b = (self.guard_pairs if guard_pairs is None else guard_pairs).T
        A, B = p[..., a, :], q[..., a, :]
        C, R = st.centres[..., b, :], st.motors[..., b, :, :]
        x = R[..., 0]
        v = closest(A - C, B - C)
        w = dot(v, x)[..., None]
        u = unit(np.stack([v, x * np.where(w < 0, -1., 1.), v - x*w], axis=-2))
        sg = np.minimum(dot((A-C)[..., None, :], u), dot((B-C)[..., None, :], u)) \
             - self.support(u, R[..., None, :, :])
        sg = np.where(norm(u) > .99, sg, -np.inf).max(axis=-1) - r[a]
        m = np.flatnonzero(np.arange(20) % 4)
        center, half = self.contact["palm_center_mm"], self.contact["palm_half_extents_mm"]
        v1, v2 = p[..., m, :] - center, q[..., m, :] - center
        sp = np.maximum(np.minimum(v1, v2), np.minimum(-v1, -v2)) - half
        sp = norm(np.maximum(sp, 0.)) - r[m]
        return sc, sg, sp

    def speeds(self, delta_deg):
        """Bound the speed in mm per unit path fraction of every stack point."""
        return np.einsum("djk,dk->dj", self.travel, np.abs(np.deg2rad(delta_deg))).ravel()


def closest(a, b):
    """Point on segment a..b closest to the origin."""
    v = b - a
    t = np.clip(-dot(v, a) / np.maximum(dot(v, v), 1e-24), 0., 1.)
    return a + t[..., None] * v


def segment_distance(a, b, c, d):
    """Closest segment points, checking the four edges and interior of [0,1]^2."""
    u, v, w = b-a, d-c, a-c
    A, B, C, D, E = dot(u, u), dot(u, v), dot(v, v), dot(u, w), dot(v, w)
    det = A*C - B*B
    inv = 1. / np.maximum(det, 1e-20)
    s, t = (B*E-C*D)*inv, (A*E-B*D)*inv
    inside = (det > 1e-13*A*C) & (s >= 0) & (s <= 1) & (t >= 0) & (t <= 1)
    gap = np.where(inside, norm(w + s[..., None]*u - t[..., None]*v), np.inf)
    for x, y in ((w, b-c), (a-d, b-d), (w, a-d), (b-c, b-d)):
        gap = np.minimum(gap, norm(closest(x, y)))
    return gap
