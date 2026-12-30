"""Learn a tabletop inverse policy from MuJoCo forward observations on CPU.

The sampler commands joint configurations, never calls the analytic inverse, and
retains only observations in the training region. A small ridge fit maps the
observed vertical tool pose back to six command angles. The phase sequence
in demo.py remains scripted, as does gravity compensation in the plant.
"""

from __future__ import annotations

import json
from argparse import ArgumentParser
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from .geometry import ECC, FORE, HIGH, LOW, SHOULDER, TIP, UPPER
from .plant import Plant, sample

# Features are radius, height, bearing, jaw azimuth and aperture, in mm and radians.
BOUNDS = np.array(
    [[140.0, 252.0], [7.0, 82.0], [-0.69, 0.69], [-np.pi / 4, np.pi / 4], [3.0, 40.0]]
)
DEGREE = 6


def features(values):
    # Express measured targets in the offset wrist frame. The regression
    # still learns all six joints from forward observations only.
    r, z, bearing, yaw, gap = np.moveaxis(np.asarray(values), -1, 0)
    u = r * np.cos(bearing) - ECC * np.sin(yaw)
    v = r * np.sin(bearing) + ECC * np.cos(yaw)
    rho = np.hypot(u, v)
    radius = np.sqrt(rho * rho - ECC**2)
    az = np.arctan2(v, u) - np.arcsin(ECC / rho)
    f = (np.stack([radius, z, az, yaw, gap], axis=-1) - BOUNDS.mean(1)) / np.ptp(BOUNDS, axis=1) * 2
    # A triangular basis eliminates unstable high-order cross terms.
    p = np.polynomial.chebyshev.chebvander2d(f[..., 0], f[..., 1], [DEGREE, DEGREE])
    mask = np.add.outer(np.arange(DEGREE + 1), np.arange(DEGREE + 1)).ravel() <= DEGREE
    return np.concatenate(
        (
            p[..., mask],
            f[..., 2:],
            f[..., 4:] ** 2,
            f[..., 4:] ** 3,
            f[..., 4:] ** 4,
            f[..., 4:] ** 5,
        ),
        axis=-1,
    )


@dataclass
class Policy:
    weights: np.ndarray

    def __call__(self, x, y, z, yaw, width):
        inp = np.array([np.hypot(x, y), z, np.arctan2(y, x), yaw, width])
        if (
            not np.isfinite(inp).all()
            or np.any(inp < BOUNDS[:, 0] - 1e-7)
            or np.any(inp > BOUNDS[:, 1] + 1e-7)
        ):
            raise ValueError("target outside the learned tabletop region")
        q = (features(inp[None, :]) @ self.weights)[0]
        if not np.isfinite(q).all() or np.any(q < LOW) or np.any(q > HIGH):
            raise ValueError("learned command outside joint window")
        return q

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(
            path,
            lengths=[UPPER, FORE, TIP, SHOULDER],
            ecc=ECC,
            weights=self.weights,
            bounds=BOUNDS,
            degree=DEGREE,
        )

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as f:
            w = f["weights"]
            if (
                not np.array_equal(f.get("lengths"), [UPPER, FORE, TIP, SHOULDER])
                or f.get("ecc") != ECC
                or not np.array_equal(f["bounds"], BOUNDS)
                or int(f["degree"]) != DEGREE
                or w.shape != (features(BOUNDS.mean(1)[None, :]).size, 6)
                or not np.isfinite(w).all()
            ):
                raise ValueError("incompatible tabletop policy")
            return cls(w)


def collect(plant, count, rng):
    obs, commands = [], []
    m, d = plant.m, plant.d
    for _ in range(count * 100):
        q = rng.uniform(LOW, HIGH)
        # Fix the tool normal to the desk. The remaining five coordinates vary.
        q[3] = -np.pi / 2 - q[1] - q[2]
        q[0] = rng.uniform(*BOUNDS[2])
        q[4] = q[0] - rng.uniform(*BOUNDS[3])
        if not LOW[3] < q[3] < HIGH[3]:
            continue
        d.qpos[:6] = q

        mj.mj_forward(m, d)
        x, y, z = plant.tcp
        r = np.hypot(x, y)
        if not (
            140 <= r <= 252 and 7 <= z <= 82 and x > 0 and abs(np.arctan2(y, x)) <= BOUNDS[2, 1]
        ):
            continue
        # Infer aperture from the vector between the two tip datums in
        # the hand frame. Hook angle changes the face normal as it closes.
        vec = d.site("hook_tip").xpos - d.site("fixed_tip").xpos
        lateral = d.body("hand").xmat.reshape(3, 3)[:, 1]
        width = 1000 * np.dot(vec, lateral)
        if not 3 <= width <= 40:
            continue
        obs.append([r, z, np.arctan2(y, x), np.arctan2(-lateral[0], lateral[1]), width])
        commands.append(q.copy())
        if len(commands) == count:
            return np.array(obs), np.array(commands)
    raise RuntimeError("too few valid configurations")


def fit(plant, count=6000, seed=41):
    if count < 256:
        raise ValueError("use at least 256 observations")
    rng = np.random.default_rng(seed)
    points, q = collect(plant, count, rng)
    # Mild sensor perturbations, not a calibrated noise model.
    phi = features(points + rng.normal(scale=[0.3, 0.3, 0.001, 0.001, 0.04], size=points.shape))
    w = np.linalg.solve(phi.T @ phi + 1e-4 * np.eye(phi.shape[1]), phi.T @ q)
    return Policy(w)


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("--samples", type=int, default=6000)
    p.add_argument("--seed", type=int, default=41)
    p.add_argument("--out", type=Path, default=Path("runs/tabletop.npz"))
    p.add_argument("--trials", type=int, default=20)
    args = p.parse_args()
    if args.out.suffix != ".npz" or args.trials < 1:
        p.error("use an .npz path and at least 1 trial")
    from .demo import transfer

    plant = Plant(audit=True)
    policy = fit(plant, args.samples, args.seed)
    policy.save(args.out)
    # Separate random stream and physical contact rollouts on the saved weights.
    rng = np.random.default_rng(args.seed + 1)
    loaded = Policy.load(args.out)
    results = [transfer(plant, sample(rng), loaded) for _ in range(args.trials)]
    print(
        json.dumps(
            dict(
                samples=args.samples,
                seed=args.seed,
                policy=str(args.out),
                trials=args.trials,
                successes=sum(r["success"] for r in results),
                worst_error_mm=max(r["error_mm"] for r in results),
                median_error_mm=round(float(np.median([r["error_mm"] for r in results])), 3),
                max_torques_nm=np.max([r["peak_nm"] for r in results], axis=0).tolist(),
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
