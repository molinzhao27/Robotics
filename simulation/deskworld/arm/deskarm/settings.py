"""Simulation priors only. These gains and torque clamps are not firmware settings."""

import numpy as np

from .geometry import ROOT, inverse

XML = ROOT / "sim/deskarm.xml"
DT = 0.002
SUBSTEPS = 10
PERIOD = DT * SUBSTEPS
KP = np.array([58.0, 75.0, 62.0, 36.0, 9.0, 3.5])
KV = np.array([2.65, 3.7, 1.8, 0.43, 0.105, 0.043])
CAP = np.array([1.15, 2.1, 1.65, 0.92, 0.32, 0.11])
SPEED = np.array([1.35, 1.05, 1.35, 1.6, 1.7, 2.0])
HOME = inverse(200.0, 0.0, 70.0, width=24.0)
