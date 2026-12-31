"""HAND20 Slim A4 cheek-vs-pre-attached-lead assembly & reverse-service CAD verifier (`lead_exit`).

Evaluates the electronics/wiring_schedule.md off-hand lead-attachment order on the actual 412-part
Slim mechanism using FCL collision/distance queries, realistic partial wire motion, S1 screw access,
wired cheek-removal finite-slack lock analysis, and calibrated negative controls.

First-party portable module; zero host/local paths embedded.
"""
from .analyze import run_analysis

__all__ = ['run_analysis']
