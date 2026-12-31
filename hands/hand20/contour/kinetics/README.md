# `contour.kinetics` — Deterministic Contour v4.2 Force, Coupling & 3D Pinch Audit

Portable, deterministic kinetics analysis for the 20-axis J1506 HAND20 Contour hand:
- Exact world actuator positions & output axes for all 20 J1506 motors across the 5 actual Contour poses (`neutral`, `rest`, `graceful`, `fist`, `pinch_index`).
- Exact $3 \times 20$ tip Jacobians $J_{\text{tip}}(q)$ and $20 \times 20$ transmission coupling Jacobian $C(q) = \partial q_{\text{motor}} / \partial q$ (including roller coupling `r_wire`, `r_drum = 9.5 mm`, mirrored `side` spread coupling, 1:1 miter bevels, 1:1 4-bar spread, and 1:1 direct-drive thumb).
- Finite-difference verification (`< 1e-10`) and sign/scale/friction negative controls.
- Real 3D surface alignment check on posed GLB (`contour_v42_pinch_index.glb`) — never substitutes proxy contacts for achieved contact.
- Sensitivity across hypothetical design torque caps (`0.277 N·m` DIP cable, `0.35 N·m` bevel/MR106) vs weaker unknown continuous torque bounds (`0.10`, `0.15`, `0.21 N·m`), capstan friction, `25 N` pretension drag, elastic DIP compliance, and 4-orientation gravity loads.

## Run (Portable, Single-CPU)

```sh
python -m pytest -q contour/kinetics/test_kinetics.py
python -m contour.kinetics.analyze \
  --config-dir contour/layout/config \
  --glb-dir <path/to/posed-glbs> \
  --out out/
```

## Explicit Limitations & Anti-Claims
- **`pinch_index` does not close:** `pinch_index` is an approach pose with a `4.52 mm` gap between opposing tip surfaces (not a closed contact grasp).
- Static geometric Jacobian and linear-elastic tendon bounds only; **no J1506 continuous torque, thermal limit, gear fatigue, or wire friction sample has been measured**.
- `0.277 N·m` and `0.35 N·m` are hypothetical design caps, not qualified operating limits. No purchasing, payload, or hardware operating claim is made.
