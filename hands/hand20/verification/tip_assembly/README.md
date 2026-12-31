# HAND20 Slim Plate Tip Assembly & Removal Path Verification (`verification/tip_assembly`)

Reusable rigid-body sweep diagnostic checking:
1. **Nail → Cup / Thumb Hood** insertion/removal (`+Z` dorsal, `±20°` oblique, and `30°` cuticle-first tilt).
2. **Cup / Thumb Hood → Distal Core / Pad** insertion/removal (`+Y` axial slip, `+Z` dorsal lift, and `25°` oblique).
3. **Preassembled Nail vs. Distal Core / Pad** along the same slip/lift paths.

Reports geometric bounds only (overlap volume, rigid shortfall span, minimum local opening bound); makes no unproved material, retention, or safety assumptions.

## Usage
```sh
# Integrated production source
python -m verification.tip_assembly --out .work/tip-assembly

# Scratch WIP candidate overlay (4 widened fingers + integrated thumb)
python -m verification.tip_assembly --out .work/tip-assembly --candidate-file /path/to/candidate.py --stem wip_candidate

# Fast unit tests
python -m pytest -q verification/tip_assembly
```
