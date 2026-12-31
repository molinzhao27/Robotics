# Plate 443 Motion Audit — Relocatable Offline Verification Kit (`verification/plate443`)

This directory carries the sealed, byte-intact verification artifacts from the canonical **HAND20 R120 L8** (`-120°` roll, `+8°` seat cant) 443-part Plate motion audit (`skeleton_sha256 = f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e`, `wire_stamp = 0ba8aacb2a20a409`, `method = 380b0c7f40708381fb2e24d090f6abd2419626435a3d613bd8bddb76a1e90b6e`, `scene = 2d0cb03c31f15ee5a79765d615679eb83c4164d2dcf0cc0dc676d9238eb5ab6e`).

The two Plate native tables (`slim/architecture/motion_inventory.json` `70651fc6…` and `slim/architecture/motion_allowlist.json` `fe3359d2…`) live in `slim/architecture/` and are not duplicated here.

## Safety Scope & Visible Holds (No Motor Approval)
- **Nominal CAD geometry only (`motor_approval: false`):** No tolerance, bending, play, wear, thermal change, torque, or control-error qualification.
- **Blocked direct fist shortcuts (all 6 collide at the 75% sample):** Direct shortcuts to `fist` are blocked in the audit and remain visibly blocked in `signed443.json` (`14` negative controls blocked). Always use `via_fold` staging and the named terminal pad permissions only.
- **Wire bounds are sampled estimates:** Solved quasi-static wire shapes with wire speed measured every `0.5°` × `1.25`; not a continuous swept-volume proof.
- **Plate cover only:** Seam and Pearl skins are not covered.

## Direct Dependencies
- Integrated R120 L8 `hand20` source tree containing:
  - `slim/architecture/motion_inventory.json` (`70651fc6d7816723a3a92538cdae4f7d8f4bb44651e0ae6941eda622ed2d14db`)
  - `slim/architecture/motion_allowlist.json` (`fe3359d2205c80b3e2556978fe1a6f6bceed13c7149ad5b3464f218adfc34f06`)
  - `slim/architecture/motion_guard.py` (`0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9`)
  - `tools/working_program/` and `verification/working416/` (for `targets.json`, `round_ok.json`, `reach256.{targets,confirmed,profile_poses}.json`)
- For full export reconciliation (`plate_verify.py`): the neutral 443 mechanical export directory `<PLATE_DIR>` (`manifest.json` `a74cb659…`, `assembly.step` `5785cd47…`, `assembly.glb` `d33e9e51…`, and STLs).

## Offline Verification Commands (Run from `<REPO_ROOT>/hand20`)

### 1. Offline Integrity & Native Readback (No Exports Required)
```sh
# Check byte-for-byte integrity of all carried proof files
(cd verification/plate443 && sha256sum -c SHA256SUMS)
(cd verification/plate443/original_hinges && sha256sum -c ../operators/inherited.sha256)

# Verify native allowlist & staged readback (all 44 moves / 88 directions)
python3 -B -c '
from slim.architecture import motion_guard as G
a = G.allowlist()
assert len(a["moves"]) == 44 and all(m["verdict"] == "clear" for m in a["moves"].values())
assert G.staged_move("rest", "fist")["guard"]["verdict"] == "clear"
assert G.staged_move("contact_ring", "open", fan="personal")["reversed"] is True
print("PLATE443_NATIVE_READBACK_OK", a["method_sha256"], a["scene_sha256"])
'
```

### 2. Full Receipt & Export Reconciliation (With Supplied Neutral 443 Export `<PLATE_DIR>`)
```sh
PYTHONPATH="$PWD" PYTHONDONTWRITEBYTECODE=1 \
python3 -B verification/plate443/operators/plate_verify.py \
  --scene <PLATE_DIR> \
  --proof verification/working416 \
  --save verification/plate443 \
  --receipt-sha e13f7d43bf224e8e04ee02d80a4548fd29f375f1c5794bf7a4aec4b08221b3a6
```
See `REPLAY.md` and `RESULTS.md` in this directory for the full audit procedure and measured witnesses.
