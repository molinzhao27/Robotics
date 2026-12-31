# Can the middle Plate fingernail be held without adhesive?

**Research only. Answer: no, not by hidden shape alone.** One keyed nail was drawn as a proof. It holds the free edge, but nothing castable and printable holds the cuticle end. Nothing here feeds a build. Nothing has been printed, cast or pulled. The adhesive question and the hardware hold in `qualification/nail_retention` stay open.

Live source: `slim/mechanical_digits.py`, same nail as `97ed7aab`. All sizes in mm, drive-local, Y runs cuticle (10.1) to free edge (25.5).

## Concepts

Rules used: rubber floor over the hard tip at least 0.50, rubber over or between hidden features at least 0.40, printed features one 0.42 line, 45 degree print starts, cast plus print error 0.15 (assumed).

| Concept | What limits it | Result |
|---|---|---|
| Blind pocket in the nail | 0.82 nail less 0.42 skin less 0.42 ledge leaves about 0 | Impossible hidden. A through hole would show |
| T-rail under the centre | Rubber over the rail head is 0.30 at Y 14.5 and gone from Y 19 | Fits only Y 10.7 to 13.6, less the 45 degree start. With 0.15 error 0.5 of length is left |
| Groove in the nail edge | Shoulder edge wall is already about 0.32 to 0.44 across | Impossible on the shoulders. At most 0.41 and 0.47 mm² per side near the cuticle, with every wall at its limit |
| **Outward hook under the skin** (proof) | Skin and hard tip pinch it out from Y 10 to 20 | About 2.4 and 3.0 mm² possible per side at the free edge, 0 at the cuticle and shoulders |

The zero is not caused by strict print rules. With the overhang rule removed the cuticle gains at most 0.54 and 0.39 mm². Cutting both the floor to 0.40 and the skin to 0.30 gives 0.37 and 0.34.

## Proof part

Two hooks, 0.32 mean reach, run beside the free edge from Y 21.0 to 25.1. They only add material below the nail edge. The centre of the free edge stays all rubber. The nail is cast in place.

| Check | Nominal |
|---|---|
| Outer shape, hard-tip pocket, nail walls | Unchanged (outer within 0.045 mesh noise, same as the control) |
| Hook to hard tip | 0.69 (plain nail 0.68) |
| Thinnest rubber floor / skin at the hooks | 0.575 / 0.405 |
| The same after 0.15 error | **0.425 / 0.255, fails** |
| Print on edge, cuticle down | No new line starting in air. A 0.42 line misses 0.6 mm² at the hook ends; a 0.50 line does not fit |
| Split mould, straight X pull | No undercut between mould and part once the nail is cast in |

**Hold, estimate only** (assumed rubber shear modulus 0.55 to 1.3 MPa, no bond, no tear): free edge about 2 to 4 N, cuticle about 0.2 to 0.5 N. Lifting the cuticle is the way it would come off.

**Insertion and removal.** Cast in, there is no insertion step. Taking the nail out shears the lips by about their own thickness, so treat it as one use. Snapping it into a finished cup would need a separate seat mould whose plug has the same hooks trapped in rubber, so that route is not proposed.

**Flex.** The nail is stiff and the cup is not. Each bend or squeeze works the free cuticle end, which has no hook.

**Side effects not solved.** Casting in fills the 0.08 side gap and the tape gap with rubber, so the fine shadow line round the nail would go. Not worked out: holding the nail in the mould, rubber flash on its face, and pulling the mandrel bead past a nail that no longer moves.

## Run

From `hands/hand20`, one stage at a time, each cached in `--out` (parts takes about 2 min, cup 1 min, the rest seconds):

```bash
python verification/nail_key/study.py parts --out DIR   # then key cup gates limit bounds make draw export verdict
python -m unittest verification.nail_key.test_nail_key
```

`verdict` exits 1 today, by design: the tolerance floor and the cuticle end both fail.
