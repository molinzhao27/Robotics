# HAND20 Slim | contract s0.2 — R120 L8 Main (2026-12-31)
Sole active HAND20 main design. Baseline `handcad` and `contract.md` stay isolated as historical archives. Units mm and degrees, frames and signs unchanged. Frozen `slim/architecture/profile.json` (`065c7ac1…`, canonical `skeleton_sha256` `f73037e5…`, `slim/profile.py` `85401675…`, `slim/thumb.py` `c62b3e0c…`) carries the **R120 L8** lifted thumb carrier (`-120°` MCP seat roll, `+8°` CMC seat cant) together with Option C longer fingertips and the 12 R120 L8 named poses (`pinch == pinch_index` is the active strict contact pose from `reach256`, `open` = `open_fit`; visual `round_ok` is an independent viewer-only register `d459883d…`, NOT `pinch_index`). Canonical R120 L8 wire bank, neutral exports and sealed native inventories are present (see *Motion* and [STATUS](../../STATUS.md)).

## Active R120 L8 Main (`f73037e5…`)
**Nominal CAD only.** Nothing here is a physical test, a load rating, or a motor approval.
* **Thumb R120 L8 carrier (`thumb_cmc_yoke`):** Opposition and CMC axes/motors stay fixed. Apply `Rx(-8°)` (`seat_cant_deg = 8`) in the CMC output frame before the MCP offset, then `Ry(-120°)` (`roll = -120`) at the MCP seat. Factory root holes and seat are preserved; only **`thumb_cmc_yoke`** changes structurally into one canted, re-clocked `17-4PH H900` machined carrier (`wire_web_setback_mm = 0.65`, `web_edge_mm = 5.95`). All 15 PETG printed mechanism parts retain their same local meshes.
* **Option C fingertips with preserved reach:** Longer fingertips (**`L3` `+3.50 / +3.50 / +3.75 / +4.00 mm`** on index / middle / ring / little) while keeping all 20 J1506 driven axes, `L1`/`L2` phalanges, and palm electronics stations fixed. Finger MCP and spread bases shift proximally (`-Y`) by matching amounts (`-3.50 / -3.50 / -3.75 / -4.00 mm`), preserving neutral wrist-crease reach within `0.01 mm` (`188.465 / 198.231 / 185.246 / 154.481 mm`).
* **Coupled curl limits apply to ALL FOUR fingers:** Lengthening `L3` means the full joint-limit box corner (`MCP 95°, PIP 110°, DIP 80°`) is **no longer clear on any finger**. Live `profile.curl_gaps()` / `profile.feasible_pose()` at `MCP 95°, PIP 110°, DIP 80°`:
  - `index`: `curl_gap = -2.05 mm` → opens to `PIP 102.06° / DIP 74.22°`
  - `middle`: `curl_gap = -0.59 mm` → opens to `PIP 106.31° / DIP 77.32°`
  - `ring`: `curl_gap = -1.96 mm` → opens to `PIP 102.41° / DIP 74.48°`
  - `little`: `curl_gap = -7.18 mm` (plus `pip_derate [80, 0.5]` and `-0.38 mm` drive-box gap) → opens to `PIP 80.22° / DIP 62.61°`.
  Do not treat joint limits or `feasible_pose()` as cleared motor commands.
* **Part counts and warm-white finish:** Primary **`working`** hand has **`416` parts** (`412` bare `mechanism` plus 4 cast finger cups; thumb pad included). **`mechanical`** (Plate) has **`443` parts** (`412` bare, 4 guard screws changed from `M2×6` to `M2×8`, plus 3 palm and 28 digit covers). Warm-white `#E6E5E0` display finish (`tools.white_finish.role_map`) applies to 40 named structures and 5 pads without changing materials, processes, or hardware. **No superseded `-70°` or pre-C digest, pose gap, or clearance result is R120 L8 evidence.**

## Historical Revisions (pre-R120 L8, archived)
* **Revision 3 (pre-C historical):** Real Plate outer tip contact on Panel A fingertips (`~0.07–0.19 mm` kissing contact, lateral opposition on little). Archived; superseded by Option C + R120 L8.
* **Revision 2 (historical):** Contact poses, `hero`, and thumb CMC floor (`thumb_cmc >= 5°` while `thumb_opposition` is in `20..70°`).
* **Revision 1:** Land **Ø13.14** (gap from root to fixed bezel `0.409 mm`, wall beside holes `0.57 mm`); unified broad screen `profile.motion_warnings(q)` / `profile.feasible_pose(q)`; **MCP links are 17-4PH H900**, like the spread yokes (PIP and DIP links stay 7075-T6; see `slim/loads/README.md`).

## Changed since s0.1
1. **Thumb base and R120 L8 carrier.** Opposition centre `(-34, 21, -4)`, yaw `40°`, tilt `20°`, CMC offset `(0, 24, -10)`, CMC carrier seat cant `+8°` (`Rx(-8°)`), MCP seat roll `-120°` (`Ry(-120°)`), `thumb_cmc_yoke` in `17-4PH H900` with `0.65 mm` rear web setback and `5.95 mm` `+Z` corner.
2. **Root has a R7.3 collar** from X `9.95` to `11.20`. Wall outside each screw recess is `0.87 mm`.
3. **Screw ownership.** Finger and thumb owners supply five `M1.6×3` rotor screws per axis, and four `M1.6×4` ear screws for every seat they carry. Palm owns the five base seats and their 20 ear screws. `drives.py` holds only stator, rotor, and contacts.
4. **Wires.** Four separate wires with slip, or a compliant loop. A continuous flat ribbon cannot bend edgewise here and is ruled out.
5. **Joint limits alone allow collisions, and so does `feasible_pose(q)`.** It is a broad screen for previews and fits. Never use its result as a cleared pose or a command. See *Motion*.
6. **All four fingers hit coupled curl limits at full flex (`MCP 95°, PIP 110°, DIP 80°`)** (see *Active R120 L8 Main* above). Do not round these limits for commands.

## Finger row & thumb stations
| | Historical Baseline | Slim R120 L8 (Active) |
|---|---:|---:|
| Drive stack, local X | -12.70..+13.25 (25.95) | **-11.25..+11.20 (22.45)** |
| MCP pitch in X | 27 / 27 / 27 | **23.8 / 24.2 / 22.9** |
| Hard width at the knuckles | 106.95 | **93.8** |
| Covered, 0.6 on the two outer sides | ~108 | **95.0** |

Active R120 L8 stations (from `slim/architecture/profile.json` `065c7ac1…`, `skeleton_sha256` `f73037e5…`; spread axis `24 mm` behind MCP, fixed fan `0 / 1.0 / 2.8 / 3.1°` toward little, zero spread = relaxed hand):

| Digit | MCP / Base `[X, Y, Z]` (mm) | `L1 / L2 / L3` (mm) | Thumb Carrier / Fan |
|---|---|---|---|
| `index` | `[-31.7, 89.05, 0.63]` | `46.064 / 25.241 / 28.110` | fan `0.0°` |
| `middle` | `[-7.9, 91.26, 1.47]` | `49.956 / 27.344 / 29.687` | fan `1.0°` |
| `ring` | `[16.3, 86.49, 0.00]` | `45.778 / 25.489 / 27.607` | fan `2.8°` |
| `little` | `[39.2, 75.40, -3.68]` | `31.165 / 22.577 / 25.455` | fan `3.1°` |
| `thumb` | opp `[-34, 21, -4]` (yaw `40°`, tilt `20°`, CMC `[0, 24, -10]`) | `24.378 / 30.815 / 28.396` | **seat cant `+8°`, roll `-120°`, setback `0.65`, web edge `5.95`** |

## Drive interface (drive-local X, +X = output)
| Zone | X | Rule |
|---|---|---|
| Wire tail | -11.25..-9.55 | 1.70 total: 0.50 termination, 0.80 max wire, 0.40 running gap. Nothing bulges along X. |
| Seat plate | -1.75..0.75 | 17.8 across flats, trimmed R11.2, bore 16.1, four 1.8 holes. Metal, not printed. |
| Ears (purchased) | 0.75..2.25 | Child parts at X < 2.65 stay at radius >= 11.6. 12.0 is preferred where there is room. |
| Child inner zone | 2.65..9.95 | Radius >= 8.5. Thicken the arm inward here. |
| Metal root | 9.55..11.20 | Ø13.14 land on the rotor, R7.3 collar and neck from X 9.95. |
| Rotor screw heads | end at 11.15 | M1.6 x **3**, recess 2.65 x 0.55, 1.90 engaged, 2.2 hard limit. Measure each screw, accept 2.80 to 3.10. |

**Neck:** 14 wide and thickened inward from Y 8.5. Use `17-4PH H900` for the four spread yokes, four finger MCP links, and the canted `thumb_cmc_yoke`. Stress figures in `slim/loads/README.md` are CAD screens only, never a load release.
**Little PIP to DIP:** use the inner zone (`X > 2.65` web ~`5.6 mm`; beside ears `2.6 mm`).

## Palm limits
Checked model: mid palm X `-20..42`, Y `2..50`, **underside no lower than Z `-10.5`**. Base drive zones down to `1.6` below each tail. Wrist Z `±13.5` up to Y `4`.
* Thumb motor leans (`tilt 20°`). Tail centre is `(-31.3, 23.3, 5.8)`, top reaches Z `9.0`, right edge X `-23.8`. Opposition root bottom is about Z `-17`.
* **PCB centre is frozen at X `+3`**, bosses X `-17 / +23`, Y `19 / 29`. Four guard screws at `(-21.8, 6.3)`, `(27.8, 6.3)`, `(-21, 43.5)`, `(30, 31)`.
* In the opposition drive frame, keep `X > -1.6` open between radius `11.6` and `37` across thumb travel.

## Assembly
Build each digit off the palm, then fit it with its base motor and seat as one cartridge (fingers from the back, thumb from the palm side). `python -m slim.architecture.access` checks straight paths on the reference links:
* All 20 motors slide into their seats from `+X` in the reference geometry. Do not treat the earlier access screen as proof of every assembled tool path. Canonical R120 L8 CAD reports five CMC output counterbores clash with a `Ø3 mm` shoulder (each `0.07766 mm³`); a `Ø2.50 mm` plain T4 blade requires physical measurement and fit verification. `thumb_opposition_ear_screw_2` also intersects the assembled palm guard; assemble off palm, guard last, and remove guard for servicing. See [STATUS](../../STATUS.md).
* Behind a seat (`next-drive X < -1.75`) keep webs at least `8.9 mm` from the axis for driver clearance.
* Fit cheeks after ear screws, looms last. Do not thread a soldered trunk through a `16.1 mm` seat.

## Poses
`neutral, personal, spread, rest, open, hero, pinch, pinch_index, pinch_middle, pinch_ring, pinch_little, fist` (12 names; `pinch == pinch_index` is the active strict contact pose from `reach256`, `open` = `open_fit`; visual `round_ok` is an independent viewer-only register `d459883d…`, NOT `pinch_index`). **Kinematic targets only. Do not interpolate directly between them or export them as motor commands.** Use the audited staged paths in `slim/reach` (`slim.reach.get_path`) only while their canonical source identities match, and ask `motion_guard.staged_move` (or `tools.working_hand.motion.staged_move` for `416`) whether a move is cleared. A pinch pose is pre-contact only — it is not a grip and holds no load.

## Motion
Three levels. Only the last two say anything about clearance, and none of them approves driving a motor.

| Question | Use | What the answer means |
|---|---|---|
| Is this pose obviously wrong? | `profile.motion_warnings(q)`. `profile.feasible_pose(q)` changes a pose until that screen is quiet | A warning is a reason to reject. **No warning does not mean clear.** Joint limits, neighbouring fingers, own-drive curl (all 4 fingers), the CMC floor, and drive boxes only |
| Is this published move checked? | `motion_guard.staged_move(start, end)` (`443` Plate) or `tools.working_hand.motion.staged_move` (`416` working) | Checked only on the pinned export matching current source hashes. Raises for anything not listed or changed |
| Is this other move clear? | `motion_guard.Guard(export).check([start, ..., goal])` | `clear`, `blocked` or `unproven`. Only `clear` is accepted. A goal without its start is always `unproven` |

**An answer holds only for the files it was made from.** A full Plate export lists the hash of every project file behind its solids, poses, and wires ([motion_sources.py](motion_sources.py)). `pin` keeps the list, and `staged_move`, `allowlist`, and `Guard` compare it with the files on disk. One edit to any of them refuses every move until the next audit. To rebuild:

1. Finish CAD, canonical R120 L8 wires (`slim.wiring.simulate`), poses, and `slim.reach` waypoints matching `065c7ac1…` / `f73037e5…`. Use a full bank solve after any source/specification change. Partial `--fixed` and `--moving` modes are only for unchanged inputs: they retain arrays from the old bank while stamping the output with current source identity, so they must never be used to certify changed geometry.
2. `python -m slim.build --variant mechanical --pose neutral --final --out EXPORT` (and `tools.working_hand build` for `416`).
3. `motion_audit pin`, `run`, `write` (and `tools.working_hand.motion pin`, `run`, `write`) from the same files.

**Plate needs more curl room than the bare hand.** With the cover on, each finger keeps `motion_guard.PLATE_CURL_GAP = 2.2 mm` of `profile.curl_gaps` (bare keeps `0.55 mm`). `Guard.check`, `allowlist`, and `staged_move` enforce it. `plate_warnings(q)` and `plate_pose(q)` are the screen and repair for a slider; like other screens they never mean clear.

`motion_guard.archived_review()` shows an older audit as history. It is labelled, uses `archived_verdict`, and is never a clearance.

**Current R120 L8 motion status: sealed nominal digital evidence.** Canonical native motion inventories and sealed audits cover 443 Plate and 416 Working (44 native routes each, plus 12 display-only Working routes via the offline program). The wire-bank stamp is `0ba8aacb2a20a409`; identity validation must still pass on current files before any use. The sealed producer and current cover-source difference are documented in [motion replay](../../tools/replay_motion/README.md); do not change pins or evidence in place. Earlier `226` `44/44` results belong strictly to the retired `-70°` skeleton (`f9616ce1…`). None of this proves continuous wire clearance, physical contact force, load or motor approval.

`motion_guard` treats rigid parts and wires differently. Gaps between rigid parts, with covers, screws, and motors, are bounded between samples. **Wire gaps are a sampled estimate, not a proof of continuous clearance:** solved shapes, with a wire speed measured on them times 1.25. A blocked move reports `contact` apart from `below_target`. The guard needs a fresh export and `python-fcl`, and refuses a missing, extra, or changed part. Limits travel with each report in `not_checked`: nominal rigid parts, joints in step, no tolerance, bending, wire sag, connector plugs, pad squash, control error, or speed. Seam and Pearl skins are not covered.

**A clear start and a clear end do not make a clear path.** No function here plans a path; `sweep` only samples one. A viewer that blends poses must say so on screen, and must not label a pose clear because the broad screen is quiet.

## Limits to be honest about
* Finger joints stay about `23 mm` covered (the drive alone is `19.10 mm` long).
* No motor, bearing, lead, or screw has been measured physically. If the physical sample needs the old `3.15 mm` rear zone, the hard knuckle row grows to about `99.6 mm`.

## Loading
`from slim.profile import ...` in place of `handcad.skeleton`. Use `slim.profile.Part`, never `handcad.core.Part`. `slim.architecture.stack` has `root(end, width)`, `seat()`, `rotor_screws()`, `ear_screws()`, `tail_keepout()`. Checks: `python -m pytest slim/architecture/test_profile.py`, `python -m slim.architecture.check --jobs 2`.
