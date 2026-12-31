# HAND20 Pearl (`organic`) — Continuous White Organic Skin & Tooling

Pearl is the continuous matte-white organic covering (`slim/organic.py`, `handcad/organic*.py`) for **HAND20 Slim** (and baseline `handcad.organic`). It is modelled as a single closed Catmull-Clark/bicubic B-spline NURBS solid (`organic_skin`), five conformal satin warm-white natural nail plates (`organic_nail_{digit}`), and a wrist part (`organic_cuff`), which is the openable PETG collar in Slim builds.

All surfaces are re-solved per pose (`POSED_WORLD = True`); Pearl **never** rigidly transforms an undeformed skin.

---

## 1. Form & Surface Architecture

- **Fingers:** near-elliptic shafts that turn squarer only over a drive, where the rotor flange corners need it. The sections are designed to clear the mechanism first (`slim/organic.py::_section`), so contact makes small, even corrections instead of local lumps.
- **Fingertips** follow the longer Option C profiles in `verification/fingertips/option_c.py`. The last joints sit 3.5 to 4 mm nearer the wrist. Reach past them is 28.1, 29.7, 27.6 and 25.5 mm from index through little, and 28.4 mm on the thumb. The extra pulp lies past the hinge. As each finger curls, the back lifts over the stator plate and slopes gently down across the nail bed to the raised lip. Each nail follows the finished skin.
- **Thumb** follows the R120 L8 carrier. Its opposed base and CMC stay fixed to their mechanism frames. The beam rises 8 degrees before the MCP origin. The seat then rolls −120 degrees about its own axis. Five rows ease the palm window into the new orientation. The tip, broad nail and raised lip follow the IP frame in each pose.
- **Pad wall** gains up to 0.30 mm on the inside. The smooth thickness limit in `_fill` preserves the outer pad and keeps flex zones thin. Firmness still needs a physical check.
- **Palm:** designed rows with a hollow, a heel on the little-finger side and one low crown per knuckle (`PALM`, `_relief`). The skin hem covers the white tongue down to the black wrist and stays put in every pose (`WRIST`), because one rigid ring has to fit it.
- **Creases** are checked on the normal offset through the local wall thickness and on the closed surface. A crease or crossing triggers another drape with local tension. Near a sharp corner the second fit projects points from the actual moving solids onto the inner B-spline patches. The solver alternates corner and finger clearance while moving both sides of the skin together. A remaining fold, crossing, missed sample or failed clearance solve stops the build.
- **Physical packaging floor (exact limiting parts):** At PIP and DIP, the purchased J1506 drive stack (`X = -11.25..+11.20 mm`, `22.45 mm` hard width including wire tail and R7.3 metal root) sets the physical minimum width (`~23.4–23.7 mm` covered at the joint axes). Narrower Wuji-like finger diameters (`17–19 mm`) require relocating distal motors (e.g., Contour / remote-distal), not shrinking the Slim mechanism.
- **Natural flush nail plates (`handcad/organic_nails.py`):** Five individual closed B-spline solids (`organic_nail_{index,middle,ring,little,thumb}`), projected directly onto the solved dorsal skin surface for each pose:
  - **Width:** about `80%` of the full skin width at the middle of the nail, so about `14.4 mm` on `18 mm` (thumb `18.1` on `22.6`). Lengths `15.4 / 16.7 / 14.8 / 12.9 / 17.6 mm`, index to thumb. A soft ovoid with a rounder fold, about `1.8 mm` of skin beside it there on the fingers, drawn in to follow the tip, `0.6..0.95 mm` behind the lip. No added reach.
  - **Seat:** the underside lies on the skin's own patches with a `0.02 mm` bond line around the whole rim. The plate stands `0.14 mm` proud (`0.10 mm` at the rolled rim), and its top is one fair surface so skin patch seams do not show in the highlight.
  - **Material contrast:** Satin warm white (`#F7F4EE`, `meta["render"] = "nail"`) against the fine matte white shell (`#EFECE7`).
- **Webs and wrist** place the crotches at Y = 93.5, 103.0, 101.875, 97.125 and 84.0 mm. In Slim assemblies the rolled-in lip is fused to the skin and seats in the openable white PETG collar.

### Checks

Use the project CAD environment with `python-fcl` from `slim/simulation/requirements.txt`. From the project root, run `python -m pytest tests/test_organic_fit.py tests/test_organic_form.py tests/test_organic_slim.py`. Select a pose with `-k` for a smaller run. Run the unparameterized negative controls too.

The offered poses are neutral, personal, spread, open, hero and rest. Each pose uses the actual joint angles and wire paths. Signed sampling checks containment. Independent triangle distances check at least 0.20 mm of air at the 351 hard parts away from the wrist seat, and positive clearance at all 30 moving looms and taps. A separate check covers all 27 fixed electronic parts, including the feed behind the little finger and the tap at the base of the thumb. The wrist and lip have their own checks in `qualification/cuff_release`. Form checks cover wall thickness, folds, self-crossings, finger separation and the Option C profile and nail seat. These are geometric checks in individual poses. They do not establish clearances along a continuous motion or a manufacturing tolerance.

---

## 2. Materials & Inter-Finger Stack Analysis

Grounded in primary-source datasheets ([docs/evidence/research/glove.md](../../docs/evidence/research/glove.md)):

- **Why commercial coated knit liners fail Slim inter-finger clearance:**
  - Verified commercial coated gloves (`Ansell HyFlex 11-618` 18G PU: `0.80 mm`; `SHOWA 381` microfiber nitrile: `0.84 mm`) consume **`1.60–1.68 mm`** across two facing fingers — exceeding the Slim bare inter-finger gap (`0.96–1.70 mm` at neutral, `0.64 mm` in `pinch_ring`).
- **Recommended Pearl construction (nominal, subject to coupon verification):**
  - **Liner:** Uncoated, ultra-thin seamless nylon-elastane knit liner (`≤ 0.25 mm` compressed thickness under `2.0 kPa` load).
  - **Elastomer dip / cast skin:** **Smooth-On Dragon Skin™ 10 Medium** (`10A` Shore, `22 psi` 100% modulus, `1000%` break elongation, **`102 pli` Die B tear**). Preferred over `Ecoflex 00-30/00-50` (`38–50 pli` tear) because thin `0.35–0.60 mm` inter-finger webs and wrist donning/doffing are tear-limited. Avoid `Ecoflex 00-10` (tacky cured surface).
  - **White pigment:** **Smooth-On Silc Pig™ White**, strictly **`≤ 3.0 wt%`** of total `(A + B)` weight (premixed into Part A; exceeding 3% risks platinum cure inhibition).
  - **Nominal Pearl wall budget:** `0.65 mm` body, `0.60 mm` hinge zones, `0.45 mm` drive ends (`0.90 mm` pair stack), `0.35 mm` ring-to-little facing walls (`0.70 mm` pair stack), `0.95 mm` fingertip pads and tips, up to a nominal `1.25 mm` where the longer pads are filled inside.
  - **Nail plates & wrist cuff bonding (room-temperature, heat-free):**
    - Bond the satin nail plates using **Smooth-On Sil-Poxy™** (1-part RT moisture cure, `100 ppi` silicone-to-silicone peel, tintable with Silc Pig). Bond no rigid ring to the skin.
    - For any permanent elastomer-to-metal pad bonding on `7075-T6` / `17-4PH`, use neutral-alkoxy **DOWSIL™ 3145 RTV** (`2.32 MPa` unprimed Al lap shear). **Never** use acetoxy silicones (`DOWSIL 732`, `RTV108`) near chassis or electronics (acetic acid corrosion risk).
    - **Wrist closure (HOLD):** `slim.organic.build()` still returns `organic_cuff` as a closed TPU fit-up ring, which cannot come off with the arm fitted. `slim.assembly` replaces it in every Slim build with the openable white PETG collar and adds the collar's soft lip to `organic_skin` as one cast body. See [qualification/cuff_release](../../qualification/cuff_release/README.md). Do not bond the ring or the collar.
    - **What the skin gives that collar:** the hem ends at `Y = -3.05` over the cord groove (`Y = -3.45..-1.75`), with a `62 x 30 mm` inside. It clears the two collar screw heads (`X = +/-16`, `Z = -15.6`) by `0.12 mm` or more and has to fold back past `Y = 6` to reach them. Renew the collar's opening data whenever the wrist changes. Not modelled: the inner skirt and cord, bonded at `Y = 7..8`. The dipping former and moulds below do not have the lip yet.
    - **The lip is not proven:** closed, it has to stretch at least `59..63%` to pass the palm and the whole thumb. That is untested, and an opening is being studied. Filling the room between this skin and the `60 x 29 mm` collar makes it only `0.4..0.7 mm` deep on average and `0.07 mm` at the wrist corners (`Y = -2.5`), rising to `0.25 mm` at `Y = -0.5`. A `0.4 mm` nozzle may not form the shallow part, so expect the lip to fade out there. Do not make this wrist until a trial piece and the entry study pass.

---

## 3. Printable Tooling & Fabrication (`handcad/organic_tooling.py`)

Both tools are generated directly from the exact solved Pearl inner/outer B-spline surfaces scaled by `SHRINK = 1.004` (`0.4%` linear allowance for platinum-cure silicone; measure your own batch):

1. **Whole-glove dipping former (`organic_tooling.former(hand, pose="open")`):**
   - One-piece solid last extending `12 mm` past the wrist edge on a flat foot with an M8 (`Ø8.4 mm`) spindle bore for dip-coating or brush-up trials. Fits comfortably inside a `250 mm` build volume.
2. **Two-part fingertip proof mold (`organic_tooling.fingertip(hand, digit="index")`):**
   - Casts the distal phalanx at true wall thickness (`~1.0–1.4 mL` shot) before committing to a full-hand mold.
   - `cavity_nail` + `cavity_pad` split `+1.0 mm` dorsal of center so **no parting line crosses the palmar pad**; perimeter feed gutter, conical gate, distal air vents, four `Ø4 mm` alignment pins, two M4 clamp bolt bores, and a 4-dowel `core` plate.
3. **Mandatory SLA/DLP mold cure-inhibition protocol:**
   - Platinum catalysts are poisoned by leached photopolymer photoinitiators (`Venzac et al., Anal. Chem. 2021`), sulfur clays, tin-cure silicones, and latex.
   - Wear **vinyl or nitrile gloves only** (never latex).
   - Post-cure resin prints thoroughly with UV + thermal bake, seal with clear acrylic lacquer barrier coat, apply `Ease Release 200`, and run a **mandatory 0.5 g witness-drop cure test** (24 h at 23°C, verify tack-free interface) before pouring any full mold.

---

## 4. Limitations & Required Physical Coupon Checks

- **Wiring envelope** includes every modelled moving loom and tap. Small positive gaps can close under load. Check the drape again after any route change. Dress the leads within the modelled X = −10.90 mm line. The reserved tail disc reaches farther, to X = −11.25 mm.
- **Contact poses** use the four registered targets. The name `pinch` selects `pinch_index`. All four and the alias stay outside the covered-hand set. The separate, viewer-only Round OK gesture has 81.31 degrees of thumb pitch against an 80 degree contact limit.
- **Physical holds** remain on the thumb. Rear projection measures 11.471 mm against a 10.85 mm limit. The positive-Z pocket misses the 0.8 mm screen by 0.183 mm. These limits remain separate from the clearance between the glove and the wire jacket.
- **Thumb wiring** uses the production CMC route with a 0.63 mm jacket OD. T19 reverses the physical landing order while each wire keeps its T18 net. Material strain, wear and physical assembly remain unverified.
- **Ring to little finger** has little room for two walls. The measured neutral skin separation is a fraction of a millimetre. Expect contact in use.
- **Uncast & geometric drape only:** The CAD drape enforces geometric clearance against rigid mechanism solids; it does **not** simulate nonlinear hyperelastic skin strain, Mullins stress-softening, viscoelastic joint torque hysteresis, or cyclic fatigue/tear life.
- **No unverified grip or thickness claims:** Supplier datasheets omit `ASTM D1894` friction (COF) and compressed knit thickness under load.
- **Six required coupon checks before committing to full-hand tooling:**
  1. `ASTM D1777` / `ISO 5084` compressed thickness at `0.5` and `2.0 kPa` (screen: `≤ 0.50 mm`/side for inter-finger zones).
  2. `ASTM D2594` cyclic biaxial stretch & recovery (`30%` and `50%` strain, 100 cycles, wale & course).
  3. `ASTM D624` Die B/C thin-wall nick-tear on `0.35–0.60 mm` pigmented (`≤ 3%` Silc Pig White) Dragon Skin 10 coupons.
  4. `ASTM D1894` static/kinetic COF on matte cast silicone against anodized aluminum, glass, and polymer.
  5. `ASTM D3330` 90° peel on `Sil-Poxy` bonded to cured pigmented silicone, TPU 95A cuff, and knit liner (24 h / 72 h RT cure).
  6. 24 h cure-inhibition witness drops on actual sealed mold material.
