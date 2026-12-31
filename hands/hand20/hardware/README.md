# HAND20 hardware shopping crosswalk

Desk research for the canonical **HAND20 R120 L8 `416` working hand** (`profile.json` `065c7ac1…`, `skeleton_sha256` `f73037e5…`, `wire_stamp` `0ba8aacb2a20a409`), verified `2026-12-31`. **Nothing has been bought, printed, measured or fitted.** "Nominal match" means published nominal dimensions agree with the named CAD assumption; it is **not** a physical fit, preload, or safety certification. **No default encoder, no assumed motor-side soldering, and no motor or 20-unit purchase authorization** (1 × sample `Mosrac J1506` + mating harness is gated strictly on written supplier answers to `Q1–Q9`). All dimensions are in mm. Screw lengths are measured under the head (Datum A). No prices are quoted.

* Machine-readable table: [crosswalk.csv](crosswalk.csv)
* Short human order-of-operations & buy-now checklist: [CHECKLIST.md](CHECKLIST.md)
* Unpowered passive `23+1` kit (`59` M3 fasteners) buyer guide: [passive_fasteners.md](passive_fasteners.md)
* 3-lot fastener sorting & ear-front protrusion kit: [sorting/README.md](sorting/README.md) ([decide.py](sorting/decide.py), [worksheet.csv](sorting/worksheet.csv))
* Related unpowered bench metrology kits: [J1506 axial-tilt & free-play fixture](../qualification/play/README.md) (`qualification/play`), [DF57H cold-fit threading & lever coupon](../qualification/loom_fit/README.md) (`qualification/loom_fit`), [Slim one-motor coupon](../qualification/slim/README.md) (`qualification/slim`)
* Fastener & micro-tooling primary research: [docs/evidence/research/fasteners.md](../docs/evidence/research/fasteners.md) ([sources](../docs/evidence/research/sources/fasteners.csv))
* Motor primary research: [docs/evidence/research/motor.md](../docs/evidence/research/motor.md) ([sources](../docs/evidence/research/sources/motor.csv))

Paths below are relative to `hands/hand20`.

---

## Buy now vs. what can wait (Kobra X, starting with NO hardware)

Start unpowered and gate every purchase on physical measurements ([build sequence](../docs/build-sequence.md), [CHECKLIST.md](CHECKLIST.md)):

| Stage | Buy / gather | Can wait? | For |
|---|---|---|---|
| **0. Printer check (today)** | **Zero fasteners.** 1 spool PETG (distinct colour for fit prints), digital calipers (`0.01 mm`), small file | **Needed first** | Paper size check (`docs/size-check/`) + `01_ladder_PETG_sample.3mf` (31 min, 7.6 g) on Kobra X (0.4 mm nozzle, textured PEI) |
| **1. First hardware buy: Slim 20-axis passive fit hand (`2-passive-hand`, unpowered ONLY)** | **Small fit-check sample first (`1` flexion joint: `1 × M3×18` + `1 × DIN 433` + `1 × DIN 985`)**, then full **`59`-piece passive set**: `17 × M3×18` (`15` flex + `2` wrist) + `5 × M3×14` (spread/opp) ISO 4762 / DIN 912 full-thread socket cap screws (head `≤ Ø5.7 × 3.1`), `22 × M3` DIN 985 nylon-insert locknuts (`≤ 5.5 AF × 4.0`), default **`15 × DIN 433 / ISO 7092 M3` small washers** (`3.2 × 6.0 × 0.50`, under the 15 flex heads ONLY — never under nut, none on wrist/spread; regular DIN 125 `OD 7` won't fit), `1 × 2.5 mm` hex key | **Exact first hardware** | Full-size 20-axis unpowered `23+1` fit hand (`23` hand prints + `1` separate fit gauge + `59` hardware = **`82` solids**; see [passive_fasteners.md](passive_fasteners.md); no printed geometry changes). Optional desk stand uses separate `4 × M3×12` + `4 × DIN 985` |
| **1b. Optional baseline passive joint/index (`12-baseline-bench`)** | `1 × M3×16` + `1 × M3` locknut (`4 + 4` for passive index), Ø1.75 PETG offcuts, slow gap-filling adhesive | Optional | Archival baseline v1.x bench copy only. **Caution:** baseline passive requires head `≤ Ø5.5 × 3.0`; knurled ISO 4762 reaches `Ø5.68` [F10]—measure before fitting |
| **2. Palm insert coupons** | 1 pack `ruthex RX-M2x4` (70/pack), 1 pack `ruthex RX-M3x5,7` (100/pack), soldering-iron setting tip (`≤ Ø3.7` Slim / `≤ Ø3.0` baseline cuff) | **Wait** until Stage 1 passes | Pilot-hole & setting trials before printing either palm |
| **3. One-motor qualification (Gate 4–5)** | **1 × sample Mosrac J1506 + mating harness** (only **after** written technical answers to `Q1–Q9` in [motor-supplier-questions.md](../docs/evidence/research/motor-supplier-questions.md) [`Q10` commercial] + G1 / Slim / [`play`](../qualification/play/README.md) / [`loom_fit`](../qualification/loom_fit/README.md) dummy/coupon practice; **no default encoder, no assumed motor-side soldering, no 20-unit authorization**), plus small sample packs of `SNZCXS-M1.6-3`, `SNZCXS-M1.6-4`, `CBSST2-5` (or `SLH0205`), plain T4 driver, verified-OD `1.3 mm` hex driver, `0.001 mm` micrometer, feeler gauges, and [`hardware/sorting`](sorting/README.md) metal Datum-A strip | **Wait** until Stage 1–2 & written `Q1–Q9` answers | Unpowered intake first: measure barrel (`Ø16.00 +0/-0.01`), ear thickness (`7.20` fixed-shoulder datum; `5 +0/-0.07` & `14.8 ±0.1` axial), passive axial-tilt/free-play (`qualification/play`), and clocking; **HOLD** pin/thread insertion (conservative `2.20 MAX` engagement design limit, unknown minimum pending `Q9`) and **STOP/HOLD** DMM continuity/diode/ohms/HV probing on unknown motor pads pending written supplier constraints (`Q6`) and a supplier-approved unpowered method (no energization; keep off-board empty-cable/PCB continuity distinct) |
| **4. Metal, full fasteners, electronics & 20 motors** | Machined 17-4PH / 7075-T6 parts, `1.5P` cutting taps, full M1.6/M2 quantities, `ISO 14581 M2×6` (plus `M2×8` `S8p` **only** if building the Plate cover with `plate_shield`), Hirose DF57H connectors, thin-wall 28–30 AWG flex wire, PCB/Teensy/ISO1430, covers/TPU 95A, remaining 19 motors | **DO NOT BUY YET** | Hard-blocked on single-motor bench qualification (Gates 5–7), physical [`loom_fit`](../qualification/loom_fit/README.md) / [`play`](../qualification/play/README.md) trials, and real-device electrical/thermal verification |

---

## Passive M3 hardware (Slim 23-part fit hand vs. legacy & bench builds)

**Current decision for the unpowered passive 23-part fit hand ONLY (`23` prints + `59` hardware = `82` solids incl. washers; gauge separate; no printed geometry changes; no torque, final fit, or physical test claimed):**

| Build | Fastener | Qty (hand / w/stand) | CAD limit | Standard & caveat |
|---|---|---:|---|---|
| **Slim 23-part passive fit hand** *(current default, unpowered ONLY)* | **M3 × 18** socket cap, full thread (`15` flex + `2` wrist) | 17 / 17 | Head `≤ Ø5.7 × 3.1`, 2.5 hex | ISO 4762 / DIN 912 (`Ø5.50` plain, `Ø5.68` knurled max, `k = 3.00 max`) [F10]; see [passive_fasteners.md](passive_fasteners.md). Verify full thread |
| **Slim 23-part passive fit hand** *(current default)* | **M3 × 14** socket cap, full thread (`5` spread/opp) | 5 / 5 *(+4 `M3×12` opt. stand)* | Head `≤ Ø5.7 × 3.1`, 2.5 hex | Same [F10] (5 dorsal base pivots; no washers) |
| **Slim 23-part passive fit hand** *(current default)* | **M3** nylon-insert locknut | 22 / 26 | `≤ 5.5 AF × 4.0` high | **DIN 985** (`5.5 × 4.0`) [S7]; verify full engagement and prevailing nylon drag under compression |
| **Slim 23-part passive fit hand** *(current default)* | **M3 small flat washer** (`3.2 × 6.0 × 0.50`) | **15** / 15 | `ID 3.20–3.38`, `OD 5.70–6.00`, `t = 0.45–0.55` inside `Ø6.20` bore | **DIN 433 / ISO 7092** — **one under each of the 15 flexion socket HEADS ONLY, never under nut, none on wrist or spread**. Regular `DIN 125` (`OD 7.0`) will **not** fit. Trial ONE first: loose washer must drop freely into printed `Ø6.20` bore and seat flat under head (`da_max = 3.60` fillet may ride up); otherwise STOP |
| **Legacy audit control** *(earlier `16/12` bare trials, `67`-solid control — `slim/mockup/bom.csv`)* | `17 × M3 × 16` + `5 × M3 × 12` + `22 × DIN 985` | 44 hw | Same head/nut limits | **Legacy sizes ONLY for reproducing older audits** (do not use generic washer-free `16/12` for current builds) |
| **Baseline passive joint / index** (`12-baseline-bench`, `prototype/README.md`) | M3 × 16 socket cap + M3 locknut | 1+1 / 4+4 | Head `≤ Ø5.5 × 3.0`, nut `≤ 5.5 × 4.0` | **Knurled ISO 4762 reaches `Ø5.68` (`> 5.5`)** [F10]—measure head OD. No countersunk screw, plain nut, or extra washer |

* **Mandatory passive fit gates & conditional fallback:** Nominal washer stack sits `-0.30 mm` tail recessed and `-1.10 mm` head recessed, but worst combinations can still stand proud — **never trust a nominal joint without measuring**. Measure tail protrusion before moving: **`≤ +0.25 mm` proud** on bare flexion joints, and **MUST be flush or recessed (`≤ 0.00 mm`)** on any fabric-sleeved / covered joint; if over, swap for a shorter measured screw or reject (**no tape substitute; no improvised trimming as default**). Conditional **washer-free `18/14` fallback** is allowed for **bare fit ONLY** under the exact same caliper and nylon-drag checks (never generic washer-free `16/12`). Do not assume stock — buy 1 sample set for fit trial before buying full counts + spares.
* **Distinct passive/bench guides (unchanged):** [qualification/true_cuff](../qualification/true_cuff/README.md) (`true_cuff` passive guide), [engineering/overtravel](../engineering/overtravel/README.md) (independent overtravel bench, `1 × M3 × 16`), and the powered 412-part Slim bill below remain separate.

---

## Printed vs. metal screw & part counts (all designs)

Zero screws thread directly into printed plastic in either motor hand: every fastener on a printed part clamps into either tapped metal or a brass heat-set insert.

| Count category | `412` Bare (`final412-259`, R120 L8) | `416` Working (`final416-259`, R120 L8) | `443` Plate (`final443-259`, R120 L8) | Slim passive (`2-passive-hand`, `82` solids) | Archival baseline v1.x (`431` parts) |
|---|---:|---:|---:|---:|---:|
| **Motors (`Mosrac J1506`, `buy`)** | 20 | 20 | 20 | 0 | 20 |
| **Total modelled screws (`buy`)** | **226** (`4× S8` M2×6) | **226** (`4× S8` M2×6) | **226** (`4× S8p` M2×8) | **22** (`17× M3×18` + `5× M3×14`; opt. stand `+4× M3×12`) | **222** |
| — Screws into **metal** (rotors/ears/links) | 206 (`100` M1.6×3 + `104` M1.6×4 + `2` M2×5) | 206 | 206 | 0 | 202 (180 M1.6 + 22 M2 unresolved) |
| — Screws into **brass inserts** (PETG palm) | 20 (`S6`/`S7`/`S8`/`S9`) | 20 (`S6`/`S7`/`S8`/`S9`) | 20 (`S6`/`S7`/`S8p`/`S9`) | 0 | 20 (all M2) |
| — Screws into **M3 locknuts** (printed hinges) | 0 | 0 | 0 | 22 (`22× DIN 985` + `15× DIN 433` = `59` hw) | 0 |
| **Heat-set inserts (`buy`)** | 24 (`20` M2 + `4` M3) | 24 | 24 | 0 | 28 (24 M2 + 4 M3) |
| **Bought outside fastener crosswalk (`buy`)** | 2 (`wrist_interposer` FR-4 + `wrist_loom_band` waxed lacing tape, unconfirmed) | 2 | 2 | 0 | 1 (`wrist_interposer`) |
| **Total `process="buy"` rows** | **272** | **272** | **272** | **59** (unpowered M3) | **271** |
| **Printed PETG parts (`print`)** | 15 | 15 | 42 (`+27` cover parts) | 23 *(+1 separate gauge)* | 10 |
| **Machined parts (`machine`)** | 29 | 29 | 29 | 0 | 52 |
| **Cast elastomer parts (`cast`)** | 1 (`thumb_ip_pad`) | 5 (`+4` fingertip cups) | 5 (`+4` fingertip cups) | 0 | 3 |
| **Reference rows (`reference`)** | 95 (`55` elec + `40` mech/pad incl. `4` board insulators) | 95 | 95 | 0 | 55+ |

---

## Slim R120 L8: signed parent BOM counts (`412` bare / `416` working / `443` Plate — NOT a final order list)

Verified against signed R120 L8 neutral exports (`profile.json` `065c7ac1…`, `skeleton_sha256` `f73037e5…`, `wire_stamp` `0ba8aacb2a20a409`; `412` bare `bom.csv` `d1a1186a…`, `416` working `bom.csv` `81bf903b…`, `443` Plate `bom.csv` `21b7c3e0…`; all `0` errors). `SNZCXS-M1.6-4` (`104` total: `80` `S2e` + `16` `S3c` + `8` `S4t`) is exported with distinct material labels (`84 × SUSXM7 stainless steel` + `20 × Stainless steel`; preserved as exported, not merged). **BUILD HOLD — NOT purchase-ready.** Confirm authentic **Mosrac J1506** revision/pinout/bearing limits in writing (`Q1–Q9`) before ordering 1 sample + mating harness (no default encoder, no assumed motor-side soldering, no 20-unit purchase authorization; never transfer bare DQ1508 specs). All torque, power, thermal, bearing-load, and physical-fit figures remain **prototype / unverified / unknown until measured on real devices**.

| ID | Qty | CAD name | CAD assumption | Candidate (alt) | Qualification & screen |
|---|---:|---|---|---|---|
| `S1r` | 100 | `*_rotor_screw_*` | M1.6 × **3**, 1.90 into motor (`2.20 MAX` open-through) | NBK `SNZCXS-M1.6-3` | **Measured-only (100% sort)** [F11/S1]: `2.80–3.10` under head; depth gauge through actual root `1.70–2.00` (**hard reject `> 2.20`**). Reject `-ALK` |
| `S2e` | 80 | `*_ear_screw_*` | M1.6 × 4, 1.50 into ear (48 fingers, 12 thumb, 20 palm) | NBK `SNZCXS-M1.6-4` | **Measured-only (100% sort)** [F11/S1]: **`3.80–4.05`** under head (`3.80` conservative min vs `3.76` ISO `js15`) + governing ear-front straightedge **`≤ 0.05` proud** (`≥ 1.25` / `≥ 3.5` pitches engagement; 15/20 joints affected — see [sorting/README.md](sorting/README.md)) |
| `S3c` | 16 | `*_cheek_screw_*` | M1.6 × 4, **`1.80` print floor** + `2.20` metal; **`Ø3.04` driver throat** (`CHEEK_THROAT_R = 1.52`) | NBK `SNZCXS-M1.6-4` | **Measured-only (100% sort)** [F11/S1]: `3.80–4.10` (segregate `> 4.05` away from `S2e`/`S4t`); offline Kobra X slice (`print-review33`, grouped 8 cheeks `slim-c29-cheeks-all-x8_PETG_L0.16.3mf`, `8abe29d0ce15`): `1.80` floor lands on exact layer 11, closed PIP throats slice **`3.02 mm`** (`2.82 mm` at `-0.20` dia shrink → `+0.32 mm` over `Ø2.50` T4), MCP & `little_pip` U-slots have 0 occlusion. Unverified physically |
| `S4t` | 8 | `{finger}_dip_tip_screw_*` | M1.6 × 4, 2.4 into `2.60 mm` 7075-T6 tongue (`slim/docs/tip_corners.md`); **`Ø3.00` driver throat** (`FINGER_TIP_CBORE_R = 1.50`), `Ø1.90` (`1.89` faceted) M1.6 bore | NBK `SNZCXS-M1.6-4` | **Measured-only (100% sort)** [F11/S1]: **`3.80–4.05`** (aligned to ear gate — `3.80` conservative min vs `3.76` ISO `js15`, `4.05` max required by `little_dip_link` pulled-down `SLIDE = 0.20 mm` stack: at `z = -1.22` (`L = 4.00`) / `-1.27` (`L = 4.05`), `-X` tap ligament drops to `0.515` nom / `0.480` 6H / `0.400` minus `0.08` CNC; limit dorsal tap chamfer `≤ 0.20 × 45°`, `Ø2.00 max`). Accepted offline Kobra X slice (`print-review44`, `tip44` 5-tip plate `slim-t44-tips-x5_PETG_L0.16.3mf`, `1ad55baa…`, `little_dip_tip` `fa19be538df1` `0.924 mm` 3D / `0.950 mm` 2D wall): T4 throats slice **`2.84–2.85 mm`** (`2.64–2.65 mm` at `-0.20` **on diameter** = **`+0.14–0.15 mm`** over `Ø2.50` T4; `-0.20` **per side** would drop to `2.44 mm` and bind) and M1.6 bores slice **`1.73–1.74 mm`** (`+0.13–0.14 mm` over `Ø1.60` screw before shrink). Mandatory dry go/no-go `Ø2.50` T4 blade & `1.60` screw drop-through check on physical first article (unverified) |
| `S5th` | 2 | `thumb_ip_tip_screw_*` | M2 × 5, stainless, head `≤ Ø3.8 × 1.3`, 1.3 hex, 3.2 into blade | **Misumi `CBSST2-5`** (verified PDF alt: **Azuma `SLH0205`**; 3rd nominal: NBK `SLHS-M2-5`) | **Nominal candidate, measured-only — observed `4.80–5.10 mm` fit only** [F02, F05, F13]. See note below |
| `S6` | 4 | `palm_board_*_screw` | M2 × 5, head `Ø3.8 × 1.3`, 1.3 hex, 3.3 into insert | NBK `SLH-M2-5` | **Measured-only** [F13/S2]: `4.80–5.10`; NBK HTTP 403 |
| `S7` | 10 | `palm_{joint}_seat_*_screw` | M2 × 6, same head, 2.5 seat + 3.5 insert | NBK `SLH-M2-6` | **Measured-only** [F13/S2]: `5.80–6.10`; NBK HTTP 403 |
| `S8` | 4 | `palm_guard_*_screw` | M2 × 6 countersunk, head `≤ Ø3.8`, `Ø4.0 × 0.8` 90° sink (`GUARD_RECESS = 0.10`) | any **ISO 14581:2013 M2×6**, T6 | **Provisional standard** [F09]: `dk = 3.50–3.80`, `k = 1.20 max`, `l = 5.76–6.24` (`js15`). **Keep on bare mechanism, Seam, Pearl, and tip-only** (never on Plate with `plate_shield`: only `2.1 mm` thread). Guard blocks `J6..J10` & middle/ring service |
| `S8p` | 4 *(Plate only)* | `palm_guard_*_screw` *(with `plate_shield`)* | M2 × 8 countersunk, `3.9` grip (`2.0` shield + `1.9` guard → `4.0` in insert) | any **ISO 14581:2013 M2×8**, T6 | **Provisional standard** [F09]: `l = 7.71–8.29` (`js15`). **Plate with `plate_shield` ONLY** (replaces `S8`; tip at `Z = 4.10`, `0.71 mm` above `Z = 3.10` pocket floor at `+0.29`). **NEVER without `plate_shield`:** bottoms `1.0 mm` past the blind pocket floor and can push the insert or split the tower. `check_bom.py` rejects both mix-ups. Plate trio (`plate_shield` `0.08 mm` white PETG `arachne`, `plate_palm` `0.12 mm` PETG `8 mm` brim, `plate_palm_grip` `0.16 mm` external-spool `TPU 95A`) sliced support-free (`8b-plate-palm-covers`, **unprinted / not physically tested**); see [slim/docs/mechanical.md](../slim/docs/mechanical.md) |
| `S9` | 2 | `palm_cuff_*_screw` | M2 × 6, head `Ø3.2 × 1.1`, 1.3 hex (`1.6` cuff / Plate panel tab) | NBK `SSHS-M2-6-SD` | **Measured-only** [F12/S3]: `5.80–6.10`; NBK HTTP 403. Also clamps `plate_palm` cuff tabs on Plate (`~3.5 mm²` PETG bearing — snug by hand only, coupon-test torque first) |
| `S10` | 20 | M2 inserts | `Ø3.2 × 5.1` pilot, 4.0 long | `ruthex RX-M2x4` | Datasheet match [S5]. Seat inserts need setting tip `≤ Ø3.7` (`2.15` free radius) |
| `S11` | 4 | `palm_arm_*_insert` | `Ø4.0 × 8.4` pilot, 5.7 long | `ruthex RX-M3x5,7` | Datasheet match [S5] |

### Slim ear screw gate (`S2e`, reconciled with `verification/assembly` & `tolerances`)

* **Strict reconciled length screen: `3.80–4.05 mm` under head (Datum A)** (strict intersection of `verification/tolerances` `3.80–4.10 mm` and `verification/assembly` `3.76–4.05 mm`; ISO 4759-1 `js15` `3.76–4.24 mm` is only a planning stand-in, not a vendor guarantee).
* **Governing assembled gate:** Straightedge + `0.05 mm` feeler on the **motor ear front / shoulder face** after tightening (zero washer, zero threadlocker lump): **must be `≤ 0.05 mm` proud** with **`≥ 1.25 mm` (`≥ 3.5` pitches)** thread engagement, plus a `0.20 mm` feeler full-range rotation check.
* **15 of 20 joints affected (14 finger joints + `thumb_opposition`):** index spread/MCP/PIP/DIP (4), middle MCP/PIP/DIP (3), ring MCP/PIP/DIP (3), little spread/MCP/PIP/DIP (4), and `thumb_opposition` (1) have `0.40 mm` nominal running gap (`0.35 mm` at `≤ 0.05` proud; `0.250 mm` worst-case `HELD`; drops to `0.16 mm` at `+0.24` and `-0.340 mm` uncontrolled `OPEN`). The other 5 joints (`middle_spread`, `ring_spread` at `7.7 mm`; `thumb_cmc`, `thumb_mcp` at `2.35 mm`; `thumb_ip` at `0.88 mm`) are exempt by geometry but use the same `SNZCXS-M1.6-4` screws.

### Slim thumb tip screws (`S5th`): `CBSST2-5` nominal candidate & `SLH0205` alternative

* **`CBSST2-5` is a nominal candidate, NOT a qualified production SKU.** Misumi Europe p. 2-189 [F02] (`1.4567` A2-50 stainless, `A = 3.8`, `E = 1.3`, `1.3 hex`, `t max = 1.0`, `500 MPa` static UTS—not fatigue) publishes **no head or length tolerances**.
* **Verified PDF second source:** **Azuma Neji `SLH0205`** [F05] (A2 stainless JIS B 1054-1, `dk = 3.8`, `k = 1.3`, `1.3 hex`, shallower hex socket `t = 0.8`, also untoleranced). Third nominal match: NBK `SLHS-M2-5` [F13] (HTTP 403). Steel `SLH-M2-5` / `LH0205` are **not** stainless.
* **Observed `4.80–5.10 mm` fit only:** Measure every screw strictly under the head (Datum A) and dry-fit on `thumb_ip_blade`. In the revised thumb (`slim/thumb.py`), the `Ø4.3 × 1.4` recess leaves `0.25 mm` radially and seats the head `0.10 mm` below the face; at `5.10 mm`, the tip stops `0.30 mm` above the printed slot floor and `0.15 mm` above the soft pad button (`3.0–3.2 mm` / `≥ 7` pitches in the through-tapped blade). Do not extrapolate ISO 4759-1 tolerances onto untoleranced catalogs.

> [!WARNING]
> **Never fit a 4 mm or 5 mm output screw (`SNZCXS-M1.6-4` / `-5`) in a Slim root.** About `2.9` or `3.9 mm` would enter the J1506 rotor, past the `2.20 MAX` limit, where the vendor STEP holes break through into the reducer with no floor to stop the screw. Never substitute nylon-patch `SNZCXS-M1.6-*-ALK` (`0.05 N·m` max tightening torque, single-sided patch for `L < 4 mm`).

---

## Baseline v1.x (wide), revision `1223b45dc9`: 222 screws + 28 inserts

Verified against `b04-evidence/baseline/bom.csv` (SHA-256 `6c9997cb…`, 431 parts): 222 screws, 28 inserts, 4 PET insulators, 20 J1506, and 1 non-fastener blank-SKU buy item (`wrist_interposer`). **22 M2 screws remain unresolved.**

| ID | Qty | Use | CAD assumption | Candidate | Verdict |
|---|---:|---|---|---|---|
| `B1` | 100 | Output (rotor) | M1.6 × 0.35 × 5, head `Ø2.4 × 0.5`, T4; 3.1 stack, 1.90 into motor (`2.20 MAX`) | NBK `SNZCXS-M1.6-5` | Measured-only [F11/S1]; screen `4.95–5.05`, reject `-ALK` |
| `B2` | 80 | Rear ears | M1.6 × 4, same head; 2.5 seat, 1.50 into ear | NBK `SNZCXS-M1.6-4` | Measured-only [F11/S1]; screen `3.80–4.05` |
| `B3` | 6 | Proximal beam | M2 × 14 button, head `≤ Ø3.8 × 1.1`, 1.3 hex, full thread | **none** | **Unresolved** (see counterbore incompatibility below) |
| `B4` | 6 | PIP seat | M2 × 6 button, same | **none** | **Unresolved** (see counterbore incompatibility below) |
| `B5` | 10 | Tips | M2 × 16 button, same | **none** | **Unresolved** (see counterbore incompatibility below) |
| `B6` | 8 | Board, guard | M2 × 5, head `Ø3.8 × 1.3`, 1.3 hex | NBK `SLH-M2-5` | Measured-only [F13/S2] |
| `B7` | 10 | Digit mounts | M2 × 6, same head, 3.5 into insert | NBK `SLH-M2-6` | Measured-only [F13/S2] |
| `B8` | 2 | Cuff | M2 × 6, head `Ø3.2 × 1.1`, 1.3 hex | NBK `SSHS-M2-6-SD` | Measured-only [F12/S3] |
| `B9` | 24 | M2 inserts | `Ø3.2 × 5.1` pilot, 4.0 long | `ruthex RX-M2x4` | Datasheet match [S5] (20 modelled + 4 shield receivers) |
| `B10` | 4 | M3 arm inserts | `Ø4.0 × 8.4` pilot, 5.7 long | `ruthex RX-M3x5,7` | Datasheet match [S5] (fixture brings M3 screws) |

### Baseline-only counterbore incompatibility: `EH0206` / `EH0214` / `EH0216` (`Ø4.0` vs `≤ Ø3.8`)

Baseline CAD requires `M2 × 0.4` full thread, head **`≤ Ø3.8 × ≤ 1.1 mm`**, `1.3 hex`, in lengths `6`, `14`, `16`. No off-the-shelf part in the surveyed US, EU, or JP catalogs meets all four constraints [F01–F08, F12, F15, F17]:

| Catalogue part | Head `dk × k` (mm) | Drive & lengths | Why it is NOT equivalent |
|---|---|---|---|
| **Azuma Neji `EH0206` / `EH0214` / `EH0216`** [F06] | **`4.0`** × 1.1 (`SCM435` black oxide) | 1.3 hex; 4 to **16** | **Baseline counterbore incompatible (`4.0` vs `≤ 3.8`, `+0.2 mm` OD / `+0.1 mm` radial).** **No equivalence without CAD redesign** (widening pockets to `≥ Ø4.2` and re-verifying PETG wall ligaments). Stainless `SEH` [F07] stops at `L = 12` |
| **ISO 14580:2011** [F15] | `3.62–3.80` × **`1.41–1.55`** (`A2/A4`) | **T6**; 14 & 16 stocked | Exceeds `k ≤ 1.1` by `+0.45 mm` and changes drive to T6. Requires CAD head-height (`≥ 1.60`) and driver-lane redesign |
| Misumi `BCB2` / `SBCB2` [F01] | 3.5 × **1.3** | 1.3 hex; to 10 / 6 | `+0.2` too tall; no 14 or 16 |
| Misumi `CBSS2` [F02] / `CBSTSE2` [F03] | **`4.0`** × 1.1 / **`4.0`** × 0.5 | 1.3 hex / T4; to 12 | `Ø4.0 > 3.8`; no 14 or 16 |
| NBK `SSHS-M2-6-SD` [F12] | 3.2 × 1.1 | 1.3 hex; **6 only** | Fits envelope for the 6 `B4` PIP seat places only, but leaves narrow `0.45 mm`/side bearing on PETG over `Ø2.3` hole (unchecked); no 14 or 16 |
| NBK `SNZS-M2-14` [S14] | 3.0 × 0.6 | Cross recess; to 14 | Wrong drive, `0.35 mm`/side bearing, no 16 |
| NBK `SLH` / `SLHS-M2` [F13], Azuma `LH02` [F04] | 3.8 × **1.3** | 1.3 hex; 5 to 12 | `+0.2` too tall; no 14 or 16 |

`check_bom.py` explicitly rejects `EH0206`, `EH0214`, and `EH0216` if entered into a baseline BOM.

---

## Drivers, collar access, `1.5P` cutting taps & AS-DELIVERED tool risk

| Area | Requirement / risk | Concrete check before buying or assembling |
|---|---|---|
| **Hex size trap (`1.3` vs `1.5` / `0.89`)** | All M2 low-head / button screws (`CBSST2-5`, `SLH0205`, `SLH-M2-*`, `SSHS-M2-6-SD`) use **`1.3 mm` hex**—**NOT** standard ISO 4762 M2 **`1.5 mm` hex** and **NOT** miniature **`0.89 mm` hex** (and M1.6 screws here are **T4**, not `1.5` or `0.89` hex). Many precision hex sets skip `1.3 mm` | Confirm `1.3 mm` hex explicitly; never force `1.27 mm` (0.050") or `1.5 mm` into a shallow M2 socket |
| **AS-DELIVERED `1.3 mm` shank OD (`Wera 2054` Ø3.0 mm)** | `Wera 2054` (`05118064001`, `1.3 × 40`) has a **`Ø3.0 mm` shank** [F19], which **exceeds** the `Ø2.0 mm` test cylinder in older baseline finger docs (`docs/mechanics/fingers.md`). Full 412-part `verification/assembly` (`c26d02f149`) confirms `Ø3.0 × 40` clears all Slim (`r ≥ 2.14` thumb tip, `≥ 2.30` palm seats, `3.51` board) and Baseline M2 lanes (`r ≥ 2.30`) | Verify actual blade OD on delivered tool; do not assume a `Ø2.0 mm` shank without measuring |
| **T4 blade & MagicSpring risk (`ISO 10664` No. 4 [F16])** | `Wiha 42477` (`T4 × 40`, `Ø2.5` blade) includes **MagicSpring** retention [F19]—it may bottom out in `SNZCXS-M1.6`'s shallow `~0.4 mm` (`0.30 min`) recess. `MISUMI CMM-4` (`Ø3.0` L-wrench [F03]) leaves zero margin after print shrink in `Ø3.00`/`Ø3.04` throats. `Ø4` bit shanks fail baseline ear lanes (`≤ Ø3.1` beside motor can until `7.3 mm` behind head) | Keep a plain-tip `Ø2.5 × 40` T4 (`Wiha 26704` or `Wera 2067 TX 4` `05118039001`) as baseline; physically test `Wiha 42477` before relying on it |
| **Collar & throat access** | Slim R7.3 root collar (`X 9.95..11.20`): rotor counterbore `Ø2.65 × 0.55` (`0.875 mm` radial wall to R7.3 rim), requires `Ø2.5` T4 blade and `0.35 mm` feeler check under the collar on real metal root. Slim cheek throats (16 places): widened to **`Ø3.04`** (`1.80 mm` floor; `print-review33` grouped 8-cheek plate slices `3.02 mm` on closed PIP → `2.82 mm` at `-0.20` diameter shrink, `+0.32 mm` over `Ø2.50` T4; MCP & `little_pip` use open U-slots). Slim finger-tip throats (8 places, accepted `tip44` 5-tip plate `print-review44` `1ad55baa…`): `Ø3.00` CAD slices **`2.84–2.85 mm`** clear (`-0.20 mm` **on diameter** gives `2.64–2.65 mm` = **`+0.14–0.15 mm`** over `Ø2.50` T4, while `-0.20 mm` **per side** would bind at `2.44 mm`) and M1.6 bores slice **`1.73–1.74 mm`** (`+0.13–0.14 mm` dia over `Ø1.60` screw before shrink); `little_dip_link` pulled-down `0.20 mm` stack requires **`3.80–4.05 mm`** 100% sort (`slim/docs/tip_corners.md`). Do not double-count slicer path rounding and CAD print error or treat sliced clear as a guaranteed tolerance. Slim ear lanes: `1.62 mm` free radius (`Ø3.24` max); elbow webs behind a seat need `≥ 8.9 mm` from axis | Run a **dry go/no-go `Ø2.50` T4 blade check** in all printed `Ø3.04`/`Ø3.00` throats and verify a real **`Ø1.60` M1.6 screw drops freely through** all 8 tip bores on the physical first article (clean gently with `Ø1.80` pin/drill if tight; never force-thread into PETG); check `0.35 mm` feeler under the R7.3 collar on the first metal root (all unverified physically) |
| **Shallow blind & thru metal taps (`1.5P` cutting tap / thread mill)** | **PROPOSED, CONFIRM WITH ACTUAL TOOL ([`engineering/small_taps`](../engineering/small_taps/README.md), BUILD HOLD):** CAD `Ø1.60 × 3.20` is modeled geometry only (do **not** read `3.20` as full thread; `3.30 ±0.10` is too shallow for a `1.5P` tap). Blind `M1.6×0.35-6H` cheek taps: `FULL THREAD 2.60 MIN`, `DRILL Ø1.25–1.30, FULL Ø DEPTH 3.50–4.10, POINT EXTRA` (clear full thread + tap chamfer + any external centre by `0.35 mm`), or single-form thread mill (`2.60 MIN` reach, `FULL Ø DEPTH 3.20–3.40`). Thru taps: `little_dip` `M1.6×0.35-6H` (`Ø1.25–1.30`), `thumb_ip_blade` `M2×0.4-6H` (`Ø1.60–1.65`). **7075-T6:** `1.5P` spiral-flute cutting tap (`Yamawa SP` or equal; check stock in Japan). **17-4PH H900:** cutting tap rated for actual hardness, shop to propose (`Yamawa SP` is not rated for 17-4PH). *(Dropped `OSG 22801`: straight-flute, no stainless rating.)* | **NO FORM TAPS** (e.g. `OSG S-XPF`, pilot `Ø1.42–1.46`). 7075 finish order: `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`. Unproven until cut: tap end-form/centre length, H900 tap & heat-treat order, anodise thickness, and scrap-coupon 6H check (incl. `little_pip` `0.958 ±0.05` proposed axis-to-distal-face wall) |
| **Insert setting tips** | Baseline cuff inserts (`0.30 mm` subflush) need nose `≤ Ø3.0` extending `≥ 0.4 mm`; Slim seat inserts need tip `≤ Ø3.7` (`2.14 mm` free radius) | Verify tip OD on caliper before heating |
| **Non-magnetic stainless** | `SUSXM7` and `A2-50` are austenitic stainless and will not stick to magnetic drivers | Use non-magnetic tweezers / wax / verified retention only |

---

## Torque, preload & engineering limits (NOT relaxed)

* **Maximum tightening torque ≠ fastener strength:** NBK's `0.10 N·m` (plain `SNZCXS-M1.6`) and `0.05 N·m` (`-ALK`) are maximum assembly tightening torques limited by the shallow T4 recess / head / patch—**not** tensile proof load, **not** fatigue strength, and **not** guaranteed preload [F11].
* **Screw tightening torque does NOT equal transmission capacity or safety:** Five screws at `0.10 N·m` do **not** sum to `0.50 N·m` (nor prove any inferred `~1.20 N·m` friction holding figure or safety margin). Friction slip torque is `T_slip = n · μ · F_p · r_pcd` (`r_pcd = 5.10 mm` on J1506); unlubricated `SUSXM7` in `SUS304` has wide torque-coefficient `K` scatter and galling risk, and `μ` is unmeasured. Rotor slip torque and joint safety must be measured on real hardware—never inferred from tightening torque. Still, `-ALK` (`0.05 N·m` ceiling) is strictly rejected because it halves the tightening ceiling and prevailing torque obscures preload.
* **No Mosrac tightening, bearing, or protocol release:** Mosrac publishes **no** tightening torque limit, **no** bearing radial/axial/overturning-moment rating, **no** RS485 protocol/SDK, and **bare DQ1508 specs never transfer to J1506** ([motor.md](../docs/evidence/research/motor.md)).
* **No ISO tolerance inference:** Never apply ISO 4762 or ISO 4759-1 tolerances onto untoleranced proprietary low-head catalogs (`SNZCXS`, `CBSST2-5`, `SLH0205`, `SLH`, `SSHS`). All such rows are **Measured-only** (100% lot length sort from Datum A under-head face + mating-datum gates).

---

## Checking BOMs & strict Slim verification

```sh
# Baseline v1.x (431 parts)
python3 hardware/check_bom.py baseline path/to/baseline/bom.csv

# Slim s0.2 r1 full mechanism (412 parts, fingers+thumb+palm+drives+electronics)
python3 hardware/check_bom.py slim path/to/slim/bom.csv

# Slim partial / module subset (e.g. thumb-only export)
python3 hardware/check_bom.py slim --subset path/to/thumb/bom.csv

# Slim 20-axis passive fit mockup
python3 hardware/check_bom.py mockup slim/mockup/bom.csv

# Automated positive & negative test suites (BOM checker + 3-lot sorting kit)
python3 -m pytest -q hardware/test_check_bom.py hardware/sorting/test_sorting.py
```

Exit `0` means every fastener row is mapped, counts agree (or subset bounds hold), and no SKU contradicts the crosswalk; still read every `MEASURE:` and `UNKNOWN:` line before ordering. Exit `1` lists `CHECK:` failures (including forbidden `-ALK`, `EH0206/14/16`, wrong rotor length, or `ISO 4762 M1.6`). Exit `2` means unreadable/malformed input.

### Canonical R120 L8 Slim assembly & bench metrology status (`412` / `416` / `443`)

* **Signed R120 L8 BOMs (`profile.json` `065c7ac1…`, `skeleton_sha256` `f73037e5…`, `wire_stamp` `0ba8aacb2a20a409`):** `412` bare (`bom.csv` `d1a1186a…`), `416` working hand (`bom.csv` `81bf903b…`, `+4` cast fingertip cups, retains `4 × S8` `M2×6`), and `443` Plate (`bom.csv` `21b7c3e0…`, `+27` print + `+4` cast cover parts, swaps `palm_guard_{1..4}_screw` to `4 × S8p` `M2×8`) all pass `hardware/check_bom.py slim` with `0` errors (`272` `buy`: `20 × J1506`, `226` screws, `24` inserts, `1 × wrist_interposer`, `1 × wrist_loom_band`; `4` board insulators are `reference`). Rev P4 machining sub-bins (`H20S-FG01..03`, `verification/machining/README.md`) match `S1r` (`2.80–3.10`), `S2e`/`S4t` (`3.80–4.05`), and `S3c` (`3.80–4.10`, cheek-only).
* **Unpowered bench metrology before ordering metal/20 motors (BUILD HOLD — NOT purchase-ready):** Run [`hardware/sorting`](sorting/README.md) (100% lot-controlled sorting across 3 lots + metal-straightedge `≤ 0.05 mm` ear protrusion), [`qualification/play`](../qualification/play/README.md) (J1506 passive axial-tilt & free-play with mandatory `rigid_dummy` repeatability gate), and [`qualification/loom_fit`](../qualification/loom_fit/README.md) (DF57H `D5`/`D6` cold-fit threading & guard-ON block rehearsal). Confirm authentic **Mosrac J1506** revision, pinout, and bearing ratings in writing before buying even 1 sample. Nominal static loose `4 × Ø0.63 mm` OD does **not** guarantee `0.40 mm` clearance (wires can X-stack and brush the MCP cheek when curling; [slim/docs/wiring.md](../slim/docs/wiring.md)), the FPC study ([electronics/flex_option/README.md](../electronics/flex_option/README.md)) is separate and **not drop-in**, and lack of backwards mechanical stops / thumb CMC overtravel ([engineering/overtravel/README.md](../engineering/overtravel/README.md)) remains a **powered hold**. All torque, power, thermal, bearing-load, and physical-fit figures remain **prototype / unverified / unknown until measured on real devices**.
* **Retest from `hands/hand20`** with single-thread capping and timeouts:

```sh
cd hands/hand20
# 1. Strict full Slim mechanism export (412 parts: fingers + thumb + palm + drives + electronics)
python3 -m slim.build --variant mechanism --pose neutral --final --out .work/slim-strict

# 2. Check exported 412-part BOM against crosswalk
python3 hardware/check_bom.py slim .work/slim-strict/bom.csv

# 3. Run full Slim assembly-path & driver-lane verification
python3 -m verification.assembly --design slim --out .work/assembly-slim

# 4. Re-run hardware & sorting test suites
python3 -m pytest -q hardware/test_check_bom.py hardware/sorting/test_sorting.py
```

If any future cover or harness revision adds fasteners or clips, update `crosswalk.csv` and `test_check_bom.py` before treating the BOM as clean. Clean up `.work/` after verification.

---

## Sources and honest verification status

Primary registers: [docs/evidence/research/sources/fasteners.csv](../docs/evidence/research/sources/fasteners.csv) (`F01`–`F20`) and [docs/evidence/research/sources/motor.csv](../docs/evidence/research/sources/motor.csv) (`S01`–`S22`).

| ID | Source | Verification status |
|---|---|---|
| `F01` / `S10` | [MISUMI Europe p. 2-183..184](https://uk.misumi-ec.com/pdf/fa/p2_0183.pdf) (`BCB`/`SBCB`) | **Verified PDF** (undated, nominal) |
| `F02` / `S11` | [MISUMI Europe p. 2-189..190](https://uk.misumi-ec.com/pdf/fa/p2_0189.pdf) (`CBSST2-5`, `CBSS2`) | **Verified PDF** (undated, no head/length tolerance) |
| `F03` / `S12` | [MISUMI Europe p. 2-191..192](https://uk.misumi-ec.com/pdf/fa/p2_0191.pdf) (`CBSTSE2`, `CMM-4`) | **Verified PDF** (undated) |
| `F04`–`F08` | Azuma Neji sheets: [LH][F04], [SLH (`SLH0205`)][F05], [EH (`EH0206/14/16`)][F06], [SEH][F07], [SSH][F08] | **Verified PDFs** (undated, no head/length tolerance) |
| `F09` / `S9` | [ISO 14581:2013 preview](https://cdn.standards.iteh.ai/samples/56219/1ae60f07e2a24bb691e8e71ff0a064f4/ISO-14581-2013.pdf) (M2, T6) | **Verified PDF preview** (1st ed. 2013-09-15) |
| `F10` / `S6` | [ISO 4762:2004 preview](https://cdn.standards.iteh.ai/samples/34460/06335046afaf46fb8e84d91a3eda001d/ISO-4762-2004.pdf) (M1.6, M2, M3) | **Verified PDF preview** (4th ed. 2004-03-01) |
| `F11`–`F13`, `S1`–`S3`, `S14` | NBK `SNZCXS-M1.6` (`-ALK`), `SSHS-M2-SD`, `SLH`/`SLHS-M2`, `SNZS-M2-14` | **Search-extract-only (HTTP 403).** Open vendor page & CAD drawing directly before ordering |
| `F14`–`F20` | ISO 4759-1 / 14580 / 10664, Accu, SAIMA, Wiha 42477 / Wera 2067 & 2054, Yamawa SP 1.5P (`engineering/small_taps/sources.json`) | **Search-extract-only / live catalog** (2026-12-30; `OSG 22801` dropped as straight-flute / unrated for stainless) |
| `S5` | [ruthex RX datasheet, 15.08.2022](https://www.igo3d.com/mediafiles/Sonstiges/Ruthex/ruthex_Datenblatt_RX-Serie.pdf) | **Verified PDF** (maker sheet via reseller) |
| `S7` | [Normtorial DIN 985 / ISO 10511](https://normtorial.com/nuts/iso-10511-din-985/) | Secondary table (search extract) |
| `M-S01`–`S06` | [Mosrac J1506 drawing V1.0](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) & [STEP archive](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip) | **Verified primary PDF & STEP** (`2026-11-28` / `2026-12-02`; STEP uses internal `DQ1508` assembly name with revised part numbers—bare DQ1508 specs do not transfer) |

[F04]: https://www.azumaneji.co.jp/images/products/lowHead/spec-lh.pdf
[F05]: https://www.azumaneji.co.jp/images/products/lowHead/spec-slh.pdf
[F06]: https://www.azumaneji.co.jp/images/products/lowHead/spec-eh.pdf
[F07]: https://www.azumaneji.co.jp/images/products/lowHead/spec-seh.pdf
[F08]: https://www.azumaneji.co.jp/images/products/lowHead/spec-ssh.pdf
