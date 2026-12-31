# Unpowered Passive 23-Part Fit Hand — Hardware Decision & Buyer Guide

**Scope: Unpowered passive 23-part fit hand ONLY (`23 prints + 59 hardware = 82 solids` including washers; fit gauge separate).**
No printed geometry changes. Commercial matching component documentation only — **no print, sourcing availability, tightening torque, final fit, or physical qualification claims.**

*Separate from (do not mix with):* earlier `M3 × 16` / `M3 × 12` bare trials and `67`-solid control (legacy — retained only for reproducing older audits), `passive true_cuff` guide, independent overtravel bench rig (`1 × M3 × 16` + `3 × M1.6 × 6` in `rig_fasteners.md`), and the powered hand BOM (`crosswalk.csv`).

---

## 1. Adopted Default Hardware Bill (82-Solid Passive Fit Hand)

*Procurement note: Do not assume live vendor stock; buy 1 joint's worth or a single small fit pack first to pass the dry-fit trial below, then buy spares.*

| Buyer Qty | Joint Assignment | Standard & Size | Checked Envelope (mm) | Verified Primary Links (`HTTP 200`, `2026-12-30`) |
|---:|---|---|---|---|
| **17** | `15` finger/thumb flexion + `2` wrist | **ISO 4762 / DIN 912 `M3 × 18`** full thread (`P = 0.50`, `2.5 mm` hex) | `l = 17.65–18.35` (`±0.35`, `b = 18` full thread), `dk = 5.32–5.50` plain / `5.68` knurled, `k = 2.86–3.00`, `s = 2.52–2.58`, `t_min = 1.30`, `da_max = 3.60`, `dw_min = 5.07` | [Aspen ME127-305X18 (A2)](https://www.aspenfasteners.com/m3-0-5-x-18mm-din-912-iso-4762-metric-hex-socket-head-cap-screws-a2-stainless-steel/); [Aspen ME266-305X18-00900 (12.9)](https://www.aspenfasteners.com/m3-0-5-x-18mm-din-912-iso-4762-metric-hex-socket-head-cap-screws-class-12-9-steel-plain/); [Aramfix ISO 4762 PDF](https://www.aramfix.com/content/files/i762caill/datasheet%20iso%204762.pdf) |
| **5** | `5` dorsal spread / thumb opposition | **ISO 4762 / DIN 912 `M3 × 14`** full thread (`P = 0.50`, `2.5 mm` hex) | `l = 13.65–14.35` (`±0.35`, full thread), same `M3` head/drive/fillet envelope as above | [Aspen ME127-305X14 (A2)](https://www.aspenfasteners.com/m3-0-5-x-14mm-din-912-iso-4762-metric-hex-socket-head-cap-screws-a2-stainless-steel/); [Aspen UB022-305X14-001600 (12.9)](https://www.aspenfasteners.com/m3-0-5-x-14mm-din-912-iso-4762-metric-socket-head-cap-screws-hex-socket-drive-class-12-9-steel-plain-unbrako/); [Fuller ISO 4762](https://fullerfasteners.com/tech/iso-4762-12474-specifications-hex-socket-cap-screws/) |
| **22** | All `22` hinges (15 flex, 5 spread/opp, 2 wrist) | **DIN 985 `M3`** hex nylon-insert locknut (`P = 0.50`, `5.5 mm` hex) | `s = 5.32–5.50` AF (fits `5.70 mm` hex pocket), `h = 3.70–4.00`, metal thread `2.40` | [Aspen ME223 (A2)](https://www.aspenfasteners.com/m3-0-5-din-985-metric-hex-nylon-insert-stop-lock-nuts-a2-stainless-steel/); [Fasten.it DIN 985](https://www.fasten.it/en/norms/norm/din_985) |
| **15** | **One under each of the 15 flexion socket HEADS only** *(never under a nut; none on wrist or spread)* | **DIN 433 / ISO 7092 `M3`** small-OD flat washer (`3.2 × 6 × 0.50`) | `ID = 3.20–3.38`, **`OD = 5.70–6.00`** (for `Ø6.20 mm` counterbore), `t = 0.45–0.55` | [Aspen DIN 433 M3 A2](https://www.aspenfasteners.com/m3-din-433-iso-7092-metric-flat-washers-small-outside-diameter-a2-stainless-steel/); [Aspen DIN 433 PDF](https://www.aspenfasteners.com/content/pdf/Metric_DIN_433_spec.pdf); [Fasten.it ISO 7092](https://www.fasten.it/en/norms/norm/din_en_iso_7092) |

*Warning:* Standard **`DIN 125 / ISO 7089 M3`** washers (`OD = 7.0 mm`) **will not fit** inside the `Ø6.20 mm` head counterbore.

---

## 2. Mandatory Single-Joint Dry-Fit Trial & Caliper Checks

1. **Trial ONE flexion joint before assembling the hand:**
   - Drop a loose `DIN 433 M3` washer into the printed `Ø6.20 mm` head counterbore — it **must drop freely** to the seat.
   - Check that the washer **seats flat under the `M3 × 18` socket head**. *Known under-head radius risk:* ISO 4762 `M3` allows `da_max = 3.60 mm` while `DIN 433` has `ID = 3.20–3.38 mm`, so the screw fillet may ride up on the washer inner rim (`~0.1–0.2 mm` rise or slight tilt). If the washer binds in the counterbore or will not seat acceptably, **stop — do not force it**.
   - Thread into the `DIN 985 M3` locknut, confirm full engagement and **positive prevailing nylon drag**, and verify zero binding across the joint's range of motion.
2. **Measure tail protrusion before moving the hand:**
   - Nominal `0.50 mm` washer stack places the `M3 × 18` tail **`0.30 mm` recessed** and the head **`1.10 mm` recessed** inside the clevis (CAD checks in `passoption115`, `fasteners115`, `snapshots/passrisk110/out`). Worst-case tolerance stacks can still stand proud.
   - **Bare flexion joints:** tail must be **`<= +0.25 mm` proud** of the outer PETG wall.
   - **Fabric sleeve or any covered joint:** tail **MUST be flush or recessed (`<= 0.00 mm`)**.
   - **If over limit:** swap for a shorter measured screw or reject the screw. **Do not use tape as a substitute; do not use improvised trimming as a default.**
3. **Conditional fallback (`M3 × 18` / `M3 × 14` without washers):**
   - Permitted for **bare fit only**, subject to the **same strict caliper (`<= +0.25 mm`) and prevailing nylon-drag checks**. Do **not** use generic `M3 × 16` / `M3 × 12` without washers as a general substitute.

---

## 3. Recommended Assembly Sequence

1. Assemble all **15 off-palm flexion joints** (`M3 × 18` + `1 × DIN 433 M3` washer under each socket head, never under a nut) across all digits.
2. Bring the assembled finger/thumb chains down onto the palm along the palmar normal.
3. Install the **5 dorsal `M3 × 14`** spread/opposition screws (`without washers`).
4. Install the **2 wrist `M3 × 18`** screws (`without washers`).

---

## 4. Legacy Reference Label
- **Legacy (`67`-solid control):** `17 × M3 × 16` + `5 × M3 × 12` + `22 × DIN 985 M3` (`without washers`) is retained **solely for reproducing older audits** and is not the default build configuration.
