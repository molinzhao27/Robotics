# `hand20.verification.passive_assembly`

Portable B-Rep verification suite and bundled real evidence (`140 KB` total, SHA-256 verified, zero host paths) for the **unpowered 23-part passive fit hand** (`passbuild102` + `base110` 44 revised routes).

## Current Default Hardware Decision (Unpowered 23-Part Passive Hand ONLY)
- **82-solid washed hardware set (23 PETG prints + 59 hardware; gauge separate):**
  - `17 × M3×18` (15 finger/thumb flexion + 2 wrist, fully threaded ISO 4762 / DIN 912)
  - `5 × M3×14` (spread / opposition, fully threaded ISO 4762 / DIN 912)
  - `22 × DIN 985 M3` nylon locknuts
  - **`15 × DIN 433 / ISO 7092 M3` small washers (`3.2 × 6 × 0.50 mm`, ID `3.20–3.38`, OD `5.70–6.00`, t `0.45–0.55`)** — one under each of the **15 flexion socket heads only** (never under a nut; none on wrist or spread).
- **Mandatory 1-joint physical dry-fit:** Loose DIN 433 washer must drop freely into the printed `6.20 mm` counterbore and seat flat under the head (under-head fillet compatibility is not verified from ideal CAD cylinders); otherwise stop and do not force (regular DIN 125 `OD 7 mm` will not fit). Buy one sample for fit before spares.
- **Pre-motion caliper & drag gates (no torque/final-fit/print-success claims):** Verify full nylon engagement, prevailing drag, and bind-free hand motion. Nominal washed stack leaves tail `-0.30 mm` recessed and head `1.10 mm` recessed; measure before moving: tail **≤ +0.25 mm** proud on bare flexion joints and **≤ 0.00 mm (flush or recessed)** on any fabric-sleeved or covered joint (if over, swap for a shorter measured screw or reject — no tape substitute, no improvised trimming as default).
- **Recommended assembly sequence:** Fit the 15 off-palm flexion screws + washers first across all digits, bring chains down via palmar normal, then fit the 5 dorsal `M3×14` spread/opposition screws and 2 wrist `M3×18` screws.
- **Distinction from legacy controls:** Earlier `17× M3×16 + 5× M3×12` (67-solid) and unwashed `18/14` checks are preserved strictly as historical / conditional controls — never as the default bill. Keep distinct from the `true_cuff` guide, independent overtravel bench (`1 × M3×16`), and powered Slim bill. See also [washer_fit.md](washer_fit.md) and [passive_fasteners.md](../../hardware/passive_fasteners.md).

---

## Bundled Verified Evidence (`evidence/`, 140 KB total)

All 4 verified JSON reports are bundled source-relative in `evidence/` with SHA-256 verification (`evidence/MANIFEST.sha256`), so clean-checkout `pytest` runs all quantitative checks and negative controls with zero external path dependencies:

| Evidence File | Role | Size | Primary Scope |
|---|---|---:|---|
| `evidence/passrisk117_report.json` | **CURRENT DEFAULT** (`82` solids) | 27 KB | `18/14 + 15× DIN 433` head & nut CAD audit across all 44 `base110` routes (`924` waypoints) |
| `evidence/passrisk110_report.json` | Unwashed `18/14` control | 38 KB | 44-route continuous-path & relative-spread MCP tail-risk audit |
| `evidence/passfit107_report.json` | Length tradeoff (`+0/+1/+2 mm`) | 39 KB | 8-pose `poses62` tail clearances, pocket depth, & palmar/wrist insertion sweeps |
| `evidence/passfit104_report.json` | Legacy `67`-solid `16/12` control | 36 KB | Neutral B-Rep validity, 67-vs-23 parity, 2,211-pair collisions, & tool access |

### Running Tests on a Clean Checkout
```bash
python3 -m pytest -v verification/passive_assembly/
```
- When no `PASS*_REPORT` env var is set, tests validate the bundled `evidence/*.json` files against `evidence/MANIFEST.sha256` (skipping cleanly with a reproduction hint only if optional `evidence/` files were removed).
- When an explicit env var (`PASSFIT104_REPORT`, `PASSFIT107_REPORT`, `PASSRISK110_REPORT`, `PASSRISK117_REPORT`) is provided, missing files, malformed JSON, swapped schemas, host-path leaks, or out-of-limit metrics **always fail**.

### Regenerating Any Report From Scratch (Single-Core, Timeout-Bounded)
```bash
# Current default 82-solid washed hardware (passrisk117):
PY=/path/to/venv/bin/python ONE_THREAD=/path/to/ops/cap/one_thread.py \
PASSBUILD_DIR=/path/to/passbuild102 BASE110_DIR=/path/to/hand20 \
./reproduce_passrisk117.sh

# Historical / control reproductions:
#   ./reproduce_passrisk110.sh   (44-route unwashed 18/14 control)
#   ./reproduce_passfit107.sh    (8-pose length tradeoff & assembly sweeps)
#   ./reproduce_passfit104.sh    (legacy 67-solid bare 16/12 control)
```
