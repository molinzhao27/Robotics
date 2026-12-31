# HAND20 interposer prototype P0

**Provisional. Not released for fabrication, assembly or power.** No current, voltage, thermal or safety rating is claimed. The folder deliberately contains no Gerber or drill files.

| Folder | What it is |
|---|---|
| `interposer/` | KiCad 9 schematic and routed 46 x 30 x 1.2 mm two-layer board. Five separate lanes, 20 one-to-one nets, ten connectors |
| `tap/` | KiCad 9 schematic and routed 11.6 x 7.6 x 0.4 mm bench test board for one motor position |
| `lib/` | The symbols and footprints both projects use, linked by relative path |
| `review/` | Schematic PDFs and board pictures, for reading only |
| `bom.csv`, `check.py`, `results.json` | Parts, the checker and its last result |

The original placement study in the parent folder is unchanged and still owns the connector positions.

## Interposer
Each lane joins one wrist connector to one digit connector: J1 to J6 thumb, J2 to J7 index, J3 to J8 middle, J4 to J9 ring, J5 to J10 little. **Pins on this board:** 1 supply, 2 return, 3 and 4 the data pair. Nothing is shared between lanes, and there is no protection, termination or active part.

Seen from the back of the hand with the fingers up, pin 1 is on the left at `J1..J5` and on the right at `J6..J10`. It is the pad beside the white dot and the `S` mark. Check the bare board and each loose harness by continuity, before either is joined to a motor or the bench box.

**Do not copy this pin order to a motor.** The motor contacts are unknown.

| World datum, mm | Baseline | Slim |
|---|---:|---:|
| Board underside / top Z | 10.0 / 11.2 | 3.0 / 4.2 |
| Board centre X | 0 | **+3** |
| Board edges Y | 9 / 39 | same |
| Holes from board centre X | ±20, at Y 19 and 29 | same |

KiCad X = 100 + world X and KiCad Y = 100 - world Y, for a board centred at X 0. Slim is a rigid move of (+3, 0, -7), so the files do not change. That keeps the board 3.35 from the thumb motor and its wire zone, against 0.39 if it stayed at X 0.

Connectors, holes and outline are locked. Keep screw heads and washers within Ø5 and support the board only at the four washers.

## Wires
The board header `DF57H-4P-1.2V(21)` (tin-plated, `29 V AC/DC` UL / `+75 °C` UL incl. self-heating / `30` mating cycles / no live mating) takes either plug. Do not mix parts between options, and never reuse a housing after contact extraction (`ETAD-H0249`).
* **A, suits Slim:** `DF57H-4S-1.2C` (max loose body `6.05 × 4.80 × 1.35 mm`, mated `~1.55 mm` max) with `DF57-2830SCF`. 28–30 AWG, jacket `0.50 to 0.63 mm` (`1.5 A/pin` @ 28 AWG, `1.0 A/pin` @ 30 AWG in 4-pos). No Hirose pre-crimped leads; hand tool `HT305/DF57-2830HC` is UL1571-only and special-order (~$2,305) — budget contract crimping with `AP105-DF57-2830S`. Fine-strand flex leads (e.g. Cooner `65/46`) are not in Hirose's 7-strand crimp table (`ETAD-H1041-00`) and require pull (`≥ 16 N` @ 28 AWG) and cross-section qualification or static `UL 10584` pigtail decoupling.
* **B, baseline alternative:** `DF57AH-4S-1.2C` (max loose body `6.05 × 4.80 × 1.55 mm`, mated `~1.75 mm` max) with `DF57-2628SCF(41)`. 26 to 28 AWG, jacket up to `0.88 mm`, too thick for the `0.80 mm` Slim wire limit. Press applicator (`AP105-DF57-2628S`) only.

## Tap board
W1 is trunk in and W2 is trunk out. The trunk runs straight through. Tails W3 to W6 are **disconnected** until someone closes the matching solder bridge, JP1 to JP4. Leave every bridge open until that motor contact has been identified on the real sample.

It is a bench aid and has not been fitted to a motor. Slim uses individual leads and does not need it. On paper, 0.4 board + 0.63 wire + 0.1 insulation is 1.13 mm of the 1.30 mm ahead of the running gap. Solder height and wire bends are not included.

## Check & current ERC/DRC audit
```
python3 -I check.py --cli kicad-cli --faults --report results.json
```
Needs KiCad 9 and only the Python standard library. It reads the parent study when present, otherwise use `--study FOLDER`. It runs KiCad's own schematic, layout and schematic-to-board checks with all severities shown, compares the pads with the Hirose land pattern, and confirms that seven deliberate faults are caught.

* **Native KiCad 9.0.9 audit (`results.json`):** **0 errors and 0 warnings on both boards**, 0 unrouted, 0 schematic mismatches, 7 of 7 faults caught. All 18 KiCad files (`interposer/`, `tap/`, `lib/`) remain **byte-identical** to `results.json` SHA-256 hashes, and parent `../interposer.kicad_pcb` remains unchanged (`interposer_sha256_unchanged: true`).
* **2026-12-30 host audit (`kicad-cli` unavailable on this Mac):** Verified offline via `check.py` geometry/study/BOM parser plus SHA-256 verification of all 18 hashed KiCad files against `results.json` (0 mismatches). Physical outlines, connector placement, and mechanical datums were not modified.
* **Native rerun still open:** The private KiCad 9.0.9 copy used for `results.json` is no longer on the GPU PC, and none is installed on this Mac. File-only checks repeat the clean geometry, study and BOM results but catch only 2 of the 7 deliberate faults (moved connector, missing paste). ERC, DRC, schematic parity and the other 5 faults rest on the earlier native run of the same 18 files.
* A clean ERC/DRC result means the files agree with each other and with the chosen layout rules. It says nothing about current, voltage, heat, flex life or motor compatibility.

## Drawing verification & still open
1. **Hirose drawing & 2× KiCad-vs-CAD fit audited (`EDC-343906-21-04` Rev 0, 2023-11-20):** Whereas legacy 2014/2018 catalog layouts printed `(Thickness: 1.0mm)` under PCB layout, Hirose's current controlling 2D header drawing `EDC-343906-21-04` specifies **`RECOMMENDED METAL MASK (FREE) THICKNESS : 0.1mm`** (100% aperture ratio) with **no `1.0 mm` PCB thickness limit**. A `0.1 mm` stencil spec is not a blanket `1.2 mm` PCB approval: keep `1.2 mm` FR-4 only with **`≤ 0.02 mm` warpage** across the connector span and verified reflow (`250 °C max ≤ 10 s`, `≥ 220 °C ≤ 60 s`, 2 cycles max). Actual drawn pads (`0.60 × 0.85` signal at lower bound of `0.6 +0.05/0 × 0.85 +0.05/0`, `0.70 × 0.80` hold-downs, `0.10 mm` stencil area ratio `1.76`, `DF57_no_conductor` `4.90 × 1.50` on `F.Cu`) have **zero confirmed discrepancy** against `EDC-343906-21-04`, so no KiCad artwork mutation is required. Across all 10 headers (`6.80 × 4.35 × 1.55 mm` max body) and 4 M2 Ø5 washers: min pad-to-edge `1.200 mm`, body-to-edge `1.325 mm`, body-to-body X gap `1.200 mm` (`8.0 mm` pitch), inboard swing-lock Y corridor `18.650 mm`, body-to-washer `1.866 mm`, and mated `DF57H` clearance to Slim `palm_guard` (`Z = 8.8 mm`) is `3.05 mm`.
2. **One-unknown-sample-first gate:** Identify J1506 motor contacts, polarity, pinout, protocol and DC vs phase current on a single physical sample before closing any tap bridge or releasing a board.
3. **Copper, thermal & voltage limits:** Choose copper weight and finish, then measure voltage drop, return-leg shift, and connector body temperature inside the enclosed palm against the binding **`+75 °C` UL cap** (incl. self-heating) and **`29 V AC/DC` UL cap**. The `0.6 mm` minimum feed width is a layout rule, not a current rating.
4. Data impedance is not controlled. Pair lengths match within 0.23 mm, but the pair is not a verified transmission line.
5. Strain relief, wire flex life (post-brace Option C `d2f6a8dfe4da8a88` moving `R_c = 5.75–6.25 mm` on thumb, `6 / 15` crossings still outside `OUTER_X = -10.85 mm` packing allowance on HOLD; widened-duct static wrist tightest `B1-S0` `3.47 mm` solver / `3.36 mm` exported / `3.47 mm` stored ([basis](../limits.md)), `J1–J5` `±0.20 mm` cut + `A-A-52081-C-3` Finish C elastomer strap flush at `Y = 1.00 mm` rejecting `0.10 mm` feeler, `B1-S3` `thumb_cmc` `+0.05..+0.20 mm` (`nom+0.125 ± 0.075 mm`, reject `< +0.05 mm`), `B2..B5-S2` finger spreads `±0.10 mm`; static `ring.feed` `3.63 / 3.61 mm`, `little.feed` `4.17 / 4.18 mm`, historical stress `3.18–4.30 mm`), crimp pull-force on fine-strand wire, and board-down `J6–J10` ordered `45°` slant / inboard swing-lock service access are unproven.
6. KiCad's STEP export of the interposer body is 1.11 mm thick because it leaves out copper and mask. Use 1.2 mm in the CAD.
