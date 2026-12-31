# HAND20

<p>
  <img src="docs/renders/hero.jpg" width="49%" alt="HAND20 in the hero pose with the ring and little fingers curled toward the palm">
  <img src="docs/renders/round-ok.jpg" width="49%" alt="HAND20 forming an OK sign with the thumb and index finger">
</p>

A right-hand mechanical design with 20 independently driven joints and removable white cover options. The sole active design is **HAND20 R120 L8** (thumb MCP seat rolled `-120°` with a `+8°` palmar lift at the CMC carrier, keeping the same four thumb axes), with the **416-part working hand** as the primary assembly and a separate unpowered 23-part passive hand for initial cold-fit checks. **No physical hardware is available and nothing has been printed, bought, measured, or powered yet.** See [STATUS.md](STATUS.md) and [docs/verification.md](docs/verification.md) for active holds and verification scope.

<p>
  <img src="docs/renders/palm.jpg" width="49%" alt="Open HAND20 palm with the thumb extended and the finger drives exposed">
  <img src="docs/renders/palm-cutaway.jpg" width="49%" alt="The same palm in cutaway, showing the support ribs, wiring and circuit board">
</p>

The palm shell is part of the frame. The cutaway on the right reveals the ribs, wiring and circuit board beneath it.

## Start here

### Source checkout versus local distribution

This repository holds editable Python CAD source, verification code, drawing source, and documentation. Generated 3D viewers, STEP/GLB/BOM bundles, native FreeCAD and Blender scenes, motion film, and offline Kobra X `.3mf` print kits live in a separate local `dist/` folder that is not tracked in source control.

| What you want | Open in a local `dist/` package | Or in a fresh checkout |
| --- | --- | --- |
| Release landing page | `dist/index.html` | Rebuild via [delivery/README.md](delivery/README.md) |
| Interactive 416 working hand | `dist/working/hand20-working-416.html` (offline WebGL 2 player; warnings flag sampled angles only, sliders are not interlocked) | Rebuild via [viewer/README.md](viewer/README.md) |
| Working-hand motion film | `dist/working/rig/hand20_slim_working416_motion_1440.mp4` | Kinematic playback only (index pinch + fist via fold) |
| STEP, BOM, and GLB exports | `dist/slim/working/` (primary 416), `dist/slim/mechanism/` (412), `dist/slim/mechanical/` (443), `dist/slim/balanced/` (431), `dist/slim/organic/` (419) | Rebuild via `python -m slim.build` and `python -m tools.working_hand` |
| Standalone yoke STEP & fit surrogate | `dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step` (steel), `dist/fit-only/` (unpowered fit only) | Isolated from Kit 8; `17-4PH H900` steel required for powered use |
| Offline 416 motion program | `verification/working416/` | [Working 416 program](docs/working-program.md) |
| Drawings & URDF bundles | `dist/drawings/` (8 Slim A3 sheets + DXF), `dist/urdf/` (`412`, `416`, `443`) | [drawings/README.md](drawings/README.md), [tools/urdf/README.md](tools/urdf/README.md) |
| Native CAD and scene editing | `dist/native/hand20_slim_working416_staged_rig.blend` and `dist/native/hand20-slim-working-pose.FCStd` (articulated 416 in `dist/`; three native static `.FCStd` files are optional adjacent downloads) | [tools/freecad](tools/freecad/README.md), [render](render/README.md) |
| 1:1 hand size check | `dist/print/size-check/` | [A4](docs/size-check/hand20-size-check-A4.pdf), [US Letter](docs/size-check/hand20-size-check-Letter.pdf), [guide](docs/size-check/README.md) |
| Offline print library (`v40`) | `dist/print/MANIFEST.json` (`19` kits / `48` projects full; `14` / `34` unpowered) | [First prints](docs/first-print.md), [Kobra filament](docs/kobra-filament.md) |
| Motor inquiry and bench intake | `dist/intake/` | [English draft](docs/evidence/research/j1506_leaded_sample_request_en.txt), [Chinese draft](docs/evidence/research/j1506_leaded_sample_request_zh.txt), [intake kit](qualification/motor_intake/README.md) |

### Primary assembly: 416-part working hand (R120 L8)

The primary interactive and mechanical reference is the **416-part working hand** (`working`), pairing the 412-part bare R120 L8 mechanism (`mechanism`) with 4 cast elastomer fingertip cups on the long fingers plus the cast thumb pad.

* **Thumb architecture (R120 L8).** Opposition and CMC axes and motors stay fixed (`thumb_opposition`, `thumb_cmc`, `thumb_mcp`, `thumb_ip`). Only **`thumb_cmc_yoke`** changes structurally into a single canted, re-clocked `17-4PH H900` machined carrier (`+8°` lift before the MCP offset, `-120°` roll at the MCP seat, preserving the factory root screw pattern and seat, with `0.65 mm` rear web setback and `5.95 mm` `+Z` corner). All 15 PETG printed mechanism parts keep their same local meshes.
* **Warm-white structural finish.** Warm-white `#E6E5E0` is applied to 40 named structural parts and the 5 fingertip pads, while retaining all purchased motors, fasteners, inserts, board, and wires in engineering colors and preserving all underlying materials and processes.
* **Named poses and motion boundaries.** Canonical R120 L8 motion checks cover staged paired paths on the primary **416 working hand** (`44` native + `12` display = `56` paths, [working-program.md](docs/working-program.md)) and **443 Plate** (`44` native paths). Independent thumb jogs in either CMC direction can put wire through metal ([cmc_interference](verification/cmc_interference/README.md)) — use staged paired paths only, never treat manual sliders as interlocked or checked playback. All seven sampled direct fist shortcuts in Working 416 and all six in Plate 443 collide at the `75%` sample; route through `fold` (`via_fold`) and stop at contact. **`round_ok`** (`81.305°` thumb pitch) is a viewer-only display pose staged through `ready_ok` (no shortcut, not physical contact). **Nominal digital geometry only — not motor commands, not load or contact-force proofs.**

### Variants (all share the same R120 L8 thumb mount)

Working fingertip cups and full-hand covers/gloves are **physically non-interchangeable** — do not mix cups, Plate shells, or glove skins across variants. Gloves and full-hand covers remain secondary and unfabricated. The 4-look viewer (`dist/viewer/hand20.html`) provides visual coverage of four static poses each for Pearl (`419`) and Seam (`431`) alongside Plate (`443`) and bare Mechanism (`412`), distinct from the primary `416` Working hand, with **no pose interpolation safety**.

| Variant | Export folder | Parts | Role |
| --- | --- | ---: | --- |
| **Working hand (primary)** | `working` | 416 | Primary dynamic working hand (412 bare + 4 cast finger cups, thumb pad included) |
| Bare reference | `mechanism` | 412 | Exposed pivots, roots, screws, and reference wire looms |
| Plate | `mechanical` | 443 | Slim white segmented shells ([gloves/mechanical](gloves/mechanical/)) |
| Seam | `balanced` | 431 | Secondary precision-knit glove concept ([gloves/balanced](gloves/balanced/README.md)) |
| Pearl | `organic` | 419 | Secondary smooth cast skin concept ([gloves/organic](gloves/organic/README.md)) |

Historical archives (superseded thumb mounts, earlier Slim s0.2, Baseline v1.x in [handcad/](handcad/), and experimental [contour/](contour/)) are isolated and must never be mixed with HAND20 R120 L8 parts.

### First cold-fit plan on the Kobra X (unpowered)

All cold-fit projects target an Anycubic Kobra X with a `0.4 mm` nozzle and PETG. **All print packages remain under physical hold** until the filament spool and print process are verified ([kobra-filament.md](docs/kobra-filament.md)). Projects carry geometry and slicer settings only — **no G-code, no Mac slicer scripting, and no automated printing**.

| Order | Step | Where |
| ---: | --- | --- |
| 1 | 1:1 landmark sheet on paper at 100 % | [A4](docs/size-check/hand20-size-check-A4.pdf) or [US Letter](docs/size-check/hand20-size-check-Letter.pdf) |
| 2 | Filament & process check (external optional Plate 0 copy trial, gauge first) | [Kobra filament](docs/kobra-filament.md) |
| 3 | First fit coupon (hole and slot ladder) | [01_ladder](printing/kit/01_ladder_PETG_sample.3mf) or `dist/print/1-printer-check/` |
| 4 | Unpowered 23-part passive hand (7 approved `.3mf` projects; single flexion joint trial first) | `dist/print/2-passive-hand/` ([First prints](docs/first-print.md)) |

* **Kit notes (`v40`):** Kits `4b` and `4d` are **withdrawn**. Kit **`4c-thumb-stencil-aid`** is an independent `thumb_ip_tip` alignment aid & `P4a+P4b` 1:1 mask only (zero dependency on `4b`/`4d`; no adhesive selected). Original `8b` panel and `8d` nail/cap remain **held** (separate isolated relief components must never silently replace production). Cover print molds (`10c-cast224-pad-molds`) do not substitute for a matching sleeve. All trials and new covers remain unqualified; never mix kits.
* Regenerate raw unpowered passive-hand STLs and STEPs with `python -m tools.passive_kit --out dist/passive_kit` ([guide](tools/passive_kit/README.md)).

### Actuator intake, wires, and shopping priorities

First fit is a **supported, stationary, disconnected** check only. Do not order 20 motors, machine metal, cut a speculative harness, or fabricate electronics before characterizing **one** Mosrac J1506 sample with its mating harness against written supplier answers.

* **Priority 1 (cold-fit starter):** One `eSUN PETG+ White` spool ([kobra-filament.md](docs/kobra-filament.md)), calipers, `2.5 mm` hex key, and a small M3 starter pack for **one** passive flexion joint (distinct from the `59`-piece full passive hardware set; see [Hardware decisions](docs/hardware-decisions.md)).
* **Priority 2 (after written Q1–Q10 replies):** At most **one** Mosrac J1506 sample with mating harness ([English draft](docs/evidence/research/j1506_leaded_sample_request_en.txt), [Chinese draft](docs/evidence/research/j1506_leaded_sample_request_zh.txt), [10-item questionnaire](docs/evidence/research/motor-supplier-questions.md)). **Do not order a default extra magnetic encoder** unless the physical sample requires one ([factory-leads.md](electronics/factory-leads.md)).
* **Priority 3 (held until 1-motor intake, bench pass, and wiring/thermal holds clear):** Remaining 19 motors, machined metal (`17-4PH H900` `thumb_cmc_yoke` and roots/yokes), interposer PCB, and harness.

## Rebuild from source

Run from `hands/hand20` with Python 3.12. See [docs/reproduce.md](docs/reproduce.md) for full rebuild steps.

```sh
python -m pip install -r requirements.txt -r viewer/requirements.txt
python -m tools.passive_kit --out dist/passive_kit
python3 -B -m tools.working_program validate --proof verification/working416
```

## More

[Independent engineering review and regression results (2026-12-31)](docs/review-2026-12-31.md)

[STATUS](STATUS.md) · [Verification](docs/verification.md) · [First prints](docs/first-print.md) · [Kobra filament](docs/kobra-filament.md) · [Build sequence](docs/build-sequence.md) · [Hardware decisions](docs/hardware-decisions.md) · [Working 416 program](docs/working-program.md) · [Thermal study](engineering/thermal/README.md) · [Source rebuild](docs/reproduce.md) · [Slim architecture](slim/architecture/contract.md) · [Electronics](electronics/README.md) · [Factory leads](electronics/factory-leads.md)
