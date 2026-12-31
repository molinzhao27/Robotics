# HAND20 Slim | surface study
**Archived surface study using Slim s0.1 envelopes.** The procedural surface explores white knit and finger proportions. Its dimensions come from the model. Wall thickness, seams, fasteners, installed wiring and motion clearances remain outside the study.

| File | What it does |
|---|---|
| `targets.json` | All proportions, palm sections and poses, in mm and degrees. Edit this first. |
| `shell.py` | Builds the skin as an implicit surface and writes a mesh with knit coordinates. |
| `scene.py` | Blender 5 studio, knit material, cameras. |
| `measure.py`, `measured.json` | Reads outer sizes back from the finished surface. |
| `check_fit.py` | Samples skin clearance at the 16 long-finger drive envelopes in one pose. |
| `page.py` | Composes the open view and the preview page. |
| `renders/` | Five renders of the procedural surfaces, up to 1600 px. |

The [Slim](renders/slim-hero.jpg) and [Slender](renders/slender-hero.jpg) renders compare two form targets. Slender assumes a different distal actuator layout that remains unverified.

```bash
uv run shell.py --pose reach --tier slim --step 1.0 --refine 2 --out build/reach_hi.npz
blender -b --factory-startup -P scene.py -- --mesh build/reach_hi.npz --view hero --out build/hero.png   # add --gpu for OptiX
uv run measure.py && uv run check_fit.py open
uv run page.py build study.html   # needs hero, detail, side, plan_back, plan_palm, and the Slender hero saved as reference.png
```
Poses `reach`, `open`, `zero`. Tiers `slim` (J1506 in the fingers) and `reference` (shown as "Slender", the Wuji taper. It needs motors turned or moved out of PIP and DIP, unproven). Drafts: `--step 1.3 --refine 1`, about 30 s. `--save scene.blend` keeps an editable file.

## Rules of the look
1. One long taper from first bone to tip. No swell, waist or dart. The last bone closes in one convex line.
2. Flat-sided section (superellipse 3.7) along the bones, softening to 2.2 at the pad.
3. Depth changes slowly. The pad hangs below the bone and the nail side stays flat.
4. One thin low web, then a clean V.
5. The back is a single taut field. Knuckles show only as a change of light.
6. Detail comes from knit gauge alone: V-stitch jersey 0.80 x 0.64 mm, round grip dots about 1 mm apart, a tighter course at the bends. Relief 0.12 mm. Changes feather over 3 mm, never a stripe.
7. Three calm grip fields on the palm: thumb oval, heel teardrop, knuckle pill.
8. Nails are 11 mm satin plates set flush, the only smooth surface.
9. White is 0.86 albedo, roughness 0.86, light sheen. Dark field, one raking key from the thumb side, one thin cool rim.
