# Slicing and printing the Seam nail tools (Linux)

Ten small PETG tools for placing film nails on a glove that is **off the robot hand**. No power involved.
Nothing in this folder has been sliced or printed yet.

## Before slicing

1. `sha256sum -c SHA256SUMS`. Stop on any mismatch.
2. Use a fresh folder. Do not reuse plates or tools from an older nail kit, even if the names match.
3. Slice on Linux only, with Anycubic Slicer Next 2.0.0.7 and `printing/linux_review` from the project.

## Input files

| File | Tools | Use |
|---|---|---|
| `middle_trial.3mf` | form M, gauge M | slice and print first |
| `remaining_eight.3mf` | forms and gauges T, I, R, L | print only after the trial nail worked |
| `all_ten.3mf` | all ten | optional, for one plate instead of two |
| `stl/*.stl` | one tool each | same shapes, already in print position |

The 3MF files hold shapes and positions only. The slicer will ask for, or fall back to, a printer preset: choose the ones below.
Keep the tools as they lie. Do not rotate, scale, repair or auto-orient them.

## Settings

| | |
|---|---|
| Printer | Anycubic Kobra X, 0.4 mm nozzle |
| Material | PETG, any colour but white |
| Layers | 0.16 mm, first layer 0.20 mm, first layer line 0.42 mm |
| Walls | 3, Arachne |
| Infill | 20% gyroid |
| Supports, brim | none |
| Scale | 100% |

Wall settings that worked on the older kit of the same design. A starting point, not proof for these shapes:

| Plate | Least line width | Least feature | Transition angle |
|---|---|---|---|
| `middle_trial` | 60% | 15% | 25 |
| `remaining_eight` | 65% | 15% | preset |

The stock PETG preset sets the bed to 75 C. Anycubic's PETG sheet says 60 to 70 C. Note which one you used.

## Accept a plate only if

- All parts are there, at the sizes in `verify.json` (`size_mm`), within 0.05 mm.
- No line is missing, floating or outside the part. The raised or sunk letter reads right: T, I, M, R, L.
- Forms stand on their open socket end, gauges lie on their flat top. No support is added.
- The short bridges over the letters (about 1 to 1.3 mm, below 1 mm height) are the only bridges, apart from the socket's roof.
- The saved project opens again and slices to the same paths. It holds no G-code, no plate name and no path of your computer.

## After printing

| Measure | Should be | If not |
|---|---|---|
| Form M, height | the third `size_mm` value for `middle` in `verify.json`, within 0.3 mm | check scale |
| Dowel in the socket | 6 mm dowel slides in 16 mm by hand | clean the socket, do not force it |
| Gauge window edge | smooth, no strings | trim with a knife, away from the fingers |

Then do the one-nail trial in `README.md`.
