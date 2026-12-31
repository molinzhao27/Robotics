# HAND20 Slim architecture

Coaxial candidate with 20 unmodified J1506 drives. Read [contract.md](contract.md) first. Numbers are in [profile.json](profile.json) (currently **preliminary Option C**, `e8b49103…`, skeleton `9210e9df…`), kinematics in [profile.py](../profile.py). Whether a move is clear is answered by [motion_guard.py](motion_guard.py), not by the pose screen in `profile.py`.

## Option C Fingertip Reallocation (Preliminary)
To give the four fingers longer, more complete fingertips without changing `L1`/`L2`, thumb length, PCB/wrist electronics, or the 20 driven axes, Option C adds **`+3.50 / +3.50 / +3.75 / +4.00 mm`** to distal `L3` (index / middle / ring / little) and shifts those four MCP and spread bases back toward the wrist (`-Y`) by the matching amounts (`index 92.55→89.05`, `middle 94.76→91.26`, `ring 90.24→86.49`, `little 79.40→75.40 mm`). That keeps neutral wrist-crease-to-tip reach within `0.01 mm` of the Personal targets (`198.231 mm` middle).

* **Coupled curl limits:** With longer `L3`, the full limit-cube corner (`MCP 95°, PIP 110°, DIP 80°`) is no longer clear on any of the four fingers (`curl_gap = -2.05 / -0.59 / -1.96 / -7.18 mm` on index / middle / ring / little); `profile.motion_warnings()` and `feasible_pose()` screen all four digits, but do not certify clearance.
* **Assembly counts & holds:** Pre-C Plate exports had **`446` parts** (`412` bare + `34` covers); upcoming Option C Plate targets **`443` parts** (`412` bare with `4` guard screw swaps + `3` palm + `28` digit parts, keeping all `5` MCP palmar clamps including `little` and removing only the `3` cosmetic `plate_{index,middle,ring}_pip_clamp` pads). Named poses in `profile.json` carry provisional `pose201` updates for `personal`/`spread`/`rest`/`fist` while all 4 pinches remain held on placeholders — **no Option C pose, pinch, or clearance sign-off is claimed** until new shapes, paths, and `motion_audit` land. All hardware/motor/measurement holds remain in effect.

## Trade study
Row width is three pitches plus one stack. Gap is measured between neighbouring MCP stacks.

| Option | Stack | Row, hard | Decision |
|---|---:|---:|---|
| Baseline: 1.5 spacer, 1.6 arm, proud heads, 3.15 rear zone | 25.95 | 106.95 | Too broad |
| One-piece root and sunk heads, rear zone unchanged | 23.90 | 99.6 | Fallback if the lead sample is tall |
| **Same root plus 1.70 rear zone** | **22.45** | **93.8** | **Chosen** |
| Root 1.20 with countersunk screws | 22.00 | ~92.0 | Later option. Needs a special screw and leaves a thin neck |
| Stagger neighbours along the finger or in depth | 22.45 | no gain | Needs about 18 to 22 of offset, joints would leave the Personal stations |
| Turn motors along the bone | n/a | n/a | Second bones are only 23 to 27 long, and it needs right-angle gears |
| Drives outside PIP and DIP | n/a | n/a | The only way to a 16 to 18 finger. Separate study |

Shaving the motor was not considered. Its shell carries the bearing and gear.

**Fan.** The fan matches Personal straight tips within 0.25 and opens the neighbour gap from about 1 to 1.7 at the knuckle to 2.6 or more at DIP. Neighbouring knuckles differ in Y, so leaning the pair changes their gap. That is why the three pitches differ.

**Thumb.** Twelve bases, then six refinements, were tried against four pinches and three Personal tip targets with box solids.

| Tilt / drop | Pinches clear | Lowest thumb base part at rest | Tip error |
|---|---|---:|---|
| 0 / 23 | 4 of 4 | -36 | 0 |
| 0 / 15 | 4 of 4 | -28 | 0 |
| 0 / 8 | 3 of 4 | -21 | up to 2.0 |
| 20 / 8 | 4 of 4 | -27 | up to 0.6 |
| **20 / 10** | **4 of 4** | **-29** | **0.1** |
| 35 / 8 | 4 of 4 | -34 | up to 0.4 |

At rest, 20 / 10 is no shallower than 0 / 15. It was picked because it sits higher with the hand open (-25 against -28). The final palm floor is Z -10.5, the table used -9.

## Run the checks
From the HAND20 root, single-threaded, on a machine with CadQuery 2.8:

```sh
python -m pytest slim/architecture/test_profile.py      # 1 s
python -m slim.architecture.access                      # assembly paths, 10 s
python -m slim.architecture.check --poses --jobs 2      # exact pose gaps, under 1 min
python -m slim.architecture.check --joint index_pip      # one hinge, repeat --joint, about 10 s each
python -m slim.architecture.fit_poses 2                 # prints pose JSON, 25 s
python -m slim.architecture.thumb_study 2               # base search, several minutes
```

`check` and `access` use the plain links in [reference.py](reference.py). Rerun them on the styled links before release.
