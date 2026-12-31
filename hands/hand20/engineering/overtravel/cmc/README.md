# Overtravel clips for the Slim thumb CMC

**A trial, separate from the finger limiters and not a release.** Nothing here has been made, fitted or loaded. The released CAD is unchanged. No contact under motor power is claimed safe.

The released thumb CMC meets no metal within 60° past either limit. Its wires get bent instead, down to 1.7 mm radius at 30° past. The finger arch does not transfer: in front of the motor ears the parent link has almost no face to push on.

## The parts

Two small 17-4PH H900 clips hook over the square plate that holds the CMC motor. Each has a horn that meets a flat end of the CMC yoke. No released part changes.

| | Back clip | Bend clip |
| --- | ---: | ---: |
| Limit of the joint | -15° | 65° |
| Stops at, clip pushed home | -17.5° | 67.5° |
| First light touch, nominal / worst tolerance | 1.8° / 0.5° past | 1.8° / 0.4° past |
| Latest stop at 0.35 N·m, worst tolerance | 4.2° past | 4.5° past |
| Latest stop at 0.90 N·m, worst tolerance | 4.4° past | 5.0° past |
| CMC wire radius: at the limit, nominal stop, latest stop | 9.6, 9.3, 9.1 mm | 5.4, 5.2, 4.9 mm |
| Weight | 2.6 g | 2.3 g |

Tolerances assume 0.05 mm on each of three machined faces plus tilt in the grooves. Every 0.05 mm moves the stop by about 0.5°.

Checked on the released 412-part STEP:

- No overlap with any part, Plate covers included, in the 12 named poses and 144 thumb poses over the full range. Smallest gap to a moving part is 0.16 mm, so travel, reach and the 20 axes stay as released.
- A clip made 3.5° too long is caught inside the stroke, so the check can fail.
- Wires stay at least 1.9 mm away in the named poses.

## Fitting

The clips slide on with the CMC yoke, motor and looms in place. Take the cover off first.

1. **Back clip:** thumb at 45 to 65°. Remove `thumb_cmc_ear_screw_1`, slide the clip on from the back of the hand, fit an M1.6x5 from behind. Hold the CMC wires aside. They pass about 0.9 mm from its path.
2. **Bend clip:** thumb at -15°. Remove `thumb_cmc_ear_screw_4`, slide on from the palm side, fit an M1.6x5. Keep to that angle: the wires leave the driver 2.2 mm there, 0.1 mm at 0°, and block it at 30°. From about 20° the CMC yoke is also in the way.
3. Turn the joint by hand through its whole range. It must not rub. Then feel both stops.

The screws only keep the clips on. They carry no stop load. Use a plain 2.5 x 40 mm T4 driver. Keep the M1.6x5 screws away from the rotor holes, where they would reach the gearbox. Break all sharp corners.

## Limits you need to know

| At the 0.90 N·m motor peak | Back clip | Bend clip |
| --- | ---: | ---: |
| Extra turn | 0.3° | 0.9° |
| Highest clip stress, 0.5 / 0.4 mm mesh | 681 / 493 MPa | 843 / 849 MPa |
| Clip starts to yield (1103 MPa) | 1.5 N·m | 1.2 N·m |
| Clearance left to the motor, from 0.12 / 0.25 mm | 0.07 mm | 0.07 mm |
| **Extra sideways load on the motor bearing** | 137 N | 144 N |

- **The motor bearing decides.** The stop arm is only 6.5 mm, so the load is high. Even 0.35 N·m gives about 55 N. The maker publishes no rating for that bearing, nor for the ear threads. Get one, or test a spare motor, before any powered contact.
- **Not a crash stop.** The bend clip reaches yield if the joint arrives at 134 rpm counting the links alone, or about 60 rpm with an assumed rotor. The back clip: 97 and 44 rpm. The motor's own inertia is not published. Its maximum is 200 rpm.
- **Folding is only just better for the wires.** 4.9 mm is below the 5.4 mm the release accepts at the limit. No flex life is known. A software limit still has to do the daily work.
- **Pearl cover at rest:** the bend clip stands 0.17 mm proud of the solved fabric at one corner. Solve that cover again with the clip in place. Seam at neutral and rest and Pearl at neutral clear both clips by 0.10 mm or more.
- **Covers not checked:** Seam `pinch_index` already cuts the released motor, so it says nothing about the clips. Other poses have no solved fabric.
- The two released yokes were not analysed under these loads. The clip hooks press on 7075 aluminium with up to about 420 N per side at peak.
- Contact stress is not claimed. The meshes are linear, without friction, impact or fatigue.

No print model is offered. The bend clip has a 0.45 mm wall that an FDM print cannot test honestly. The next step is one machined pair on a spare thumb, turned by hand.

## Files

Run from `hands/hand20`. `RELEASE` is the folder of the 412-part `assembly.step` and its `manifest.json`.

```sh
python -m engineering.overtravel.cmc.check RELEASE/assembly.step --part bench --out bench.json   # also rest, poses, fit
python -m engineering.overtravel.cmc.fabric CACHE RELEASE/assembly.step --out fabric.json
python -m engineering.overtravel.cmc.wires --out wires.json --shapes wire_shapes.npz
python -m engineering.overtravel.cmc.strength --side bend --size .5 --out strength_bend.json
python -m engineering.overtravel.cmc.bounds RELEASE/assembly.step --bench bench.json --strength-back strength_back.json --strength-bend strength_bend.json --wires wires.json --out bounds.json
python -m engineering.overtravel.cmc.export RELEASE/assembly.step --out trial --full
python -m engineering.overtravel.cmc.proof trial RELEASE/assembly.step --shapes wire_shapes.npz --wires wires.json --out images
python -m pytest engineering/overtravel/cmc
```

[clip.py](clip.py) holds the shapes. [results.json](results.json) holds every number above, with source hashes. [room.json](room.json) is the space under the solved fabrics.
