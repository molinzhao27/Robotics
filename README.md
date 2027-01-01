# Robotics

My robot hands, desk-mounted arms and the MuJoCo simulator I use to test them.

[HAND20](#hand20) · [Personal hand](#personal-right-hand) · [Talon](#deskarm-talon-v1) · [AmazingHand](#amazinghand) · [Deskworld](#deskworld) · [Run locally](#run-locally)

## HAND20

<p>
  <img src="hands/hand20/docs/renders/hero.jpg" width="49%" alt="HAND20 in the hero pose with the ring and little fingers curled toward the palm">
  <img src="hands/hand20/docs/renders/round-ok.jpg" width="49%" alt="HAND20 forming an OK sign with the thumb and index finger">
</p>

HAND20 has **20 independently driven joints**, four per digit. These renders show the 416-part CAD model with its soft fingertip pads and exposed motors. The OK sign is a display pose. Hardware testing hasn’t started.

<p>
  <img src="hands/hand20/docs/renders/palm.jpg" width="49%" alt="Open HAND20 palm with the thumb extended and the finger drives exposed">
  <img src="hands/hand20/docs/renders/palm-cutaway.jpg" width="49%" alt="The same palm in cutaway, showing the support ribs, wiring and circuit board">
</p>

The palm shell is part of the frame. The cutaway on the right reveals the ribs, wiring and circuit board beneath it.

[Design](hands/hand20/) · [CAD](hands/hand20/slim/) · [Viewer](hands/hand20/viewer/) · [Motion checks](hands/hand20/docs/working-program.md)

## Personal right hand

<p>
  <img src="hands/personal/hardware/grip/render/bare-rest.jpg" width="49%" alt="Relaxed right hand with white finger links and tendons visible through the open palm frame">
  <img src="hands/personal/hardware/grip/render/bare-bottle.jpg" width="49%" alt="Exposed finger links wrapped around a water bottle in the target grip">
</p>

This **199 mm right hand** follows the proportions and resting curl of my own hand. The design uses 14 tendons and ten desk-mounted motors. The bottle shows the target grip. Hardware testing starts with one unpowered finger.

[Design](hands/personal/) · [Palm view](hands/personal/hardware/grip/render/bare-palm.jpg) · [Hardware](hands/personal/hardware/grip/) · [First print](hands/personal/hardware/grip/first_card/first_print.pdf) · [Parts](hands/personal/hardware/grip/order/) · [Motion studio](hands/personal/hardware/viewer/)

## Deskarm Talon V1

<p>
  <img src="arms/deskarm/talon/output/Deskarm-Talon.png" width="49%" alt="Talon clamped to a desk with its claw open">
  <img src="arms/deskarm/talon/output/Deskarm-Talon-close.png" width="49%" alt="Talon folded in to pick up a small orange block near the clamp">
</p>

A desk clamp carries two printed links, **210 mm and 258 mm** between pivots. Five servos position the arm and roll the wrist. A sixth closes the claw. The folded pose lets it reach objects close to its own base.

[Arm project](arms/deskarm/) · [Assembly book](arms/deskarm/talon/output/pdf/Assembly-book.pdf) · [Kobra X plates](arms/deskarm/talon/print/Packed/) · [STEP assembly](arms/deskarm/talon/assembly/Deskarm-Talon.step)

## AmazingHand

<p>
  <img src="hands/amazing-hand/Demo/AHSimulation/five_finger/renders/beauty/no_shells/hero.jpg" width="49%" alt="Five-finger AmazingHand with the palm shell removed, showing the servo pairs">
  <img src="hands/amazing-hand/Demo/AHSimulation/five_finger/renders/beauty/no_shells/ok.jpg" width="49%" alt="Exposed thumb and index mechanisms meeting in an OK gesture">
</p>

My earlier fork of [Pollen Robotics’ AmazingHand](https://github.com/pollen-robotics/AmazingHand) adds a little finger, three-segment fingers and a powered wrist. The shell is off in both views so you can see the **five pairs of palm servos**.

[Fork files](hands/amazing-hand/) · [Five-finger design](hands/amazing-hand/FIVE_FINGER.md) · [CAD](hands/amazing-hand/cad/five_finger/) · [MuJoCo models](hands/amazing-hand/Demo/AHSimulation/AHSimulation/)

## Deskworld

<p>
  <img src="simulation/deskworld/docs/images/typing.png" width="49%" alt="Simulated Talon pressing a laptop key on a desk with a cup and cube">
  <img src="simulation/deskworld/docs/images/cup.png" width="49%" alt="Close view of the simulated claw lifting a red cup by its rim">
</p>

Talon shares a simulated desk with a laptop and movable objects. Drag the claw, adjust individual joints or run a scripted task. Here the arm types **hello** and lifts a cup by its rim.

[Simulator](simulation/deskworld/) · [Controls](simulation/deskworld/AGENTS.md) · [Task scripts](simulation/deskworld/deskworld/skills.py) · [Training data](simulation/deskworld/README.md#training-data)

## Run locally

From the repository root, build a single-file hand viewer with Python 3.11 or newer.

```sh
python3 hands/personal/hardware/viewer/portable.py --installed
```

Open `hands/personal/out/Right-hand.html` in a browser. It works offline without a CAD build.

With [uv](https://docs.astral.sh/uv/) installed, start the unified simulator for the desk and all three live MuJoCo hands from the repository root.

```sh
cd simulation/deskworld
uv run --frozen python -m deskworld.live --open
```

[Deskarm Talon V1](http://127.0.0.1:8777/) · [HAND20](http://127.0.0.1:8777/?project=hand20) · [Personal hand](http://127.0.0.1:8777/?project=personal) · [AmazingHand](http://127.0.0.1:8777/?project=amazing-hand)

[Hand checks](hands/personal/reference/) · [Talon checks](arms/deskarm/docs/TALON.md) · [Simulator checks](simulation/deskworld/README.md#when-the-arm-design-changes)

## Project layout

Keep each design with its own CAD, print files, software and build notes. New arm generations can sit beside `arms/deskarm/` and new hand designs beside `hands/personal/`. Deskworld keeps a [tested copy of Talon](simulation/deskworld/README.md#when-the-arm-design-changes) so CAD edits do not silently change simulations.

This private repository preserves the [public fork](https://github.com/molinzhao27/AmazingHand) history through [8c22159](https://github.com/molinzhao27/Robotics/commit/8c221599e8ef3acd7ff913296e57e2e7d2a53cd5) and its `v1.0` tag. The repositories evolve independently. See the [hand license](hands/LICENSE) and [original mechanical design credits](hands/amazing-hand/README.md).
