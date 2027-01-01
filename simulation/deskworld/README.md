# Deskworld

A simulated desk for the Deskarm: the arm clamped to the edge, a MacBook, and whatever you put on it.

<p>
  <img src="docs/images/typing.png" width="49%" alt="Talon typing on a laptop">
  <img src="docs/images/cup.png" width="49%" alt="The claw lifting a cup by its rim">
</p>

```sh
uv run python -m deskworld.live --open                       # http://127.0.0.1:8777
uv run python -m deskworld.live --project hand20 --open      # start on a specific project
```

Run these commands from `simulation/deskworld`. One server runs all four live MuJoCo projects at `http://127.0.0.1:8777/`. Switch between them in-app, pass `--project <id>`, or open a `?project=` link directly. The simulator includes its own copy of [Deskarm Talon V1](../../arms/deskarm/README.md).

| Project | Local link | Model |
| --- | --- | --- |
| `talon` | [http://127.0.0.1:8777/](http://127.0.0.1:8777/) | Deskarm Talon V1 — interactive desk, MacBook, movable objects, claw |
| `hand20` | [/?project=hand20](http://127.0.0.1:8777/?project=hand20) | HAND20 Slim R120 L8 — 20-DOF direct-drive right hand, 11 poses, coupled-limit warnings |
| `personal` | [/?project=personal](http://127.0.0.1:8777/?project=personal) | Personal Right Hand — 19-DOF tendon hand from `hand.zip`, 7 poses, bottle guide |
| `amazing-hand` | [/?project=amazing-hand](http://127.0.0.1:8777/?project=amazing-hand) | AmazingHand 5F 3S + Wrist — 12-DOF open-chain hand + 2-DOF wrist, 9 poses, removable palm shells |

The hand projects simulate motion, poses, and joint limits in MuJoCo. They do not measure grip or command real motors.

- **Drag the claw** to move the arm. Hold Shift, or use the small arrows, to change height.
- **Drag a joint's number** to turn that joint, or click it and type. Dragging the link itself works too.
- **+** adds an object. Drag objects to move them, or off the desk to remove them.
- **Drag the laptop** to slide it, or by a corner to turn it.
- `R` resets. Double-click empty space to return to the starting view.

Joints turn as far as the servos can, 360° or 240° for the wrist roll, and stop where the arm would hit itself or the desk. The real arm is designed for less. Add `--design-limits` to see only what it is meant to do. Recording and training always stay inside the design limits.

## Let Codex or Claude drive

Start either one in this folder and ask for something, such as "put the cube next to the cup, then type hello". [AGENTS.md](AGENTS.md) tells it how. Grab the arm at any time to take over.

## Training data

```sh
uv run python -m deskworld.record --hours 0.2 --out ~/deskdata     # record
uv run python -m deskworld.record --replay ~/deskdata              # check it replays exactly
uv run python -m deskworld.data ~/deskdata                         # summary and contact sheet
```

## Train and score

```sh
uv run --group train python -m deskworld.train ~/deskdata --out runs/main      # carries on if interrupted
uv run --group train python -m deskworld.score runs/main/last.pt               # drives new desks, counts successes
```

For quick comparisons, read the last `check` line in `runs/main/log.jsonl`: `aim_near_mm` (has to get under 2) and `ahead_tip_mm` against `ahead_tip_wrong_mm` (the first has to be far lower). The final word is the score.

Measured on one RTX A4000 with batches of 64:

| | Samples per second | GPU memory | Full run (60,000 steps) |
|---|---|---|---|
| Main model | 64 | 14 GB | 17 hours |
| `--no-predict`, no JEPA part | 111 | 11.5 GB | 10 hours |
| `--eyes dino`, frozen DINOv2 | 55 | 5.3 GB | 19 hours |

An hour is about 3,600 steps of the main model. An M5 Pro Mac does 23 samples per second in batches of 16.

### Several GPUs

`--gpus 8 --batch 128` trains one model on eight GPUs with 16 desks on each. `--batch` is always the total. The batch statistics are shared, so splitting a batch over more GPUs doesn't change what is learned.

| RTX A4000s | Desks on each | Samples per second | Memory on each |
|---|---|---|---|
| 1 | 64 | 64 | 14 GB |
| 4 | 16 | 174 | 4 GB |
| 4 | 32 | 220 | 7.4 GB |

For trying ideas, run a separate one-GPU experiment on each GPU instead. That wastes nothing.

### On Franklin

```sh
sbatch --gpus=1 slurm/train.sbatch my-idea sample --steps 3600
sbatch --gpus=8 --cpus-per-task=48 --mem=160G slurm/train.sbatch big data/20h --batch 256 --steps 15000
```

[slurm/train.sbatch](slurm/train.sbatch) takes a run name and a data folder on EZGH (`molin-colab/deskworld`), then any option of `deskworld.train`. It works in a temporary folder that is deleted afterwards. Checkpoints and logs go to `runs/NAME` on EZGH. If the job is interrupted it saves, goes back in the queue and carries on. The code it runs is `code/code.tar.gz` on EZGH, so upload that again after changing something. It avoids `gpu-9-18`, where CUDA doesn't start.

The plan is in [docs/PLAN.md](docs/PLAN.md), and how the code fits together is in [docs/CONTRACT.md](docs/CONTRACT.md).

## When the arm design changes

`uv run python sync_arm.py --check` compares the frozen model, meshes and geometry code with [Deskarm](../../arms/deskarm/). It compiles the saved MuJoCo model and checks the fingertip over 200 poses without changing the snapshot.

To adopt a reviewed change, `uv run python sync_arm.py` copies the design from `../../arms/deskarm` and refuses a copy whose fingertip doesn't match the arm's own math. Then run `uv run pytest` and the checks:

```sh
uv run python -m deskworld.check type      # also: move, reach
```

Everything here is simulation. Motor strength, friction, stiffness and key feel are estimates until the real arm is measured.
