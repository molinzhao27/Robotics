# Training a JEPA to run the desk arm

Written 28 December 2026. Goal: the arm sits on the side edge of a desk, finds a MacBook wherever it was put, types on it, and picks up a cup. It learns mostly in simulation and has to work on the real desk.

**The recommendation.** Train one small model (about 35M parameters) that proposes arm motions *and* predicts what the cameras will see next. The prediction half is the JEPA. Let ordinary code handle spelling, joint math and the final press. Fine-tune on a small amount of real data.

The arm design is final (28 December 2026), the simulator matches it, and the training code is written and tested. No real training has been started.

## Where things stand

These numbers come from scripts that are told where everything is, on desks they hadn't seen. "Worn" adds lag, gear slop, weak motors and small errors in every joint. "Seen" means the script may correct itself by looking at the claw. "Blind" means it trusts the motors.

| Test in simulation | Perfect motors | 1° error, blind | Worn, seen | Worn, blind |
|---|---|---|---|---|
| Keys pressed | 500 of 500 | 349 | 499 | 484 |
| Cube moved | 40 of 40 | 32 | 40 | 38 |
| Can moved | 39 of 40 | 28 | 39 | 38 |
| Cup moved | 40 of 40 | 36 | 40 | 40 |
| Ball moved | 39 of 40 | 18 | 40 | 30 |
| Marker moved | 36 of 40 | 8 | 36 | 19 |

Measured on the arm copy from 21:47. On a later copy with rounded fingertip sleeves, a smaller check gave 200 of 200 keys and 60 of 60 moves with perfect motors, and 200 and 59 on the worn arm when it may look.

Placements the arm can't manage were skipped: 74 of 174 for the laptop, 75 of 275 for objects.

What shapes the design:

1. **Looking beats trusting the motors.** With 1° of error, blind typing falls to 70%. Correcting by eye brings a worn arm back to nearly perfect.
2. **Aim has to be within about 7 mm in simulation.** 7 mm off centre typed the right key 100 of 100 times, 8 mm 95 of 100. The pass marks below stay stricter, because the real arm will add errors of its own.
3. **A key press is invisible to the cameras.** Keys are about 5 pixels apart in a 224-pixel picture of the whole desk, so the model also gets a sharp crop around the fingertip, and the Mac reports each keystroke.
4. **The MacBook can't go just anywhere.** About a third of the placements tried (1,618 of 4,951) put every key in reach.
5. **Two fixed cameras are enough.** The current pair sees fingertip and target 92% of the time. A pair with the front camera on a boom 32 cm off the desk's front edge would see them 97.5%.

## The model

| Part | Choice | Why |
|---|---|---|
| Eyes | ResNet-18 that starts from ImageNet weights, then trains with everything else | In [Roll-JEPA](https://arxiv.org/html/2612.37438) this scored 96.7% on LIBERO against 93.0% frozen. In [JEPA Dots](https://arxiv.org/html/2611.24062) a small encoder trained end to end scored 84.9%, and frozen V-JEPA 2.1 features under 70%. |
| Inputs | From each mounted camera, the whole desk at 224 px plus a 224 px crop around the tool cut from the full-resolution frame. Also joint angles, commanded angles, last keystroke, and the goal | The gap between commanded and actual angle is a rough force hint. No paper I read tests that, so it is an experiment. |
| Goal | A key name, or a cup destination marked on the webcam image | A picture of a pressed key carries no usable signal (point 3). |
| Actions | Small moves of the fingertip: x, y, z, tilt, roll, jaw. Ten per second, planned in chunks of 16. | Fingertip moves survive a gripper redesign better than joint angles. |
| World model | Predicts how the image features *change* after each quarter of a chunk, given the actions | Removing prediction in Roll-JEPA cut LIBERO-Plus from 79.0% to 69.1%. Predicting the change scored 95.4% on a cube task against 67.7% for a plain JEPA in [Res-JEPA](https://arxiv.org/html/2612.30832). |
| Short memory | The last second of actions goes in too | It lets the model notice motor lag. In [PACE-WM](https://arxiv.org/html/2611.27173) this kind of memory helped most in fast motion. |
| Extra training signals | Recover the action from two moments. Read out fingertip, key and cup positions. | Without the first, a plain JEPA fell to 0.3% when little of the image moves ([study](https://arxiv.org/html/2610.03137)). The second raised real-robot success from 60.0% to 79.3% in [PSG-JEPA](https://arxiv.org/html/2608.06799). |
| Camera robustness | Record two mounted camera positions at once and predict each from the other | [MV-JEPA](https://arxiv.org/html/2612.39254) went from 0.6% to 28.6% under mismatched views. Low, but it is the best evidence available. |

**How it decides.** The model proposes 32 candidate motions and predicts the features each would lead to. The position read-outs turn those features into a distance: fingertip to the requested key, or cup to its destination, plus a penalty for predicted contact with the screen. It runs the first part of the best candidate, then looks again. The first version runs without the imagining step, so we can tell whether that step earns its place.

**What stays ordinary code.** Turning "hello" into five keys. Fingertip-to-joint math. Speed, torque and workspace limits. The last few millimetres of a press: move down slowly, stop when the Mac reports a keystroke.

**What I'd skip.** Planning only from a goal picture, which is the classic JEPA demo. [V-JEPA 2-AC](https://arxiv.org/html/2506.09985) took 16 seconds per action on an RTX 4090. [RoboJEPA](https://arxiv.org/html/2610.10515)'s largest model (8B) picked and placed successfully 27% of the time on a real Franka.

## Stages

Each stage has a pass mark. If it fails, fix that stage before spending more compute.

### 1. Record data (in simulation)
- Scripts drive the simulated arm. Nobody has to record anything by hand, and the real arm isn't used until stage 4.
- 20 robot-hours to start: about 14,000 key presses (8 h), 4,000 cup moves (8 h) and 4 h of loose play near objects.
- Include wobbly approaches, near misses and recoveries. Perfect demonstrations teach nothing about recovering.
- Use the frontier-model teacher (below) for what scripts can't do. The recorder skips goals its script can't reach, so those cases are missing from the data until then.
- Randomize MacBook position, angle, lid and colour. Also desk texture, lighting, camera position and lens, cup size, weight and grip, motor error, gear slop, delay and stiffness.
- Stamp every recording with the arm version from `arm/stamp.json`.
- **Pass:** replaying recorded actions reproduces the result in at least 99% of episodes.

#### Frontier models as the teacher

GPT Astra or Claude Opus controls the simulated arm for the hard cases. The JEPA learns from its successes and then runs locally.

- [Think Slow, Act Fast](https://arxiv.org/html/2612.32909) (Dec 2026) did this with GPT-6.2 Astra in MuJoCo: 20 successful runs per task, varied into 1,000 in simulation, then used to train a small ResNet-18 policy. On a real small arm the policy scored 75%, 65% and 45% on three moving-object tasks. The teacher took 5.6 s per decision and scored 0% on them directly.
- [RoboCurve](https://robocurve.org/) lists real-arm costs of about $9.46 per attempt for GPT-6.2 Astra in Codex (97.3% score) and $12.08 for Fable 5.2 in Claude Code (89.0%). Opus 5.5 scored 36–38% through a simpler interface. There are no rows for Opus 5.6 or GPT-6.3 Astra.
- Letting the model write its own tools appears to matter: the same Astra model scored 65.7% through a fixed set of moves.
- Give the teacher only camera images and joint angles, never the simulator's hidden positions, so the same setup works on the real arm.
- Collect 20 to 50 successes per hard task, then vary object positions in simulation and keep only the variations that still succeed.
- First test: 10 runs each with Astra and Opus on "move the cup around the screen". Choose by cost per success.

### 2. Train
- Pilot on 5 robot-hours first, then the full set.
- Before any control test, check that fingertip, key and cup positions can be read back from the model's features, and that different actions lead to different predictions.
- **Pass:** fingertip-to-key error on unseen layouts has a median under 2 mm, with 95% under 4 mm.

### 3. Test in simulation
All on MacBook placements, cups and textures the model never saw, 500 trials per task.

| Test | Pass mark |
|---|---|
| Type a requested key, MacBook in reach | 90% |
| Move a cup, clear path | 85% |
| Move a cup around the open screen | 60% |
| New textures, lighting and a 3 cm camera shift | Lose no more than 10 points |

Compare against three alternatives with the same data:
- the same model without future prediction, which shows whether the JEPA part helps
- a frozen DINOv2 encoder
- [VLA-JEPA](https://github.com/ginwind/VLA-JEPA), if a large GPU is available. It has open weights and a documented way to add a new arm through LeRobot, but it is built on a 2B language model and its authors used eight A100s.
- a plain pipeline that finds the laptop with markers and runs the script

**The plain pipeline may win at typing.** It is the honest bar. The JEPA should pull ahead when things shift, slip or get in the way.

### 4. Move to the real arm
This starts once the arm is built and its power setup is checked.

1. **Measure the arm.** Gear slop, delay, stiffness, sag and camera lens. Put those values in the simulator and retrain.
2. **Practise on a cheap USB keyboard.** Then move to the MacBook.
3. **Let it label its own data.** The arm presses a key it located with markers and the computer logs what was typed. The marker-guided script can collect cup moves the same way.
   The frontier model can run the real arm for cup moves the marker-guided script can't do, with speed and force limits enforced in code.
4. **Fine-tune** on about 100 examples per task.
5. **Test** 50 trials per task, with the MacBook moved between trials.

- **Pass:** 80% of requested keys and 70% of cup moves, on placements not used in fine-tuning.

## Sim-to-real

This is the largest risk, and no recent paper removes it.

- The papers I read that counted real-arm successes all trained on real robot data. Examples: [100 demonstrations per task](https://arxiv.org/html/2608.06799), [200 recordings of the target arm](https://arxiv.org/html/2611.39990) after pretraining on a large robot dataset, or [180 demonstrations](https://arxiv.org/html/2611.39342) plus practice.
- [JEPA4R](https://arxiv.org/html/2611.19771) went straight from a digital twin to a real arm using depth points. It says all three tasks were completed. We found no success rates.
- [NVIDIA's SO-101 typing project](https://github.com/NVIDIA/so101-typing-task) is the closest match to ours. It passed 2,048 of 2,048 simulated episodes, and its docs still report recent hardware tests failing after a few letters. Fitting its simulator to the real arm turned up a 10° elbow offset.
- That project uses a fixed key map and can't follow a moved keyboard. Yours has to, so the mounted cameras need a clear, sharp view of the keys.

**Photoreal scenes come later, if needed.** Start with random textures, lighting and camera positions. If the real tests show the model is misreading images, rebuild your actual desk from photos and train on that. Photorealism won't fix motor error or gear slop.

If the real results still stall, try a depth camera.

## Compute and storage

| Job | Where | Basis |
|---|---|---|
| Recording | Your Mac or a cluster | Measured on your Mac: 6.4 robot-hours per hour with 3 workers, 1.1 GB per robot-hour |
| 5-hour pilot set | Your Mac | About 50 minutes and 6 GB |
| 20-hour set | EZGH storage | About 3 hours and 22 GB |
| One training run | One GPU with 16 GB | Measured on an RTX A4000: 17 hours for a full run, 14 GB. More in [README.md](../README.md) |
| Main model plus two trained comparisons, three seeds each | 9 separate one-GPU jobs | Your cluster access helps most here, since they can run side by side |

Jobs should save checkpoints and resume, because shared queues can interrupt them.

## Estimated values to measure

Key spacing (19.0 mm), keycap size (16.4 mm), key height and key force are estimates. The MacBook's outer size comes from [Apple's 16-inch specifications](https://support.apple.com/en-us/121554), and reviews put key travel at about 1 mm. The arm's motor strength, friction and stiffness are also estimates, because the arm hasn't been built.

## Papers behind this

I searched arXiv through late December 2026. Some figures came from automated page summaries, so check them against the paper before quoting them.

| Paper | Date | What I took from it |
|---|---|---|
| [Roll-JEPA](https://arxiv.org/html/2612.37438) | Dec 2026 | The base recipe. Its code has no licence, so we would write our own. |
| [MV-JEPA](https://arxiv.org/html/2612.39254) | Dec 2026 | Train on two views. Unseen views are still unsolved. |
| [Res-JEPA](https://arxiv.org/html/2612.30832) | Dec 2026 | Predict the change, not the whole scene. Simulation only. |
| [ExAbs-JEPA](https://arxiv.org/html/2612.07358) | Dec 2026 | A reality check: its best basket transfer on a small real arm was 28%. |
| [Fast-JEPA](https://arxiv.org/html/2611.25927), [PACE-WM](https://arxiv.org/html/2611.27173) | Nov 2026 | Score only the end result, which cut planning to 11 ms on a workstation GPU. Remember recent actions. |
| [Planning as Likelihood](https://arxiv.org/html/2611.39990) | Nov 2026 | A better score than plain distance: 85 against 60 of 100 on a real arm. Worth trying second. |
| [RS-JEPA](https://arxiv.org/html/2611.39342) | Nov 2026 | Learning from the arm's own attempts helps on longer tasks. |
| [JEPA Dots](https://arxiv.org/html/2611.24062) | Nov 2026 | Small end-to-end encoders beat large frozen ones. |
| [JEPA4R](https://arxiv.org/html/2611.19771) | Nov 2026 | Depth points as the fallback. |
| [JEPA-ICL](https://arxiv.org/html/2611.30516) | Nov 2026 | Aim at checkpoints in the task instead of fixed time steps. |
| [La-JEPA](https://arxiv.org/html/2611.08156) | Nov 2026 | Image augmentation was worth 13 to 15 points. |
| [RoboJEPA](https://arxiv.org/html/2610.10515) | Oct 2026 | Large models help, but are slow and licensed for non-commercial use. |
| [Slot-JEPA](https://arxiv.org/html/2610.28074), [HIJP](https://arxiv.org/html/2610.23615), [H-JEPA](https://arxiv.org/html/2610.06805) | Oct 2026 | Options for moving objects far, faster planning and longer tasks. |
| [JEPA-Bisim](https://arxiv.org/html/2602.18639v2) | Oct 2026 | Ignoring changed backgrounds is possible, at some cost to normal performance. Simulation only. |
| [Small-motion JEPA](https://arxiv.org/html/2610.03137) | Oct 2026 | The fix for scenes where little moves. |
| [GAWM](https://arxiv.org/html/2609.03565), [PSG-JEPA](https://arxiv.org/html/2608.06799) | Aug–Sep 2026 | Tie the features to real positions. |
| [ContactWorld](https://arxiv.org/html/2606.13877v1) | Jun 2026 | Point clouds helped more than touch sensors. |
| [LeWorldModel](https://arxiv.org/html/2603.19312) | Mar 2026 | MIT-licensed code for a small JEPA. |
| [JEPA-WMs](https://arxiv.org/html/2512.24497v4), [V-JEPA 2](https://arxiv.org/html/2506.09985) | 2025, updated 2026 | Joint angles as input help. Baselines. |

Found but not read closely: JEPA-WAM (two papers share the name), FF-JEPA, GEMS, Demo-JEPA, A Generalization Theory for JEPA-Based World Models, and the touch-sensor papers other than ContactWorld and TacForeSight.
