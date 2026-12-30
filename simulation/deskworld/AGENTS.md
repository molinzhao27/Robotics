# Driving the desk arm

A simulated robot arm clamped to a desk with a MacBook and small objects. You move it with a few commands; the person watches the same arm at http://127.0.0.1:8777. Nothing here touches real hardware.

**Work from the pictures.** Find things with `look` and `locate`. Don't read the simulator's code or state to learn where an object or the laptop is: a real desk can't tell you, and neither should this one. Only the person moves objects or resets the desk, unless they ask you to.

## Start

The first command starts the simulator if it isn't running and prints the page's address. To start it yourself: `uv run python -m deskworld.live --open`.

- **Claude Code**: opened in this folder, it finds the `deskworld` tools through `.mcp.json`.
- **Codex**: `codex mcp add deskworld -- uv run --directory "$PWD" python -m deskworld.mcp_server`, run once in this folder.
- **Any shell**, no setup, from this folder:

```sh
uv run python -m deskworld.client look front        # saves a picture, prints its path; open it
uv run python -m deskworld.client go 300 0 80
uv run python -m deskworld.client run - <<'PY'      # several moves in one go, `arm` is ready
arm.go(300, 0, 80)
print(arm.state())
PY
```

Send several moves per turn with `run`, then look. One move per turn is slow and no safer.

## Space

Millimetres and degrees. The origin is on the desk under the arm's turning axis, at the desk's left edge. **+X** goes right across the desk, **+Y** away from the laptop's user, **+Z** up. z=0 is the desk.

- The claw hangs straight down 200 to 440 mm from the origin. It leans to reach 70 to 550 mm, so far things need `tilt` left out.
- It turns all the way round, but there is no desk left of the origin.
- `tilt` leans the claw outward. Leave it out and the arm picks the most upright that works, and something it is holding goes back to the lean it was picked up at wherever the arm can manage it. An object leans with the claw, so set tall things down within 440 mm.
- `roll` turns the claw about its own length, -120 to 120. Leave it out to keep it.
- Roll 0 opens the claw sideways to the arm, so it turns with the arm. Before gripping a box, use `roll = bearing - turn`: bearing is `atan2(y, x)` in degrees, turn is how far the box is rotated anticlockwise from square with the desk. Add or subtract 90 to stay near 0. `arm.square(x, y, turn)` does this.

## Commands

| Command | What it does |
|---|---|
| `look(camera)` | Picture from `front` or `side` |
| `locate(camera, u, v, z)` | Picture point (0 to 1 from the top left) to desk x, y **at height z**. Use the height of what you point at: 0 desk, 11 laptop keys, 24 the top of a 24 mm cube. Unknown height: locate the same top point from both cameras and use the z where they agree |
| `go(x, y, z, tilt, roll)` | Puts the middle of the claw opening there. Refuses before moving if it can't |
| `grip(mm)` | Opens or closes to a gap of 2 to 48 mm around that same middle point |
| `press(x, y, roll)` | Presses one point with a fingertip, comes back up, says which key the Mac got |
| `type(text)` | Types and checks each key. Lower case, digits, `` `-=[]\;',./ ``, space, newline, `\b` to delete |
| `state()` | `tip`, `tilt`, `roll`, `gap`, `joints`, motor `load` (1 = limit), `typed` |

A `note` in a result means something went wrong and says what. Read it before going on.

## Pick up and put down

1. Look with both cameras. Locate the middle of the object's top face, at the height of the top. If the two cameras differ by more than about 3 mm, look again.
2. For a box, locate two corners of one edge to get its turn.
3. Then run it in one go:

```python
p = arm.locate("front", 0.53, 0.72, 24)
x, y = p["x"], p["y"]
arm.go(x, y, 100, roll=arm.square(x, y))
arm.grip(48)
arm.go(x, y, 12)                    # the middle of the object
print(arm.grip(10))                 # aim well below its width; it stops at the object
arm.go(x, y, 100)
arm.go(400, -180, 100, roll=arm.square(400, -180))
arm.go(400, -180, 13)
arm.grip(48)
arm.go(400, -180, 100)
arm.look("front")
```

- `holding` is true when the claw stopped on something. Check `gap` too: 24 mm on a 24 mm cube is good, 32 means you caught the corners, so let go and square up. The squeeze stays on while you move.
- A box gripped on its corners usually slips out on the way up. Get the roll right first.
- With the claw wide open, z can't go below about 7. Opening swings the hook out about 25 mm to one side, so leave that much room next to anything standing nearby, or turn `roll` by 90 to put the fingers on the free sides. The hand above the fingers is about 55 mm across.
- Travel at z=100 or more, higher over a cup. The laptop's open screen is about 240 mm tall. Go around it, not through it.
- A cup is wider than the claw. Pinch its rim: `grip(30)`, one finger inside, about 10 mm below the rim, with roll 0, at `cx + (R - 2) * sin(b), cy - (R - 2) * cos(b)` for a cup of centre cx, cy and rim radius R, where b is `atan2(cy, cx)`.

## Type

The arm doesn't know where the keyboard is. Show it with two presses at least 60 mm apart:

```python
a, l = arm.locate("front", 0.41, 0.44, 11), arm.locate("front", 0.56, 0.44, 11)
print(arm.press(a["x"], a["y"])["key"], arm.press(l["x"], l["y"])["key"])
print(arm.type("\b\bhello"))        # rubs out the two test letters first; use one \b per letter that registered
```

Any two keys will do, and hitting a neighbour is fine because the Mac says which key it got. After that, `type` works until the laptop moves; if it reports that, press two keys again. The laptop's screen stays blank in the camera pictures. What it received is `typed` in `state()`. Empty the claw first. If the screen stands between the arm and the keys, the arm can't type; ask the person to turn the laptop.

## When it goes wrong

- **Refused**: the message gives the reach in that direction or a tilt that works. Nothing moved.
- **Something is in the way**: it stopped and backed off. Look, go up, go around.
- **Lost what it was holding**: look for the object again. It has moved.
- **A person took the arm**: stop, and carry on only when they say so.
