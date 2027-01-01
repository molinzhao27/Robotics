# How the pieces fit

One process owns the active MuJoCo world—either the Talon desk or one of the hand projects—and steps it in real time. The browser and coding agents are both clients of it, so a person watches the agent move the same arm. Training skips the server and steps `World` directly, much faster than real time.

```
browser ── /ws ──┐                   ┌── ops.py ── world.py ── scene.py ── arm/ (frozen)
                 ├── live.py ────────┼── projects/ (hand20, personal, amazing-hand)
agents ── /api ──┘                   └── meshpack.py
training ── env.py ── record.py ── skills.py ── world.py
```

Frame: millimetres for Talon ops and wire commands; metres for MuJoCo scenes. Talon origin is on the desk surface at the arm's turning axis: +X across the desk, +Y away from the laptop user, +Z up. Tilt and roll in degrees; tilt 0 points the claw straight down, positive leans outward; roll 0 opens the claw sideways to the arm.

| File | Job |
|---|---|
| `world.py`, `scene.py`, `__init__.py`, `sync_arm.py` | Talon core. `World`, `Layout`, `Obj`, `solve`, `pose_of`, `joints` |
| `projects/` | Project registry (`__init__.py`, `base.py`) and live hand worlds (`hand20.py`, `personal.py`, `amazing.py`) |
| `meshpack.py` | Raw per-mesh packing and pre-creased `MSH2` binary mesh bundles (cached in `.meshcache/`) |
| `live.py` | Real-time loop, project switching, web server, WebSocket, HTTP API |
| `web/` | Unified browser UI (Three.js viewer, project switcher, controls) |
| `ops.py`, `client.py`, `mcp_server.py`, `../AGENTS.md` | What an agent can do |
| `skills.py`, `check.py`, `reachmap.py`, `cameras.py`, `measure.py`, `film.py` | Scripted experts and the checks |
| `env.py`, `randomize.py`, `record.py`, `data.py` | Training environment and recordings |

## Ops (ops.py ↔ live.py)

`OPS: dict[str, callable]` (available when the active project is `talon`; other projects return 400). Each op is a generator: `op(world, memory, **args)`. It yields joint targets (6 radians), one per 1/50 s tick, and **returns** a JSON-safe dict. `live.py` calls `world.tick(q)` for every yield. Bad arguments and unreachable targets raise `ValueError` with a sentence an agent can act on, before the arm moves. `memory` is a plain dict that lives as long as the server; `live.py` clears `memory["keys"]` when the laptop moves only if a real computer could know (it can't, so it does not).

An op only uses what a real arm would have: joint angles, motor load, camera pictures, calibrated cameras, and the Mac's own keystrokes (`world.log`). Never object or laptop positions.

| Op | Arguments | Returns, besides `state` |
|---|---|---|
| `go` | `x, y, z, tilt=None, roll=None` | `arrived`, `miss_mm` |
| `grip` | `mm` | `holding` (motor stopped short of the target gap) |
| `press` | `x, y` | `key` or null, `touched_z` |
| `type` | `text` | `sent`, `corrected`; needs two earlier presses to know where the keyboard is |

`state` everywhere: `{"tip":[x,y,z], "tilt", "roll", "gap", "joints":[6 deg], "load":[6, 1 = limit], "typed": str}`.

## HTTP (live.py ↔ client.py)

`127.0.0.1:8777`. JSON bodies. Errors: status 400 (bad, unreachable, or unsupported for the active project), 409 (a person took the arm, another op is running, or the project switched mid-op), body `{"error": "sentence"}`.

- `GET /api/projects` returns `{"active": id, "projects": [{"id", "name", "subtitle", "kind"}, ...]}`.
- `POST /api/select` with `{"project": id}` switches the active project (`talon`, `hand20`, `personal`, `amazing-hand`) and returns `{"active": id}`.
- `POST /api/{op}` runs a Talon op to completion and returns its dict.
- `GET /api/state` returns `state` for `talon`, or `{"project", "joints", "cmd", "load", "warnings"}` for hand projects.
- `GET /api/look?camera=front&width=960` returns a 4:3 PNG (`talon` only). Cameras: the names in `Layout.cameras`.
- `GET /api/locate?camera=front&u=0.5&v=0.5&z=0` turns a picture position (0–1 from the top left) into `{"x","y","z"}` in desk mm at height z (`talon` only). Uses only the camera's own calibration.
- `POST /api/stop`, `POST /api/reset`
- `GET /meshes.bin?v=` returns the pre-creased `MSH2` binary bundle of all visible meshes for the active scene: little-endian `uint32 magic` (`0x4D534832` `"MSH2"`), `uint32 count`, then per mesh `uint32 id, uint32 nv, uint32 ni`, `float32[nv*3]` positions, `float32[nv*3]` crease-split normals, `uint32[ni]` indices.
- `GET /mesh/{id}?v=` per-mesh raw fallback, little-endian: `uint32 nv`, `uint32 ni`, `float32[nv*3]` vertices, `uint32[ni]` indices.

Legacy URLs `/hardware.html` and `/personal.html` redirect to `/?project=personal`; `/amazing.html` redirects to `/?project=amazing-hand`. A person touching the arm in the browser cancels the running op at once.

## WebSocket `/ws` and `/ws?fmt=bin` (live.py ↔ web/)

Server sends `scene` as JSON text on connect and after every rebuild or project switch:

- `{"t":"scene","v":int,"project":id,"projects":[...],"capabilities":{"desk","ik","objects","mac"},"bodies":[{"name","kind":"arm"|"object"|"mac"|"desk"|"hand"|"stand"|...,"geoms":[{"type":"box"|"sphere"|"cylinder"|"capsule"|"mesh","size":[...],"mesh":id?,"pos":[3],"quat":[wxyz],"rgba":[4],"key":name?}]}],"joints":[{"name","label","group","body","min","max","unit":"deg"|"mm"}],"poses":[str,...],"cameras":[{"name","label","pos":[3],"target":[3]}],"options":[{"key","label","value":bool}],"extent":float,"center":[3],"kinds":["cube",...],"screen":{...}|null}`. Metres; sizes are MuJoCo half-sizes. Only visible geoms (groups 0–2, or the hand project's visibility rule). Talon joint 6 is shown as the gap in mm. Hand worlds may append extra metadata via `scene_extras()`.

30 times a second, the server sends `state`:

- JSON (`/ws`): `{"t":"state","v":int,"p":[7 floats per body, in scene order: xyz, wxyz],"q":[in joint units],"cmd":[in joint units],"tip":[x,y,z mm]|null,"load":[...],"typed":str,"agent":str|null,"reach":bool,"warn":[str,...]}`. `agent` is the op in progress in plain words, e.g. `go 300, 40, 80`. `reach` is false while a drag asks for somewhere the arm can't go. `warn` holds live coupled-limit or constraint warnings for hand projects.
- Binary (`/ws?fmt=bin`): little-endian `uint32 v`, `uint32 n_bodies`, `float32[n_bodies * 7]` poses (`xyz, wxyz` in scene order), `uint32 meta_len`, followed by `meta_len` UTF-8 JSON bytes encoding `{"q","cmd","tip","load","typed","agent","reach","warn"}`.

Client sends JSON text:

- `{"t":"select","project":id}` switches the active project
- `{"t":"joint","i":index,"v":value in joint units}`
- `{"t":"pose","name":str}` glides a hand project to a named pose
- `{"t":"option","key":str,"value":bool}` toggles a hand display option (rebuilds `scene` if visibility changes)
- `{"t":"reset"}`
- Talon desk only:
  - `{"t":"arm","xyz":[mm]}` repeatedly while dragging the claw, `{"t":"arm_end"}`
  - `{"t":"pull","name","xyz":[mm]}` repeatedly while dragging an object, `{"t":"drop","name"}`
  - `{"t":"mac","xy":[mm],"yaw":deg}`
  - `{"t":"add","kind","xy":[mm]}`, `{"t":"remove","name"}`

## Actions for learning (env.py, skills.py, record.py)

Tool pose = `[x, y, z mm, tilt, roll deg, gap mm]` (`world.pose_of`). An action is the change in the commanded pose over 0.1 s (`World.step_pose`), limited to ±25 mm, ±8°, ±8°, ±12 mm. A skill is a generator `skill(world, ...)` that yields the next absolute pose every 0.1 s and returns a result dict, so the same expert drives checks and recordings, and a recording replays from its actions alone.
