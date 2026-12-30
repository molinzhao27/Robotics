# How the pieces fit

One process owns the simulated desk and steps it in real time. The browser and coding agents are both clients of it, so a person watches the agent move the same arm. Training skips the server and steps `World` directly, much faster than real time.

```
browser ── /ws ──┐
                 ├── live.py ── ops.py ── world.py ── scene.py ── arm/ (frozen)
agents ── /api ──┘                          │
training ── env.py ── record.py ── skills.py┘
```

Frame: millimetres. Origin on the desk surface at the arm's turning axis. +X across the desk, +Y away from the laptop user, +Z up. Tilt and roll in degrees; tilt 0 points the claw straight down, positive leans outward; roll 0 opens the claw sideways to the arm.

| File | Job |
|---|---|
| `world.py`, `scene.py`, `__init__.py`, `sync_arm.py` | Core. `World`, `Layout`, `Obj`, `solve`, `pose_of`, `joints` |
| `live.py` | Real-time loop, web server, WebSocket, HTTP API |
| `web/` | The page |
| `ops.py`, `client.py`, `mcp_server.py`, `../AGENTS.md` | What an agent can do |
| `skills.py`, `check.py`, `reachmap.py`, `cameras.py`, `measure.py`, `film.py` | Scripted experts and the checks |
| `env.py`, `randomize.py`, `record.py`, `data.py` | Training environment and recordings |

## Ops (ops.py ↔ live.py)

`OPS: dict[str, callable]`. Each op is a generator: `op(world, memory, **args)`. It yields joint targets (6 radians), one per 1/50 s tick, and **returns** a JSON-safe dict. `live.py` calls `world.tick(q)` for every yield. Bad arguments and unreachable targets raise `ValueError` with a sentence an agent can act on, before the arm moves. `memory` is a plain dict that lives as long as the server; `live.py` clears `memory["keys"]` when the laptop moves only if a real computer could know (it can't, so it does not).

An op only uses what a real arm would have: joint angles, motor load, camera pictures, calibrated cameras, and the Mac's own keystrokes (`world.log`). Never object or laptop positions.

| Op | Arguments | Returns, besides `state` |
|---|---|---|
| `go` | `x, y, z, tilt=None, roll=None` | `arrived`, `miss_mm` |
| `grip` | `mm` | `holding` (motor stopped short of the target gap) |
| `press` | `x, y` | `key` or null, `touched_z` |
| `type` | `text` | `sent`, `corrected`; needs two earlier presses to know where the keyboard is |

`state` everywhere: `{"tip":[x,y,z], "tilt", "roll", "gap", "joints":[6 deg], "load":[6, 1 = limit], "typed": str}`.

## HTTP (live.py ↔ client.py)

`127.0.0.1:8777`. JSON bodies. Errors: status 400 (bad or unreachable), 409 (a person took the arm, or another op is running), body `{"error": "sentence"}`.

- `POST /api/{op}` runs an op to completion and returns its dict.
- `GET /api/state`
- `GET /api/look?camera=front&width=960` returns a 4:3 PNG. Cameras: the names in `Layout.cameras`.
- `GET /api/locate?camera=front&u=0.5&v=0.5&z=0` turns a picture position (0–1 from the top left) into `{"x","y","z"}` in desk mm at height z. Uses only the camera's own calibration.
- `POST /api/stop`, `POST /api/reset`

A person touching the arm in the browser cancels the running op at once.

## WebSocket `/ws` (live.py ↔ web/)

Server sends JSON text.

- On connect and after every rebuild: `{"t":"scene","v":int,"bodies":[{"name","kind":"arm"|"object"|"mac"|"desk","geoms":[{"type":"box"|"sphere"|"cylinder"|"capsule"|"mesh","size":[...],"mesh":id?,"pos":[3],"quat":[wxyz],"rgba":[4],"key":name?}]}],"joints":[{"name","min","max","unit":"deg"|"mm"}],"kinds":["cube",...],"screen":{...}}`. Metres; sizes are MuJoCo half-sizes. Only what is visible (MuJoCo groups 0–2). Joint 6 is shown as the gap in mm.
- 30 times a second: `{"t":"state","v":int,"p":[7 floats per body, in scene order: xyz, wxyz],"q":[6, in joint units],"cmd":[6],"tip":[x,y,z mm],"load":[6],"typed":str,"agent":str|null,"reach":bool}`. `agent` is the op in progress in plain words, e.g. `go 300, 40, 80`. `reach` is false while a drag asks for somewhere the arm can't go.

`GET /mesh/{id}?v=` returns little-endian: uint32 vertex count, uint32 index count, float32 xyz × vertices, uint32 indices.

Client sends:

- `{"t":"arm","xyz":[mm]}` repeatedly while dragging the claw, `{"t":"arm_end"}`
- `{"t":"joint","i":0-5,"v":value in joint units}`
- `{"t":"pull","name","xyz":[mm]}` repeatedly while dragging an object, `{"t":"drop","name"}`
- `{"t":"mac","xy":[mm],"yaw":deg}`
- `{"t":"add","kind","xy":[mm]}`, `{"t":"remove","name"}`, `{"t":"reset"}`

## Actions for learning (env.py, skills.py, record.py)

Tool pose = `[x, y, z mm, tilt, roll deg, gap mm]` (`world.pose_of`). An action is the change in the commanded pose over 0.1 s (`World.step_pose`), limited to ±25 mm, ±8°, ±8°, ±12 mm. A skill is a generator `skill(world, ...)` that yields the next absolute pose every 0.1 s and returns a result dict, so the same expert drives checks and recordings, and a recording replays from its actions alone.
