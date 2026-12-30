"""Random desks: `sample` draws one, `apply` puts its looks and motor faults on a built World.

`Layout` holds what has to be known when the model is built. `look` is a plain dict (JSON-safe) of
everything that can be changed afterwards. Lengths in Layout are metres, elsewhere millimetres.
"""

from __future__ import annotations

import colorsys
from functools import cache

import mujoco as mj
import numpy as np

from .scene import (
    CAMERAS,
    DESK_X,
    DESK_Y,
    KEYS,
    KINDS,
    MAC_D,
    MAC_W,
    Layout,
    Obj,
    clears_base,
    footprint,
    on_laptop,
)
from .world import GAP_MAX, GRIP, POKE, solve

# name: (normal, low, high, held-out band, why). Training never draws from a held-out band and
# testing draws only from it. `level` shrinks each range toward normal, 0 = normal, 1 = full.
RANGES = {
    "lid_deg": (110, 95, 130, (112, 117), "further back than 130 the lid hits the desk's far edge"),
    "key_stiffness": (300, 200, 450, None, "N/m; estimated, so kept wide"),
    "key_preload_n": (0.35, 0.22, 0.50, None, "force before a key starts to move; estimated"),
    "key_damping": (0.6, 0.4, 1.0, None, ""),
    "object_scale": (1.0, 0.85, 1.15, (1.02, 1.07), "above 1.2 a can stops fitting the claw"),
    "object_mass": (1.0, 0.6, 1.6, None, "times the kind's usual mass"),
    "object_friction": (0.7, 0.4, 1.0, None, "against the desk"),
    "pad_friction": (1.15, 0.8, 1.3, None, "fingertip rubber; contact uses the larger of the two"),
    "light_strength": (0.48, 0.32, 0.62, None, "main lamp; more washes out a silver laptop"),
    "light_fill": (0.46, 0.38, 0.54, None, "light from everywhere; keeps shadows readable"),
    "light_warmth": (0.0, -0.12, 0.12, None, "red up and blue down by this share"),
    "light_azimuth": (270, 0, 360, (150, 205), "degrees around the desk"),
    "light_height": (0.9, 0.6, 1.5, None, "m; lower lamps give long shadows and hot spots"),
    "camera_shift_mm": (0, 0, 30, (30, 42), "someone bumped the stand; held out = a bigger bump"),
    "camera_aim_mm": (0, 0, 20, None, "how far the point it looks at moves"),
    "camera_fov_deg": (0, -1.5, 1.5, None, "lens tolerance"),
    "calibration_mm": (0, 0, 2, None, "error left after calibrating the camera"),
    "exposure": (1.0, 0.85, 1.25, None, "webcams drift by about this much indoors"),
    "white_balance": (1.0, 0.92, 1.08, None, "red and blue gain"),
    "blur_px": (0.3, 0.0, 1.1, None, "sigma in the full frame; 1.5 makes key legends unreadable"),
    "noise": (2, 0, 6, None, "sigma out of 255"),
    "jpeg": (88, 70, 95, None, "quality; also the quality recordings are stored at"),
    "offset_deg": (0, -0.5, 0.5, None, "constant joint error the encoders don't see"),
    "backlash_deg": (0, 0, 0.4, None, "gear slop; hobby servos quote up to 0.5"),
    "delay_ticks": (0, 0, 3, None, "20 ms each: serial bus plus servo loop"),
    "motor_strength": (1.0, 0.8, 1.1, None, "torque limit and stiffness; low battery is weaker"),
    "motor_speed": (1.0, 0.85, 1.05, None, "top speed against the rated one"),
}
HELD = ("placement", "look", "camera", "object")  # what can be drawn from its held-out part
GROUP = {"camera_shift_mm": "camera", "object_scale": "object"}  # the rest are "look"

# Object and desk hues (0-1) kept for testing: greens and teals.
HELD_HUE = (0.22, 0.48)
LAPTOPS = {"train": [(0.30, 0.31, 0.33), (0.68, 0.69, 0.70), (0.13, 0.13, 0.14)],
           "test": [(0.17, 0.20, 0.29), (0.80, 0.70, 0.58)]}
PATTERNS = {"train": ["plain", "grain", "speckle"], "test": ["checks", "stripes"]}

MOVABLE = ("cube", "ball", "can", "marker", "cup")  # the mug is too wide and heavy to lift
RADIUS = {"cube": 0.017, "ball": 0.016, "can": 0.017, "marker": 0.062, "cup": 0.036, "mug": 0.068}
GRASP_Z = {"cube": 12, "ball": 16, "can": 30, "marker": 8, "cup": 70}  # mm above the desk
CLEAR = 0.025  # m between things, so the claw's fingers fit
# Keys worth asking for. Power would lock the Mac and the modifiers type nothing.
TYPED = tuple(k for k in KEYS if k not in
              ("power", "caps", "shift", "rshift", "fn", "ctrl", "opt", "cmd", "rcmd", "ropt"))


def reserved(x, y, yaw=0.0):
    """Placement cells (6 cm by 6 cm by 20 degrees) kept for testing. One in five."""
    cell = np.floor([x / 0.06, y / 0.06, np.degrees(yaw) / 20]).astype(int)
    return int(cell @ [1, 2, 1]) % 5 == 0


def draw(rng, name, level=1.0, held=(), size=None):
    normal, low, high, band, _ = RANGES[name]
    if band and GROUP.get(name, "look") in held:
        return rng.uniform(*band, size)
    for _ in range(1000):
        x = normal + level * (rng.uniform(low, high, size) - normal)
        if not band or not np.any((x > band[0]) & (x < band[1])):
            return x
    raise RuntimeError(f"no training values left for {name}")


def direction(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


def colour(rng, held, value=(0.35, 0.9), saturation=(0.25, 0.85)):
    """An RGBA from the training hues, or only from the held-out ones."""
    while True:
        hue = rng.uniform()
        if (HELD_HUE[0] <= hue <= HELD_HUE[1]) == bool(held):
            rgb = colorsys.hsv_to_rgb(hue, rng.uniform(*saturation), rng.uniform(*value))
            return (*(round(c, 3) for c in rgb), 1.0)


@cache
def reach_band():
    """Nearest and furthest distance from the arm's axis (mm) it can work at, just off the desk."""
    ok = []
    for r in range(60, 520, 10):
        try:
            solve(r, 0, 12)
            solve(r, 0, 70)
            ok.append(r)
        except ValueError:
            pass
    return min(ok), max(ok)


def near(x, y):
    """Quick test for a spot (mm) the arm can probably reach."""
    low, high = reach_band()
    return low < np.hypot(x, y) < high and abs(np.arctan2(y, x)) < np.radians(78)


def key_spots(s: Layout, keys=TYPED):
    c, n = np.cos(s.mac_yaw), np.sin(s.mac_yaw)
    xy = np.array([KEYS[k][:2] for k in keys])
    return (np.array(s.mac_xy) + xy @ np.array([[c, n], [-n, c]])) * 1000


def on_desk(s: Layout):
    c, n = np.cos(s.mac_yaw), np.sin(s.mac_yaw)
    half = [(abs(c) * MAC_W + abs(n) * MAC_D) / 2, (abs(n) * MAC_W + abs(c) * MAC_D) / 2]
    return (DESK_X[0] < s.mac_xy[0] - half[0] and s.mac_xy[0] + half[0] < DESK_X[1]
            and DESK_Y[0] < s.mac_xy[1] - half[1] and s.mac_xy[1] + half[1] < DESK_Y[1])


def free(s: Layout, xy, radius, others=()):
    """Room for something round at xy (m): on the desk, off the laptop, clear of arm and objects."""
    x, y = xy
    return (DESK_X[0] + radius < x < DESK_X[1] - radius and abs(y) < DESK_Y[1] - radius
            and not on_laptop(s, xy, radius + CLEAR)
            and np.hypot(*(footprint() - xy).T).min() > radius + CLEAR
            and all(np.hypot(x - o.xy[0], y - o.xy[1]) > radius + RADIUS[o.kind] * o.scale + CLEAR
                    for o in others))


def sample_layout(rng, level, held, task):
    """One random arrangement, or None if this draw doesn't fit on the desk."""
    test = "placement" in held
    far = 0.50 if task == "press" else 0.62
    xy, yaw = (rng.uniform(0.15, far), rng.uniform(-0.17, 0.17)), np.radians(rng.uniform(-90, 90))
    if reserved(*xy, yaw) != test:
        return None
    s = Layout(mac_xy=tuple(map(float, xy)), mac_yaw=float(yaw), objects=(),
               lid=float(np.radians(draw(rng, "lid_deg", level, held))),
               key_stiffness=float(draw(rng, "key_stiffness", level)),
               key_preload_n=float(draw(rng, "key_preload_n", level)))
    if not on_desk(s) or not clears_base(s, 0.008):
        return None
    if task == "press" and np.mean([near(*p) for p in key_spots(s)]) < 0.3:
        return None
    objects = []
    kinds = list(rng.permutation(list(KINDS))[: rng.integers(0, 4) if task == "press"
                                             else rng.integers(1, 5)])
    if task == "move" and not set(kinds) & set(MOVABLE):
        kinds[0] = str(rng.choice(MOVABLE))
    for kind in map(str, kinds):
        scale = float(draw(rng, "object_scale", level, held))
        for _ in range(60):
            r, a = rng.uniform(0.12, 0.50), rng.uniform(-1.4, 1.4)
            spot = (float(r * np.cos(a)), float(r * np.sin(a)))
            if free(s, spot, RADIUS[kind] * scale, objects):
                shape = KINDS[kind]
                mass = shape[2] if isinstance(shape, tuple) else shape.mass
                objects.append(Obj(
                    kind, kind, spot, float(rng.uniform(-np.pi, np.pi)),
                    colour(rng, "look" in held) if level or held else None, scale,
                    float(draw(rng, "object_friction", level)),
                    float(mass * scale**3 * draw(rng, "object_mass", level))))
                break
    if task == "move" and not any(o.kind in MOVABLE for o in objects):
        return None
    cameras = {}
    for name, (eye, target, fovy) in CAMERAS.items():
        eye = np.array(eye) + direction(rng) * draw(rng, "camera_shift_mm", level, held) / 1000
        target = np.array(target) + direction(rng) * draw(rng, "camera_aim_mm", level) / 1000
        cameras[name] = (tuple(eye.tolist()), tuple(target.tolist()),
                         float(fovy + draw(rng, "camera_fov_deg", level)))
    # Mostly what desks come in: white to black, or wood. One in five is any colour.
    desk, style = s.desk_rgba, rng.random()
    if "look" in held:
        desk = colour(rng, True, (0.18, 0.85), (0.2, 0.5))
    elif level and style < 0.4:
        desk = colour(rng, False, (0.18, 0.85), (0.0, 0.08))
    elif level and style < 0.8:
        wood = colorsys.hsv_to_rgb(rng.uniform(0.05, 0.11), rng.uniform(0.25, 0.6),
                                   rng.uniform(0.25, 0.82))
        desk = (*(round(c, 3) for c in wood), 1.0)
    elif level:
        desk = colour(rng, False, (0.25, 0.8), (0.15, 0.5))
    return Layout(**{**s.__dict__, "objects": tuple(objects), "cameras": cameras,
                     "desk_rgba": desk})


def sample_look(rng, level, held, cameras):
    kit = "test" if "look" in held else "train"
    d = lambda name, size=None: np.round(draw(rng, name, level, held, size), 4).tolist()  # noqa: E731
    calibration = {}
    for name, (eye, target, fovy) in cameras.items():
        eye, target = (np.array(p) + direction(rng) * d("calibration_mm") / 1000
                       for p in (eye, target))
        calibration[name] = [eye.tolist(), target.tolist(), fovy]
    plain = not level and not held
    return dict(
        seed=int(rng.integers(2**31)),
        light=dict(strength=d("light_strength"), fill=d("light_fill"), warmth=d("light_warmth"),
                   azimuth=d("light_azimuth"), height=d("light_height")),
        pattern="plain" if plain else str(rng.choice(PATTERNS[kit])),
        laptop=list(LAPTOPS["train"][0] if plain else
                    LAPTOPS[kit][rng.integers(len(LAPTOPS[kit]))]),
        screen=[0.16, 0.27, 0.44] if plain else list(
            colour(rng, "look" in held, (0.15, 0.75), (0.0, 0.7))[:3]),
        room=[0.75, 0.83, 0.84] if plain else list(colour(rng, "look" in held, (0.3, 0.85),
                                                          (0.0, 0.3))[:3]),
        key_damping=d("key_damping"), pad_friction=d("pad_friction"),
        motors=dict(offset_deg=d("offset_deg", 6), backlash_deg=d("backlash_deg", 6),
                    delay_ticks=int(round(d("delay_ticks"))), strength=d("motor_strength", 6),
                    speed=d("motor_speed", 6)),
        calibration=calibration,
        image={name: dict(exposure=d("exposure"), red=d("white_balance"), blue=d("white_balance"),
                          blur=d("blur_px"), noise=d("noise"), jpeg=int(d("jpeg")))
               for name in cameras})


def sample(rng, level=1.0, held=(), task="play"):
    """(Layout, look) for one episode. held = parts of HELD to draw from their held-out side."""
    if set(held) - set(HELD):
        raise ValueError(f"held must come from {HELD}, got {held}")
    for _ in range(5000):
        s = sample_layout(rng, level, held, task)
        if s:
            return s, sample_look(rng, level, held, s.cameras)
    raise RuntimeError("no valid desk in 5000 draws")


# ---- goals and start poses, checked against the built model


def collides(world, q, keys_ok=True):
    """Would the arm touch the laptop, desk or an object in this pose? Never disturbs the world."""
    m, d = world.m, world.spare
    mj.mj_copyData(d, m, world.d)
    d.qpos[:6] = q
    mj.mj_kinematics(m, d)
    mj.mj_collision(m, d)
    for c in d.contact:
        a, b = c.geom1, c.geom2
        if world.is_arm[a] and world.is_arm[b]:
            return True
        if world.is_arm[a] != world.is_arm[b]:
            other = world.names[b if world.is_arm[a] else a]
            if not (keys_ok and other.startswith("key:")):
                return True
    return False


def can_press(world, key):
    x, y, z = world.key_xyz(key)
    for tilt in (0, 10, -10, 20, -20, 30):
        for roll in (0, 30, -30, 60, -60):
            try:
                low, high = (solve(x, y, z + dz, GAP_MAX, roll, tilt, POKE)[0] for dz in (-1, 15))
            except ValueError:
                continue
            if not collides(world, low) and not collides(world, high, keys_ok=False):
                return True
    return False


def can_hold(world, kind, xy):
    """Can the open claw get down to an object at xy (mm), and lift off again, at some angle?"""
    x, y, z = *xy, GRASP_Z[kind]
    if kind == "cup":  # pinched by the rim, one finger inside
        r = 34.0
        spots = [(x + r * np.cos(a), y + r * np.sin(a)) for a in np.arange(0, 6.2, np.pi / 4)]
    else:
        spots = [(x, y)]
    for spot in spots:
        for roll in (0, 45, -45, 75, -75):
            try:
                low, high = (solve(*spot, z + dz, 40, roll, tool=GRIP)[0] for dz in (0, 50))
            except ValueError:
                continue
            if not blocked(world, low, kind) and not blocked(world, high, kind):
                return True
    return False


def blocked(world, q, kind):
    """collides(), but ignoring the object that is about to be picked up."""
    keep = world.d.qpos.copy()
    a = world.loose.get(kind)
    if a is not None:
        world.d.qpos[a : a + 3] = [0, 0, -5]
    try:
        return collides(world, q, keys_ok=False)
    finally:
        world.d.qpos[:] = keep


def pick_goal(world, task, rng):
    """A goal the arm can reach as {"key"} or {"object", "xy" mm}; {} for play; None if hopeless."""
    s = world.layout
    if task == "press":
        for key in map(str, rng.permutation(TYPED)[:12]):
            if near(*world.key_xyz(key)[:2]) and can_press(world, key):
                return dict(key=key)
        return None
    if task == "move":
        for o in rng.permutation(np.array(s.objects, object)):
            if o.kind not in MOVABLE or not can_hold(world, o.kind, np.array(o.xy) * 1000):
                continue
            others = [p for p in s.objects if p is not o]
            for _ in range(60):
                r, a = rng.uniform(0.12, 0.45), rng.uniform(-1.35, 1.35)
                xy = np.array([r * np.cos(a), r * np.sin(a)])
                if (np.hypot(*(xy - o.xy)) > 0.05 and near(*xy * 1000)
                        and free(s, xy, RADIUS[o.kind] * o.scale, others)
                        and can_hold(world, o.kind, xy * 1000)):
                    return dict(object=o.name, xy=(xy * 1000).round(2).tolist())
        return None
    return {}


def pick_start(world, rng):
    """Joint angles for a random place in the air that touches nothing, or None."""
    for _ in range(60):
        r, a = rng.uniform(150, 330), rng.uniform(-1.1, 1.1)
        try:
            q = solve(r * np.cos(a), r * np.sin(a), rng.uniform(90, 200), rng.uniform(15, 45),
                      rng.uniform(-40, 40), rng.uniform(-10, 15))[0]
        except ValueError:
            continue
        if not collides(world, q):
            return q
    return None


# ---- changes to a built model


def texture(pattern, n, rng):
    """A square tile that repeats without a seam. White where the desk keeps its own colour."""
    if pattern == "plain":
        t = np.zeros((n, n))
    elif pattern in ("grain", "speckle"):
        f = np.fft.fftfreq(n) * n
        fx, fy = np.meshgrid(f, f)
        # Filtering in frequency makes the noise wrap around. Grain is long in one direction.
        wide = np.exp(-((fx / 3) ** 2 + (fy / 28) ** 2)) if pattern == "grain" else np.exp(
            -((fx**2 + fy**2) / 45**2))
        t = np.fft.ifft2(np.fft.fft2(rng.normal(size=(n, n))) * wide).real
        t = np.clip((t - t.min()) / np.ptp(t), 0, 1)
    else:
        x, y = np.meshgrid(np.arange(n) * 4 // n % 2, np.arange(n) * 4 // n % 2)
        t = (x ^ y if pattern == "checks" else x).astype(float)
    t = 1 - rng.uniform(0.25, 0.55) * t
    return (np.repeat(t[..., None], 3, 2) * 255).astype(np.uint8)


def room(rgb, size, rng):
    """Six faces of soft blotches around one colour, standing in for whatever is behind the desk."""
    faces = []
    for _ in range(6):
        small = np.clip(np.array(rgb) * rng.uniform(0.6, 1.25, (5, 5, 1))
                        + rng.uniform(-0.06, 0.06, (5, 5, 3)), 0, 1)
        at = np.linspace(0, 4, size)
        i = np.minimum(at.astype(int), 3)
        f = (at - i)[:, None, None]
        rows = small[i] * (1 - f) + small[i + 1] * f
        f = (at - i)[None, :, None]
        faces.append(rows[:, i] * (1 - f) + rows[:, i + 1] * f)
    return (np.concatenate(faces) * 255).astype(np.uint8)


def fill_texture(m, i, pixels):
    a = m.tex_adr[i]
    m.tex_height[i], m.tex_width[i] = pixels.shape[:2]
    m.tex_data[a : a + pixels.size] = pixels.ravel()


def apply(world, look, rng=None):
    """Put a look and its motor faults on a built World. Nothing is rebuilt."""
    m, light = world.m, look["light"]
    rng = np.random.default_rng(look["seed"]) if rng is None else rng
    a = np.radians(light["azimuth"])
    target = np.array([0.30, 0.0, 0.0])
    eye = target + [0.45 * np.cos(a), 0.45 * np.sin(a), light["height"]]
    tint = np.array([1 + light["warmth"], 1, 1 - light["warmth"]])
    m.light_pos[0], m.light_dir[0] = eye, (target - eye) / np.linalg.norm(target - eye)
    m.light_cutoff[0], m.light_exponent[0] = 80, 1  # a room lamp, not the export's spotlight
    m.light_diffuse[0], m.light_specular[0] = light["strength"] * tint, 0.15
    m.vis.headlight.ambient[:] = light["fill"] * tint
    m.vis.headlight.diffuse[:] = 0.4 * light["fill"] * tint

    fill_texture(m, 0, room(look["room"], m.tex_width[0], rng))
    if world.layout.mac:
        # The arm export gives the desk no texture and MuJoCo can't add one later. The space bar has
        # a big blank one, so the desk takes that and the space bar shares the power key's.
        cap = {k: m.geom_matid[m.geom(f"key:{k}").id] for k in ("space", "power")}
        rgb = mj.mjtTextureRole.mjTEXROLE_RGB
        spare = m.mat_texid[cap["space"], rgb]
        if spare != m.mat_texid[cap["power"], rgb]:
            m.mat_texid[cap["space"], rgb] = m.mat_texid[cap["power"], rgb]
            top = m.mat("surface").id
            m.mat_texid[top, rgb] = spare
            m.mat_texuniform[top], m.mat_texrepeat[top] = 1, [4, 4]
        i = m.mat_texid[m.mat("surface").id, rgb]
        n = int(np.sqrt(m.tex_width[i] * m.tex_height[i]))
        fill_texture(m, i, texture(look["pattern"], n, rng))
        shade = np.array(look["laptop"])
        for g in range(m.ngeom):
            if world.names[g].startswith("mac_") and world.names[g] != "mac_floor":
                m.geom_rgba[g, :3] = shade
        m.geom_rgba[m.geom("trackpad").id, :3] = np.clip(shade * 1.12, 0, 1)
        m.mat_rgba[m.mat("screen").id, :3] = look["screen"]
        for k in KEYS:
            m.dof_damping[m.joint(f"key:{k}").dofadr[0]] = look["key_damping"]
    for pad in ("left_pad", "right_pad"):
        m.geom_friction[m.geom(pad).id, 0] = look["pad_friction"]
    world.set_motors(**look["motors"])
    world.close()  # textures are uploaded when a renderer is made
