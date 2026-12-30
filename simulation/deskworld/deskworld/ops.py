"""What a coding agent can make the arm do: go, grip, press, type.

Each op is a generator. It yields joint targets, one per 1/50 s, and returns a JSON-safe dict.
Ops see only what a real arm has: joint angles, motor load and the Mac's own keystrokes. They never
read where an object or the laptop is. Millimetres and degrees, unless a name says otherwise.
"""

from __future__ import annotations

import numpy as np
from deskarm.geometry import ROUND_CENTRE, frames
from deskarm.settings import KP, KV
from scipy.optimize import least_squares

from .scene import KEYS
from .world import (
    GAP_MAX,
    GAP_MIN,
    HIGH,
    LOW,
    MAX_TILT,
    PERIOD,
    POKE,
    SPEED,
    gap,
    hits,
    middle,
    opening_angle,
    point,
    solve,
    tilt_of,
)

FIXED = np.array([ROUND_CENTRE[0], -ROUND_CENTRE[1], 0, 1])  # fingertip centres in their own parts
HOOK = np.array([ROUND_CENTRE[0], ROUND_CENTRE[1], 0, 1])
# Outline of a rounded fingertip sleeve, from its centre: along the finger, across, sideways.
DOME = np.array([[3, 0, 0, 0], *([2, y, z, 0] for y in (-1.6, 1.6) for z in (-2.4, 2.4)),
                 *([2, y, 0, 0] for y in (-2.2, 2.2)), *([2, 0, z, 0] for z in (-3.3, 3.3)),
                 *([0, y, 0, 0] for y in (-3, 3.9)), *([0, 0, z, 0] for z in (-5.2, 5.2)),
                 *([-3, y, 0, 0] for y in (-3, 5.3)), *([-3, 0, z, 0] for z in (-6, 6))])
OPEN_CLAW = float(opening_angle(GAP_MAX))
CLEAR = 1.0  # the claw stays this far above the desk
LAG = (KV + [0.07, 0.06, 0.05, 0.03, 0.015, 0.003]) / KP  # how far the joints trail a command, s
BLOCKED = 4.0  # mm the hand may stray from where a free arm would be, about 3 N
TOUCH = 2.0  # the same while feeling for a key
# World.tick clips the command after adding gravity compensation, so the arm sags this close to a
# joint limit. Stay out of that sliver.
SAG = np.radians([0, 1.7, 1.0, 0.3, 0, 0])
SQUEEZE = 0.06  # N m on the claw motor, about 1 N at the fingertip
TEXT = {"space": " ", "return": "\n", "tab": "\t"}
CHARS = {k: k for k in KEYS if len(k) == 1} | {" ": "space", "\n": "return", "\b": "delete"}


def typed(w):
    """What the Mac has received, as text."""
    text = ""
    for _, key, event in w.log:
        if event == "down":
            text = text[:-1] if key == "delete" else text + TEXT.get(key, key if len(key) == 1 else "")
    return text[-400:]


def state(w):
    q = w.q
    return {
        "tip": [round(float(v), 1) for v in point(q, middle(q[5]))],
        "tilt": round(tilt_of(q), 1), "roll": round(float(np.degrees(q[4])), 1),
        "gap": round(w.width, 1), "joints": [round(float(v), 1) for v in np.degrees(q)],
        "load": [round(float(v), 2) for v in w.load_fraction], "typed": typed(w),
    }


def number(name, value, low=-np.inf, high=np.inf):
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number, got {value!r}") from None
    if not low <= value <= high:
        raise ValueError(f"{name} must be between {low:g} and {high:g}, got {value:g}")
    return value


# --- planning ---------------------------------------------------------------------------------


def lowest(q):
    """Height of the lowest point of either fingertip."""
    f = frames(q)
    return min((f[part][2] @ (tip + DOME * [1, out, 1, 1]).T).min()
               for part, tip, out in (("hand", FIXED, -1), ("hook", HOOK, 1)))


def aim(x, y, z, roll, tilt, tool, upright=0.0):
    """World.solve, away from the joint limits and without folding the arm into itself. tilt None = nearest to `upright` that works."""
    tilts = [tilt] if tilt is not None else sorted(
        {upright, *np.arange(-MAX_TILT, MAX_TILT + 1, 5)}, key=lambda t: abs(t - upright))
    for t in tilts:
        try:
            q = solve(x, y, z, roll=roll, tilt=t, tool=tool)[0]
        except ValueError:
            continue
        if (q[:5] < (HIGH - SAG)[:5]).all() and not hits(q, desk=False):
            return q, float(t)
    raise ValueError("out of reach")


def reach_hint(x, y, z, roll, tool):
    """Say what would work instead, in the same direction and at the same height."""
    far = np.hypot(x, y) or 1.0
    ok = []
    for r in range(40, 660, 10):
        try:
            aim(x / far * r, y / far * r, z, roll, None, tool)
            ok.append(r)
        except ValueError:
            pass
    if not ok:
        return "nothing in that direction works at that height"
    return (f"in that direction at that height it reaches {ok[0]} to {ok[-1]} mm from the arm's axis, "
            f"and you asked for {far:.0f} mm")


def path(w, goal, tilt=None, roll=None, tool=None, claw=None, upright=0.0):
    """Joint angles along the way to a tool point, or ValueError if any of it is out of bounds."""
    start = w.setpoint.copy()
    claw = start[5] if claw is None else claw
    tool = middle(w.q[5]) if tool is None else tool
    roll0, tilt0 = float(np.degrees(start[4])), tilt_of(start)
    roll = roll0 if roll is None else roll
    goal, a = np.asarray(goal, float), point(start, tool)
    asked = f"({goal[0]:.0f}, {goal[1]:.0f}, {goal[2]:.0f}) mm"
    try:
        end, tilt = aim(*goal, roll, tilt, tool, upright)
    except ValueError:
        why = reach_hint(*goal, roll, tool)
        if tilt is not None:
            for t in sorted(range(-int(MAX_TILT), int(MAX_TILT) + 1), key=abs):
                try:
                    why = f"tilt {aim(*goal, roll, t, tool)[1]:g} works there"
                    break
                except ValueError:
                    pass
        raise ValueError(f"can't reach {asked}: {why}") from None
    end[5] = claw
    if lowest(end) < CLEAR - 0.01:
        raise ValueError(f"z={goal[2]:.0f} would push the claw into the desk; the lowest here is "
                         f"z={np.ceil(goal[2] + CLEAR - lowest(end)):.0f}")
    if hits(end):
        raise ValueError(f"the arm would hit itself or the desk at {asked}; go farther out or higher")
    length = np.linalg.norm(goal - a)
    n = max(8, int(length / 3), int(np.degrees(np.abs(end - start)[:5].max()) / 2))
    s = np.linspace(0, 1, n + 1)[:, None]
    polar = [np.array([np.hypot(*p[:2]), np.arctan2(p[1], p[0]), p[2]]) for p in (a, goal)]
    r, t, z = (polar[0] + s * (polar[1] - polar[0])).T
    floor = min(CLEAR, lowest(start)) - 0.05
    for points in (a + s * (goal - a), np.c_[r * np.cos(t), r * np.sin(t), z], None):
        if points is None:  # neither a straight line nor an arc works, so turn all joints at once
            qs = start + s * (end - start)
        else:
            try:
                qs = np.array([aim(*p, roll0 + u * (roll - roll0), tilt0 + u * (tilt - tilt0), tool)[0]
                               for p, u in zip(points, s[:, 0])])
            except ValueError:
                continue
        qs[:, 5] = start[5] + s[:, 0] * (claw - start[5])
        if min(map(lowest, qs)) > floor and not any(map(hits, qs[4::4])):
            return qs
    raise ValueError(f"no safe path to {asked} from here; go up to z=150 first, then across")


def paced(qs, speed):
    """Spread a path over 1/50 s ticks: gentle start and stop, joints inside their speed limits."""
    points = np.array([point(q) for q in qs])
    mm = np.linalg.norm(np.diff(points, axis=0), axis=1)
    turn = (np.abs(np.diff(qs, axis=0)) / SPEED).max(1)
    # Stretched out, the shoulder has little torque left to brake with.
    speed = speed * np.clip((560 - np.hypot(*points[1:, :2].T)) / 200, 0.35, 1)
    clock = np.r_[0, np.cumsum(np.maximum(mm / speed, turn * 373 / speed))]
    t = np.linspace(0, 1, int(np.ceil(max(0.3, 1.875 * clock[-1]) / PERIOD)) + 1)[1:]
    s = t**3 * (10 + t * (-15 + 6 * t)) * clock[-1]
    return np.array([np.interp(s, clock, column) for column in qs.T]).T


# --- moving -----------------------------------------------------------------------------------


class Free:
    """Where the joints would be if nothing pushed on the arm. The difference is contact."""

    def __init__(self, w):
        self.w, self.q = w, w.q

    def update(self):
        self.q = self.q + (self.w.setpoint - self.q) * (1 - np.exp(-PERIOD / LAG))

    def push(self):
        """How far the hand has been held back, mm."""
        return float(np.linalg.norm(point(self.q) - point(self.w.q)))

    def pinch(self):
        """Torque the claw motor spends on something between the fingers."""
        return float(KP[5] * (self.w.q[5] - self.q[5]))


def follow(w, qs, limit=BLOCKED, stop=None, settle=8):
    """Run a path and settle. Returns None, or where in the path it was stopped."""
    free = Free(w)
    for i, q in enumerate([*qs, *[qs[-1]] * 40]):
        before = w.q
        yield q
        free.update()
        if stop and i < len(qs) and stop():
            return i
        if free.push() > limit:
            return min(i, len(qs) - 1)
        if i >= len(qs) + settle and np.abs(w.q - before).max() < 5e-4:
            break
    return None


def holding(w):
    """Something is keeping the claw from closing. A wide-open claw is only being bumped."""
    push = KP[5] * (w.q[5] - w.setpoint[5])
    return bool(push > SQUEEZE / 4 and w.setpoint[5] < OPEN_CLAW - 0.02)


def travel(w, qs, settle=8):
    """Follow a path. If something is in the way, back off a little and return where that was."""
    qs = paced(qs, 170 if holding(w) else 280)
    at = yield from follow(w, qs, settle=settle)
    if at is None:
        return None
    hit = point(w.q, middle(w.q[5]))
    back = max(0, at - 1)
    while back and np.linalg.norm(point(qs[back]) - point(w.q)) < 8:
        back -= 1
    yield from follow(w, paced(np.array([w.setpoint, qs[back]]), 60), limit=np.inf)
    return hit


def go(w, memory, x, y, z, tilt=None, roll=None):
    """Move the middle of the claw opening to a point."""
    goal = np.array([number("x", x), number("y", y), number("z", z)])
    tilt = None if tilt is None else number("tilt", tilt, -MAX_TILT, MAX_TILT)
    roll = None if roll is None else number("roll", roll, *np.degrees([LOW[4], HIGH[4]]))
    held, tool = holding(w), middle(w.q[5])
    # Something held goes back to the lean it was picked up at wherever the arm can manage it.
    upright = memory.get("lean", 0.0) if held else 0.0
    hit = yield from travel(w, path(w, goal, tilt, roll, upright=upright))
    miss = float(np.linalg.norm(point(w.q, tool) - goal))
    out = {"arrived": hit is None and miss < 3, "miss_mm": round(miss, 1), "state": state(w)}
    if hit is not None:
        out["note"] = ("something is in the way near ({:.0f}, {:.0f}, {:.0f}); "
                       "stopped and backed off".format(*hit))
    if held and not holding(w):
        out["note"] = (out.get("note", "") + " the claw lost what it was holding; "
                       "for a box, set roll so the fingers lie flat on its sides").strip()
    return out


def grip(w, memory, mm):
    """Open or close to a gap. Both fingertips close onto the same point, so the hand shifts."""
    mm = number("mm", mm, GAP_MIN, GAP_MAX)
    start, claw = w.setpoint.copy(), w.q[5]
    centre, roll, tilt = point(start, middle(claw)), np.degrees(start[4]), tilt_of(start)
    qs, widths = [], [w.width]
    while widths[-1] != mm:  # 40 mm/s, but let go of things gently
        step = 0.1 if holding(w) and abs(widths[-1] - w.width) < 3 else 0.8
        widths.append(widths[-1] + float(np.clip(mm - widths[-1], -step, step)))
    for width in widths:
        q = start.copy()
        a = float(opening_angle(width))
        try:
            q = solve(*centre, roll=roll, tilt=tilt, tool=middle(a))[0]
        except ValueError:
            pass  # at the edge of reach only the hook moves
        q[5] = a
        qs.append(q if lowest(q) > min(CLEAR, lowest(start)) - 0.05 else np.r_[start[:5], a])
    free = Free(w)
    held = False
    for q in [*qs, *[qs[-1]] * 12]:
        yield q
        free.update()
        if free.pinch() > SQUEEZE and mm < gap(claw):
            held = True
            break
    if held:  # stop here and keep a constant light squeeze
        memory["lean"] = round(tilt, 1)
        q = w.setpoint.copy()
        q[5] = max(LOW[5], w.q[5] - SQUEEZE / KP[5])
        for _ in range(12):
            yield q
    return {"holding": holding(w), "state": state(w)}


# --- keyboard ---------------------------------------------------------------------------------

LAYOUT = {k: np.array(v) * 1000 for k, v in KEYS.items()}  # x, y, width, depth in mm
HOVER, FLOOR, DECK = 45.0, 4.0, 11.0
APART = 60.0  # two presses closer than this say too little about the laptop's angle


def spin(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])


def outside(fit, press):
    """How far a press landed outside the key it registered, per axis, and off its centre."""
    x, y, key = press
    kx, ky, width, depth = LAYOUT[key]
    off = spin(fit[2]).T @ (np.array([x, y]) - fit[:2]) - [kx, ky]
    return np.sign(off) * np.maximum(0, np.abs(off) - [width / 2 + 2, depth / 2 + 2]), off


def place(presses):
    """Laptop x, y (mm) and yaw (rad) that best explain the presses, or None if too few."""
    if len(presses) < 2:
        return None
    seen = np.array([p[:2] for p in presses], float)
    keys = np.array([LAYOUT[p[2]][:2] for p in presses])
    if max(np.linalg.norm(keys - k, axis=1).max() for k in keys) < APART:
        return None
    a, b = keys - keys.mean(0), seen - seen.mean(0)
    yaw = np.arctan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    first = np.r_[seen.mean(0) - spin(yaw) @ keys.mean(0), yaw]

    def cost(fit):
        parts = [outside(fit, p) for p in presses]
        return np.concatenate([np.r_[10 * out, 0.1 * off] for out, off in parts])

    return least_squares(cost, first, x_scale=[1, 1, 0.01]).x


def remember(memory, new):
    """Keep the latest presses that agree on one laptop position. Older ones go when it moves."""
    presses = memory.setdefault("keys", [])
    presses += new
    del presses[:-12]
    memory["moved"] = False
    while (fit := place(presses)) is not None and max(
            np.abs(outside(fit, p)[0]).max() for p in presses) > 2:
        del presses[0]
        memory["moved"] = True


def centre(fit, key):
    """Middle of a key in desk mm."""
    return map(float, fit[:2] + spin(fit[2]) @ LAYOUT[key][:2])


def presses_from(x, y, hover, tilt, roll):
    """Joint angles above a key if the whole stroke is in reach with this tilt and roll, or None."""
    try:
        aim(x, y, FLOOR, roll, tilt, POKE)
        return np.r_[aim(x, y, hover, roll, tilt, POKE)[0][:5], OPEN_CLAW]
    except ValueError:
        return None


def key_pose(x, y, back, hover, roll=None):
    """Tilt and roll that press here with the open hook up and away from the laptop's screen."""
    rolls = [roll] if roll is not None else range(-84, 85, 12)
    best = None
    for t in sorted(range(-40, 41, 5), key=abs):
        if best and abs(t) / 5 >= best[0]:
            break
        for r in rolls:
            high = presses_from(x, y, hover, float(t), r)
            if high is None:
                continue
            f = frames(high)
            arm = (f["hook"] @ HOOK - f["hand"] @ FIXED)[:3]
            cost = abs(t) / 5 + (max(0, arm[:2] @ back) / 12) ** 2
            if arm[2] > 3 and (best is None or cost < best[0]):
                best = cost, float(t), float(r)
    if best is None:
        with_roll = "" if roll is None else f" with roll {roll:g}"
        raise ValueError(f"can't press at ({x:.0f}, {y:.0f}){with_roll}: "
                         + reach_hint(x, y, DECK, roll or 0, POKE))
    return best[1:]


def screen_side(fit):
    """Direction from the keys to the screen. Unknown laptops are assumed to face the user."""
    return np.array([0.0, 1.0]) if fit is None else spin(fit[2]) @ [0, 1]


def tap(w, memory, x, y, tilt, roll, hover):
    """Go above a point, feel downwards, come back up. Returns (keys that went down, height)."""
    here = point(w.setpoint, POKE)
    if here[2] < hover - 1:
        yield from travel(w, path(w, [*here[:2], hover], tool=POKE, claw=OPEN_CLAW))
    hit = yield from travel(w, path(w, [x, y, hover], tilt, roll, POKE, OPEN_CLAW), settle=2)
    if hit is not None:
        return [], None, "something is in the way near ({:.0f}, {:.0f}, {:.0f})".format(*hit)
    seen = len(w.log)
    down = [solve(x, y, z, roll=roll, tilt=tilt, tool=POKE)[0] for z in np.arange(hover, FLOOR, -0.5)]
    down = np.array(down)
    down[:, 5] = OPEN_CLAW
    at = yield from follow(w, down, TOUCH, lambda: len(w.log) > seen)
    landed = point(w.q, POKE)
    for _ in range(2):
        yield w.setpoint
    up = np.array([w.setpoint, down[0]])
    yield from follow(w, paced(up, 150), np.inf, settle=0)
    keys = [k for _, k, e in w.log[seen:] if e == "down"]
    if keys:
        remember(memory, [(float(landed[0]), float(landed[1]), k) for k in keys])
        memory["deck"] = float(landed[2])
    return keys, None if at is None else round(float(landed[2]), 1), None


def press(w, memory, x, y, roll=None):
    """Press whatever is at x, y with the fixed fingertip and say which key the Mac received."""
    x, y = number("x", x), number("y", y)
    roll = None if roll is None else number("roll", roll, *np.degrees([LOW[4], HIGH[4]]))
    if holding(w):
        raise ValueError("the claw is holding something; put it down and open it with grip 48 first")
    back = screen_side(place(memory.get("keys", [])))
    tilt, roll = key_pose(x, y, back, HOVER, roll)
    keys, z, note = yield from tap(w, memory, x, y, tilt, roll, HOVER)
    out = {"key": keys[0] if keys else None, "touched_z": z, "state": state(w)}
    if len(keys) > 1:
        note = "pressed several keys at once: " + " ".join(keys)
    elif not keys and not note:
        note = "touched something, but the Mac got no key" if z else "touched nothing above the desk"
    return out | ({"note": note} if note else {})


def type_text(w, memory, text):
    """Type on the Mac, checking every keystroke. Needs two earlier presses far enough apart."""
    text = str(text)
    bad = sorted({c for c in text if c not in CHARS})
    if bad or not text:
        raise ValueError(f"can't type {''.join(bad)!r}: only lower-case letters, digits, space, newline, "
                         "\\b for delete, and `-=[]\\;',./ work")
    if holding(w):
        raise ValueError("the claw is holding something; put it down and open it with grip 48 first")
    presses = memory.setdefault("keys", [])
    fit = place(presses)
    if fit is None:
        raise ValueError(f"press two keys at least {APART:.0f} mm apart first, for example a and l, so "
                         f"I know where the keyboard is (so far: {[p[2] for p in presses]})")

    lean, side = {}, screen_side(fit)
    for key in {CHARS[c] for c in text}:
        yield w.setpoint  # hold still; each check takes a while
        x, y = centre(fit, key)
        try:
            lean[key] = key_pose(x, y, side, memory["deck"] + 11)
        except ValueError as e:
            raise ValueError(f"the {key} key is out of reach where the laptop is now ({e})") from None

    def hit(key):
        """Press one key. Returns the keys that registered and a reason to give up, if any."""
        fit, hover = place(presses), memory["deck"] + 11
        for nudge in [(0, 0), (0, -4), (0, 4), (-4, 0), (4, 0)]:  # it may land between two keys
            x, y = np.array(list(centre(fit, key))) + spin(fit[2]) @ nudge
            if key not in lean or presses_from(x, y, hover, *lean[key]) is None:
                lean[key] = key_pose(x, y, side, hover)
            keys, z, note = yield from tap(w, memory, float(x), float(y), *lean[key], hover)
            if keys or note or z is None or abs(z - memory["deck"]) > 2:
                break
        if not keys:
            note = note or (f"pressed where {key} should be and the Mac got nothing; "
                            "if the laptop moved, press two keys again")
        elif memory["moved"] and len(presses) < 3:
            note = f"got {' '.join(keys)} for {key}, so the laptop has moved; press two keys again"
        return keys, note

    done, note, corrected = "", None, 0
    for char in text:
        key = CHARS[char]
        keys, note = yield from hit(key)
        if keys and keys != [key] and not note:  # rub it out and try once more
            for _ in [k for k in keys if k in TEXT or len(k) == 1]:
                gone, note = yield from hit("delete")
                if gone != ["delete"]:
                    note = f"got {' '.join(keys)} for {key} and could not delete it"
                    break
            else:
                corrected += 1
                keys, note = yield from hit(key)
                if keys != [key]:
                    note = note or f"wanted {key} but got {' '.join(keys)} twice in a row"
        if note:
            break
        done += char
    out = {"sent": done, "corrected": corrected, "state": state(w)}
    return out | ({"note": f"stopped before {text[len(done):]!r}: {note}"} if note else {})


OPS = {"go": go, "grip": grip, "press": press, "type": type_text}
