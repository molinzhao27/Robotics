"""HAND20 input validation, named poses and exact joint-space sampling."""
from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, radians, sin
import re
from types import ModuleType

import numpy as np

from handcad import assembly as baseline_assembly, skeleton
from handcad.core import Part, SKINS, place

from .geometry import bounds, inspect_solid


@dataclass(frozen=True)
class Design:
    """Always select the assembly and kinematics together, without monkey-patching."""
    name: str
    sk: ModuleType
    assembly: ModuleType

    @property
    def convergence_deg(self):
        config = self.sk.CONFIG
        if self.name == "slim":
            return config["spread_plan"].get("max_convergence")
        return config.get("screening", {}).get("convergence_warning_deg", .4)

    @property
    def strip_gap_mm(self):
        if self.name == "slim":
            return self.sk.CONFIG["spread_plan"].get("min_gap")


BASELINE = Design("baseline", skeleton, baseline_assembly)


def design_for(name):
    if name == "baseline":
        return BASELINE
    if name == "slim":
        from slim import assembly, profile
        return Design("slim", profile, assembly)
    raise ValueError(f"unknown profile {name!r}")


@dataclass
class Sample:
    name: str
    angles: dict[str, float]
    delta: dict[str, np.ndarray]
    unsupported: dict[str, str] = field(default_factory=dict)


@dataclass
class Snapshot:
    shape_id: int
    box: np.ndarray
    volume: float


@dataclass
class Item:
    part: Part
    variants: int
    box: np.ndarray
    volume: float
    channel: str
    # None means this instance is rigid. An empty map means no valid posed
    # snapshot has been built yet, never permission to substitute neutral.
    snapshots: dict[str, Snapshot] | None = None


def channel(part):
    """Reference is a purchase/process designation, not a softness flag."""
    if part.group in {"drive", "transmission"}:
        return "rigid"
    if part.group == "electronics" and (
        part.meta.get("deformable") or part.meta.get("role") in {"loom", "rear tap", "saddle tie"}
        or part.name.startswith(("tap_", "loom_", "wrist_loom_", "tail_", "flex_", "wire_"))
        or part.meta.get("role") in {"wire", "wire bundle", "lead", "flex tail"}
    ):
        return "routing"
    soft = {"elastomer", "silicone", "textile", "knit", "fabric", "foam",
            "tpu", "tpe", "microfibre", "spandex", "lycra"}
    if (part.process == "textile" or part.meta.get("deformable")
            or soft.intersection(re.findall("[a-z]+", part.material.lower()))):
        return "soft"
    return "rigid"


def collect(variants, modules, design=BASELINE, *, unavailable=None):
    """Share the mechanism across skins. Distinct covers never meet each other."""
    assembly = design.assembly
    items, common, cache, selection = [], {}, {}, {}
    for number, variant in enumerate(variants):
        selected = assembly.selection(variant, modules)
        if variant in SKINS and variant not in selected:
            raise ValueError(f"{variant}: include the matching skin module or use mechanism")
        selection[variant] = list(selected)
        try:
            components = assembly.components(variant, "neutral", selected, cache=cache)
        except Exception as exc:
            # A missing cover must not cancel the mechanism or a sibling
            # variant. Only continue when that same mechanism already built.
            if unavailable is None or variant not in SKINS or "mechanism" not in selection:
                raise
            unavailable[variant] = f"{type(exc).__name__}: {exc}"
            continue
        if len(components) < 2:
            raise ValueError(f"{variant}: need at least two parts")
        for source in components:
            p = source.part
            if design.name == "slim" and not isinstance(p, design.sk.Part):
                raise TypeError(f"{p.name}: baseline Part in a Slim assembly")
            if p.group not in SKINS and p.name in common:
                item = common[p.name]
                if item.part is not p:
                    raise ValueError(f"{p.name}: mechanism not shared across variants")
                item.variants |= 1 << number
                continue
            try:
                box, volume = inspect_solid(p.shape)
            except Exception as exc:
                raise ValueError(f"{variant}/{p.name}: {exc}") from exc
            # Boards, connectors, taps and bands in a posed wiring build still
            # follow their link (verified per pose in snapshots()). Only
            # deformable leads and posed skins change shape.
            posed = source.posed_world and (p.group in SKINS or bool(p.meta.get("deformable")))
            item = Item(p, 1 << number, box, volume, channel(p), {} if posed else None)
            items.append(item)
            if p.group not in SKINS:
                common[p.name] = item
    return items, selection


def snapshots(items, poses, folder, design=BASELINE, variants=None):
    """Resolve each pose-dependent cover or wire in world space, once per sample.

    Stream B-reps to private temporary files so a long sweep does not keep
    every NURBS skin resident in the parent and each spawned process.
    """
    sk, assembly = design.sk, design.assembly
    shapes = [item.part.shape for item in items]
    groups = [g for g in dict.fromkeys(it.part.group for it in items if it.snapshots is not None)]
    for group in groups:
        expected = {it.part.name: (i, it) for i, it in enumerate(items)
                    if it.part.group == group and (it.snapshots is not None or group not in SKINS)}
        # Wiring belongs to every variant, so a failed solve leaves none of them complete.
        variant = group if group in SKINS else "mechanism"
        affected = (group,) if group in SKINS else (variants or assembly.VARIANTS)
        for pose in poses:
            if pose.name == "neutral":
                for i, item in expected.values():
                    if item.snapshots is not None:
                        item.snapshots[pose.name] = Snapshot(i, item.box, item.volume)
                continue
            request = pose.name if pose.name in sk.POSES else pose.angles
            try:
                built = assembly.build(variant, request, modules=group)
                if {p.name for p in built} != set(expected) or len(built) != len(expected):
                    raise ValueError("posed part IDs differ from neutral")
                for part in built:
                    _, item = expected[part.name]
                    if (part.link, part.group, channel(part)) != (item.part.link, group, item.channel):
                        raise ValueError(f"{part.name}: changed link, group or material class")
                    try:
                        box, volume = inspect_solid(part.shape)
                    except Exception as exc:
                        raise ValueError(f"{part.name}: {exc}") from exc
                    if item.snapshots is None:
                        carried = bounds(place(item.part.shape, pose.delta[item.part.link]))
                        if not np.allclose(box, carried, rtol=0., atol=1e-3):
                            raise ValueError(f"{part.name}: rigid part left its link")
                        continue
                    path = folder / f"{len(shapes)}.bin"
                    if not part.shape.exportBin(str(path)):
                        raise RuntimeError(f"{part.name}: could not spool B-rep")
                    item.snapshots[pose.name] = Snapshot(len(shapes), box, volume)
                    shapes.append(path)
            except Exception as exc:
                pose.unsupported.update(dict.fromkeys(affected, f"{group}: {type(exc).__name__}: {exc}"))
                for _, item in expected.values():
                    if item.snapshots is not None:
                        item.snapshots.pop(pose.name, None)
    return shapes


def _near(a, b, label):
    if not np.allclose(a, b, atol=1e-8, rtol=0):
        raise ValueError(f"{label}: inconsistent transforms")


def validate_axes(design=BASELINE):
    """Check the tree used to cache pair-relative transforms."""
    sk = design.sk
    joints = sk.joints()
    if (len(joints) != 20 or len(set(sk.JOINTS)) != 20
            or tuple(j.name for j in joints) != sk.JOINTS):
        raise ValueError("expected exactly the 20 unique HAND20 joints")
    paths = {"palm": ()}
    for j in joints:
        if j.parent not in paths or j.child != j.name or j.child in paths:
            raise ValueError(f"{j.name}: invalid parent/child links {j.parent}/{j.child}")
        paths[j.child] = (*paths[j.parent], j.name)
        _near(np.linalg.norm(j.axis), 1., f"{j.name} axis")
        lo, hi = j.limits
        if not (np.isfinite([lo, hi]).all() and lo <= 0 <= hi and lo < hi):
            raise ValueError(f"{j.name}: invalid limits {j.limits}")
        R = j.origin[:3, :3]
        _near(R.T @ R, np.eye(3), f"{j.name} basis")
        _near(np.linalg.det(R), 1., f"{j.name} handedness")
        _near(j.origin[3], [0., 0., 0., 1.], f"{j.name} origin")
    if set(paths) != set(sk.LINKS) or any(sk.pose("neutral").values()):
        raise ValueError("inconsistent link list or nonzero neutral")
    return paths


def _pose_diagnostic(angles, design):
    if design.name == "baseline":
        return design.sk.pose(angles, check_limits=True, check_coupled=False)
    return design.sk.pose(angles, check_limits=True)


def _sample(name, angles, design):
    sk = design.sk
    q = _pose_diagnostic(angles, design)
    D, frames = sk.delta(q), sk.frames(q)
    neutral = sk.frames()
    _near(frames["palm"], np.eye(4), f"{name} palm")
    for link in sk.LINKS:
        _near(D[link] @ neutral[link], frames[link], f"{name}/{link} delta")
    for j in sk.joints():
        base = frames[j.parent] @ j.origin
        x, y, z = j.axis
        K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        theta = radians(q[j.name])
        spin = np.eye(4)
        spin[:3, :3] += sin(theta) * K + (1. - cos(theta)) * (K @ K)
        label = f"{name}/{j.name}"
        _near(frames[j.child], base @ spin, f"{label} revolute")
        drive = sk.drive_frame(j.name, q)
        _near(drive, D[j.parent] @ sk.drive_frame(j.name), f"{label} stator")
        _near(drive[:3, 3], base[:3, 3], f"{label} drive origin")
        axis = base[:3, :3] @ j.axis
        _near(abs(axis @ drive[:3, 0]), 1., f"{label} drive axis")
    return Sample(name, q, D)


def samples(poses, motions, axes, steps, converge=(), converge_deg=None, *, design=BASELINE,
            custom=None):
    """Steps include both endpoints. Keep each named endpoint exactly once."""
    sk = design.sk
    if steps < 2:
        raise ValueError("steps must include at least two endpoints")
    named = dict(sk.POSES)
    if custom is not None:
        if not isinstance(custom, dict) or not custom:
            raise ValueError("--poses-json needs a nonempty object of named degree maps")
        for key, pose in custom.items():
            if key in named or key == "all" or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]*", key):
                raise ValueError(f"invalid or reserved pose name {key!r}")
            if not isinstance(pose, dict) or not pose:
                raise ValueError(f"{key}: expected a nonempty joint-to-degree map")
            named[key] = _pose_diagnostic(pose, design)

    def lookup(name):
        if name not in named:
            raise ValueError(f"{design.name}: unknown pose {name!r}, available {list(named)}")
        return _pose_diagnostic(named[name], design)

    values = {}
    if not (poses or motions or axes or converge):
        poses = list(custom) if custom else [p for p in ("neutral", "rest") if p in named]
    if "all" in poses:
        preferred = [p for p in ("neutral", "rest", "personal") if p in sk.POSES]
        poses = list(dict.fromkeys([*preferred, *named, *(p for p in poses if p != "all")]))
    for name in poses:
        values[name] = lookup(name)
    for segment in motions:
        if segment.count(":") != 1:
            raise ValueError(f"{segment!r}: expected START:END")
        start, end = segment.split(":")
        a, b = lookup(start), lookup(end)
        if a == b:
            raise ValueError(f"{segment}: motion has identical endpoints")
        values[start] = a
        for i in range(1, steps - 1):
            t = i / (steps - 1)
            values[f"{segment}@{i}/{steps-1}"] = {k: a[k] + t * (b[k] - a[k]) for k in a}
        values[end] = b
    unknown = set(axes) - {"all", *sk.JOINTS}
    if unknown:
        raise ValueError(f"unknown axes {sorted(unknown)}")
    for j in sk.joints():
        if "all" in axes or j.name in axes:
            values["neutral"] = sk.pose("neutral")
            for i, angle in enumerate(np.linspace(*j.limits, steps)):
                if angle != 0.:
                    values[f"axis:{j.name}@{i}/{steps-1}"] = {j.name: float(angle)}
    limits = {j.name: j.limits for j in sk.joints()}
    for left, right in zip(sk.FINGERS, sk.FINGERS[1:]):
        if "all" in converge or left in converge:
            a, b = f"{left}_spread", f"{right}_spread"
            angle = min(limits[a][1], -limits[b][0]) if converge_deg is None else converge_deg
            if not np.isfinite(angle) or angle <= 0:
                raise ValueError("--converge-deg must be a finite positive angle")
            values["neutral"] = sk.pose("neutral")
            for i, q in enumerate(np.linspace(0, angle, steps)[1:], 1):
                values[f"converge:{left}:{right}@{i}/{steps-1}"] = {a: float(q), b: -float(q)}
    if not values:
        raise ValueError("no poses selected")
    return [_sample(name, angles, design) for name, angles in values.items()]


def spread_warnings(poses, design=BASELINE):
    """Packaging study's proxy trigger, independent of actual contact tests."""
    sk = design.sk
    warnings = []
    for sample in poses:
        if design.strip_gap_mm is not None:
            # Slim s0.2 uses a bend-dependent projected strip instead of a
            # fixed convergence angle. Keep the requested angles unchanged.
            for (left, right), gap in sk.finger_gaps(sample.angles).items():
                if gap < design.strip_gap_mm:
                    warnings.append(dict(pose=sample.name, axes=[f"{left}_spread", f"{right}_spread"],
                                         strip_gap_mm=float(gap), minimum_mm=design.strip_gap_mm))
            continue
        if design.convergence_deg is None:
            raise ValueError(f"{design.name}: no supported spread screen")
        for left, right in zip(sk.FINGERS, sk.FINGERS[1:]):
            a, b = f"{left}_spread", f"{right}_spread"
            convergence = sample.angles[a] - sample.angles[b]
            if convergence > design.convergence_deg:
                warnings.append(dict(pose=sample.name, axes=[a, b],
                                     convergence_deg=round(convergence, 10)))
    return warnings


def coupled_warnings(poses, design):
    """Expose baseline and Slim coupled rules without projecting or clipping the sample."""
    sk = design.sk
    limits = sk.CONFIG["finger_limits"]
    warnings = []
    for f, (start, slope) in limits.get("pip_derate", {}).items():
        mcp, pip = f"{f}_mcp", f"{f}_pip"
        for sample in poses:
            cap = limits["pip"][1] - slope * max(0., sample.angles[mcp] - start)
            if sample.angles[pip] > cap:
                warnings.append(dict(pose=sample.name, axes=[mcp, pip], pip_deg=sample.angles[pip],
                                     pip_limit_deg=cap))
    if design.name == "slim":
        for sample in poses:
            opp, cmc = sample.angles["thumb_opposition"], sample.angles["thumb_cmc"]
            if 20. - 1e-6 <= opp <= 70. + 1e-6 and cmc < 5. - 1e-6:
                warnings.append(dict(pose=sample.name, axes=["thumb_opposition", "thumb_cmc"],
                                     thumb_opposition_deg=opp, thumb_cmc_deg=cmc,
                                     opposition_window_deg=[20., 70.], min_cmc_deg=5.))
    if design.name == "baseline":
        max_sum = sk.LITTLE_MCP_PIP_MAX_DEG
        opp_guard = sk.THUMB_OPPOSITION_CMC_GUARD_DEG
        cmc_min = sk.THUMB_CMC_MIN_ABOVE_OPPOSITION_DEG
        for sample in poses:
            total = sample.angles["little_mcp"] + sample.angles["little_pip"]
            if total > max_sum + 1e-9:
                warnings.append(dict(pose=sample.name, axes=["little_mcp", "little_pip"],
                                     sum_deg=round(total, 10), max_sum_deg=max_sum))
            opp, cmc = sample.angles["thumb_opposition"], sample.angles["thumb_cmc"]
            if opp > opp_guard + 1e-9 and cmc < cmc_min - 1e-9:
                warnings.append(dict(pose=sample.name, axes=["thumb_opposition", "thumb_cmc"],
                                     thumb_opposition_deg=opp, thumb_cmc_deg=cmc,
                                     opposition_threshold_deg=opp_guard, min_cmc_deg=cmc_min))
    return warnings


def hardware_checks(items, selection, design=BASELINE):
    """Check nominal drive/adapter stations on the actual neutral solids.

    Do not trust part names alone or cut any relief. These are fit-contract
    checks on the CAD nominal, not manufacturing or motor tolerance claims.
    """
    sk, slim = design.sk, design.name == "slim"
    station_tol = design.assembly.STATION_TOLERANCE if slim else 1e-4
    selected = set().union(*selection.values())
    parts = {item.part.name: item.part for item in items if item.part.group not in SKINS}
    issues = []

    def check(name, field, actual, expected):
        if actual != expected:
            issues.append(dict(part=name, field=field, actual=actual, expected=expected))

    def require(name, link, group, joint):
        p = parts.get(name)
        if p is None:
            check(name, "present", False, True)
            return None
        check(name, "link", p.link, link)
        check(name, "group", p.group, group)
        if "joint" in p.meta or not slim:
            check(name, "joint", p.meta.get("joint"), joint)
        return p

    for mount in ("board", "lid"):
        washers = {f"palm_{mount}_insulator_{i}" if slim else f"palm_{mount}_{i}_insulator"
                   for i in range(1, 5)}
        if washers.intersection(parts):
            for missing in sorted(washers.difference(parts)):
                check(missing, "present", False, True)

    interface = sk.CONFIG["interface"]
    x0, x1 = interface["root_x" if slim else "adapter_x"]
    radius = interface["boss_diameter"] / 2
    barrel = interface["motor_diameter"] / 2
    rear = -interface["motor_length"] / 2

    def fasteners(joint, inv, kind, link, group):
        pattern = "stator" if kind == "ear" else "output"
        r = interface[f"{pattern}_pcd"] / 2
        stations = np.asarray([[r * cos(radians(a)), r * sin(radians(a))]
                               for a in interface[f"{pattern}_angles"]])
        occupied = {}
        for i in range(1, len(stations) + 1):
            name = f"{joint}_{kind}_screw_{i}"
            p = require(name, link, group, joint)
            if p is None:
                continue
            check(name, "process", p.process, "buy")
            box = bounds(place(p.shape, inv))
            centre = box[:, 1:].mean(axis=0)
            distances = np.linalg.norm(stations - centre, axis=1)
            station = int(np.argmin(distances))
            if distances[station] > station_tol:
                check(name, "hole_yz_mm", centre.tolist(), stations.tolist())
            elif station in occupied:
                check(name, "shared_hole_with", occupied[station], None)
            else:
                occupied[station] = name
            if slim:
                check(name, "station_number", station + 1, i)
            height = interface["head_height"] if slim else .5
            head = interface["head_diameter"] if slim else 2.4
            diameter = (box[1, 1:] - box[0, 1:]).tolist()
            if not np.allclose(diameter, head, atol=station_tol, rtol=0):
                check(name, "screw_diameter_mm", diameter, [head] * 2)
            if kind == "rotor":
                seat = x1 - interface["counterbore"][1] if slim else interface["arm_x"][1]
                length = interface["rotor_screw_length"] if slim else 5.
                expected = [seat - length, seat + height]
            else:
                seat = interface["seat_x"][0] if slim else interface["stator_ear_x"][0] - 2.5
                expected = [seat - height, seat + 4.]
            actual = box[:, 0].tolist()
            if not np.allclose(actual, expected, rtol=0., atol=station_tol):
                check(name, "screw_axial_mm", actual, expected)
            if kind == "rotor" and (
                    box[0, 0] < x0 - 2.2 - 1e-4 or box[1, 0] > interface["head_limit_x"] + 1e-4):
                check(name, "axial_limits_mm", box[:, 0].tolist(), [x0 - 2.2, interface["head_limit_x"]])
            if kind == "rotor" and box[0, 0] < x0 - 2.2 - 1e-4:
                # A through-bored Slim flange cannot stop an overlong screw.
                # Its actual tip station establishes insertion independently
                # of the rotor/screw common and the screw's reported SKU.
                check(name, "insertion_mm", float(x0 - box[0, 0]), 2.2)

    for j in sk.joints():
        joint = j.name
        inv = np.linalg.inv(sk.drive_frame(joint))
        stations = {}
        if "drives" in selected:
            for role in ("stator", "rotor", "contacts"):
                name = f"drive_{joint}_{role}"
                p = require(name, j.child if role == "rotor" else j.parent, "drive", joint)
                if p:
                    check(name, "role", p.meta.get("role"), role)
                    if role == "stator":
                        check(name, "process", p.process, "buy")
                        stations[name] = [rear, -barrel, -barrel, x0 - .1, barrel, barrel]
                    if role == "rotor":
                        stations[name] = [x0 - 2.4, -6.7, -6.7, x0, 6.7, 6.7]
        carrier = "thumb" if j.digit == "thumb" else "fingers"
        if slim:
            if f"{joint}_rotor_adapter" in parts:
                check(f"{joint}_rotor_adapter", "present", True, False)
            if carrier in selected:
                fasteners(joint, inv, "rotor", joint, carrier.removesuffix("s"))
        elif "transmission" in selected:
            name = f"{joint}_rotor_adapter"
            if require(name, joint, "transmission", joint):
                stations[name] = [x0, -radius, -radius, x1, radius, radius]
            fasteners(joint, inv, "rotor", joint, "transmission")
        owner = "palm" if j.parent == "palm" else carrier
        if owner in selected:
            fasteners(joint, inv, "ear", j.parent, owner.removesuffix("s"))
        for name, nominal in stations.items():
            actual = bounds(place(parts[name].shape, inv)).ravel()
            if not np.allclose(actual, nominal, rtol=0., atol=station_tol):
                check(name, "drive_frame_bounds_mm", actual.tolist(), nominal)
    return issues
