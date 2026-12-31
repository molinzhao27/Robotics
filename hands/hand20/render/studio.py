"""HAND20 product photographs from released CAD. Run inside Blender, headless.

blender -b --factory-startup --python-exit-code 1 -P studio.py -- \
    --export EXPORT_DIR --out RENDER_DIR [--views portrait palm ...]

See README.md for the shot list and render settings.
"""

import argparse
import hashlib
import json
import re
import sys
import time
from pathlib import Path

import bpy
import numpy as np
import zstandard  # ships with Blender

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True

import cad  # noqa: E402
import finishes as finishes_of  # noqa: E402
import materials  # noqa: E402
import release  # noqa: E402
import stage  # noqa: E402
import views  # noqa: E402

PITCH = 0.185  # between hands in the lineup
# A path of the machine that rendered. None may reach a delivered file.
LOCAL = re.compile(rb"(?<![\w.~-])/(?:home|Users|root|tmp|private|var|mnt|media|run|snap|Volumes)/?[\w.-]*"
                   rb"(?=[/\0\"\s])|[A-Za-z]:\\{1,2}Users|file:///[A-Za-z0-9._~]|"
                   rb"~/(?:\.[c]ache|Desktop|Documents|Downloads)/|\.[c]ache/[h]and20")


def arguments():
    p = argparse.ArgumentParser(prog="studio.py", description=__doc__.split("\n")[0])
    p.add_argument("--export", type=Path, nargs="+", default=[],
                   help="HAND20 export directories, two or more in display order for lineup")
    p.add_argument("--hardware", type=Path, metavar="DIR",
                   help="complete export of the same pose, worn under covers built with --module")
    p.add_argument("--contour", type=Path, metavar="GLB",
                   help="assembled Contour hand, alone or beside one export with --views pair")
    p.add_argument("--bom", type=Path, metavar="JSON", help="Contour parts list, checked against every finish")
    p.add_argument("--glove", type=Path, metavar="GLB",
                   help="Contour glove in the same pose, alone or combined with its hand. "
                   "With --views pair it stands beside the same hand bare")
    p.add_argument("--pose", default="neutral", help="pose the Contour GLB was assembled in")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--views", nargs="+", choices=sorted(views.VIEWS),
                   help="default is the shot list for the variant")
    p.add_argument("--set", choices=("auto", "night", "studio", "graphite", "slate"), default="auto",
                   help="auto: night, graphite for exploded plates, pale studio for cutaway")
    p.add_argument("--device", choices=("cpu", "optix", "cuda", "metal"), default="cpu")
    p.add_argument("--threads", type=int, default=3)
    p.add_argument("--samples", type=int, default=512)
    p.add_argument("--noise", type=float, default=0.006, help="adaptive sampling threshold")
    p.add_argument("--scale", type=int, default=100, help="percent of full resolution")
    p.add_argument("--denoiser", choices=("oidn", "optix", "none"), default="oidn")
    p.add_argument("--exposure", type=float, default=0.0, help="stops, applied to every view")
    p.add_argument("--digit", choices=("thumb", *views.FINGERS),
                   help="finger for the close-ups that show one. The thumb is for nail only")
    p.add_argument("--camera", type=float, nargs=3, metavar=("AZ", "EL", "ROLL"),
                   help="try the view from another angle. The angle goes into the file name")
    p.add_argument("--depth", choices=("8", "16"), default="8", help="PNG bits per channel")
    p.add_argument("--region", type=float, nargs=4, metavar=("X0", "Y0", "X1", "Y1"),
                   help="render only this part of the frame, fractions from bottom left")
    p.add_argument("--native", type=Path, metavar="DIR",
                   help="also save the headline views as self-contained .blend scenes here")
    p.add_argument("--no-render", action="store_true", help="build the scene and report only")
    p.add_argument("--allow-diagnostic", action="store_true",
                   help="accept incomplete CAD. Files are prefixed diagnostic_")
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    args = p.parse_args(argv)
    if args.digit == "thumb" and args.views != ["nail"]:
        p.error("--digit thumb is for --views nail")
    paired = args.views == ["pair"] and len(args.export) == 1
    if bool(args.export) == bool(args.contour) and not (args.contour and paired):
        p.error("give --export or --contour, or one of each with --views pair")
    if (args.glove or args.bom) and not args.contour:
        p.error("--glove and --bom belong to --contour")
    return args


def subjects(args):
    hardware = release.load(args.hardware) if args.hardware else None
    out = []
    for path in args.export:
        export = release.load(path)
        bare = export.variant not in release.COVERS
        out.append(export if bare or not hardware else release.dress(export, hardware))
    if args.contour:
        out.append(release.contour(args.contour, args.pose, args.glove, args.bom))
        if args.glove and args.views == ["pair"] and not args.export:  # the glove beside the hand it covers
            out.append(release.contour(args.contour, args.pose, None, args.bom))
    return out


def configure(args):
    scene = bpy.context.scene
    scene.unit_settings.system, scene.unit_settings.scale_length = "METRIC", 1.0
    scene.unit_settings.length_unit = "MILLIMETERS"
    render, cycles = scene.render, scene.cycles
    render.engine = "CYCLES"
    render.threads_mode, render.threads = "FIXED", args.threads
    if args.device == "cpu":
        cycles.device = "CPU"
    else:
        kind = args.device.upper()
        prefs = bpy.context.preferences.addons["cycles"].preferences
        try:
            prefs.compute_device_type = kind
        except TypeError:
            raise SystemExit(f"this Blender has no {kind} support") from None
        prefs.get_devices()
        for d in prefs.devices:
            d.use = d.type == kind
        if not any(d.use for d in prefs.devices):
            raise SystemExit(f"no {kind} device. Refusing to fall back to another one")
        cycles.device = "GPU"
    cycles.samples, cycles.seed = args.samples, 20
    cycles.use_adaptive_sampling, cycles.adaptive_threshold = True, args.noise
    cycles.adaptive_min_samples = min(32, args.samples)
    cycles.use_denoising = args.denoiser != "none"
    if cycles.use_denoising:
        cycles.denoiser = {"oidn": "OPENIMAGEDENOISE", "optix": "OPTIX"}[args.denoiser]
        cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        cycles.denoising_use_gpu = args.device != "cpu"
    cycles.max_bounces, cycles.diffuse_bounces, cycles.glossy_bounces = 10, 4, 5
    cycles.sample_clamp_indirect = 6.0
    cycles.caustics_reflective = cycles.caustics_refractive = False
    view = scene.view_settings
    view.view_transform, view.gamma = "Khronos PBR Neutral", 1.0
    settings = render.image_settings
    settings.file_format, settings.color_mode, settings.color_depth = "PNG", "RGB", args.depth
    settings.compression = 30
    for p in render.bl_rna.properties:  # no path, host or date inside the PNG
        if p.identifier.startswith("use_stamp"):
            setattr(render, p.identifier, False)
    render.resolution_percentage = args.scale
    if args.region:
        render.use_border = render.use_crop_to_border = True
        render.border_min_x, render.border_min_y, render.border_max_x, render.border_max_y = args.region
    scene.world = bpy.data.worlds.new("Studio")
    return scene


def ambient(level):
    fill = next(n for n in bpy.context.scene.world.node_tree.nodes if n.type == "BACKGROUND")
    fill.inputs[0].default_value, fill.inputs[1].default_value = (0.95, 0.97, 1.0, 1.0), level


def collection(name):
    out = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(out)
    return out


def build(exports, name, view, mood, args, library):
    """Fresh objects for one view: hand(s), stand(s) and paper."""
    for old in list(bpy.data.collections):
        for ob in list(old.objects):
            bpy.data.objects.remove(ob)
        bpy.data.collections.remove(old)
    # Finishes stay, the next view may need them again.
    bpy.data.batch_remove([b for block in (bpy.data.meshes, bpy.data.lights)
                           for b in block if not b.users])
    subject, backdrop, metal = collection("HAND20"), collection("Studio props"), collection("Hardware")
    lineup, look = name in views.ROWS, stage.SETS[mood]
    digit = args.digit or view.get("digit", "index")
    stands = look["stand"] and name != "module"
    objects, fit, finishes, polished, accents = [], [], {}, {}, []
    for i, export in enumerate(exports if lineup else exports[:1]):
        # The row runs across the picture, so each hand is seen from one angle.
        along = (i - (len(exports) - 1) / 2) * view.get("pitch", PITCH) if lineup else 0.0
        a = np.radians(view["az"])
        spot = np.array([along * np.cos(a), along * np.sin(a), 0.0])
        place = np.eye(4)
        place[:3, 3] = spot + [0, 0, stage.CREASE]
        place = place @ cad.UPRIGHT
        offsets = {"module": lambda: views.module_offsets(export, digit),
                   "service": lambda: views.service_offsets(export)}.get(name, dict)()
        plane, normal = views.cut_plane(export)
        plane, normal = place[:3, :3] @ plane + place[:3, 3], place[:3, :3] @ normal
        used = finishes.setdefault(export.look, {})
        skin = "glove" if export.look == "contour_glove" else export.variant
        low = {part: collection(f"Hand {i + 1} {part}") for part in ("housing", "thumb")}
        for one in view.get("accents", ()):
            link, p = one["at"]
            accents.append((one, place[:3, :3] @ export.point(link, p) + place[:3, 3], low[one["only"]]))
        for row in export.manifest["parts"]:
            if not views.shown(row, view, digit):
                continue
            shift = offsets.get(row["name"], np.zeros(3))
            if shift is None:
                continue
            key, material = library.pick(row, export)
            used.setdefault(key, []).append(row["name"])
            moved = np.eye(4)
            moved[:3, 3] = shift
            ob = cad.make_object(export, row, material, subject, place @ moved)
            if name == "cutaway" and row["group"] == skin:
                ob = cad.section(ob, plane, normal, library.finish("section"))
            if ob:
                objects.append(ob)
                if helped := views.helped(row, key):
                    low[helped].objects.link(ob)
                if key not in finishes_of.WHITES:
                    metal.objects.link(ob)
                if key in finishes_of.NAILS:
                    whose = next((d for d in release.CHAINS if d in row["name"].split("_")), "index")
                    polished.setdefault("Thumb nail" if whose == "thumb" else f"Nails {i + 1}", []).append(
                        (ob, *(place[:3, :3] @ p for p in views.nails(export, [row])[whose]), place[:3, 3]))
        if view["fit"] == "hand":
            envelope = export.envelope(look["wrist"])
        elif view["fit"] in ("parts", "solid"):
            envelope = []
        else:
            spots = [(j, (0, 0, 0), 13) if isinstance(j, str) else j for j in view["fit"]]
            if view.get("square"):
                tip = release.CHAINS[digit][-1]
                turned = place[:3, :3] @ export.frame(tip)[:3, :3]
                az, el, roll = stage.square(turned[:, 2], turned[:, 1])
                spots = [(tip, p, r) for _, p, r in spots]
                view = {**view, "az": az, "el": el, "roll": roll, "turn": az - 50,
                        "focus_at": (tip, view["focus_at"][1])}
                if digit == "thumb":  # it stands low and off to the side, away from where the lamps aim
                    view["light"] = {k: x * dict(key=1.7, front=2.2).get(k, 1) for k, x in view["light"].items()}
            envelope = [(export.point(j.format(digit), p), r * 1e-3) for j, p, r in spots]
        if view.get("focus_at"):
            link, p = view["focus_at"]
            sharp = place[:3, :3] @ export.point(link.format(digit), p) + place[:3, 3]
        fit += [(place[:3, :3] @ np.array(p) + place[:3, 3], r) for p, r in envelope]
        if stands:
            stage.stand(backdrop, library.made["prop stand"], spot)
            if view["fit"] in ("hand", "parts"):
                fit += [(spot + [0.050 * s, 0, 0], 0.0) for s in (-1, 1)]
    bpy.context.view_layer.update()
    if view["fit"] == "parts":
        fit += [(ob.matrix_world @ c, 0.0) for ob in objects
                for c in (stage.Vector(corner) for corner in ob.bound_box)]
    outline = stage.solid(objects) if view["fit"] == "solid" else []
    fit += outline
    if name == "module":  # floats clear of the floor
        low = min(p[2] for p, _ in fit)
        lift = 0.05 - low
        for ob in objects:
            ob.location.z += lift
        fit = [((p[0], p[1], p[2] + lift), r) for p, r in fit]
        bpy.context.view_layer.update()
    width = 0.87 * len(exports) if lineup else 1.0
    paper = stage.sweep(library.made[f"prop paper {mood}"], backdrop, room=width, **look.get("sweep", {}))
    paper.rotation_euler[2] = np.radians(view["az"])
    if not stands:
        # A floor the hand stands on. A longer wrist or cuff lowers it, nothing is cut off by the paper.
        paper.location.z = min(look["floor"], stage.lowest(objects) - 1e-4) if "floor" in look else -0.4
    ambient(look["world"])
    view = stage.fit(fit, {"margins": look["margins"] if view["fit"] == "hand" else (0.07,) * 3, **view})
    if view.get("focus_at"):
        toward = stage.orbit(view["target"], view["az"], view["el"], 1.0) - view["target"]
        view["focus"] = float((stage.Vector(sharp) - view["target"]) @ toward)
    stage.camera(view)
    bare = all(e.look in ("mechanism", "working") for e in (exports if lineup else exports[:1]))
    if bare and name != "lineup" and mood in views.BARE_LIGHT:
        view["light"] = {**views.BARE_LIGHT[mood], **view.get("light", {})}
    stage.rig(view, look, subject, backdrop, width, metal if mood in ("night", "graphite", "slate") else None)
    for one, at, own in accents:
        if own.objects:
            # No azimuth of its own: where the flat back or palm (0 or 180) mirrors the camera.
            square = 360 * (abs(view["az"]) > 90) - 2 * view["az"] + 12
            turn = view["az"] + (square if one["az"] is None else one["az"])
            stage.softbox(one["name"], at, turn, one["el"], one["distance"], one["size"],
                          one["watts"] * view.get("light", {}).get("accent", 1), one["tint"], own, one["feather"])
    view["room"] = stage.room(outline, view) if outline else None
    eye = stage.orbit(view["target"], view["az"], view["el"], view["distance"])
    for label, found in polished.items():
        group = collection(label)
        for ob, *_ in found:
            group.objects.link(ob)
        centre = np.mean([c + at for _, c, _, at in found], 0)
        stage.nail_card(label, centre, np.mean([n for _, _, n, _ in found], 0), eye, group,
                        views.NAIL_CARD * view.get("light", {}).get("nail", 1))
        # The satin PETG nail sits on a shell of nearly its own white, so its far rim gets a line too.
        satin = [m for name, m in library.made.items() if name.split()[0] == "petg_nail"]
        if any(ob.data.materials[0] in satin for ob, *_ in found):
            stage.nail_card(f"{label} rim", centre, np.mean([n for _, _, n, _ in found], 0), eye, group,
                            views.NAIL_RIM * view.get("light", {}).get("nail", 1), 0.0, 34.0, (0.10, 0.50))
    return objects, view, finishes


def tones(path):
    """Exposure check on the written file, sRGB code values out of 255."""
    image = bpy.data.images.load(str(path.resolve()), check_existing=False)
    image.colorspace_settings.name = "Non-Color"
    px = np.empty(len(image.pixels), "f4")
    image.pixels.foreach_get(px)
    bpy.data.images.remove(image)
    rgb = px.reshape(-1, 4)[:, :3] * 255
    luma = rgb @ (0.2126, 0.7152, 0.0722)
    return dict(p01=round(float(np.percentile(luma, 1)), 1),
                median=round(float(np.median(luma)), 1),
                p99=round(float(np.percentile(luma, 99)), 1),
                p999=round(float(np.percentile(luma, 99.9)), 1),
                clipped_percent=round(float((rgb.min(1) >= 254).mean() * 100), 4))


def stuff(export, used):
    """{finish: what the manifest or BOM calls the material}, so a picture can be checked against it."""
    says = {r["name"]: r["material"] for r in export.manifest["parts"]}
    return {k: sorted({says[n] for n in names if says.get(n)}) for k, names in sorted(used.items())}


def tints(export, used):
    """{finish: CAD colours it was drawn in}, for the finishes that take the colour of their part."""
    rows = {r["name"]: r for r in export.manifest["parts"]}
    drawn = {k: sorted({c for n in names if (c := finishes_of.own_colour(rows[n], k))}) for k, names in used.items()}
    return {k: codes for k, codes in sorted(drawn.items()) if codes}


def illustration(exports, finishes):
    """What the shading shows that the CAD does not contain."""
    note = dict(shading_only=True, geometry="unchanged GLB, see glb_sha256",
                surface="tool marks, knit, grain and softened edges")
    white = [f"{r['name']}: {r['material']}, CAD {r['color']}" for e in exports for r in e.manifest["parts"]
             if finishes_of.recoloured(r, finishes_of.classify(r))]
    if white:
        note["shown_in_graphite"] = white
    drawn = [n for f in finishes.values() for key in ("screw_t4", "screw_t4_plain") for n in f.get(key, [])]
    if drawn:
        rows = [r for e in exports for r in e.manifest["parts"] if r["name"] in set(drawn)]
        across, valley, depth = materials.SOCKET
        note["t4_socket"] = dict(
            drive="hexalobular size 4", skus=sorted({r["meta"]["sku"] for r in rows}), screws=len(drawn),
            across_mm=across, valley_mm=valley, depth_mm=depth,
            basis="manufacturer and SKU in the manifest, size as modelled on the baseline ear screws",
            clocking="lobe drawn along the finger, real screws stop at any angle")
    return note


def portable(path):
    """Refuse and remove a file just written if it names a folder of this machine."""
    data = path.read_bytes()
    if data[:4] == b"\x28\xb5\x2f\xfd":
        with zstandard.ZstdDecompressor().stream_reader(data, read_across_frames=True) as stream:
            data = stream.read()
    places = [str(p).encode() for p in (Path.home(), HERE, path.resolve().parent)]
    found = LOCAL.search(data)
    leak = found.group() if found else next((p for p in places if len(p) > 6 and p in data), None)
    if leak:
        path.unlink()
        raise SystemExit(f"{path.name} contained a local path: {leak.decode(errors='replace')}")


def save_native(scene, path):
    """The scene and all it uses. Blender's window layout, which stores folders, stays out."""
    path.parent.mkdir(parents=True, exist_ok=True)
    scene.name, scene.render.filepath = path.stem, f"//{path.stem}.png"
    bpy.data.libraries.write(str(path.resolve()), {scene}, path_remap="NONE", compress=True)
    portable(path)


def main():
    args = arguments()
    exports = subjects(args)
    first = exports[0]
    wanted = args.views or (["lineup"] if len(exports) > 1 else views.default(first.look, first.pose))
    if len(exports) > 1 and (len(wanted) > 1 or wanted[0] not in views.ROWS):
        raise SystemExit("several exports are only for --views lineup or pair")
    if "pair" in wanted and len(exports) != 2:
        raise SystemExit("pair needs two hands")
    if "lineup" in wanted and len({e.pose for e in exports}) + (len(exports) < 2) != 1:
        raise SystemExit("lineup needs two or more exports in the same pose")
    # Contour is another design. Beside Slim it keeps its own skeleton, and the report lists both.
    if not all(first.matches(e) for e in exports if e.variant != "contour" or first.variant == "contour"):
        raise SystemExit("exports differ in skeleton or joint angles")
    for name in wanted:
        if first.look not in views.VIEWS[name].get("only", views.SKINS + views.BONES):
            raise SystemExit(f"{name} is not a view of {first.look}")
    for e in exports:
        wrong = [f"{r['name']}: {r['material']}" for r in e.manifest["parts"]
                 if r["material"] and not finishes_of.agrees(finishes_of.classify(r), r["material"])]
        if wrong:
            raise SystemExit("finish and BOM disagree: " + "; ".join(wrong[:5]))
    draft = any(e.incomplete for e in exports)
    if draft and not args.allow_diagnostic:
        raise SystemExit("incomplete or diagnostic CAD. Fix the export, or use --allow-diagnostic for tests")

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = configure(args)
    library = materials.Library()
    for mood, look in stage.SETS.items():
        library.made[f"prop paper {mood}"] = materials.satin(f"prop paper {mood}", look["paper"], 0.92, edge=0.01)
    library.made["prop stand"] = materials.satin("prop stand", "#5F676A", 0.55, 0.0, 0.006, edge=0.4)
    args.out.mkdir(parents=True, exist_ok=True)
    source = hashlib.sha256()
    for path in sorted(HERE.glob("*.py")):
        source.update(path.read_bytes())

    for name in wanted:
        start = time.monotonic()
        spec = views.of(name, first.look, first.pose)
        mood = args.set if args.set != "auto" else spec.get(
            "mood", "studio" if name in views.STUDIO_VIEWS else "night")
        spec = views.on(mood, name, spec, first.pose)
        if args.camera:
            spec.update(zip(("az", "el", "roll"), args.camera))
            spec.pop("turn", None)
        objects, view, finishes = build(exports, name, spec, mood, args, library)
        title = {"lineup": ["lineup"], "pair": ["pair", *(e.title for e in exports)]}.get(name, [first.title])
        stem = "_".join(["diagnostic"] * draft + [first.profile] * (first.profile not in ("baseline", "contour"))
                        + title + [first.pose] * (first.pose != "custom") + [name] * (name not in views.ROWS)
                        + [args.digit] * bool(args.digit))
        if args.set != "auto":
            stem += f"_{mood}"
        if args.camera:
            stem += "_az{:g}_el{:g}_roll{:g}".format(*args.camera)
        scene.view_settings.exposure = args.exposure + view.get("exposure", 0.0)
        report = dict(
            schema="hand20.render.v1", view=name, set=mood, pose=first.pose, diagnostic=draft,
            joint_degrees=first.manifest["joint_degrees"],
            exports=[dict(variant=e.look, profile=e.profile, pose=e.pose, revision=e.manifest.get("revision"),
                          materials=stuff(e, finishes[e.look]), glb_sha256=e.glb_sha256, parts=len(e.meshes),
                          sources=e.sources, colours=tints(e, finishes[e.look]),
                          skeleton_sha256=e.manifest["skeleton_sha256"],
                          errors=e.manifest["errors"]) for e in exports],
            render_source_sha256=source.hexdigest(), blender=bpy.app.version_string,
            build=bpy.app.build_hash.decode(), device=args.device, samples=args.samples,
            noise=args.noise, denoiser=args.denoiser, scale=args.scale,
            view_transform=scene.view_settings.view_transform,
            exposure=scene.view_settings.exposure,
            camera=dict(azimuth=view["az"], elevation=view["el"], lens_mm=view["lens"],
                        fstop=view["fstop"], distance_m=round(view["distance"], 6),
                        target_m=[round(v, 6) for v in view["target"]]),
            finishes={v: {k: len(n) for k, n in sorted(f.items())} for v, f in finishes.items()},
            unmapped=library.unmapped,
            frame_room=dict(zip(("left", "right", "top", "bottom"), view["room"])) if view.get("room") else None,
            illustration=illustration(exports, finishes),
            props=[o.name for o in bpy.data.objects if o.get("studio_prop")],
            shown_parts=len(objects),
            digits_left_out=sorted({d for d in release.CHAINS for r in first.manifest["parts"]
                                    if r["link"].startswith(d) and not views.shown(
                                        r, view, args.digit or view.get("digit", "index"))}),
            cropped=stage.outside(objects, view)
            if view["fit"] in ("parts", "solid") or stage.SETS[mood]["stand"] and view["fit"] == "hand" else None,
        )
        if args.native and name in views.NATIVE_VIEWS:
            save_native(scene, args.native / f"{stem}.blend")
        if not args.no_render:
            image = args.out / f"{stem}.png"
            scene.render.filepath = str(image.resolve())
            bpy.ops.render.render(write_still=True)
            portable(image)
            report["image_sha256"] = hashlib.sha256(image.read_bytes()).hexdigest()
            report["tones"] = tones(image)
        report["seconds"] = round(time.monotonic() - start, 1)
        sidecar = args.out / f"{stem}.json"
        sidecar.write_text(json.dumps(report, indent=2) + "\n")
        portable(sidecar)
        print(f"HAND20 {stem} {report['seconds']} s", report.get("tones", ""),
              f"cropped {len(report['cropped'] or [])}, unmapped {len(library.unmapped)}", flush=True)


main()
