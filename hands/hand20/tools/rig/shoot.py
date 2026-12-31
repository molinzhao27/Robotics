"""Render the rig's motion as PNG frames, or join finished frames into an MP4.

Supports `--hide-wires` to render the clean 355-part exposed mechanism view from
a 412-part wired .blend without modifying the file.
"""
import argparse
import sys
import time
from pathlib import Path

import bpy

p = argparse.ArgumentParser(prog="shoot.py")
p.add_argument("mode", choices=("frames", "join"))
p.add_argument("dir", type=Path)
p.add_argument("video", type=Path, nargs="?")
p.add_argument("--range", type=int, nargs="+", default=None, metavar="FRAME", help="first last [step]")
p.add_argument("--frames", type=int, nargs="+", default=None, help="explicit list of frame numbers")
p.add_argument("--prefix", default="", help="optional filename prefix")
p.add_argument("--hide-wires", action="store_true", help="hide Electronics fixed and Harness looms collections")
p.add_argument("--scale", type=int, default=100)
p.add_argument("--samples", type=int, default=128)
p.add_argument("--fps", type=int, default=30)
p.add_argument("--device", choices=("OPTIX", "CUDA", "METAL", "CPU"), default="OPTIX")
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
a.dir = a.dir.resolve()


def png(f):
    return a.dir / f"{a.prefix}{f:04d}.png"


if a.mode == "frames":
    scene, cycles = bpy.context.scene, bpy.context.scene.cycles
    if a.hide_wires:
        for cname in ("Electronics fixed", "Harness looms"):
            col = bpy.data.collections.get(cname)
            if col:
                col.hide_render = True
                col.hide_viewport = True
    if a.device == "CPU":
        cycles.device = "CPU"
    else:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = a.device
        prefs.get_devices()
        for d in prefs.devices:
            d.use = d.type == a.device
        if not any(d.use for d in prefs.devices):
            raise SystemExit(f"no {a.device} device, not falling back")
        cycles.device, cycles.denoising_use_gpu = "GPU", True
    render, settings = scene.render, scene.render.image_settings
    render.threads_mode, render.threads, render.use_persistent_data = "FIXED", 2, True
    render.resolution_percentage, cycles.samples = a.scale, a.samples
    settings.file_format, settings.color_mode, settings.color_depth = "PNG", "RGB", "8"
    a.dir.mkdir(parents=True, exist_ok=True)
    if a.frames:
        frame_list = a.frames
    else:
        first, last, *step = a.range or (scene.frame_start, scene.frame_end)
        frame_list = list(range(first, last + 1, *(step or (1,))))
    for f in frame_list:
        if png(f).is_file():
            continue
        t = time.time()
        scene.frame_set(f)
        part = a.dir / f".{a.prefix}{f:04d}.png"
        render.filepath = str(part)
        bpy.ops.render.render(write_still=True)
        part.rename(png(f))
        print(f"SHOT {a.prefix}{f:04d} {time.time() - t:.1f} s", flush=True)
else:
    frames = sorted(a.dir.glob("[0-9]*.png"))
    if [int(f.stem) for f in frames] != list(range(1, len(frames) + 1)) or not a.video:
        raise SystemExit("join needs frames 1..N without gaps and an output name")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    size = bpy.data.images.load(str(frames[0])).size
    editor = scene.sequence_editor_create()
    strips = editor.strips if hasattr(editor, "strips") else editor.sequences
    strip = strips.new_image("frames", str(frames[0]), channel=1, frame_start=1)
    for f in frames[1:]:
        strip.elements.append(f.name)
    render = scene.render
    render.resolution_x, render.resolution_y, render.resolution_percentage = *size, 100
    render.fps, scene.frame_start, scene.frame_end = a.fps, 1, len(frames)
    scene.view_settings.view_transform = "Standard"
    render.threads_mode, render.threads = "FIXED", 2
    settings = render.image_settings
    if hasattr(settings, "media_type"):
        settings.media_type = "VIDEO"
    settings.file_format = "FFMPEG"
    ff = render.ffmpeg
    ff.format, ff.codec, ff.audio_codec = "MPEG4", "H264", "NONE"
    ff.constant_rate_factor, ff.ffmpeg_preset, ff.gopsize = "HIGH", "GOOD", a.fps
    render.use_file_extension = False
    render.filepath = str(a.video.resolve())
    render.use_stamp = render.use_stamp_date = False
    bpy.ops.render.render(animation=True)
    print("JOINED", len(frames), "frames", tuple(size), a.video.name, a.video.stat().st_size)
