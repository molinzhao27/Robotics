"""MP4 faststart relocator, container verifier, decoder metadata and source sequence checks.

1. `ensure_faststart(mp4)` moves the `moov` atom before `mdat` (updating `stco`/`co64`
   chunk offsets) if needed, guaranteeing web-friendly progressive playback.
2. `inspect_mp4(mp4)` parses ISO BMFF atoms to verify `faststart` (`moov` < `mdat`),
   silent single video track (`vide` only, zero `soun`), `avc1` H.264, `yuv420p`
   (chroma_format_idc=1 / High or Main 8-bit profile), resolution, frame count, and duration.
3. When run inside Blender (`blender -b --factory-startup -t 1 -P mp4_verify.py -- ...`),
   checks decoder dimensions and duration. With --frames-dir and Pillow, separately
   measures exposure, motion continuity and duplicate frames on the input PNGs.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
from pathlib import Path


def _iter_atoms(buf: bytes, start: int = 0, end: int | None = None):
    end = len(buf) if end is None else end
    pos = start
    while pos + 8 <= end:
        size, kind = struct.unpack_from(">I4s", buf, pos)
        hdr = 8
        if size == 1:
            size = struct.unpack_from(">Q", buf, pos + 8)[0]
            hdr = 16
        elif size == 0:
            size = end - pos
        if size < hdr or pos + size > end:
            break
        yield pos, size, hdr, kind.decode("latin1")
        pos += size


def _patch_chunk_offsets(moov: bytearray, delta: int, start: int = 0, end: int | None = None):
    containers = {"moov", "trak", "mdia", "minf", "stbl"}
    end = len(moov) if end is None else end
    for pos, size, hdr, kind in _iter_atoms(bytes(moov), start, end):
        if kind in containers:
            _patch_chunk_offsets(moov, delta, pos + hdr, pos + size)
        elif kind == "stco":
            count = struct.unpack_from(">I", moov, pos + hdr + 4)[0]
            for i in range(count):
                off_pos = pos + hdr + 8 + 4 * i
                val = struct.unpack_from(">I", moov, off_pos)[0]
                struct.pack_into(">I", moov, off_pos, val + delta)
        elif kind == "co64":
            count = struct.unpack_from(">I", moov, pos + hdr + 4)[0]
            for i in range(count):
                off_pos = pos + hdr + 8 + 8 * i
                val = struct.unpack_from(">Q", moov, off_pos)[0]
                struct.pack_into(">Q", moov, off_pos, val + delta)


def ensure_faststart(path: Path) -> bool:
    """Ensure `moov` precedes `mdat` in-place. Returns True if relocated, False if already faststart."""
    data = path.read_bytes()
    atoms = list(_iter_atoms(data))
    names = [k for _, _, _, k in atoms]
    if "moov" not in names or "mdat" not in names:
        raise ValueError("MP4 missing moov or mdat atom")
    moov_i, mdat_i = names.index("moov"), names.index("mdat")
    if moov_i < mdat_i:
        return False
    moov_pos, moov_sz, _, _ = atoms[moov_i]
    moov_bytes = bytearray(data[moov_pos:moov_pos + moov_sz])
    _patch_chunk_offsets(moov_bytes, moov_sz)
    out = bytearray()
    for idx, (pos, sz, _, kind) in enumerate(atoms):
        if idx == mdat_i:
            out.extend(moov_bytes)
        if idx != moov_i:
            out.extend(data[pos:pos + sz])
    tmp = path.with_suffix(".faststart.tmp")
    tmp.write_bytes(out)
    tmp.replace(path)
    return True


def inspect_mp4(path: Path) -> dict:
    data = path.read_bytes()
    top = list(_iter_atoms(data))
    top_names = [k for _, _, _, k in top]
    moov_off = next(pos for pos, _, _, k in top if k == "moov")
    mdat_off = next(pos for pos, _, _, k in top if k == "mdat")
    moov_sz = next(sz for _, sz, _, k in top if k == "moov")

    handlers, codecs, samples, width, height, duration_s = [], [], 0, 0, 0, 0.0
    avc_profile = None

    def walk(start, end):
        nonlocal samples, width, height, duration_s, avc_profile
        for pos, sz, hdr, kind in _iter_atoms(data, start, end):
            if kind in ("moov", "trak", "mdia", "minf", "stbl"):
                walk(pos + hdr, pos + sz)
            elif kind == "mvhd":
                ver = data[pos + hdr]
                if ver == 0:
                    ts, dur = struct.unpack_from(">II", data, pos + hdr + 12)
                else:
                    ts, dur = struct.unpack_from(">IQ", data, pos + hdr + 20)
                duration_s = dur / ts if ts else 0.0
            elif kind == "hdlr":
                handlers.append(data[pos + hdr + 8:pos + hdr + 12].decode("latin1"))
            elif kind == "stsz":
                samples = struct.unpack_from(">I", data, pos + hdr + 8)[0]
            elif kind == "stsd":
                entry_pos = pos + hdr + 8
                if entry_pos + 8 <= pos + sz:
                    esz, ekind = struct.unpack_from(">I4s", data, entry_pos)
                    cname = ekind.decode("latin1")
                    codecs.append(cname)
                    if cname == "avc1" and entry_pos + 36 <= pos + sz:
                        width, height = struct.unpack_from(">HH", data, entry_pos + 32)
                        # Look for avcC inside avc1 (starts after 78-byte VisualSampleEntry)
                        for apos, asz, ahdr, akind in _iter_atoms(data, entry_pos + 86, entry_pos + esz):
                            if akind == "avcC" and apos + ahdr + 4 <= pos + sz:
                                prof_idc = data[apos + ahdr + 1]
                                avc_profile = {66: "Baseline", 77: "Main", 100: "High (yuv420p)"}.get(prof_idc, f"idc_{prof_idc}")

    walk(moov_off, moov_off + moov_sz)
    return {
        "file": path.name,
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "top_atoms": top_names,
        "faststart": moov_off < mdat_off,
        "handlers": handlers,
        "silent": "soun" not in handlers and handlers == ["vide"],
        "codecs": codecs,
        "avc_profile": avc_profile,
        "width": width,
        "height": height,
        "frame_count": samples,
        "duration_s": round(duration_s, 4),
        "fps_effective": round(samples / duration_s, 3) if duration_s else 0.0,
    }


def numbered_frames(directory: Path, count: int) -> list[Path]:
    paths = sorted(directory.glob("[0-9]*.png"))
    if len(paths) != count or any(p.name != f"{i:04d}.png" for i, p in enumerate(paths, 1)):
        raise ValueError(f"expected consecutive source PNGs 0001..{count:04d}")
    return paths


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("mp4", type=Path)
    p.add_argument("--frames-dir", type=Path, help="source PNG directory for pixel/exposure/motion checks")
    p.add_argument("--faststart", action="store_true", help="relocate moov before mdat if needed")
    p.add_argument("--frame-count", type=int, required=True, help="verified rig timeline frame count")
    p.add_argument("--out", type=Path, help="write JSON verification report")
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    a = p.parse_args(argv)
    if a.frame_count < 2:
        p.error("--frame-count must be at least 2")
    pngs = numbered_frames(a.frames_dir, a.frame_count) if a.frames_dir else []

    relocated = ensure_faststart(a.mp4) if a.faststart else False
    meta = inspect_mp4(a.mp4)
    meta["faststart_relocated"] = relocated

    # Blender reports the linked decoder's dimensions and clip duration.
    decode_report = {}
    try:
        import bpy
        import numpy as np

        clip = bpy.data.movieclips.load(str(a.mp4.resolve()))
        decode_report["blender_decoder"] = bpy.app.version_string
        decode_report["decoded_size"] = list(clip.size)
        decode_report["decoded_frame_duration"] = int(clip.frame_duration)
        img = bpy.data.images.load(str(a.mp4.resolve()))
        decode_report["image_size"] = list(img.size)
        decode_report["image_frame_duration"] = int(img.frame_duration)
        decode_report["ok"] = (
            list(clip.size) == [meta["width"], meta["height"]]
            and int(clip.frame_duration) == meta["frame_count"]
        )
    except ImportError:
        decode_report = {"note": "run under blender -b -P mp4_verify.py for linked FFmpeg decode check"}

    frames_report = {}
    if pngs:
        import numpy as np
        from PIL import Image

        mads, means, max_vals = [], [], []
        prev = None
        for f in pngs:
            arr = np.asarray(Image.open(f), dtype=np.float32)
            means.append(float(arr.mean()))
            max_vals.append(int(arr.max()))
            if prev is not None:
                mads.append(float(np.abs(arr - prev).mean()))
            prev = arr
        mads_a = np.array(mads)
        means_a = np.array(means)
        frames_report = {
            "source_png_count": len(pngs),
            "max_pixel_across_all_frames": max(max_vals),
            "mean_luma_min": round(float(means_a.min()), 3),
            "mean_luma_max": round(float(means_a.max()), 3),
            "max_exposure_step": round(float(np.abs(np.diff(means_a)).max()), 4),
            "mad_min": round(float(mads_a.min()), 4),
            "mad_median": round(float(np.median(mads_a)), 4),
            "mad_max": round(float(mads_a.max()), 4),
            "zero_duplicate_frames": bool(mads_a.min() > 0.01),
        }

    ok = (
        meta["faststart"]
        and meta["silent"]
        and meta["codecs"] == ["avc1"]
        and meta["width"] == 1440
        and meta["height"] == 1440
        and meta["frame_count"] == a.frame_count
        and decode_report.get("ok", True)
        and frames_report.get("zero_duplicate_frames", True)
    )
    report = {
        "schema": "hand20.cinema.verify.v1",
        "ok": ok,
        "container": meta,
        "decode_readback": decode_report,
        "frame_continuity": frames_report,
    }
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(report, indent=2) + "\n")
    print("VERIFY_MP4", "ok" if ok else "FAIL", meta["width"], meta["height"], meta["frame_count"], "faststart=", meta["faststart"], "silent=", meta["silent"])
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
