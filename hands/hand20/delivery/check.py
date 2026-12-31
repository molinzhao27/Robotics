"""Check a finished dist/ without changing it.

    python3 delivery/check.py                  (in hands/hand20)

Fails on broken or outbound links, network resources, private paths, G-code,
named 3MF plates, symlinks and stale checksums. Looks inside 3MF/ZIP members,
PNG text chunks, PDF streams and compressed .blend files.
"""
from __future__ import annotations

import argparse
import ast
import gzip
import hashlib
import io
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import zipfile
import zlib
from html.parser import HTMLParser
from itertools import chain
from pathlib import Path
from urllib.parse import unquote

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (INDEX, INVENTORY, SUMS, ignored, load_config, record,  # noqa: E402
                    sha256, walk)

# (label, literal that must be present, pattern). The literal is a fast first look:
# the exports run to hundreds of megabytes and the patterns alone are slow on them.
LEAKS = tuple((label, hint, re.compile(pattern)) for label, hint, pattern in (
    ("home folder", b"/Users/", rb"(?<![A-Za-z0-9_])/Users/(?!Shared\b)[A-Za-z0-9._-]+"),
    ("home folder", b"/home/", rb"(?<![A-Za-z0-9_])/home/[A-Za-z0-9._-]+/"),
    ("home folder", b"Users", rb"(?<![A-Za-z0-9_])[A-Za-z]:\\{1,2}Users\\{1,2}[A-Za-z0-9._-]+"),
    ("temporary folder", b"/private/", rb"/private/(?:var|tmp)/"),
    ("temporary folder", b"/var/", rb"/var/[f]olders/"),
    ("volume path", b"/Volumes/", rb"(?<![A-Za-z0-9_.])/Volumes/[A-Za-z0-9]"),
    ("home shortcut", b"~/", rb"~/(?:\.cache|Desktop|Documents|Downloads)/"),
    ("work cache", b".cache/", rb"\.cache/[h]and20"),
    ("file URL", b"file:///", rb"file:///[A-Za-z0-9._~]"),
))
GCODE = (".gcode", ".gco", ".bgcode", ".nc")
ZIPS = (".3mf", ".zip", ".f3d", ".fcstd")

# Known outdated size-check PDFs (never allowed in a non-draft release under any filename or inside any archive).
OUTDATED_SIZE_CHECK_DIGESTS = {
    "73bd7dcd2320c419f1180d3aef36b1cab58a97f51038f48a4018506471a5de11": "outdated pre-fbb333dc A4 size-check PDF",
    "52acfe593300118292a7d0fab4e5308f577e06fecd3649026214639a658187f9": "outdated pre-fbb333dc Letter size-check PDF",
    "8dcec47f16694ccfa3ad0383d4dfba8cea161cf4eabae14bdf108dd9cee39181": "outdated fbb333dc A4 size-check PDF (page 4 widths outdated per sizereview132)",
    "028b641a82c7d90db92a43a10d9cc83fc3cd8d8c3c3227851a391c34c15dc93d": "outdated fbb333dc Letter size-check PDF (page 4 widths outdated per sizereview132)",
}
# Provisional size-check PDFs (allowed only in draft / internal review until final R120 L8 frozen-neutral sheets land).
PROVISIONAL_SIZE_CHECK_DIGESTS = {
    "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305": "provisional A4 size-check PDF (internal review only until final frozen-neutral sheets)",
    "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8": "provisional Letter size-check PDF (internal review only until final frozen-neutral sheets)",
    "f2f39a6ff6eda637b23ec729781e5d06711db6e9077c95cadc63b18769aa54e5": "superseded pre-R120-L8 size-check A4 PDF (old thumb landmarks; regenerate against R120 L8 before release)",
    "dfc38afb5a969b1eeb2da2ed04c5b52e88844ab99738db09b54790a3aa721977": "superseded pre-R120-L8 size-check Letter PDF (old thumb landmarks; regenerate against R120 L8 before release)",
}
NON_RELEASE_SIZE_CHECK_DIGESTS = OUTDATED_SIZE_CHECK_DIGESTS | PROVISIONAL_SIZE_CHECK_DIGESTS
WORKING_CUPS = ("plate_index_dip_cup", "plate_middle_dip_cup", "plate_ring_dip_cup", "plate_little_dip_cup")
WORKING_A2_CUPS = ("plate_index_dip_cup", "plate_little_dip_cup_relief", "plate_middle_dip_cup", "plate_ring_dip_cup")
WORKING_GUARD_SCREWS = ("palm_guard_1_screw", "palm_guard_2_screw", "palm_guard_3_screw", "palm_guard_4_screw")
STALE_WORKING_PARENT_DIGESTS = {
    "76a4d1009ede45d387e142ff105fb9fd9df18fee37fcd73edd635220152cf4af": "stale final-core219 bare parent (pre-226)",
    "f8fb5908273731d525c831e96026dcb38f2d6fb25932f1e1ecc6e350219018eb": "stale final-plate219 Plate parent (pre-226)",
    "951e1589b669f91a3eaecb2ad119240bbca7804cb99d0a13eadcbe36605b8313": "superseded pre-R120-L8 final-core226 bare 412 manifest",
    "e2617170ce5ed310caf93b4e93b0d004529de5ea123a38cace0368162c9bf458": "superseded pre-R120-L8 final-plate226 Plate 443 manifest",
    "479a0e5122d906d31096681255a1e4da1de7c4c76eb4c21c52f3f53d5f7d589a": "superseded pre-R120-L8 final-work226 working 416 manifest",
}
SUPERSEDED_PRE_R120L8_PROFILES = {
    "ece28c7a6544778cd8ac1f73fe6442ad8ed321ced54e6c809fa430fd55c2b26b": "superseded pre-R120-L8 Option C profile.json",
}
SUPERSEDED_PRE_R120L8_SKELETONS = {
    "f9616ce1e251fa4a9aa0031e20a7f38ea7aada0e6f0078b140545b7b53d2eaab": "superseded pre-R120-L8 Option C skeleton_sha256",
}
SUPERSEDED_PRE_R120L8_WIRE_STAMPS = {
    "d2f6a8dfe4da8a88": "superseded pre-R120-L8 wire bank stamp",
}
ACTIVE_R120L8_PROFILE_SHA256 = "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5"
ACTIVE_R120L8_SKELETON_SHA256 = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
ACTIVE_R120L8_WIRE_STAMP = "0ba8aacb2a20a409"
ACTIVE_R120L8_BANK_SHA256 = "786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5"
ACTIVE_R120L8_SUMMARY_SHA256 = "5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618"
ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256 = "282a73cb52efd19a60521d1562e1f904ad1738603ce2d7d6304651eb9cb643cb"
ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256 = "4b6178c14e3cd5de92737c00fe018d6c020bca849eaa5d5363bf1b81641f036c"
MARKDOWN_LINK = re.compile(r"\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
CSS_URL = re.compile(r"""url\(\s*['"]?([^'")]+)['"]?\s*\)|@import\s+['"]([^'"]+)['"]""")
SCRIPT_BODY = re.compile(r"(<script\b[^>]*>).*?(</script\s*>)", re.S | re.I)


class Links(HTMLParser):
    """Every address a page loads or links to."""

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.found: list[str] = []
        self.style = False

    def handle_starttag(self, tag, attrs):
        self.style = self.style or tag == "style"
        for name, value in attrs:
            if value is None:
                continue
            if name in ("href", "src", "poster", "data", "action", "xlink:href"):
                self.found.append(value)
            elif name == "srcset":
                self.found += [v.split()[0] for v in value.split(",") if v.strip()]
            elif name == "style":
                self.css(value)

    def handle_endtag(self, tag):
        if tag == "style":
            self.style = False

    def handle_data(self, data):
        if self.style:
            self.css(data)

    def css(self, text):
        self.found += [a or b for a, b in CSS_URL.findall(text)]


def page_links(path: Path) -> list[str]:
    text = path.read_text(encoding="utf-8", errors="replace")
    if path.suffix.lower() == ".css":
        return [a or b for a, b in CSS_URL.findall(text)]
    parser = Links()
    # Script bodies hold megabytes of geometry and no tags to follow.
    parser.feed(SCRIPT_BODY.sub(r"\1\2", text))
    parser.close()
    return parser.found


def exact(path: Path, root: Path) -> bool:
    """True when every part is spelled as on disk. macOS alone would not care."""
    here = root
    for part in path.relative_to(root).parts:
        if part not in os.listdir(here):
            return False
        here = here / part
    return True


def resolve(url: str, page: Path, root: Path) -> tuple[Path | None, str | None]:
    """Target file of a relative link, or the reason it cannot work from disk."""
    url = url.strip()
    if not url or url.startswith(("#", "data:", "blob:", "about:")):
        return None, None
    if url.startswith("//") or re.match(r"[a-z][a-z0-9+.-]*:", url, re.I):
        return None, "leaves the disk"
    if url.startswith("/"):
        return None, "is absolute"
    plain = unquote(url.split("#", 1)[0].split("?", 1)[0])
    if not plain:
        return None, None
    target = Path(os.path.normpath(page.parent / plain))
    if target != root and root not in target.parents:
        return None, "points outside the HAND20 folder"
    if not target.exists():
        return None, "is missing"
    if not exact(target, root):
        return None, "differs in letter case from the file on disk"
    real = target.resolve()
    if real != root and root not in real.parents:
        return None, "is a symlink out of the HAND20 folder"
    return target, None


# Besides the catalog, verify_release rebuilds the HTML with pages.document.
# Keep the reader usable from a relocated source-linked package.
PRINT_READER_DEPENDENCIES = (
    "delivery/check.py", "delivery/common.py", "delivery/config.json",
    "delivery/library.py", "delivery/library.json", "delivery/meshes.py",
    "delivery/pages.py", "delivery/style.css",
    "viewer/vendor/instrument-sans.woff2", "viewer/vendor/LICENSE-instrument-sans.txt",
)


def check_links(root: Path, dist: Path, source_links: bool):
    errors, linked = [], set()
    for page in walk(dist):
        if page.suffix.lower() not in (".html", ".htm", ".css", ".md", ".svg"):
            continue
        name = page.relative_to(root).as_posix()
        if page.suffix.lower() == ".md":
            # A cited web page in a guide is fine. A page that needs the web is not.
            links = [u for u in MARKDOWN_LINK.findall(page.read_text(errors="replace"))
                     if not re.match(r"(https?|mailto):", u)]
        else:
            links = page_links(page)
        for url in links:
            target, fault = resolve(url, page, root)
            if fault:
                errors.append(f"{name}: link {url[:120]!r} {fault}")
            elif target is not None:
                outside = target != dist and dist not in target.parents
                if outside and not source_links:
                    errors.append(f"{name}: link {url[:120]!r} leaves dist/")
                if page == dist / INDEX:
                    linked.add(target)
    if source_links and linked & {root / "delivery/check.py", root / "delivery/restore_print.py"}:
        dependencies = PRINT_READER_DEPENDENCIES
        if (dist / "working/hand20-working-416.html").is_file():
            dependencies += ("delivery/working_viewer.py", "delivery/working_viewer.json")
        for name in dependencies:
            dependency = root / name
            if dependency.is_file() and not dependency.is_symlink() and root.resolve() in dependency.resolve().parents:
                linked.add(dependency)
            else:
                errors.append(f"{name}: missing or unsafe print reader dependency")
    return errors, linked


def outside_files(root: Path, dist: Path, linked: set[Path]) -> list[Path]:
    """Files the front page reaches beyond dist/, with linked folders expanded."""
    found = set()
    for target in linked:
        if target == dist or dist in target.parents:
            continue
        found.update(walk(target) if target.is_dir() else [target])
    # A canonical size PDF depends on both the measurements and any later
    # recheck. Keep them in inventory.json so package.py relocates the proof.
    sheets = root / "docs/size-check"
    if any(path.parent == sheets and path.suffix.lower() == ".pdf" for path in found):
        for name in ("widths.json", "widths.recheck.json"):
            if (sheets / name).is_file():
                found.add(sheets / name)
    return sorted(found, key=lambda p: p.relative_to(root).as_posix())


# ---- Contents

def png_text(data: bytes):
    at = 8
    while at + 8 <= len(data):
        size, kind = struct.unpack(">I4s", data[at:at + 8])
        body = data[at + 8:at + 8 + size]
        at += size + 12
        if kind == b"zTXt":
            yield zlib.decompress(body.split(b"\0", 1)[1][1:])
        elif kind == b"iTXt":
            rest = body.split(b"\0", 1)[1]
            if rest[:1] == b"\1":
                yield zlib.decompress(rest[2:].split(b"\0", 2)[2])


def pdf_streams(data: bytes):
    for found in re.finditer(rb"stream\r?\n", data):
        try:
            yield zlib.decompressobj().decompress(data[found.end():data.find(b"endstream", found.end())], 1 << 26)
        except zlib.error:
            continue


def unpacked(name: str, data: bytes, notes: list[str], depth=0):
    """The file's own bytes, then whatever is compressed inside it."""
    yield name, data
    lower = name.lower()
    try:
        if data[:4] == b"PK\3\4" and depth < 2:
            with zipfile.ZipFile(io.BytesIO(data)) as archive:
                for member in archive.namelist():
                    yield from unpacked(f"{name}!{member}", archive.read(member), notes, depth + 1)
        elif data[:8] == b"\x89PNG\r\n\x1a\n":
            yield from ((f"{name} (text chunk)", t) for t in png_text(data))
        elif data[:5] == b"%PDF-":
            yield from ((f"{name} (stream)", t) for t in pdf_streams(data))
        elif data[:2] == b"\x1f\x8b" and depth < 2:
            yield from unpacked(f"{name} (gzip)", gzip.decompress(data), notes, depth + 1)
        elif data[:4] == b"\x28\xb5\x2f\xfd":
            raw = None
            try:
                from compression import zstd
                raw = zstd.decompress(data)
            except ImportError:
                zstd_bin = shutil.which("zstd")
                if zstd_bin:
                    proc = subprocess.run([zstd_bin, "-dc", "--no-progress"], input=data,
                                          capture_output=True, timeout=60)
                    if proc.returncode != 0:
                        raise ValueError(f"{name}: zstd decompress failed")
                    raw = proc.stdout
            if raw is not None:
                yield f"{name} (zstd)", raw
            else:
                notes.append(f"{name}: compressed with zstd, not inspected (needs Python 3.14+ or zstd)")
        elif lower.endswith(ZIPS) and depth == 0:
            raise zipfile.BadZipFile("not a zip archive")
    except (zipfile.BadZipFile, zlib.error, OSError, EOFError, IndexError, RuntimeError) as error:
        raise ValueError(f"{name}: cannot be read ({type(error).__name__})") from error


def plate_names(data: bytes) -> list[str]:
    """Static unnamed-plate crash guard for Anycubic Slicer Next on macOS."""
    found = []
    for tag in re.findall(rb"<metadata\b[^>]*>", data):
        if re.search(rb"""(?:key|name)\s*=\s*["']plater_name["']""", tag):
            value = re.search(rb"""value\s*=\s*(?:"([^"]*)"|'([^']*)')""", tag)
            found += [v for v in (value.groups() if value else ()) if v]
    for match in re.findall(rb"""<metadata\b[^>]*(?:key|name)\s*=\s*["']plater_name["'][^>]*>([^<]+)</metadata>""", data):
        if match:
            found.append(match)
    found += re.findall(rb'"plater_name"\s*:\s*\[?\s*"([^"]+)"', data)
    return [v.decode(errors="replace") for v in found]


_ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"
_SCAN_BLOCK = 1 << 20
# All bounded LEAKS prefixes (including lookaround) fit in 32 bytes.
# A Unix home name can span arbitrarily many blocks before its closing slash.
_HOME_TAIL = re.compile(rb"(?<![A-Za-z0-9_])/home/[A-Za-z0-9._-]+\Z")
_HOME_MORE = re.compile(rb"[A-Za-z0-9._-]*")


def _blocks(stream):
    return iter(lambda: stream.read(_SCAN_BLOCK), b"")


def _stream_leaks(blocks):
    """Match the same LEAKS across block and frame boundaries, once per label."""
    labels = set()
    tail = b""
    start = 0
    pending_home = False
    for part in chain(blocks, (b"",)):
        data = tail + part
        # Defer a short suffix so a split /Users/Shared name is classified
        # with its full lookahead. Keep a byte of left context for lookbehind.
        limit = len(data) - 32 if part else len(data)
        for label, hint, pattern in LEAKS:
            if label not in labels and hint in data:
                match = pattern.search(data, start)
                if match and match.start() < limit:
                    labels.add(label)
        if pending_home:
            end = _HOME_MORE.match(part).end()
            if end < len(part):
                if part[end:end + 1] == b"/":
                    labels.add("home folder")
                pending_home = False
        if not pending_home and b"/home/" in data:
            pending_home = _HOME_TAIL.search(data, start) is not None
        tail = data[-128:]
        start = int(len(data) > len(tail) or start)
    return sorted(labels)


def _zstd_blocks(source):
    """Drain every frame. Reject decoder errors, trailing junk and partial frames."""
    try:
        from compression import zstd
    except ImportError:
        exe = shutil.which("zstd")
        if not exe:
            raise ValueError("zstd inspection requires Python 3.14+ or zstd") from None
        # A file descriptor for stdin avoids buffering either side of the decoder.
        with subprocess.Popen([exe, "-dc", "--single-thread", "--no-progress"], stdin=source,
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as decoder:
            yield from _blocks(decoder.stdout)
            if decoder.wait() != 0:
                raise ValueError("zstd decompression failed")
        return

    # A single blend can contain hundreds of frames, including skippable ones.
    # Check EOF per frame so a valid prefix cannot hide damaged trailing data.
    frame = None
    try:
        for piece in _blocks(source):
            while piece or (frame is not None and not frame.needs_input):
                if frame is None:
                    frame = zstd.ZstdDecompressor()
                block = frame.decompress(piece, max_length=_SCAN_BLOCK)
                if block:
                    yield block
                piece = b""
                if frame.eof:
                    piece = frame.unused_data
                    frame = None
    except zstd.ZstdError as exc:
        raise ValueError("zstd decompression failed") from exc
    if frame is not None:
        raise ValueError("truncated zstd frame")


def _check_streamed_file(path: Path, name: str, errors: list[str]) -> bool:
    """Scan standalone zstd files and uncompressed Blender projects without full buffers."""
    with path.open("rb") as source:
        magic = source.peek(8)[:8]
        compressed = magic.startswith(_ZSTD_MAGIC)
        if not compressed and not (name.lower().endswith(".blend") and magic.startswith(b"BLENDER")):
            return False
        for label in _stream_leaks(_blocks(source)):
            errors.append(f"{name}: private path ({label})")
        if compressed:
            if ".gcode" in name.split("!")[-1].lower():
                errors.append(f"{name} (zstd): G-code inside an archive")
            source.seek(0)
            try:
                for label in _stream_leaks(_zstd_blocks(source)):
                    errors.append(f"{name} (zstd): private path ({label})")
            except (ValueError, OSError, EOFError) as exc:
                # Never echo a decoder's input filename or payload.
                reason = str(exc) if isinstance(exc, ValueError) else type(exc).__name__
                errors.append(f"{name}: cannot inspect zstd ({reason})")
    return True


def check_contents(root: Path, files: list[Path]):
    errors, notes = [], []
    for path in files:
        name = path.relative_to(root).as_posix()
        lower = name.lower()
        if lower.endswith(GCODE) or ".gcode." in lower:
            errors.append(f"{name}: G-code must not ship")
        try:
            if _check_streamed_file(path, name, errors):
                continue
            for inner, data in unpacked(name, path.read_bytes(), notes):
                if inner != name and ".gcode" in inner.split("!")[-1].lower():
                    errors.append(f"{inner}: G-code inside an archive")
                if ".3mf!" in inner.lower() and plate_names(data):
                    errors.append(f"{inner}: named plater_name, crashes Slicer Next")
                # Report the kind and place only. Echoing the path would repeat the leak.
                for label in sorted({label for label, hint, pattern in LEAKS if hint in data and pattern.search(data)}):
                    errors.append(f"{inner}: private path ({label})")
        except ValueError as error:
            errors.append(str(error))
    return errors, notes


def _cad_sources_from_make(make_py: Path) -> dict[str, str]:
    """Read CAD_SOURCES dict literal from docs/size-check/make.py without executing it."""
    try:
        tree = ast.parse(make_py.read_text(encoding="utf-8"))
    except (OSError, SyntaxError):
        return {}
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "CAD_SOURCES":
                    try:
                        val = ast.literal_eval(node.value)
                        if isinstance(val, dict):
                            return {str(k): str(v) for k, v in val.items()}
                    except (ValueError, TypeError):
                        return {}
    return {}


def size_check_manifest(root: Path, dist: Path, config: dict | None = None) -> dict | None:
    """Relocation-invariant record of size-check PDFs present in docs/size-check/ and dist/print/size-check/."""
    print_rel = (config or {}).get("print_library", "dist/print")
    docs_dir = root / "docs/size-check"
    pack_dir = root / print_rel / "size-check"
    canonical = {p.name: sha256(p) for p in sorted(docs_dir.glob("*.pdf"))} if docs_dir.is_dir() else {}
    packaged = {p.name: sha256(p) for p in sorted(pack_dir.glob("*.pdf"))} if pack_dir.is_dir() else {}
    if not canonical and not packaged:
        return None
    return {"canonical": canonical, "packaged": packaged}


def check_size_sheets(root: Path, dist: Path, files: list[Path], config: dict, draft: bool) -> tuple[list[str], list[str]]:
    """Enforce fresh, non-outdated size-check PDFs and block internal-review libraries on non-draft releases.

    Returns (errors, warnings). On draft builds, outdated-digest / internal-review / CAD_SOURCES drift
    findings become warnings (notes) so drafts remain buildable with clear explanation; canonical-vs-packaged
    PDF mismatch is always an error.
    """
    errors: list[str] = []
    warnings: list[str] = []
    bucket = warnings if draft else errors

    # 1. Reject known outdated or provisional size-check PDFs anywhere in dist/, linked files, or nested ZIPs (even if renamed).
    seen_outdated: set[str] = set()
    for path in files:
        if not path.is_file():
            continue
        rel = path.relative_to(root).as_posix()
        low = rel.lower()
        if low.endswith(".pdf"):
            digest = sha256(path)
            reason = NON_RELEASE_SIZE_CHECK_DIGESTS.get(digest)
            if reason and rel not in seen_outdated:
                seen_outdated.add(rel)
                bucket.append(f"{rel}: {reason} (regenerate final docs/size-check before release)")
        elif low.endswith(".zip"):
            try:
                with zipfile.ZipFile(path, "r") as zf:
                    for member in zf.namelist():
                        if member.lower().endswith(".pdf"):
                            digest = hashlib.sha256(zf.read(member)).hexdigest()
                            reason = NON_RELEASE_SIZE_CHECK_DIGESTS.get(digest)
                            key = f"{rel}!{member}"
                            if reason and key not in seen_outdated:
                                seen_outdated.add(key)
                                bucket.append(f"{key}: {reason} (regenerate final docs/size-check before release)")
            except (zipfile.BadZipFile, OSError):
                pass

    # 2. Reject internal-review-only print libraries on non-draft releases.
    print_dir = root / config.get("print_library", "dist/print")
    mf_path = print_dir / "MANIFEST.json"
    if mf_path.is_file():
        try:
            mf = json.loads(mf_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            mf = {}
        if not isinstance(mf, dict):
            mf = {}  # check_library reports invalid manifests
        title_str = str(mf.get("title", ""))
        edition_str = str(mf.get("edition", ""))
        if (mf.get("internal_review_only")
                or "internal review" in title_str.lower()
                or "internal review" in edition_str.lower()):
            bucket.append(
                f"{mf_path.relative_to(root).as_posix()}: print library is marked internal review only "
                "(not eligible for a non-draft release)"
            )

    # 3. Canonical docs/size-check/*.pdf vs packaged print-library size-check/*.pdf alignment.
    docs_dir = root / "docs/size-check"
    pack_dir = print_dir / "size-check"
    canonical = {p.name: p for p in sorted(docs_dir.glob("*.pdf"))} if docs_dir.is_dir() else {}
    packaged = {p.name: p for p in sorted(pack_dir.glob("*.pdf"))} if pack_dir.is_dir() else {}
    if canonical and packaged:
        for name, src in sorted(canonical.items()):
            copy = packaged.get(name)
            if not copy:
                errors.append(
                    f"{config.get('print_library', 'dist/print')}/size-check/{name} is missing "
                    f"(canonical docs/size-check/{name} exists)"
                )
            elif sha256(copy) != sha256(src):
                errors.append(
                    f"{config.get('print_library', 'dist/print')}/size-check/{name} is stale "
                    f"(differs from docs/size-check/{name}); rebuild print library"
                )
        for name in sorted(set(packaged) - set(canonical)):
            errors.append(
                f"{config.get('print_library', 'dist/print')}/size-check/{name} has no canonical match in docs/size-check/"
            )

    # 4. At staging (when docs/size-check/widths.json or make.py and CAD sources exist), reject provisional
    #    widths.json, honor a strictly verified widths.recheck.json proof (matching docs/size-check/make.py
    #    width_sources() without running CAD), and verify both CAD source hashes and staged Plate manifest parity.
    cad_sources: dict[str, str] = {}
    plate_input_shas: list[str] = []
    widths_json = docs_dir / "widths.json"
    if widths_json.is_file():
        try:
            widths_raw = widths_json.read_bytes()
            wdata = json.loads(widths_raw.decode("utf-8"))
        except (OSError, ValueError):
            widths_raw = b""
            wdata = {}
            bucket.append("docs/size-check/widths.json: cannot be read or parsed")
        if isinstance(wdata, dict):
            wstatus = str(wdata.get("status", "")).lower()
            if wstatus and wstatus != "final":
                bucket.append(
                    f"docs/size-check/widths.json: status is {wstatus!r} (provisional measurements are not eligible for a non-draft release)"
                )
            base_sources = {str(k): str(v) for k, v in (wdata.get("sources") or {}).items()} if isinstance(wdata.get("sources"), dict) else {}
            base_plate_shas = [
                str(row.get("manifest_sha256", ""))
                for row in ((wdata.get("robot") or {}).get("inputs") or [])
                if isinstance(row, dict) and row.get("variant") == "mechanical" and row.get("manifest_sha256")
            ]
            recheck_json = docs_dir / "widths.recheck.json"
            if recheck_json.is_file():
                try:
                    rdata = json.loads(recheck_json.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    rdata = None
                widths_actual_sha = hashlib.sha256(widths_raw).hexdigest() if widths_raw else ""
                recheck_ok = False
                if not isinstance(rdata, dict) or rdata.get("schema") != "hand20.size-check.recheck.v1":
                    bucket.append("docs/size-check/widths.recheck.json: invalid or unsupported schema")
                elif rdata.get("widths_sha256") != widths_actual_sha:
                    bucket.append(
                        "docs/size-check/widths.recheck.json: widths_sha256 does not match docs/size-check/widths.json "
                        "(recheck proof is stale)"
                    )
                else:
                    rsources = rdata.get("sources")
                    rinputs = rdata.get("robot_inputs")
                    missing_keys = sorted(set(base_sources) - set(rsources or {})) if isinstance(rsources, dict) else sorted(base_sources)
                    bad_hex = (
                        not isinstance(rsources, dict)
                        or not rsources
                        or any(not re.fullmatch(r"[0-9a-f]{64}", str(v)) for v in rsources.values())
                    )
                    rplate_shas = [
                        str(row.get("manifest_sha256", ""))
                        for row in (rinputs or [])
                        if isinstance(row, dict)
                        and row.get("variant") == "mechanical"
                        and re.fullmatch(r"[0-9a-f]{64}", str(row.get("manifest_sha256", "")))
                    ]
                    if missing_keys or bad_hex:
                        bucket.append("docs/size-check/widths.recheck.json: incomplete or invalid sources map")
                    elif not rplate_shas:
                        bucket.append("docs/size-check/widths.recheck.json: missing valid mechanical robot_inputs manifest_sha256")
                    else:
                        recheck_ok = True
                        cad_sources.update({str(k): str(v) for k, v in rsources.items()})
                        plate_input_shas = rplate_shas
                if not recheck_ok:
                    cad_sources.update(base_sources)
                    plate_input_shas = base_plate_shas
            else:
                cad_sources.update(base_sources)
                plate_input_shas = base_plate_shas
    make_py = docs_dir / "make.py"
    if make_py.is_file():
        for k, v in _cad_sources_from_make(make_py).items():
            cad_sources.setdefault(k, v)
    for src_rel, expected in sorted(cad_sources.items()):
        src_path = root / src_rel
        if src_path.is_file():
            actual = sha256(src_path)
            if actual != expected:
                bucket.append(
                    f"docs/size-check is stale: {src_rel} changed ({actual[:12]} != {expected[:12]}), "
                    "regenerate docs/size-check before release"
                )
    plate_manifest = root / config.get("variants", "dist/slim") / "mechanical/manifest.json"
    if plate_input_shas and plate_manifest.is_file():
        actual_plate = sha256(plate_manifest)
        if actual_plate not in plate_input_shas:
            bucket.append(
                f"docs/size-check is stale: mechanical/manifest.json ({actual_plate[:12]}) does not match "
                f"measured/rechecked Plate input ({plate_input_shas[0][:12]}), regenerate docs/size-check before release"
            )

    return errors, warnings


# ---- Checksums

def inventory(root: Path, dist: Path, linked: set[Path], config: dict | None = None) -> dict:
    inv = {"schema": "hand20.inventory.v1",
           "files": [record(p, dist) for p in walk(dist)
                     if p.is_file() and p.relative_to(dist).as_posix() not in (INVENTORY, SUMS)],
           "linked_outside_dist": [record(p, root) for p in outside_files(root, dist, linked)]}
    size_meta = size_check_manifest(root, dist, config)
    if size_meta:
        inv["size_check"] = size_meta
    return inv


def inventory_text(value: dict) -> str:
    return json.dumps(value, indent=1, sort_keys=True, ensure_ascii=False) + "\n"


def sums_text(dist: Path) -> str:
    return "".join(f"{sha256(p)}  {p.relative_to(dist).as_posix()}\n" for p in walk(dist)
                   if p.is_file() and p.relative_to(dist).as_posix() != SUMS)


def check_sums(root: Path, dist: Path, linked: set[Path], config: dict | None = None) -> list[str]:
    errors = []
    if not (dist / SUMS).is_file() or not (dist / INVENTORY).is_file():
        return [f"{SUMS} or {INVENTORY} is missing, run build.py"]
    listed = dict(reversed(line.split("  ", 1)) for line in (dist / SUMS).read_text().splitlines())
    actual = dict(reversed(line.split("  ", 1)) for line in sums_text(dist).splitlines())
    for name in sorted(listed.keys() | actual.keys()):
        if listed.get(name) != actual.get(name):
            state = "not listed" if name not in listed else "gone" if name not in actual else "changed"
            errors.append(f"dist/{name}: {state} since {SUMS} was written")
    if (dist / INVENTORY).read_text() != inventory_text(inventory(root, dist, linked, config)):
        errors.append(f"{INVENTORY} no longer matches the files, run build.py")
    return errors


# The two historical projects may travel only as part of the verified v40
# unpowered fit kit. Keep these identities independent of an older import of
# library.py, which did not yet have an approved carry-over inventory.
_COVERS = "8c-plate-digit-covers"
_REVIEWED_8C = {
    "98cb180097d35f330cde670dcc9c2a16e99c97f12d1cf64ea8535d1e6d28dbb1":
        _COVERS + "/plate110-s2b1-standing-clamps-x2_PETG_L0.12_no_sup.3mf",
    "7a6568a852cb3fc1e4e0e13e2fd994dbaacc2b827b8ec2b8a84fdc3a8318a89f":
        _COVERS + "/plate121-thumb-mcp-back-distal-pitch28_PETG_L0.12_sup45.3mf",
}


def _has_reviewed_plate(folder: Path, manifest: dict) -> bool:
    """Even a renamed or unlisted copy must still require the signed review."""
    for row in manifest.get("files", []):
        if isinstance(row, dict) and (str(row.get("sha256")) in _REVIEWED_8C
                                     or row.get("path") in _REVIEWED_8C.values()):
            return True
    return any(p.relative_to(folder).as_posix() in _REVIEWED_8C.values() or sha256(p) in _REVIEWED_8C
               for p in walk(folder) if p.is_file() and not p.is_symlink())


def _check_cover_binding(manifest: dict) -> list[str]:
    """Check active geometry and use limits only after canonical verification."""
    source = manifest["source_revision"]
    if (source["profile_sha256"], source["skeleton_sha256"], source["wire_stamp"]) != (
            ACTIVE_R120L8_PROFILE_SHA256, ACTIVE_R120L8_SKELETON_SHA256, ACTIVE_R120L8_WIRE_STAMP):
        return ["8c: print evidence does not match the active R120 L8 geometry and wiring"]
    restrictions = ("physically_validated", "physical_print_authorized", "powered_motion_authorized", "production_release")
    covers = [kit for kit in manifest["kits"] if kit["id"] == _COVERS]
    if (manifest.get("release_id") != "hand20.r120l8.v40" or manifest.get("scope") not in ("all", "unpowered")
            or any(manifest.get(key) is not False for key in restrictions)
            or len(covers) != 1 or covers[0].get("role") != "nominal_unpowered_digit_cover_trial"):
        return ["8c: expected only the reviewed v40 nominal unpowered digit-cover trial"]
    projects = {project["sha256"]: project["place"] for project in covers[0]["projects"]}
    if any(projects.get(digest) != rel for digest, rel in _REVIEWED_8C.items()):
        return ["8c: missing or misplaced carry-over plate"]
    return []


def check_print_release(folder: Path, manifest: dict) -> list[str]:
    """Use the trusted reader's catalog for both v40 scopes and any 8c carry-over."""
    # Earlier standalone kits also have scope, release_tier and motor holds.
    v40 = re.compile(r"\bv40\b", re.IGNORECASE)
    declared = (manifest.get("release_id") == "hand20.r120l8.v40"
                or {"review_stage_sha256", "passive_review_sha256"} <= manifest.keys()
                or any(v40.search(str(manifest.get(key, ""))) for key in ("title", "edition")))
    if not declared and not _has_reviewed_plate(folder, manifest):
        index = folder / INDEX
        if not index.is_file():
            return []
        title = re.search(r"<title>(.*?)</title>", index.read_text(encoding="utf-8", errors="replace"),
                          flags=re.IGNORECASE | re.DOTALL)
        if not title or not v40.search(title.group(1)):
            return []
    try:
        # verify_release binds every byte, project, role and audit sidecar
        # to the pinned recipe. Never import a verifier from the input folder.
        import library
        problems = library.verify_release(folder)
        return problems or _check_cover_binding(manifest)
    except (ImportError, AttributeError, KeyError, TypeError, OSError, ValueError) as exc:
        return [f"v40 print release could not be verified ({type(exc).__name__})"]


def _check_print_parents(root: Path, config: dict, manifest: dict) -> list[str]:
    """Cross-check a verified print library when its original export manifests are staged."""
    if manifest.get("release_id") != "hand20.r120l8.v40":
        return []
    source = manifest["source_revision"]
    required = {}
    variants = root / config.get("variants", "dist/slim")
    if variants.is_dir():
        required[variants / "mechanism/manifest.json"] = source["bare_manifest_sha256"]
        required[variants / "mechanical/manifest.json"] = source["plate_manifest_sha256"]
    # Print-only relocation does not require the CAD source tree. When these
    # files travel with the reader, they must still match the verified audit.
    for name, digest in source["method_files_sha256"].items():
        if (root / name).exists():
            required[root / name] = digest
    return [f"{path.relative_to(root).as_posix()}: does not match the signed 8c review"
            for path, digest in required.items()
            if not path.is_file() or path.is_symlink() or sha256(path) != digest]


def check_library(root: Path, config: dict) -> list[str]:
    """dist/print/ must still be what library.py wrote."""
    folder = root / config.get("print_library", "dist/print")
    path = folder / "MANIFEST.json"
    if not path.is_file():
        # Removing the manifest must not turn a checksummed print release into an absent library.
        if (folder / SUMS).is_file() and (folder / INDEX).is_file() and not (folder / "PARTIAL_MANIFEST.json").is_file():
            return [f"{path.relative_to(root).as_posix()} is missing"]
        return check_print_release(folder, {})
    try:
        manifest = json.loads(path.read_text(encoding="utf-8"))
        rows = manifest["files"]
        if not isinstance(rows, list):
            raise ValueError
        listed = [(row["path"], row["sha256"]) for row in rows]
    except (OSError, ValueError, KeyError, TypeError):
        return [f"{path.relative_to(root).as_posix()} cannot be read"]
    errors = []
    for name, digest in listed:
        if not isinstance(name, str) or not name or Path(name).is_absolute() or ".." in Path(name).parts:
            return [f"{path.relative_to(root).as_posix()}: unsafe file path"]
        asset = folder / name
        if not asset.is_file() or sha256(asset) != digest:
            errors.append(f"{asset.relative_to(root).as_posix()} changed after the print library was assembled")
    errors.extend(check_print_release(folder, manifest))
    return errors or _check_print_parents(root, config, manifest)


def _working_counts_ok(proof: dict) -> bool:
    counts = proof.get("proof")
    return isinstance(counts, dict) and (
        counts.get("identical_to_bare"), counts.get("identical_to_plate"),
        counts.get("altered"), counts.get("removed")) == (412, 4, 0, 0)


def working_viewer(root: Path, config: dict, errors: list[str]) -> tuple[Path | None, tuple[str, ...]]:
    """An optional viewer may be absent. A supplied viewer must be the verified 416 playback."""
    wh_cfg = config.get("working_hand")
    if not isinstance(wh_cfg, dict) or not wh_cfg.get("viewer"):
        return None, ()
    rel = wh_cfg["viewer"]
    path = root / rel
    if not path.exists() and not path.is_symlink():
        return None, ()
    try:
        # Print-only bundles have no viewer and need no playback contract.
        from working_viewer import verified_poses
        if not path.is_file():
            raise ValueError("not a regular file")
        return path, verified_poses(path, root, config)
    except (OSError, ImportError, ValueError) as exc:
        reason = str(exc) if type(exc) is ValueError else type(exc).__name__
        errors.append(f"{rel} is not an audited non-draft R120 L8 416 working viewer ({reason})")
        return None, ()


def check_working_hand(root: Path, config: dict) -> list[str]:
    """Validate dist/slim/working (416-part bare+4-cups prototype) when present."""
    wh_cfg = config.get("working_hand")
    if not isinstance(wh_cfg, dict) or not wh_cfg.get("folder"):
        return []
    errors: list[str] = []
    working_viewer(root, config, errors)
    folder = root / wh_cfg["folder"]
    if not folder.exists():
        return errors
    rel_dir = folder.relative_to(root).as_posix()
    m_path = folder / "manifest.json"
    p_path = folder / "working_hand.json"
    if not m_path.is_file():
        return [f"{rel_dir}/manifest.json is missing"]
    if not p_path.is_file():
        return [f"{rel_dir}/working_hand.json proof file is missing (run tools.working_hand build/verify)"]
    try:
        manifest = json.loads(m_path.read_text(encoding="utf-8"))
        proof = json.loads(p_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return [f"{rel_dir}: cannot parse manifest.json or working_hand.json ({type(exc).__name__})"]
    if not isinstance(manifest, dict) or not isinstance(proof, dict):
        return [f"{rel_dir}: manifest.json and working_hand.json must be JSON objects"]

    # 1. Manifest header & safety/held invariants.
    if manifest.get("schema") != "hand20.export.v1":
        errors.append(f"{rel_dir}/manifest.json is not hand20.export.v1")
    if manifest.get("variant") != "working":
        errors.append(f"{rel_dir}/manifest.json variant must be 'working', got {manifest.get('variant')!r}")
    if manifest.get("profile") != config.get("profile"):
        errors.append(f"{rel_dir}/manifest.json profile {manifest.get('profile')!r} != {config.get('profile')!r}")
    if manifest.get("diagnostic"):
        errors.append(f"{rel_dir}/manifest.json is a diagnostic export")
    if manifest.get("errors"):
        errors.append(f"{rel_dir}/manifest.json lists export errors")
    if manifest.get("pose") != "neutral" or manifest.get("module") != "all":
        errors.append(f"{rel_dir}/manifest.json must be neutral/all")
    if "sources_sha256" in manifest:
        errors.append(f"{rel_dir}/manifest.json must not carry sources_sha256 (belongs to Plate only)")
    if not manifest.get("not_checked"):
        errors.append(f"{rel_dir}/manifest.json must preserve not_checked safety/held disclosures")
    if (manifest.get("motion") or {}).get("inherits_motion_pins") is not False:
        errors.append(f"{rel_dir}/manifest.json must declare motion.inherits_motion_pins=false")

    # 2. Exact 416 parts: 412 bare (M2x6 guard screws + cast thumb_ip_pad) + exactly 4 cups (no extra Plate parts).
    parts = manifest.get("parts") or []
    by_name = {r.get("name"): r for r in parts if isinstance(r, dict) and r.get("name")}
    if len(parts) != 416 or len(by_name) != 416:
        errors.append(f"{rel_dir}/manifest.json must have exactly 416 unique parts (412 bare + 4 cups), found {len(parts)}")
    plate_parts = sorted(n for n in by_name if n.startswith("plate_"))
    if plate_parts != sorted(WORKING_CUPS):
        errors.append(f"{rel_dir}/manifest.json Plate parts must be exactly the 4 dip cups, found {plate_parts}")
    thumb_pad = by_name.get("thumb_ip_pad")
    if not thumb_pad or thumb_pad.get("process") != "cast":
        errors.append(f"{rel_dir}/manifest.json is missing cast thumb_ip_pad from bare hand")
    for screw_name in WORKING_GUARD_SCREWS:
        row = by_name.get(screw_name)
        if not row:
            errors.append(f"{rel_dir}/manifest.json is missing bare guard screw {screw_name}")
            continue
        blob = json.dumps(row, sort_keys=True, ensure_ascii=False)
        length = (row.get("meta") or {}).get("length_mm") if isinstance(row.get("meta"), dict) else None
        if "M2x8" in blob or "M2×8" in blob or length == 8:
            errors.append(f"{rel_dir}/manifest.json {screw_name} uses M2x8 (M2x8 belongs to Plate; working hand requires bare M2x6)")
        elif "M2x6" not in blob and "M2×6" not in blob and length != 6:
            errors.append(f"{rel_dir}/manifest.json {screw_name} does not declare bare M2x6 guard screw")

    for req_file in ("assembly.step", "assembly.glb", "bom.csv", "bom_delta.csv", "SHA256SUMS"):
        if not (folder / req_file).is_file():
            errors.append(f"{rel_dir}/{req_file} is missing")

    # The internal checksum list alone cannot establish that a mesh is the
    # one named in its part row. Hash each unique file once, then check all rows.
    mesh_hashes = {}
    for name, row in by_name.items():
        rel = row.get("stl")
        digest = row.get("stl_sha256")
        if not isinstance(rel, str) or not rel or not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
            errors.append(f"{rel_dir}/manifest.json {name}: missing or malformed STL identity")
            continue
        relative = Path(rel)
        mesh = folder / relative
        if (relative.is_absolute() or ".." in relative.parts or mesh.is_symlink()
                or folder.resolve() not in mesh.resolve().parents or not mesh.is_file()):
            errors.append(f"{rel_dir}/manifest.json {name}: missing or unsafe STL path")
            continue
        if mesh not in mesh_hashes:
            mesh_hashes[mesh] = sha256(mesh)
        if mesh_hashes[mesh] != digest:
            errors.append(f"{rel_dir}/manifest.json {name}: mesh hash differs from manifest ({rel})")

    # 3. Proof & parent provenance checks (reject stale 219 and mismatched parents).
    if proof.get("schema") != "hand20.working_hand.v2":
        errors.append(f"{rel_dir}/working_hand.json schema must be hand20.working_hand.v2")
    if proof.get("variant") != "working" or proof.get("parts") != 416:
        errors.append(f"{rel_dir}/working_hand.json must describe variant='working' with 416 parts")
    actual_m_sha = sha256(m_path)
    if proof.get("manifest_sha256") != actual_m_sha:
        errors.append(f"{rel_dir}/working_hand.json manifest_sha256 does not match manifest.json")
    if not _working_counts_ok(proof):
        errors.append(f"{rel_dir}/working_hand.json proof counts must be 412 bare + 4 plate, 0 altered/removed")
    if not isinstance(proof.get("motion"), dict) or proof["motion"].get("inherits_motion_pins") is not False:
        errors.append(f"{rel_dir}/working_hand.json must declare motion.inherits_motion_pins=false")

    parents = proof.get("parents") if isinstance(proof.get("parents"), dict) else {}
    bare_sha = str(parents.get("bare_manifest_sha256", ""))
    plate_sha = str(parents.get("plate_manifest_sha256", ""))
    for label, digest in (("bare", bare_sha), ("plate", plate_sha)):
        if not re.fullmatch(r"[0-9a-f]{64}", digest):
            errors.append(f"{rel_dir}/working_hand.json parents.{label}_manifest_sha256 is not a valid 64-hex SHA-256")
        elif digest in STALE_WORKING_PARENT_DIGESTS:
            errors.append(f"{rel_dir}/working_hand.json uses {STALE_WORKING_PARENT_DIGESTS[digest]} ({digest[:12]})")
    if parents.get("skeleton_sha256") and parents.get("skeleton_sha256") != manifest.get("skeleton_sha256"):
        errors.append(f"{rel_dir}/working_hand.json parents.skeleton_sha256 differs from manifest.json")

    variants_dir = root / config.get("variants", "dist/slim")
    bare_mf = variants_dir / "mechanism/manifest.json"
    plate_mf = variants_dir / "mechanical/manifest.json"
    if bare_mf.is_file() and bare_sha != sha256(bare_mf):
        errors.append(f"{rel_dir}/working_hand.json bare_manifest_sha256 ({bare_sha[:12]}) != {bare_mf.relative_to(root).as_posix()} ({sha256(bare_mf)[:12]})")
    if plate_mf.is_file() and plate_sha != sha256(plate_mf):
        errors.append(f"{rel_dir}/working_hand.json plate_manifest_sha256 ({plate_sha[:12]}) != {plate_mf.relative_to(root).as_posix()} ({sha256(plate_mf)[:12]})")
    if wh_cfg.get("expected_bare_sha256") and bare_sha != wh_cfg["expected_bare_sha256"]:
        errors.append(f"{rel_dir}/working_hand.json bare_manifest_sha256 != expected_bare_sha256")
    if wh_cfg.get("expected_plate_sha256") and plate_sha != wh_cfg["expected_plate_sha256"]:
        errors.append(f"{rel_dir}/working_hand.json plate_manifest_sha256 != expected_plate_sha256")

    # 4. Internal SHA256SUMS parity inside dist/slim/working/.
    sums_path = folder / "SHA256SUMS"
    if sums_path.is_file():
        try:
            listed = dict(reversed(line.split("  ", 1)) for line in sums_path.read_text(encoding="utf-8").splitlines() if line.strip())
        except ValueError:
            errors.append(f"{rel_dir}/SHA256SUMS is malformed")
        else:
            actual = {p.relative_to(folder).as_posix(): sha256(p) for p in walk(folder) if p.is_file() and p.name != "SHA256SUMS"}
            for name in sorted(listed.keys() | actual.keys()):
                if listed.get(name) != actual.get(name):
                    state = "not listed" if name not in listed else "missing" if name not in actual else "changed"
                    errors.append(f"{rel_dir}/{name}: {state} vs {rel_dir}/SHA256SUMS")

    # 5. Optional airgapped working-hand motion audit, separate Plate motion audit, and render sheet provenance.
    extra_dir = root / "dist/working"
    if extra_dir.is_dir():
        wh_allow = extra_dir / "motion_allowlist.json"
        wh_inv = extra_dir / "motion_inventory.json"
        if wh_allow.is_file() or wh_inv.is_file():
            if not (wh_allow.is_file() and wh_inv.is_file()):
                errors.append("dist/working: motion_allowlist.json and motion_inventory.json must be shipped together")
            else:
                try:
                    a_data = json.loads(wh_allow.read_text(encoding="utf-8"))
                    i_data = json.loads(wh_inv.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    errors.append("dist/working: cannot parse 416 motion allowlist or inventory JSON")
                else:
                    if i_data.get("schema") != "hand20.working_hand.motion_inventory.v1" or i_data.get("variant") != "working":
                        errors.append("dist/working/motion_inventory.json is not a valid working-hand motion inventory")
                    if i_data.get("manifest_sha256") != actual_m_sha:
                        errors.append("dist/working/motion_inventory.json manifest_sha256 is stale (does not match dist/slim/working/manifest.json)")
                    if a_data.get("schema") != "hand20.working_hand.motion_allowlist.v1" or a_data.get("variant") != "working" or a_data.get("parts") != 416:
                        errors.append("dist/working/motion_allowlist.json is not a valid 416-part working-hand motion allowlist")
                    if a_data.get("inventory_sha256") != hashlib.sha256(json.dumps(i_data, sort_keys=True).encode()).hexdigest():
                        errors.append("dist/working/motion_allowlist.json inventory_sha256 does not match motion_inventory.json")
                    if a_data.get("skeleton_sha256") != manifest.get("skeleton_sha256"):
                        errors.append("dist/working/motion_allowlist.json skeleton_sha256 differs from dist/slim/working/manifest.json")

        pl_allow = extra_dir / "plate_motion_allowlist.json"
        pl_inv = extra_dir / "plate_motion_inventory.json"
        if pl_allow.is_file() or pl_inv.is_file():
            if not (pl_allow.is_file() and pl_inv.is_file()):
                errors.append("dist/working: plate_motion_allowlist.json and plate_motion_inventory.json must be shipped together")
            else:
                try:
                    pa_data = json.loads(pl_allow.read_text(encoding="utf-8"))
                    pi_data = json.loads(pl_inv.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    errors.append("dist/working: cannot parse 443 Plate motion allowlist or inventory JSON")
                else:
                    if pi_data.get("schema") != "hand20.slim.motion_inventory.v1" or pi_data.get("variant") != "mechanical":
                        errors.append("dist/working/plate_motion_inventory.json is not a valid 443 Plate motion inventory")
                    if pa_data.get("schema") != "hand20.slim.motion_allowlist.v1" or pa_data.get("parts") != 443:
                        errors.append("dist/working/plate_motion_allowlist.json is not a valid 443-part Plate motion allowlist")
                    if pa_data.get("inventory_sha256") != hashlib.sha256(json.dumps(pi_data, sort_keys=True).encode()).hexdigest():
                        errors.append("dist/working/plate_motion_allowlist.json inventory_sha256 does not match plate_motion_inventory.json")
                    if pa_data.get("skeleton_sha256") != manifest.get("skeleton_sha256"):
                        errors.append("dist/working/plate_motion_allowlist.json skeleton_sha256 differs from dist/slim/working/manifest.json")

        sheet_json = extra_dir / "working_hand_sheet.json"
        sheet_png = extra_dir / "working_hand_sheet.png"
        if sheet_json.is_file() or sheet_png.is_file():
            if not (sheet_json.is_file() and sheet_png.is_file()):
                errors.append("dist/working: working_hand_sheet.png and working_hand_sheet.json must be shipped together")
            else:
                try:
                    s_data = json.loads(sheet_json.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    errors.append("dist/working/working_hand_sheet.json cannot be parsed")
                else:
                    if s_data.get("image_sha256") != sha256(sheet_png):
                        errors.append("dist/working/working_hand_sheet.json image_sha256 does not match working_hand_sheet.png")
                    w_exports = (s_data.get("exports") or {}).get("working") or []
                    if not w_exports or w_exports[0].get("manifest_sha256") != actual_m_sha:
                        errors.append("dist/working/working_hand_sheet.json working manifest_sha256 is stale (does not match dist/slim/working/manifest.json)")

        # 6. Working-look studio renders (hero + neutral).
        wr_dir = extra_dir / "renders"
        if wr_dir.is_dir():
            working_glb = folder / "assembly.glb"
            working_glb_sha = sha256(working_glb) if working_glb.is_file() else None
            for img in sorted(p for p in wr_dir.iterdir() if p.is_file() and p.suffix.lower() in (".png", ".jpg", ".jpeg", ".webp")):
                rel_img = img.relative_to(root).as_posix()
                sidecar = img.with_suffix(".json")
                if not sidecar.is_file():
                    errors.append(f"{rel_img} is missing its render provenance JSON sidecar")
                    continue
                try:
                    rec = json.loads(sidecar.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    errors.append(f"{rel_img}: cannot parse render sidecar JSON")
                    continue
                shown = rec.get("exports") or []
                if rec.get("schema") != "hand20.render.v1" or rec.get("diagnostic"):
                    errors.append(f"{rel_img}: invalid or diagnostic render provenance record")
                elif not shown or any(e.get("profile") != config.get("profile") or e.get("variant") != "working" for e in shown):
                    errors.append(f"{rel_img}: render does not match slim/working")
                elif any(e.get("skeleton_sha256") != manifest.get("skeleton_sha256") for e in shown):
                    errors.append(f"{rel_img}: render skeleton_sha256 does not match dist/slim/working/manifest.json")
                elif rec.get("pose") == "neutral" and working_glb_sha and any(e.get("glb_sha256") != working_glb_sha for e in shown):
                    errors.append(f"{rel_img}: neutral render glb_sha256 does not match dist/slim/working/assembly.glb")

        # 8. Rig238 summary, .blend and .mp4 hash parity.
        rig_sum = extra_dir / "rig/SUMMARY.json"
        if rig_sum.is_file():
            try:
                rd = json.loads(rig_sum.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                errors.append("dist/working/rig/SUMMARY.json cannot be parsed")
            else:
                if rd.get("variant") != "working" or rd.get("parts") != 416:
                    errors.append("dist/working/rig/SUMMARY.json must describe working 416")
                if rd.get("parent_manifest_sha256") != actual_m_sha:
                    errors.append("dist/working/rig/SUMMARY.json parent_manifest_sha256 does not match dist/slim/working/manifest.json")
                if rd.get("check_wired_ok") is not True:
                    errors.append("dist/working/rig/SUMMARY.json check_wired_ok is not true")
                blend_rel = wh_cfg.get("blend")
                if blend_rel and (root / blend_rel).is_file():
                    exp_b = (rd.get("blend") or {}).get("sha256")
                    if exp_b and sha256(root / blend_rel) != exp_b:
                        errors.append(f"{blend_rel} SHA-256 does not match dist/working/rig/SUMMARY.json")
                mp4_rel = (wh_cfg.get("film") or {}).get("file") if isinstance(wh_cfg.get("film"), dict) else None
                if mp4_rel and (root / mp4_rel).is_file():
                    exp_m = (rd.get("mp4") or {}).get("sha256")
                    if exp_m and sha256(root / mp4_rel) != exp_m:
                        errors.append(f"{mp4_rel} SHA-256 does not match dist/working/rig/SUMMARY.json")

        # 9. Grip reports: never ship stale compare236 notes.
        grip_dir = extra_dir / "grip"
        if grip_dir.is_dir():
            for gf in walk(grip_dir):
                if "compare236" in gf.name.lower():
                    errors.append(f"{gf.relative_to(root).as_posix()}: stale compare236 file is forbidden (use matched friction238 mu=0.25)")

    # 10. Separate Revised A2 little-cup trial export (dist/slim/working_little_relief).
    a2_cfg = wh_cfg.get("a2_relief") if isinstance(wh_cfg.get("a2_relief"), dict) else {}
    a2_folder = root / a2_cfg["folder"] if a2_cfg.get("folder") else None
    if a2_folder and a2_folder.exists():
        a2_rel = a2_folder.relative_to(root).as_posix()
        a2_mf_path = a2_folder / "manifest.json"
        a2_fin_path = a2_folder / "finish.json"
        if not a2_mf_path.is_file() or not a2_fin_path.is_file():
            errors.append(f"{a2_rel}: manifest.json and finish.json are both required")
        else:
            try:
                a2_mf = json.loads(a2_mf_path.read_text(encoding="utf-8"))
                a2_fin = json.loads(a2_fin_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                errors.append(f"{a2_rel}: cannot parse manifest.json or finish.json")
            else:
                a2_mf_sha = sha256(a2_mf_path)
                if a2_mf.get("schema") != "hand20.export.v1" or a2_mf.get("variant") != "working_little_relief":
                    errors.append(f"{a2_rel}/manifest.json must be hand20.export.v1 variant='working_little_relief'")
                if a2_mf.get("profile") != config.get("profile") or a2_mf.get("pose") != "neutral" or a2_mf.get("module") != "all":
                    errors.append(f"{a2_rel}/manifest.json must be slim/neutral/all")
                if a2_mf.get("diagnostic") or a2_mf.get("errors"):
                    errors.append(f"{a2_rel}/manifest.json is diagnostic or lists export errors")
                if not a2_mf.get("not_checked"):
                    errors.append(f"{a2_rel}/manifest.json must preserve not_checked disclosures")
                a2_mot = a2_mf.get("motion") or {}
                if a2_mot.get("audited") is not False or a2_mot.get("inherits_motion_pins") is not False:
                    errors.append(f"{a2_rel}/manifest.json must declare motion.audited=false and motion.inherits_motion_pins=false (no stock motion pin borrowing)")
                if (a2_mf.get("derived_from") or {}).get("manifest_sha256") != actual_m_sha:
                    errors.append(f"{a2_rel}/manifest.json derived_from.manifest_sha256 does not match stock 416 manifest.json")
                a2_parts = a2_mf.get("parts") or []
                a2_by_name = {r.get("name"): r for r in a2_parts if isinstance(r, dict) and r.get("name")}
                if len(a2_parts) != 416 or len(a2_by_name) != 416:
                    errors.append(f"{a2_rel}/manifest.json must have exactly 416 unique parts, found {len(a2_parts)}")
                a2_plate = sorted(n for n in a2_by_name if n.startswith("plate_"))
                if a2_plate != sorted(WORKING_A2_CUPS):
                    errors.append(f"{a2_rel}/manifest.json Plate parts must be {sorted(WORKING_A2_CUPS)}, found {a2_plate}")
                for screw_name in WORKING_GUARD_SCREWS:
                    srow = a2_by_name.get(screw_name)
                    if not srow or "M2x8" in json.dumps(srow) or "M2×8" in json.dumps(srow):
                        errors.append(f"{a2_rel}/manifest.json {screw_name} must remain bare M2x6")
                if a2_fin.get("schema") != "hand20.working_finish.v1" or a2_fin.get("variant") != "working_little_relief" or a2_fin.get("parts") != 416:
                    errors.append(f"{a2_rel}/finish.json must be hand20.working_finish.v1 working_little_relief (416 parts)")
                if a2_fin.get("manifest_sha256") != a2_mf_sha:
                    errors.append(f"{a2_rel}/finish.json manifest_sha256 does not match manifest.json")
                if (a2_fin.get("provenance") or {}).get("stock_416_manifest_sha256") != actual_m_sha:
                    errors.append(f"{a2_rel}/finish.json provenance.stock_416_manifest_sha256 does not match stock 416 manifest.json")
                rep = a2_fin.get("replaced") or {}
                if (rep.get("in") or {}).get("name") != "plate_little_dip_cup_relief" or (rep.get("out") or {}).get("name") != "plate_little_dip_cup":
                    errors.append(f"{a2_rel}/finish.json replaced in/out labels must be plate_little_dip_cup_relief replacing plate_little_dip_cup")
                unc = a2_fin.get("unchanged") or {}
                if (unc.get("manifest_rows_identical") != 415 or unc.get("mesh_files_identical") != 415
                        or (unc.get("glb") or {}).get("meshes_identical") != 415):
                    errors.append(f"{a2_rel}/finish.json must verify 415 unchanged parts across manifest, meshes, and GLB")
                for req_a2 in ("assembly.step", "assembly.glb", "bom.csv", "bom_delta.csv", "SHA256SUMS",
                               "parts/plate_little_dip_cup_relief.step", "parts/plate_little_dip_cup_relief.stl",
                               "proof/motion_416.json", "proof/motion_443.json"):
                    if not (a2_folder / req_a2).is_file():
                        errors.append(f"{a2_rel}/{req_a2} is missing")
                a2_sums = a2_folder / "SHA256SUMS"
                if a2_sums.is_file():
                    try:
                        a2_listed = dict(reversed(line.split("  ", 1)) for line in a2_sums.read_text(encoding="utf-8").splitlines() if line.strip())
                    except ValueError:
                        errors.append(f"{a2_rel}/SHA256SUMS is malformed")
                    else:
                        a2_actual = {p.relative_to(a2_folder).as_posix(): sha256(p) for p in walk(a2_folder) if p.is_file() and p.name != "SHA256SUMS"}
                        for name in sorted(a2_listed.keys() | a2_actual.keys()):
                            if a2_listed.get(name) != a2_actual.get(name):
                                state = "not listed" if name not in a2_listed else "missing" if name not in a2_actual else "changed"
                                errors.append(f"{a2_rel}/{name}: {state} vs {a2_rel}/SHA256SUMS")
    return errors


_PRIMARY_EXPORTS = {"mechanism": (412, "bare_manifest_sha256"),
                    "mechanical": (443, "plate_manifest_sha256"),
                    "working": (416, "manifest_sha256")}
_WIRE_BANK = "slim/wiring/shapes.npz"
_WIRE_SUMMARY = "slim/wiring/summary.json"
_WIRE_SOLVERS = ("rod", "routes", "feeds", "wrist_feed", "simulate")


def _read_object(root: Path, path: Path, errors: list[str]) -> dict:
    """Read required lineage without treating absent or corrupt evidence as optional."""
    rel = path.relative_to(root).as_posix()
    try:
        data = json.loads(path.read_bytes())
    except (OSError, ValueError) as exc:
        errors.append(f"{rel}: cannot read R120 L8 evidence ({type(exc).__name__})")
    else:
        if isinstance(data, dict):
            return data
        errors.append(f"{rel}: expected a JSON object")
    return {}


def _check_wire_sources(root: Path, sources: dict, errors: list[str]) -> None:
    """Bind the Plate table and the solve metadata to the files that travel with Slim."""
    summary_path = root / _WIRE_SUMMARY
    summary = _read_object(root, summary_path, errors)
    if not summary_path.is_file() or summary_path.is_symlink() or sha256(summary_path) != ACTIVE_R120L8_SUMMARY_SHA256:
        errors.append(f"{_WIRE_SUMMARY}: missing or changed vs approved R120 L8 solve")
    if summary.get("stamp") != ACTIVE_R120L8_WIRE_STAMP:
        errors.append(f"{_WIRE_SUMMARY}: stamp does not match active R120 L8 wire_stamp")

    # The stamp describes inputs to the solve. The approved bank digest also
    # covers every stored coordinate, even if a replacement carries that stamp.
    if sources.get(_WIRE_BANK) != ACTIVE_R120L8_BANK_SHA256:
        errors.append(f"mechanical/manifest.json: sources_sha256[{_WIRE_BANK}] is not the approved solved bank")
    if sources.get("slim/architecture/profile.json") != ACTIVE_R120L8_PROFILE_SHA256:
        errors.append("mechanical/manifest.json: sources_sha256 does not bind the active R120 L8 profile")
    algorithms = {f"{name}_sha256": sources.get(f"slim/wiring/{name}.py") for name in _WIRE_SOLVERS}
    if summary.get("sources") != {"profile_sha256": ACTIVE_R120L8_PROFILE_SHA256,
                                  "skeleton_sha256": ACTIVE_R120L8_SKELETON_SHA256,
                                  "palm_sha256": sources.get("slim/palm.py")}:
        errors.append(f"{_WIRE_SUMMARY}: sources disagree with the active profile, skeleton or Plate palm")
    solver = summary.get("solver")
    if not isinstance(solver, dict) or solver.get("algorithm_hashes") != algorithms:
        errors.append(f"{_WIRE_SUMMARY}: solver.algorithm_hashes disagree with Plate sources_sha256")
    for rel in (_WIRE_BANK, "slim/architecture/profile.json", "slim/palm.py", "slim/wiring/shapes.py",
                *(f"slim/wiring/{name}.py" for name in _WIRE_SOLVERS)):
        path = root / rel
        if not path.is_file() or path.is_symlink() or sha256(path) != sources.get(rel):
            errors.append(f"{rel}: missing or changed vs mechanical/manifest.json sources_sha256")


def _same_part_value(a, b) -> bool:
    """Match the Working producer's last-digit comparison for JSON values."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same_part_value(a[key], b[key]) for key in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_same_part_value(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        if type(a) not in (int, float) or type(b) not in (int, float):
            return False
        try:
            return math.isfinite(a) and math.isfinite(b) and abs(a - b) <= 1e-6 + 1e-6 * abs(b)
        except OverflowError:
            return False
    return type(a) is type(b) and a == b


def _changed_parent_fields(actual: dict, expected: dict) -> list[str]:
    return sorted(key for key in actual.keys() | expected.keys()
                  if key not in actual or key not in expected
                  or (actual[key] != expected[key] if key == "meta"
                      else not _same_part_value(actual[key], expected[key])))


def _check_primary_lineage(root: Path, variants: Path, manifests: dict, errors: list[str]) -> None:
    """hand20.export.v1 records the solve through Plate and working_hand.v2."""
    proof_path = variants / "working/working_hand.json"
    proof = _read_object(root, proof_path, errors)
    rel = proof_path.relative_to(root).as_posix()
    if (proof.get("schema"), proof.get("variant"), proof.get("pose"), proof.get("parts")) != (
            "hand20.working_hand.v2", "working", "neutral", 416):
        errors.append(f"{rel}: expected a neutral 416-part hand20.working_hand.v2 proof")
    if not _working_counts_ok(proof):
        errors.append(f"{rel}: proof counts must be 412 bare + 4 plate, 0 altered/removed")
    parents = proof.get("parents")
    if not isinstance(parents, dict):
        errors.append(f"{rel}: missing or malformed parents")
        parents = {}
    for field, want in (("skeleton_sha256", ACTIVE_R120L8_SKELETON_SHA256),
                        ("wire_stamp", ACTIVE_R120L8_WIRE_STAMP)):
        if parents.get(field) != want:
            errors.append(f"{rel}: parents.{field} does not match active R120 L8 {want[:16]}")
    if "profile_sha256" in parents and parents["profile_sha256"] != ACTIVE_R120L8_PROFILE_SHA256:
        errors.append(f"{rel}: parents.profile_sha256 does not match active R120 L8")
    if "wire_stamp" in proof and proof["wire_stamp"] != ACTIVE_R120L8_WIRE_STAMP:
        errors.append(f"{rel}: wire_stamp does not match active R120 L8")
    # The bare manifest has no source table. Each export must carry the
    # same 15 moving looms, five palm feeds and five wrist feeds.
    looms = {}
    parts_by_variant = {}
    for variant, (count, field) in _PRIMARY_EXPORTS.items():
        mf = variants / variant / "manifest.json"
        name = mf.relative_to(root).as_posix()
        if variant not in manifests:
            errors.append(f"{name}: missing primary R120 L8 manifest")
            continue
        data = manifests[variant]
        rows = data.get("parts")
        if (data.get("schema"), data.get("variant"), data.get("profile"), data.get("pose"),
                data.get("module")) != ("hand20.export.v1", variant, "slim", "neutral", "all") or (
                data.get("diagnostic") is not False or data.get("errors") != [] or
                not isinstance(rows, list) or len(rows) != count):
            errors.append(f"{name}: expected a complete neutral {count}-part {variant} export")
        if variant != "mechanical" and "sources_sha256" in data:
            errors.append(f"{name}: sources_sha256 belongs to Plate only")
        if isinstance(rows, list):
            by_name = {row["name"]: row for row in rows
                       if isinstance(row, dict) and isinstance(row.get("name"), str)}
            if len(by_name) != count:
                errors.append(f"{name}: expected {count} distinct parts")
            parts_by_variant[variant] = by_name
            looms[variant] = {k: v for k, v in by_name.items() if k.startswith("loom_")}
            if len(looms[variant]) != 25 or any(not re.fullmatch(r"[0-9a-f]{64}", str(row.get("stl_sha256", "")))
                                                for row in looms[variant].values()):
                errors.append(f"{name}: expected 25 loom parts with mesh hashes")
        holder = proof if variant == "working" else parents
        if holder.get(field) != sha256(mf):
            errors.append(f"{rel}: {field} does not match staged {variant}/manifest.json")

    for variant in ("mechanism", "working"):
        if looms.get(variant) != looms.get("mechanical"):
            errors.append(f"{variant}/manifest.json: loom rows differ from Plate")
    if set(parts_by_variant) == set(_PRIMARY_EXPORTS):
        bare = parts_by_variant["mechanism"]
        plate = parts_by_variant["mechanical"]
        working = parts_by_variant["working"]
        expected = dict(bare)
        for cup in WORKING_CUPS:
            if cup not in plate or cup in bare:
                errors.append(f"working/manifest.json: missing or ambiguous Plate parent {cup}")
            else:
                expected[cup] = plate[cup]
        for part in sorted(expected.keys() ^ working.keys()):
            errors.append(f"working/manifest.json: part {part} differs from parent inventory")
        for part in sorted(expected.keys() & working.keys()):
            fields = _changed_parent_fields(working[part], expected[part])
            if fields:
                errors.append(f"working/manifest.json: {part} differs from parent in {', '.join(fields)}")

    sources = manifests.get("mechanical", {}).get("sources_sha256")
    if not isinstance(sources, dict) or not sources or any(
            not isinstance(d, str) or not re.fullmatch(r"[0-9a-f]{64}", d) for d in sources.values()):
        errors.append("mechanical/manifest.json: missing or malformed sources_sha256")
        return
    # Exactly the canonicalization used by tools.working_hand.core.prove().
    table_digest = hashlib.sha256(json.dumps(sources, sort_keys=True).encode()).hexdigest()
    if parents.get("sources_table_sha256") != table_digest:
        errors.append(f"{rel}: parents.sources_table_sha256 does not match Plate sources_sha256")
    _check_wire_sources(root, sources, errors)


def check_r120_only(root: Path, config: dict) -> list[str]:
    """Positively bind active R120 L8 profile/skeleton/manifests/stamps and reject pre-R120/pre-v39 assets."""
    errors: list[str] = []
    dist = root / "dist"
    if not dist.is_dir():
        return []

    # A missing or substituted profile must not turn positive checks off.
    variants_root = root / config.get("variants", "dist/slim")
    prof_path = root / config.get("profile_file", "slim/architecture/profile.json")
    primary = variants_root.is_dir()
    enforce_positive = primary or prof_path.exists()
    if enforce_positive and (not prof_path.is_file() or prof_path.is_symlink()
                             or sha256(prof_path) != ACTIVE_R120L8_PROFILE_SHA256):
        errors.append(f"{prof_path.relative_to(root).as_posix()}: missing or wrong active R120 L8 profile")

    manifests: dict[str, dict] = {}
    for mf in sorted(variants_root.glob("*/manifest.json")):
        rel = mf.relative_to(root).as_posix()
        variant = mf.parent.name
        data = _read_object(root, mf, errors)
        if variant in _PRIMARY_EXPORTS and mf.is_file():
            manifests[variant] = data
        if mf.is_file() and (digest := sha256(mf)) in STALE_WORKING_PARENT_DIGESTS:
            errors.append(f"{rel}: {STALE_WORKING_PARENT_DIGESTS[digest]} (R120 L8 only)")
        for key, forbidden in (("profile_sha256", SUPERSEDED_PRE_R120L8_PROFILES),
                               ("skeleton_sha256", SUPERSEDED_PRE_R120L8_SKELETONS),
                               ("wire_stamp", SUPERSEDED_PRE_R120L8_WIRE_STAMPS)):
            value = str(data.get(key, ""))
            if value in forbidden:
                errors.append(f"{rel}: {forbidden[value]} (R120 L8 only)")
        if enforce_positive and (variant in _PRIMARY_EXPORTS or variant in ("balanced", "organic")):
            if data.get("skeleton_sha256") != ACTIVE_R120L8_SKELETON_SHA256:
                errors.append(f"{rel}: skeleton_sha256 does not match active R120 L8 {ACTIVE_R120L8_SKELETON_SHA256[:12]}")
            if "profile_sha256" in data and data["profile_sha256"] != ACTIVE_R120L8_PROFILE_SHA256:
                errors.append(f"{rel}: profile_sha256 does not match active R120 L8 {ACTIVE_R120L8_PROFILE_SHA256[:12]}")
            if "wire_stamp" in data and data["wire_stamp"] != ACTIVE_R120L8_WIRE_STAMP:
                errors.append(f"{rel}: manifest and active R120 L8 disagree on wire_stamp ({ACTIVE_R120L8_WIRE_STAMP})")
    if primary:
        _check_primary_lineage(root, variants_root, manifests, errors)

    # 2. Scan render sidecars and working proofs for superseded pre-R120-L8 stamps AND positive R120 L8 binding.
    scan_dirs = [dist / "renders", dist / "working/renders", dist / "working/rig", dist / "working"]
    seen_json: set[Path] = set()
    for sdir in scan_dirs:
        if not sdir.is_dir():
            continue
        for jp in sorted(sdir.glob("*.json")):
            if jp in seen_json or not jp.is_file():
                continue
            seen_json.add(jp)
            rel = jp.relative_to(root).as_posix()
            try:
                raw = jp.read_text(encoding="utf-8")
            except OSError:
                continue
            for bad_sha, why in STALE_WORKING_PARENT_DIGESTS.items():
                if bad_sha in raw:
                    errors.append(f"{rel}: references {why} (R120 L8 only)")
            for bad_sha, why in SUPERSEDED_PRE_R120L8_PROFILES.items():
                if bad_sha in raw:
                    errors.append(f"{rel}: references {why} (R120 L8 only)")
            for bad_sha, why in SUPERSEDED_PRE_R120L8_SKELETONS.items():
                if bad_sha in raw:
                    errors.append(f"{rel}: references {why} (R120 L8 only)")
            for bad_st, why in SUPERSEDED_PRE_R120L8_WIRE_STAMPS.items():
                if bad_st in raw:
                    errors.append(f"{rel}: references {why} (R120 L8 only)")
            if enforce_positive:
                try:
                    jdata = json.loads(raw)
                except ValueError:
                    jdata = None
                if isinstance(jdata, dict):
                    if jdata.get("skeleton_sha256") and jdata["skeleton_sha256"] != ACTIVE_R120L8_SKELETON_SHA256:
                        errors.append(f"{rel}: skeleton_sha256 does not match active R120 L8 {ACTIVE_R120L8_SKELETON_SHA256[:12]}")
                    if jdata.get("profile_sha256") and jdata["profile_sha256"] != ACTIVE_R120L8_PROFILE_SHA256:
                        errors.append(f"{rel}: profile_sha256 does not match active R120 L8 {ACTIVE_R120L8_PROFILE_SHA256[:12]}")
                    if "wire_stamp" in jdata and jdata["wire_stamp"] != ACTIVE_R120L8_WIRE_STAMP:
                        errors.append(f"{rel}: wire_stamp {jdata['wire_stamp']!r} != active R120 L8 {ACTIVE_R120L8_WIRE_STAMP!r}")

    # 3. Validate standalone R120 L8 machining STEP & UNPOWERED fit-only yoke surrogate + Kit 8 exclusion.
    yoke_step = dist / "machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step"
    if yoke_step.is_file() and sha256(yoke_step) != ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256:
        errors.append(f"dist/machining/{yoke_step.name}: SHA-256 does not match approved R120 L8 17-4PH H900 STEP ({ACTIVE_R120L8_YOKE_MACHINING_STEP_SHA256[:12]})")
    yoke_stl = dist / "fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl"
    if yoke_stl.is_file() and sha256(yoke_stl) != ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256:
        errors.append(f"dist/fit-only/{yoke_stl.name}: SHA-256 does not match approved UNPOWERED yoke surrogate ({ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256[:12]})")
    kit8_dir = root / config.get("print_library", "dist/print") / "8-slim-powered-parts"
    if kit8_dir.is_dir():
        for kf in walk(kit8_dir):
            if kf.is_file() and (
                sha256(kf) == ACTIVE_R120L8_YOKE_SURROGATE_STL_SHA256
                or "yoke" in kf.name.lower()
                or "unpowered" in kf.name.lower()
            ):
                errors.append(f"{kf.relative_to(root).as_posix()}: UNPOWERED yoke surrogate must NEVER be placed in 8-slim-powered-parts")

    # 4. Reject pre-v39 print libraries (e.g. v37/v38 carrying withdrawn 4b/4d/pre-R120 thumb/tip/glove plates).
    print_mf = root / config.get("print_library", "dist/print") / "MANIFEST.json"
    if print_mf.is_file():
        try:
            pdata = json.loads(print_mf.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pdata = None
        if isinstance(pdata, dict):
            ed = str(pdata.get("edition", ""))
            m_ver = re.search(r"\bv(\d+)\b", ed)
            if m_ver and int(m_ver.group(1)) < 39:
                errors.append(
                    f"{print_mf.relative_to(root).as_posix()}: pre-v39 print library ({ed[:60]!r}) is refused on R120 L8"
                )
            try:
                import library as _lib
                forbidden = _lib.FORBIDDEN_PART_DIGESTS
            except (ImportError, AttributeError):
                errors.append("Cannot verify the historical print exclusions with this reader")
                forbidden = {}
            if forbidden and isinstance(pdata.get("files"), list):
                for row in pdata["files"]:
                    if not isinstance(row, dict):
                        continue  # check_library reports malformed rows
                    d = str(row.get("sha256", ""))
                    if d in forbidden:
                        errors.append(
                            f"{config.get('print_library', 'dist/print')}/{row.get('path')}: forbidden historical part ({forbidden[d]})"
                        )
    # Include the complete library gate here so assemble_stage --skip-build
    # and a relocated release exercise the same authenticated 8c review.
    return errors + check_library(root, config)


def check(root: Path, config: dict, sums=True):
    """Returns (errors, notes). Notes never fail a release."""
    root = root.resolve()
    dist = root / "dist"
    if not (dist / INDEX).is_file():
        return [f"dist/{INDEX} is missing, run build.py"], []
    everything = walk(dist)
    errors = [f"{p.relative_to(root).as_posix()}: symlink, ship the real file"
              for p in everything if p.is_symlink()]
    source_links = config.get("source_links", True)
    broken, linked = check_links(root, dist, source_links)
    errors += broken + check_working_hand(root, config) + check_r120_only(root, config)
    files = [p for p in everything if p.exists()] + outside_files(root, dist, linked)
    faults, notes = check_contents(root, files)
    errors += faults
    is_draft = '<details class="draft">' in (dist / INDEX).read_text(errors="replace")
    if is_draft:
        notes.insert(0, f"dist/{INDEX} is a draft, not a release")
    sc_errors, sc_warnings = check_size_sheets(root, dist, files, config, draft=is_draft)
    errors += sc_errors
    notes += sc_warnings
    # Guides outside dist/ belong to other owners: report their dead links, don't block.
    for guide in (p for p in outside_files(root, dist, linked) if p.suffix.lower() == ".md"):
        for url in MARKDOWN_LINK.findall(guide.read_text(errors="replace")):
            if re.match(r"(https?|mailto):", url):
                continue
            fault = resolve(url, guide, root)[1]
            if fault:
                notes.append(f"{guide.relative_to(root).as_posix()}: its link {url[:80]!r} {fault}")
    if sums and not errors:
        errors += check_sums(root, dist, linked, config)
    return errors, notes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument("--config", type=Path)
    args = parser.parse_args(argv)
    errors, notes = check(args.root, load_config(args.config))
    for note in notes:
        print("note ", note)
    for error in errors:
        print("FAIL ", error)
    print(f"{len(errors)} failures, {len(notes)} notes")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
