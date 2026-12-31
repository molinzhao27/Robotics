"""Small streaming regression tests. No production Blender file is loaded into memory."""
from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402


def compress(data: bytes) -> bytes:
    try:
        from compression import zstd
    except ImportError:
        executable = shutil.which("zstd")
        if not executable:
            raise RuntimeError("zstd tests require Python 3.14+ or the zstd command")
        return subprocess.run([executable, "--single-thread", "-q", "-c"], input=data,
                              stdout=subprocess.PIPE, check=True, timeout=30).stdout
    return zstd.compress(data)


class StreamTests(unittest.TestCase):
    def test_all_boundaries_agree_with_original_byte_scan(self):
        samples = [
            b"/" + b"Users/local/project", b"/" + b"home/local/asset",
            b"C:" + b"\\Users\\local", b"C:" + b"\\\\Users\\\\local",
            b"/private/" + b"var/", b"/private/" + b"tmp/", b"/var/" + b"folders/",
            b"/Volumes/" + b"Disk", b"~/" + b".cache/", b"~/" + b"Desktop/",
            b"~/" + b"Documents/", b"~/" + b"Downloads/", b".cache/" + b"hand20",
            b"file:///" + b"asset", b"/" + b"Users/Shared/example", b"/" + b"Users/SharedX",
            b"a/" + b"home/local/file", b"x/" + b"Users/local", b".)" + b"no paths",
            b"_" + b"C:" + b"\\Users\\local", b"abc/Volumes/" + b"disk",
            b"/home/" + b"a" * 360 + b"/file", b"/home/" + b"a" * 360 + b" ",
            b"x/home/" + b"a" * 360 + b"/file",
        ]
        for value in samples:
            data = b" " * 150 + value + b"\0" * 200
            expected = sorted({label for label, hint, regex in check.LEAKS if hint in data and regex.search(data)})
            for at in range(147, 151 + len(value)):
                self.assertEqual(check._stream_leaks([data[:at], data[at:]]), expected, at)
            for size in (1, 19, 63, 128, 199):
                parts = (data[i:i + size] for i in range(0, len(data), size))
                self.assertEqual(check._stream_leaks(parts), expected, size)

    def test_blend_streams_and_frame_boundaries(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            path = root / "sample.blend"
            # Split the marker across a decoder block and two frames. Splitting
            # later can leave a real home-path token in the compressed bytes.
            prefix = b"BLENDER" + b" " * (check._SCAN_BLOCK - 7 - 3) + b"/Us"
            clean = compress(prefix) + compress(b"ers/Shared/example")
            path.write_bytes(clean)
            self.assertEqual(check.check_contents(root, [path]), ([], []))
            private = compress(prefix) + compress(b"ers/Shape/example")
            path.write_bytes(private)
            errors, notes = check.check_contents(root, [path])
            self.assertEqual(notes, [])
            self.assertIn("sample.blend (zstd): private path (home folder)", errors)
            self.assertNotIn("example", " ".join(errors))
            path.write_bytes(prefix + b"ers/Shape/example")
            self.assertEqual(check.check_contents(root, [path]), (["sample.blend: private path (home folder)"], []))

    def test_bad_or_partial_frame_cannot_pass(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            path = root / "invalid.blend"
            valid = compress(b"BLENDER" * 64)
            for content in (valid[:4], valid[:-1], valid + valid[:5], valid + b"trailing invalid data",
                            valid[:4] + b"\xff" * 16):
                path.write_bytes(content)
                errors, _ = check.check_contents(root, [path])
                self.assertTrue(any("zstd" in error for error in errors), errors)

    def test_decoder_limits_output_blocks(self):
        raw = b"X" * (2 * check._SCAN_BLOCK + 39)
        with tempfile.TemporaryFile() as encoded:
            encoded.write(compress(raw))
            encoded.seek(0)
            sizes = [len(b) for b in check._zstd_blocks(encoded)]
        self.assertEqual(sum(sizes), len(raw))
        self.assertLessEqual(max(sizes), check._SCAN_BLOCK)


if __name__ == "__main__":
    unittest.main()
