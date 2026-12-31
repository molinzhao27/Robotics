from pathlib import Path
from hashlib import sha256
from tempfile import TemporaryDirectory
import unittest

from tools.release import check_canonical_proofs as c


class ByteAuditTests(unittest.TestCase):
    def test_checksum_index_rejects_bad_records(self):
        good = "a" * 64
        self.assertEqual(c.checksum_index(f"{good}  x/file\n".encode(), 1), {"x/file": good})
        for raw, count in [
            (f"{good}  ../x\n".encode(), 1),
            (f"{good}  /x\n".encode(), 1),
            (f"{good}  x\\y\n".encode(), 1),
            (f"{good}  x\n{good}  x\n".encode(), 2),
            (b"not-a-sha  x\n", 1),
            (f"{good}  x\n".encode(), 2),
        ]:
            with self.subTest(raw=raw, count=count), self.assertRaises(ValueError):
                c.checksum_index(raw, count)

    def test_json_rejects_duplicates_and_nonfinite(self):
        for raw in [b'{"x":0,"x":1}', b'{"x":NaN}', b'{"x":1e999}', b'[]']:
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                c.json_object(raw)

    def test_digest_table_coverage_and_paths(self):
        for value in [None, {}, {"../a": "b" * 64}, {"a": "b" * 63}]:
            with self.subTest(value=value), self.assertRaises(ValueError):
                c.digest_table(value, 1)

    def test_raw_bytes_and_conflicting_pin(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            raw = b"correct\r\nraw\xff"
            p = root / "original"
            p.write_bytes(raw)
            valid = sha256(raw).hexdigest()
            audit = c.Audit(root)
            self.assertEqual(audit.pinned("original", valid), raw)
            with self.assertRaisesRegex(ValueError, "conflicting"):
                audit.pinned("original", "0" * 64)
            p.write_bytes(raw + b"\n")
            with self.assertRaisesRegex(ValueError, "changed"):
                audit.pinned("original", valid)
            p.unlink()
            with self.assertRaisesRegex(ValueError, "missing"):
                c.Audit(root).pinned("original", valid)

    def test_refuse_symlinks_and_traversal(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            p = root / "real"
            p.write_bytes(b"x")
            (root / "link").symlink_to(p)
            audit = c.Audit(root)
            for path in ["link", "../real", str(p)]:
                with self.subTest(path=path), self.assertRaises(ValueError):
                    audit.pinned(path, sha256(b"x").hexdigest())

    def test_cover_restore_preserves_bytes(self):
        raw = b"a\r\nchanged\nlast"
        self.assertEqual(c.restore(raw, [[1, 2, "old\n"]]), b"a\r\nold\nlast")
        for edits in [[[0, 99, ""]], [[1, 2, ""], [1, 3, ""]], [[False, 1, ""]]]:
            with self.subTest(edits=edits), self.assertRaises(ValueError):
                c.restore(raw, edits)

    def test_kernel_virtual_hash(self):
        lines = ["numpy==2", "cadquery==2", "trimesh==5", "cadquery-ocp==7"]
        expected = sha256("\n".join(sorted(lines)).encode()).hexdigest()
        self.assertEqual(c.kernel_sha(("\n".join(reversed(lines)) + "\npytest==9\n").encode()), expected)
        with self.assertRaises(ValueError):
            c.kernel_sha(("\n".join(lines + [lines[0]])).encode())


if __name__ == "__main__":
    unittest.main()
