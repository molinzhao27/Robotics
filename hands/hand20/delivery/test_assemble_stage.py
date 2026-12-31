"""Unit tests & negative controls for delivery/assemble_stage.py (zero host paths)."""
from __future__ import annotations

import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import assemble_stage as asm  # noqa: E402
from test_delivery import release  # noqa: E402


class TestAssembleStage(unittest.TestCase):
    def _make_fake_base_and_dist(self, root: Path):
        base = root / "base_hand20"
        (base / "delivery").mkdir(parents=True)
        (base / "delivery/build.py").write_text("# stub\n", encoding="utf-8")
        (base / "docs/size-check").mkdir(parents=True)
        (base / "docs/size-check/widths.json").write_text('{"status":"final"}\n', encoding="utf-8")

        release(base)
        sdist = root / "start_dist"
        (base / "dist").rename(sdist)
        return base, sdist

    def test_refuses_existing_stage_out(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            base, sdist = self._make_fake_base_and_dist(t)
            stage = t / "stage"
            stage.mkdir()
            rc = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--starting-dist", str(sdist),
                "--stage-out", str(stage),
                "--skip-build",
            ]))
            self.assertEqual(rc, 2)

    def test_copy_not_hardlink_and_preserves_manifests(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            base, sdist = self._make_fake_base_and_dist(t)
            stage = t / "stage_fresh"
            rc = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--starting-dist", str(sdist),
                "--stage-out", str(stage),
                "--skip-build",
            ]))
            self.assertEqual(rc, 0)
            src_m = sdist / "slim/working/manifest.json"
            dst_m = stage / "dist/slim/working/manifest.json"
            self.assertEqual(asm.sha256(src_m), asm.sha256(dst_m))
            # Must NOT be a hardlink (distinct inode)
            self.assertNotEqual(os.stat(src_m).st_ino, os.stat(dst_m).st_ino)

    def test_refuses_render_without_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            base, sdist = self._make_fake_base_and_dist(t)
            rdir = t / "bad_renders"
            rdir.mkdir()
            (rdir / "slim_balanced_hero_portrait.png").write_bytes(b"\x89PNG\r\n\x1a\n")
            with self.assertRaises(ValueError):
                asm.overlay_renders(rdir, t / "out_renders")

    def test_accepts_render_with_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            rdir = t / "good_renders"
            rdir.mkdir()
            (rdir / "slim_balanced_hero_portrait.png").write_bytes(b"\x89PNG\r\n\x1a\n")
            (rdir / "slim_balanced_hero_portrait.json").write_text('{"schema":"hand20.render.v1"}\n', encoding="utf-8")
            out = t / "out_renders"
            n = asm.overlay_renders(rdir, out)
            self.assertEqual(n, 1)
            self.assertTrue((out / "slim_balanced_hero_portrait.png").is_file())
            self.assertTrue((out / "slim_balanced_hero_portrait.json").is_file())

    def test_fresh_r120_stage_without_starting_dist_and_rejects_old_stamps(self):
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            base, sdist = self._make_fake_base_and_dist(t)
            wdir = sdist / "slim/working"
            parents = ["--mechanism-dir", str(sdist / "slim/mechanism"),
                       "--mechanical-dir", str(sdist / "slim/mechanical")]
            stage_ok = t / "stage_r120_ok"
            rc_ok = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--stage-out", str(stage_ok),
                *parents,
                "--working-dir", str(wdir),
                "--engineering-handoff",
                "--skip-build",
            ]))
            self.assertEqual(rc_ok, 0)
            self.assertTrue((stage_ok / "dist/slim/working/manifest.json").is_file())

            # Negative 1: pre-R120-L8 profile_sha256 / wire_stamp must be rejected at stage time.
            bad_wdir = t / "old_working"
            bad_wdir.mkdir()
            (bad_wdir / "manifest.json").write_text(
                '{"variant":"working","profile_sha256":"ece28c7a6544778cd8ac1f73fe6442ad8ed321ced54e6c809fa430fd55c2b26b","wire_stamp":"d2f6a8dfe4da8a88"}\n',
                encoding="utf-8",
            )
            rc_bad = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--stage-out", str(t / "stage_bad_stamp"),
                *parents,
                "--working-dir", str(bad_wdir),
                "--skip-build",
            ]))
            self.assertEqual(rc_bad, 1)

            # Removing evidence must fail even when the page build is deferred.
            bad_bank = t / "changed"
            shutil.copytree(base / "slim/wiring", bad_bank / "slim/wiring")
            (bad_bank / "slim/wiring/shapes.npz").write_bytes(b"untrusted")
            rc_bank = asm.assemble(asm.parse_args([
                "--base-hand20", str(base), "--stage-out", str(t / "stage_bad_bank"),
                *parents, "--working-dir", str(wdir), "--source-overlay", str(bad_bank),
                "--skip-build",
            ]))
            self.assertEqual(rc_bank, 1)

            # Negative 2: pre-v39 print library must be rejected at stage time.
            bad_print = t / "old_print_v38"
            bad_print.mkdir()
            (bad_print / "MANIFEST.json").write_text('{"edition":"v38 (old)"}\n', encoding="utf-8")
            rc_p = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--stage-out", str(t / "stage_bad_print"),
                "--print-dir", str(bad_print),
                "--skip-build",
            ]))
            self.assertEqual(rc_p, 1)

            # Negative 3: tampered yoke machining STEP SHA-256 must fail closed at stage time.
            bad_yoke = t / "bad_yoke.step"
            bad_yoke.write_text("ISO-10303-21;\n/* tampered */\nEND-ISO-10303-21;\n", encoding="utf-8")
            rc_y = asm.assemble(asm.parse_args([
                "--base-hand20", str(base),
                "--stage-out", str(t / "stage_bad_yoke"),
                "--yoke-machining-step", str(bad_yoke),
                "--skip-build",
            ]))
            self.assertEqual(rc_y, 1)


if __name__ == "__main__":
    unittest.main()
