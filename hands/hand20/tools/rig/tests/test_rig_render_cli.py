"""Exercise only argument validation and dry-run ranges. No renderer or GPU queue."""
import subprocess
import sys
from pathlib import Path

import pytest

RIG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(RIG), str(RIG / "cinema")]
import mp4_verify  # noqa: E402
import staged_motion  # noqa: E402


def test_guard_must_be_named_before_planning(monkeypatch, tmp_path, capsys):
    path = tmp_path / "plan.json"
    monkeypatch.setattr(sys, "argv", ["staged_motion.py", "--project", ".", "--out", str(path)])
    with pytest.raises(SystemExit) as err:
        staged_motion.main()
    assert err.value.code == 2 and "--guard" in capsys.readouterr().err and not path.exists()


def test_verifier_needs_explicit_frame_count(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["mp4_verify.py", "unopened.mp4"])
    with pytest.raises(SystemExit) as err:
        mp4_verify.main()
    assert err.value.code == 2 and "--frame-count" in capsys.readouterr().err


def test_numbered_frames_rejects_missing_stale_and_nonconsecutive(tmp_path):
    for i in (1, 2, 3):
        (tmp_path / f"{i:04d}.png").touch()
    assert len(mp4_verify.numbered_frames(tmp_path, 3)) == 3
    for n in (2, 4):
        with pytest.raises(ValueError, match="consecutive"):
            mp4_verify.numbered_frames(tmp_path, n)
    (tmp_path / "0002.png").rename(tmp_path / "0004.png")
    with pytest.raises(ValueError, match="consecutive"):
        mp4_verify.numbered_frames(tmp_path, 3)
    with pytest.raises(ValueError, match="consecutive"):
        mp4_verify.numbered_frames(tmp_path / "none", 3)


@pytest.mark.parametrize("count", [None, 64, 65, 380, 385])
def test_batches_cover_only_the_requested_frames(count):
    cmd = ["bash", str(RIG / "cinema" / "render_motion81.sh"), "--ranges"]
    if count is not None:
        cmd.append(str(count))
    output = subprocess.run(cmd, check=True, timeout=5, text=True, capture_output=True)
    spans = [tuple(map(int, line.split())) for line in output.stdout.splitlines()]
    assert [f for a, b in spans for f in range(a, b + 1)] == list(range(1, (count or 380) + 1))
    assert all(0 <= b - a < 64 for a, b in spans)
    if count in (None, 380):
        assert len(spans) == 6 and spans[-1] == (321, 380)
