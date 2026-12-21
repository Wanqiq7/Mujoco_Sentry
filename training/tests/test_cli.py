import os
import subprocess
import sys


def test_help_uses_no_gpu_or_optional_integration(tmp_path):
    environment = os.environ.copy()
    environment["CUDA_VISIBLE_DEVICES"] = ""
    result = subprocess.run(
        [sys.executable, "-m", "sentry_pitch.cli", "--help"],
        cwd=tmp_path,
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "validate-cpp" in result.stdout
    assert "Warp" not in result.stdout


def test_clean_rejects_foreign_directory(tmp_path):
    (tmp_path / "pitch_run.json").write_text("{}")
    sentinel = tmp_path / "navigation-output"
    sentinel.write_text("keep")
    result = subprocess.run(
        [sys.executable, "-m", "sentry_pitch.cli", "clean", "--run", str(tmp_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode != 0
    assert sentinel.read_text() == "keep"
