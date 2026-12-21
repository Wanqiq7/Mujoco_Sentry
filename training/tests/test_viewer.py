import json
import math
import os
import subprocess
import sys
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from sentry_pitch.config import OUTPUT, robot_config
from sentry_pitch.contract import Contract


def make_checkpoint(run):
    checkpoint = run / "mjlab/model_0.pt"
    checkpoint.parent.mkdir(parents=True)
    (checkpoint.parent.parent / "pitch_run.json").write_text("{}")
    actor = {}
    for index, (inputs, outputs) in zip((0, 2, 4), ((8, 32), (32, 32), (32, 1))):
        actor[f"mlp.{index}.weight"] = torch.zeros(outputs, inputs)
        actor[f"mlp.{index}.bias"] = torch.zeros(outputs)
    actor["mlp.4.bias"][0] = 0.5
    torch.save(
        {
            "actor_state_dict": actor,
            "iter": 1,
            "infos": {
                "pitch": {
                    "interface": Contract.default().description,
                    "robot": robot_config(),
                    "run_id": "test",
                    "seed": 1,
                }
            },
        },
        checkpoint,
    )
    return checkpoint


@pytest.fixture
def checkpoint():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix="test-viewer-", dir=OUTPUT) as run:
        yield make_checkpoint(Path(run))


def test_play_cli_runs_without_display_and_keeps_outputs_in_its_run(tmp_path, checkpoint):
    environment = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY")}
    environment["CUDA_VISIBLE_DEVICES"] = ""
    command = [
        sys.executable,
        "-m",
        "sentry_pitch.cli",
        "play",
        "--checkpoint",
        str(checkpoint),
        "--headless",
        "--case",
        "hold_10",
        "--duration",
        "0.025",
    ]
    result = subprocess.run(
        command,
        env=environment,
        cwd=tmp_path,
        text=True,
        capture_output=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "Warp" not in result.stdout
    directories = list((checkpoint.parent.parent / "play").iterdir())
    assert len(directories) == 1
    report = json.loads((directories[0] / "pitch_play.json").read_text())
    assert report["formal_acceptance"] is False
    assert report["adopted"] is False
    assert report["episodes"][0]["steps"] == 25
    assert report["case"]["target"] == math.radians(10)
    rows = np.genfromtxt(directories[0] / "episode_000.csv", delimiter=",", skip_header=1)
    assert rows.shape == (25, 19)
    assert np.all(rows[:, 6] == 1)
    rejected = subprocess.run(
        command + ["--loop"],
        env=environment,
        cwd=tmp_path,
        text=True,
        capture_output=True,
        timeout=30,
        check=False,
    )
    assert rejected.returncode != 0
    assert "cannot loop" in rejected.stderr
    assert list((checkpoint.parent.parent / "play").iterdir()) == directories


def test_play_rejects_external_runs_and_symlinked_outputs(tmp_path, checkpoint):
    external = make_checkpoint(tmp_path / "external")
    command = [sys.executable, "-m", "sentry_pitch.cli", "play", "--headless", "--checkpoint"]
    rejected = subprocess.run(
        command + [str(external)], capture_output=True, text=True, check=False
    )
    assert rejected.returncode != 0
    assert "this training workspace" in rejected.stderr
    assert not (external.parent.parent / "play").exists()
    redirected = tmp_path / "redirected"
    redirected.mkdir()
    (checkpoint.parent.parent / "play").symlink_to(redirected, target_is_directory=True)
    rejected = subprocess.run(
        command + [str(checkpoint)], capture_output=True, text=True, check=False
    )
    assert rejected.returncode != 0
    assert "must not be a symlink" in rejected.stderr
    assert not list(redirected.iterdir())


def test_display_shows_current_physics_time_and_angles(monkeypatch, checkpoint):
    import mujoco.viewer

    from sentry_pitch import viewer
    from sentry_pitch.cli import parser
    from sentry_pitch.model import sensor_truth

    frames = []
    scenes = []

    def launch(model, data, **kwargs):
        scenes.append(mujoco.MjvScene(model, maxgeom=2))
        return SimpleNamespace(
            cam=SimpleNamespace(lookat=np.zeros(3)),
            lock=nullcontext,
            user_scn=scenes[-1],
            viewport=None,
            is_running=lambda: not frames,
            set_texts=lambda text: frames.append((text[2], sensor_truth(model, data, robot)[0])),
            sync=lambda **kwargs: None,
            close=lambda: None,
        )

    robot = robot_config()
    monkeypatch.setenv("DISPLAY", ":test")
    monkeypatch.setattr(mujoco.viewer, "launch_passive", launch)
    clock = iter([0.0, 0.1, 0.1])
    monkeypatch.setattr(
        viewer, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None)
    )
    args = parser().parse_args(["play", "--checkpoint", str(checkpoint), "--case", "hold_5"])
    viewer.play(args)
    overlay, actual = frames[0]
    # At 100 ms the symmetric 200 ms move from 0 to 5 degrees is halfway done.
    assert "t 0.100 s" in overlay
    assert "reference +2.500 deg" in overlay
    assert f"actual {math.degrees(actual):+.3f} deg" in overlay
    # Two close angles still need separately visible markers.
    assert scenes[0].ngeom == 2
    reference, measured = scenes[0].geoms
    assert np.linalg.norm(reference.pos - measured.pos) > 0.01


@pytest.mark.parametrize(
    ("paused", "rate", "frames", "expected_steps", "terminal_fault"),
    [
        (False, 1, [(1.0, "")], [1000], False),
        (True, 8, [(1.0, "P"), (0.125, "")], [1000], False),
        (
            True,
            1,
            [(1, "P"), (0.01, ""), (0.5, "P"), (0.1, "NN"), (0.1, "RN"), (0.1, "NR")],
            [12, 2, 0],
            False,
        ),
        (False, 1, [(0.022, ""), (0.1, "")], [22], True),
        (False, 1, [(0.022, ""), (0.1, "RN")], [22, 1], True),
    ],
)
def test_play_preserves_clock_rate_and_ordered_controls(
    monkeypatch, checkpoint, paused, rate, frames, expected_steps, terminal_fault
):
    from sentry_pitch import viewer

    # Stub only the external desktop and clock. Real policy, model, playback,
    # recording and reset paths execute through the public play entry point.
    clock = [0.0]
    schedule = iter(frames)
    if terminal_fault:
        state = torch.load(checkpoint, weights_only=False)
        state["actor_state_dict"]["mlp.4.bias"][0] = -1
        torch.save(state, checkpoint)

    class Window:
        def __init__(self, episode, keys):
            self.keys = keys

        def is_running(self):
            frame = next(schedule, None)
            if frame is None:
                return False
            elapsed, keys = frame
            clock[0] += elapsed
            for key in keys:
                self.keys.put(ord(key))
            return True

        def draw(self, *args):
            pass

        def close(self):
            pass

    monkeypatch.setattr(viewer, "DesktopViewer", Window)
    monkeypatch.setattr(
        viewer, "time", SimpleNamespace(monotonic=lambda: clock[0], sleep=lambda _: None)
    )
    report = viewer.play(
        SimpleNamespace(
            checkpoint=checkpoint,
            robot_config=None,
            robot_assets=None,
            case="hold_0",
            duration=0.022 if terminal_fault else 3.0,
            rate=rate,
            fps=1,
            headless=False,
            paused=paused,
            loop=terminal_fault,
        )
    )
    assert [episode["steps"] for episode in report["episodes"]] == expected_steps
    if terminal_fault:
        assert report["episodes"][0]["failure"] == "overspeed"
        assert report["episodes"][0]["end_reason"] == "fault"
        if len(expected_steps) > 1:
            assert report["episodes"][1]["failure"] is None
            assert report["episodes"][1]["end_reason"] == "closed"
    else:
        assert all(episode["failure"] is None for episode in report["episodes"])
    if not terminal_fault and len(expected_steps) > 1:
        assert [x["end_reason"] for x in report["episodes"]] == ["reset", "reset", "closed"]
        events = json.loads((Path(report["directory"]) / "controls.json").read_text())
        np.testing.assert_allclose(
            [x["simulation_time_s"] for x in events], [0, 0.01, 0.01, 0.011, 0.012, 0, 0.001, 0.002]
        )
