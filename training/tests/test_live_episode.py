import numpy as np
import pytest

from sentry_pitch.config import robot_config
from sentry_pitch.model import build_model


def test_live_steps_preserve_existing_cpu_trajectory_and_reset(tmp_path):
    from sentry_pitch.evaluate_cpu import CpuEpisode

    robot = robot_config()
    model, _ = build_model(robot, tmp_path)
    case = {"name": "hold", "kind": "hold", "mode": "none", "seed": 7, "target": 0.1}
    episode = CpuEpisode(model, robot, lambda raw: 1.0, case, 0.2)
    while not episode.finished:
        episode.step()
    _, rows = episode.result()
    # Recorded from the original batch CPU evaluator before adding live stepping.
    assert rows.shape == (200, 19)
    np.testing.assert_allclose(
        rows[-1, [0, 1, 2, 6, 7, 9, 10]],
        [
            0.199,
            0.09999987593562523,
            0.0008111934297779429,
            1,
            1,
            0.004337247263486312,
            0.000811404115293124,
        ],
        atol=1e-10,
        rtol=1e-8,
    )
    assert rows[0, 18] == 0.0
    assert np.all(rows[1:, 18] == 1.0)
    episode.reset()
    assert episode.data.time == 0
    assert not episode.finished
    while not episode.finished:
        episode.step()
    np.testing.assert_array_equal(episode.result()[1], rows)


def test_live_episode_stops_without_applying_invalid_policy_output(tmp_path):
    from sentry_pitch.evaluate_cpu import CpuEpisode

    robot = robot_config()
    model, _ = build_model(robot, tmp_path)
    case = {"name": "hold", "kind": "hold", "mode": "full", "seed": 7, "target": 0.1}
    episode = CpuEpisode(model, robot, lambda raw: float("nan"), case, 0.2)
    assert episode.step() is None
    assert episode.finished
    assert episode.failure == "invalid_command"
    assert episode.data.time == 0
    assert episode.previous == 0
    assert episode.step() is None
    metrics, rows = episode.result()
    assert metrics["failure"] == "invalid_command"
    assert rows.shape == (0, 19)
    with pytest.raises(ValueError, match="duration"):
        CpuEpisode(model, robot, lambda raw: 0.0, case, float("nan"))


def test_final_physical_tick_cannot_finish_with_unreported_overspeed(tmp_path):
    from sentry_pitch.evaluate_cpu import CpuEpisode

    robot = robot_config()
    model, _ = build_model(robot, tmp_path)
    case = {"name": "hold", "kind": "hold", "mode": "none", "seed": 7, "target": 0.0}
    run = CpuEpisode(model, robot, lambda raw: -2.0, case, 0.022)
    while not run.finished:
        run.step()
    assert run.failure == "overspeed"
    assert run.result()[0]["failure"] == "overspeed"
    assert len(run.rows) == 22
