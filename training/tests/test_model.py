import numpy as np

from sentry_pitch.config import robot_config
from sentry_pitch.model import build_model, preflight


def test_public_model_has_correct_coordinates_and_real_dynamics(tmp_path):
    robot = robot_config()
    path, metadata = build_model(robot, tmp_path)
    report = preflight(path, robot)
    assert report["passed"]
    assert metadata["calibration"]["hardware_verified"] is False
    assert np.isfinite(report["effective_inertia_kg_m2"])
    assert report["effective_inertia_kg_m2"] > 0
    assert report["max_fixed_motion_rad"] < 0.001


def test_robot_config_cannot_silently_change_frozen_policy_period(tmp_path):
    import pytest

    robot = robot_config()
    robot["dt_s"] = 0.002
    with pytest.raises(ValueError, match="1 ms"):
        build_model(robot, tmp_path)
