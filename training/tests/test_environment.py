import pytest
import torch

from sentry_pitch.config import read_config, robot_config
from sentry_pitch.model import build_model


@pytest.mark.skipif(not torch.cuda.is_available(), reason="GPU rollout test requires CUDA")
def test_command_history_reset_and_sensor_only_delay(tmp_path):
    from sentry_pitch.env_cfg import PitchEnv

    robot = robot_config()
    cfg, _ = read_config(name="pitch_train_nominal.yaml")
    cfg["num_envs"] = 4
    model, _ = build_model(robot, tmp_path)
    env = PitchEnv(model, robot, cfg)
    assert torch.equal(env.get_observations()["actor"][:, 7], torch.zeros(4, device=env.device))
    obs, _, _, _ = env.step(torch.full((4, 1), 7.0, device=env.device))
    assert torch.all(obs["actor"][:, 7] == 1)
    assert torch.all(env.command == 2)
    env.sensor_delay[:] = 2
    env.sensor_queue[:, 2] = torch.tensor([0.2, 0.1, 0.3, 0.4], device=env.device)
    raw = env.get_observations()["actor"] * env.scale + env.offset
    torch.testing.assert_close(raw[:, 0], torch.full((4,), 0.2, device=env.device))
    torch.testing.assert_close(raw[:, 4], env.commands.get()[:, 0] - 0.2)
    env.reset(env.indices)
    assert torch.all(env.command_queue == 0)
    assert torch.all(env.command == 0)
    assert torch.equal(env.sensor_queue[:, 0], env.sensor_queue[:, 2])
    invalid = torch.full((4, 1), float("nan"), device=env.device)
    _, reward, done, _ = env.step(invalid)
    assert torch.all(done == 1)
    assert torch.all(reward < -4.9)  # -5 is a single failure, not -0.005
    assert torch.all(env.command == 0)
