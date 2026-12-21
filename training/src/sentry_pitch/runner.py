import copy
import random
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch
from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from rsl_rl.runners import OnPolicyRunner

from .config import json_write, update_run
from .contract import Contract
from .env_cfg import PitchEnv


def ppo_config(config):
    cfg = RslRlOnPolicyRunnerCfg(
        seed=config["seed"],
        num_steps_per_env=config["steps_per_env"],
        max_iterations=config["iterations"],
        save_interval=config["save_interval"],
        logger="tensorboard",
        upload_model=False,
        actor=RslRlModelCfg(
            hidden_dims=(32, 32),
            activation="relu",
            obs_normalization=False,
            distribution_cfg={
                "class_name": "GaussianDistribution",
                "init_std": 0.3,
                "std_type": "log",
            },
        ),
        critic=RslRlModelCfg(hidden_dims=(64, 64), activation="relu", obs_normalization=False),
        algorithm=RslRlPpoAlgorithmCfg(**config["ppo"], normalize_advantage_per_mini_batch=False),
    )
    result = asdict(cfg)
    for field in ("actor", "critic"):
        for key in ("cnn_cfg", "rnn_type", "rnn_hidden_dim", "rnn_num_layers"):
            result[field].pop(key, None)
        if result[field]["distribution_cfg"] is None:
            result[field].pop("distribution_cfg")
    return result


class PitchRunner(OnPolicyRunner):
    def __init__(self, env, config, run):
        self.run = Path(run)
        self.pitch_config = config
        super().__init__(env, ppo_config(config), str(self.run / "mjlab"), str(env.device))
        self.logger.git_status_repos = []  # source hashes are path-scoped in pitch_run.json

    def save(self, path, infos=None):
        state = self.alg.save()
        state["iter"] = self.current_learning_iteration + 1
        state["infos"] = {
            "pitch": {
                "interface": Contract.default().description,
                "robot": self.env.robot,
                "seed": self.pitch_config["seed"],
                "run_id": self.run.name,
            },
            "rng": {
                "python": random.getstate(),
                "numpy": np.random.get_state(),
                "torch": torch.get_rng_state(),
                "cuda": torch.cuda.get_rng_state_all(),
            },
        }
        torch.save(state, path)
        if self.current_learning_iteration and self.current_learning_iteration % 50 == 0:
            from .config import read_config
            from .evaluate_cpu import evaluate
            from .policy import Policy

            config, _ = read_config(name="pitch_eval_suite.yaml")
            config.update(seed=5001, random_episodes=0)
            directory = (
                self.run / "internal_validation" / f"iteration_{self.current_learning_iteration}"
            )
            evaluate(
                self.run / "models/pitch_fixed_base.xml",
                self.env.robot,
                Policy.from_checkpoint(path),
                config,
                directory,
                smoke=True,
            )


def train(run, model_path, robot, config, resume=None):
    random.seed(config["seed"])
    np.random.seed(config["seed"])
    torch.manual_seed(config["seed"])
    torch.set_num_threads(4)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    start_iteration = 0
    state = None
    if resume:
        state = torch.load(resume, map_location="cpu", weights_only=False)
        if state["infos"]["pitch"]["interface"] != Contract.default().description:
            raise ValueError("Resume contract mismatch")
        if state["infos"]["pitch"]["robot"]["calibration"] != robot["calibration"]:
            raise ValueError("Resume calibration mismatch")
        start_iteration = int(state["iter"])
    env = PitchEnv(model_path, robot, config, start_iteration=start_iteration)
    runner = PitchRunner(env, config, run)
    if state is not None:
        # New run, explicit checkpoint, optimizer restored; physical episodes restart.
        runner.alg.load(state, load_cfg=None, strict=True)
        runner.current_learning_iteration = start_iteration
        update_run(
            run,
            parent_checkpoint=str(Path(resume).resolve()),
            parent_run_id=state["infos"]["pitch"]["run_id"],
            resume_semantics="optimizer/policy restored, new seeded episodes",
        )
    env.iteration_offset = start_iteration
    started = time.monotonic()
    update_run(run, status="training", config=copy.deepcopy(config))
    try:
        runner.learn(config["iterations"], init_at_random_ep_len=False)
    except BaseException as error:
        update_run(run, status="failed", error=str(error))
        raise
    elapsed = time.monotonic() - started
    checkpoint = Path(run) / "mjlab" / f"model_{runner.current_learning_iteration}.pt"
    result = {
        "checkpoint": str(checkpoint),
        "iterations": config["iterations"],
        "transitions": config["iterations"] * config["num_envs"] * config["steps_per_env"],
        "elapsed_s": elapsed,
        "peak_gpu_bytes": torch.cuda.max_memory_allocated(),
        "status": "candidate",
        "adopted": False,
    }
    json_write(Path(run) / "pitch_training.json", result)
    update_run(run, status="candidate", training=result)
    return result
