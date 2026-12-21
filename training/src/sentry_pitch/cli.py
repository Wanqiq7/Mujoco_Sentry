"""Core commands resolve no firmware or navigation dependencies at import time."""

import argparse
import json
from pathlib import Path

import yaml

from .config import (
    create_run,
    json_write,
    read_config,
    robot_config,
    run_for_checkpoint,
    unique_dir,
    update_run,
)


def parser():
    result = argparse.ArgumentParser(
        prog="sentry-pitch", description="Independent Pitch PPO and deployment validation"
    )
    commands = result.add_subparsers(dest="command", required=True)
    for name in (
        "preflight",
        "compare-dynamics",
        "compare-policy",
        "smoke",
        "train",
        "evaluate",
        "export",
        "validate-cpp",
        "play",
    ):
        p = commands.add_parser(name)
        p.add_argument("--robot-assets", type=Path)
        p.add_argument("--robot-config", type=Path)
        if name in ("preflight", "compare-dynamics", "smoke", "train"):
            p.add_argument("--seed", type=int, default=1)
        if name in ("smoke", "train"):
            p.add_argument("--train-config", type=Path)
            p.add_argument("--num-envs", type=int)
        if name == "smoke":
            p.add_argument("--steps", type=int, default=128)
        if name == "train":
            p.add_argument("--iterations", type=int)
            p.add_argument("--resume-checkpoint", type=Path)
        if name in ("evaluate", "export", "compare-policy", "play"):
            p.add_argument("--checkpoint", type=Path, required=True)
        if name in ("evaluate", "validate-cpp"):
            p.add_argument("--eval-config", type=Path)
            p.add_argument("--smoke", action="store_true")
        if name == "validate-cpp":
            p.add_argument("--firmware-root", type=Path, required=True)
            p.add_argument("--policy", type=Path, required=True)
        if name == "play":
            p.add_argument(
                "--case", default="sweep", help="Evaluation case, e.g. hold_10, sine, random_056"
            )
            p.add_argument(
                "--duration", type=float, default=10.0, help="Simulated seconds per episode"
            )
            p.add_argument(
                "--rate", type=float, default=1.0, help="Initial real-time speed, 0.125 to 8"
            )
            p.add_argument("--fps", type=int, default=60, help="Viewer refresh rate, 1 to 120")
            p.add_argument(
                "--loop", action="store_true", help="Repeat completed episodes, never faults"
            )
            p.add_argument(
                "--paused", action="store_true", help="Open paused; P resumes and N steps"
            )
            p.add_argument(
                "--headless", action="store_true", help="Check the same episode without a display"
            )
    p = commands.add_parser("validate-simulator")
    p.add_argument("--sim-executable", type=Path, required=True)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("arguments", nargs=argparse.REMAINDER)
    p = commands.add_parser("clean")
    p.add_argument("--run", type=Path, required=True)
    p = commands.add_parser("adopt")
    p.add_argument("--policy", type=Path, required=True)
    p.add_argument("--firmware-root", type=Path, required=True)
    for name in ("cpu", "cpp", "dynamics", "arm"):
        p.add_argument(f"--{name}-report", type=Path, required=True)
    p.add_argument(
        "--apply", action="store_true", help="Copy an accepted model; otherwise only inspect gates"
    )
    return result


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command == "play":
        from .viewer import play

        print(json.dumps(play(args), indent=2))
        return
    if args.command == "adopt":
        from .adopt import adopt

        print(json.dumps(adopt(args), indent=2))
        return
    if args.command == "clean":
        import shutil

        from .config import OUTPUT

        path = args.run.resolve(strict=True)
        if path.parent != OUTPUT.resolve() or not (path / "pitch_run.json").is_file():
            raise ValueError("Clean accepts only one owned training/output/pitch run")
        shutil.rmtree(path)
        return
    if args.command == "validate-simulator":
        import subprocess

        executable = args.sim_executable.resolve(strict=True)
        directory = unique_dir(args.run.resolve() / "navigation_integration", "explicit")
        subprocess.run([str(executable), *args.arguments], cwd=directory, check=True, timeout=60)
        return
    if args.command == "validate-cpp":
        from .integrate import validate_cpp

        print(json.dumps(validate_cpp(args), indent=2))
        return
    from .model import build_model, preflight

    if args.command in ("preflight", "compare-dynamics", "smoke", "train"):
        robot = robot_config(args.robot_config, args.robot_assets)
        run = create_run(args.seed, robot, args.command)
        print(f"PITCH_RUN={run}", flush=True)
        model, metadata = build_model(robot, run / "models")
        report = preflight(model, robot)
        json_write(run / "models/pitch_preflight.json", report)
        update_run(run, status="preflight_passed", model=metadata)
        if args.command in ("preflight", "compare-dynamics"):
            if args.command == "compare-dynamics":
                from .dynamics import compare

                report = compare(model, robot)
                json_write(run / "models/pitch_dynamics_comparison.json", report)
            print(json.dumps(report, indent=2))
            return
        cfg, _ = read_config(args.train_config, "pitch_train_nominal.yaml")
        cfg["seed"] = args.seed
        if args.num_envs is not None:
            cfg["num_envs"] = args.num_envs
        if args.command == "train" and args.iterations is not None:
            cfg["iterations"] = args.iterations
        (run / "config/pitch_train_resolved.yaml").write_text(yaml.safe_dump(cfg))
        if args.command == "train":
            from .runner import train

            try:
                result = train(run, model, robot, cfg, args.resume_checkpoint)
            except Exception as error:
                update_run(run, status="failed", error=str(error))
                raise
            print(json.dumps(result, indent=2))
        else:
            import torch

            from .env_cfg import PitchEnv

            torch.manual_seed(args.seed)
            env = PitchEnv(model, robot, cfg)
            for _ in range(args.steps):
                obs, reward, done, _ = env.step(torch.zeros(cfg["num_envs"], 1, device=env.device))
                if not torch.isfinite(obs["actor"]).all() or not torch.isfinite(reward).all():
                    raise ValueError("Nonfinite rollout")
            result = {
                "kind": "smoke",
                "steps": args.steps,
                "num_envs": cfg["num_envs"],
                "passed": True,
                "last_reset_count": int(done.sum().item()),
                "trained": False,
            }
            json_write(run / "pitch_smoke.json", result)
            update_run(run, status="smoke_passed")
            print(json.dumps(result, indent=2))
        return
    from .policy import Policy

    policy = Policy.from_checkpoint(args.checkpoint.resolve(strict=True))
    run = run_for_checkpoint(args.checkpoint)
    if args.command == "compare-policy":
        from .dynamics import compare_policy

        directory = unique_dir(run / "evaluation", "warp_cpu")
        robot = policy.data["robot"].copy()
        if args.robot_assets:
            robot["assets"] = str(args.robot_assets.resolve(strict=True))
        model, model_metadata = build_model(robot, directory / "models")
        cfg, _ = read_config(name="pitch_eval_suite.yaml")
        report = compare_policy(model, robot, policy, cfg)
        report["model"] = model_metadata
        json_write(directory / "pitch_policy_comparison.json", report)
        print(json.dumps({"directory": str(directory), **report}, indent=2))
    elif args.command == "export":
        from .export import export_policy

        directory = unique_dir(run / "export", "export")
        print(
            json.dumps({"directory": str(directory), **export_policy(policy, directory)}, indent=2)
        )
    else:
        from .evaluate_cpu import evaluate

        cfg, _ = read_config(args.eval_config, "pitch_eval_suite.yaml")
        directory = unique_dir(run / "evaluation", "cpu")
        robot = policy.data["robot"]
        if args.robot_config or args.robot_assets:
            requested = robot_config(args.robot_config, args.robot_assets)
            if requested["calibration"] != robot["calibration"]:
                raise ValueError("Evaluation calibration differs from trained policy")
            robot = requested
        model, model_metadata = build_model(robot, directory / "models")
        (directory / "pitch_eval_resolved.yaml").write_text(yaml.safe_dump(cfg))
        report = evaluate(model, robot, policy, cfg, directory, args.smoke)
        report["model"] = model_metadata
        json_write(directory / "pitch_metrics.json", report)
        print(
            json.dumps(
                {
                    "directory": str(directory),
                    "passed": report["passed"],
                    "kind": report["kind"],
                    "cases": len(report["cases"]),
                },
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
