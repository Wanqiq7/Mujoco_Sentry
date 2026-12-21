"""Explicit inputs and exclusive, owned output directories."""

import hashlib
import importlib.metadata
import json
import math
import os
import shutil
import subprocess
import uuid
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import yaml

PACKAGE = Path(__file__).resolve().parent
if PACKAGE.parent.name == "src":
    PROJECT = PACKAGE.parents[1]
elif "SENTRY_PITCH_WORKSPACE" in os.environ:
    PROJECT = Path(os.environ["SENTRY_PITCH_WORKSPACE"]).expanduser().resolve()
else:
    raise RuntimeError(
        "A wheel installation requires SENTRY_PITCH_WORKSPACE pointing to the training workspace"
    )
CONFIG = PROJECT / "config" / "pitch"
if not CONFIG.is_dir():  # Installed wheel includes the same declared config assets.
    CONFIG = Path(__file__).parent / "config" / "pitch"
OUTPUT = PROJECT / "output" / "pitch"
INTEGRATIONS = PROJECT / "integrations"
if not INTEGRATIONS.is_dir():
    INTEGRATIONS = PACKAGE / "integrations"


def read_config(path=None, name="pitch_robot.yaml"):
    source = Path(path).expanduser().resolve() if path else CONFIG / name
    with source.open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or data.get("schema") != 1:
        raise ValueError(f"Unsupported config schema: {source}")
    return data, source


def robot_config(path=None, assets=None):
    cfg, source = read_config(path)
    cfg["assets"] = str(
        Path(assets).expanduser().resolve() if assets else (source.parent / cfg["assets"]).resolve()
    )
    cfg["config_source"] = str(source)
    validate_robot(cfg)
    return cfg


def validate_robot(robot):
    if robot["dt_s"] != 0.001:
        raise ValueError("The deployed Pitch policy requires a 1 ms physical/policy period")
    for key, expected in (
        ("torque_limit_nm", 2.0),
        ("max_velocity_rad_s", 2.0),
        ("max_acceleration_rad_s2", 20.0),
        ("max_actual_velocity_rad_s", 4.0),
    ):
        if robot[key] != expected:
            raise ValueError(f"Frozen policy envelope mismatch: {key}")
    for key, degrees in (("reference_rad", (-24, 34)), ("protection_rad", (-25, 35))):
        if len(robot[key]) != 2 or any(
            not math.isclose(x, math.radians(y), abs_tol=1e-8) for x, y in zip(robot[key], degrees)
        ):
            raise ValueError(f"Frozen policy envelope mismatch: {key}")
    calibration = robot["calibration"]
    if calibration["joint_sign"] not in (-1, 1) or calibration["control_pitch_sign"] not in (-1, 1):
        raise ValueError("Coordinate signs must be -1 or +1")
    if any(
        not math.isfinite(calibration[name])
        for name in ("cad_zero_rad", "firmware_zero_rad", "world_offset_rad")
    ):
        raise ValueError("Calibration coordinates must be finite")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def json_write(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def unique_dir(parent, prefix):
    stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%dT%H%M%S%z")
    path = Path(parent).resolve() / f"{prefix}_{stamp}_{uuid.uuid4().hex[:8]}"
    path.mkdir(parents=True, exist_ok=False)
    return path


def create_run(seed, robot, kind, output_root=None):
    run = unique_dir(output_root or OUTPUT, f"pitch_s{seed}")
    for name in ("config", "models", "mjlab", "evaluation", "export", "cpp_validation"):
        (run / name).mkdir()
    (run / "config/pitch_robot_resolved.yaml").write_text(yaml.safe_dump(robot))
    files = [Path(robot["config_source"]), Path(__file__).resolve()]
    files.extend(sorted(Path(__file__).parent.rglob("*.py")))
    files.extend(sorted(CONFIG.glob("*.yaml")))
    lock = PROJECT / "uv.lock"
    if lock.is_file():
        files.append(lock)
    # Reproduce uncommitted runs without depending on a later worktree state.
    snapshot = run / "source"
    shutil.copytree(
        PACKAGE, snapshot / "sentry_pitch", ignore=shutil.ignore_patterns("__pycache__")
    )
    shutil.copytree(CONFIG, snapshot / "config")
    for filename in ("pyproject.toml", "uv.lock"):
        if (PROJECT / filename).is_file():
            shutil.copyfile(PROJECT / filename, snapshot / filename)
    versions = {}
    for package in ("mjlab", "mujoco-core", "mujoco-warp", "torch", "rsl-rl-lib", "numpy"):
        try:
            versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            versions[package] = "unavailable"
    # Path-limited Git queries never enumerate the parent navigation worktree.
    source: dict[str, object] = {"state": "unversioned"}
    try:
        head = subprocess.check_output(
            ["git", "-C", str(PROJECT), "rev-parse", "HEAD"], stderr=subprocess.DEVNULL, text=True
        ).strip()
        dirty = subprocess.check_output(
            ["git", "-C", str(PROJECT), "status", "--porcelain", "--", "."],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        source = {"head": head, "training_dirty": bool(dirty)}
    except (OSError, subprocess.CalledProcessError):
        pass
    json_write(
        run / "pitch_run.json",
        {
            "schema": 1,
            "run_id": run.name,
            "kind": kind,
            "seed": seed,
            "status": "created",
            "adopted": False,
            "robot": robot,
            "versions": versions,
            "source": source,
            "inputs": {str(p): digest(p) for p in set(files)},
            "firmware": "not_used",
            "navigation": "not_used",
        },
    )
    return run


def update_run(run, **updates):
    path = Path(run) / "pitch_run.json"
    data = json.loads(path.read_text())
    data.update(updates)
    json_write(path, data)


def run_for_checkpoint(checkpoint):
    path = Path(checkpoint).expanduser().resolve(strict=True)
    if path.parent.name != "mjlab" or not (path.parent.parent / "pitch_run.json").is_file():
        raise ValueError("Checkpoint must belong to an explicit Pitch run (mjlab/model_*.pt)")
    return path.parent.parent
