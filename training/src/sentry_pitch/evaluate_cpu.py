"""Independent native CPU MuJoCo evaluator; no substitute PID implementation."""

import csv
import math
from pathlib import Path

import mujoco
import numpy as np

from .config import json_write
from .contract import observation
from .evaluation_inputs import sample_case
from .metrics import passed_metrics, tracking_metrics
from .model import load_plant, sensor_truth
from .trajectory import reference_at

TRACE_COLUMNS = (
    "time_s",
    "ref_rad",
    "truth_rad",
    "measured_rad",
    "ref_velocity",
    "ref_acceleration",
    "command_nm",
    "applied_nm",
    "slew_nm_s",
    "truth_velocity",
    "joint_rad",
    *[f"obs_{i}" for i in range(8)],
)
TRACE_INDEX = {name: index for index, name in enumerate(TRACE_COLUMNS)}


def quantize(value, limits, bits):
    lo, hi = limits
    return (
        math.floor((np.clip(value, lo, hi) - lo) / (hi - lo) * (2**bits - 1) + 0.5)
        * (hi - lo)
        / (2**bits - 1)
        + lo
    )


def cases_for(config, smoke=False):
    cases = [
        {
            "name": f"hold_{x}",
            "kind": "hold",
            "target": math.radians(x),
            "mode": "none",
            "seed": config["seed"] + i,
        }
        for i, x in enumerate(config["hold_deg"])
    ]
    cases += [
        {"name": x, "kind": x, "target": 0.0, "mode": "none", "seed": config["seed"] + 100 + i}
        for i, x in enumerate(config["trajectories"])
    ]
    if smoke:
        return [cases[len(cases) // 2], cases[-1]]
    for i in range(config["random_episodes"]):
        cases.append(
            {
                "name": f"random_{i:03d}",
                "kind": "hold" if i % 4 == 0 else config["trajectories"][i % 3],
                "target": math.radians(config["hold_deg"][i % len(config["hold_deg"])]),
                "mode": "full",
                "seed": config["seed"] + 1000 + i,
            }
        )
    if config.get("stress_cases"):
        for index in range(8):
            cases.append(
                {
                    "name": f"corner_{index}",
                    "kind": "reversal",
                    "target": 0.0,
                    "mode": "full",
                    "seed": config["seed"] + 2000 + index,
                    "corner": index,
                }
            )
    return cases


class CpuEpisode:
    """The same 1 ms closed loop for batch evaluation and interactive policy play."""

    def __init__(self, model_path, robot, policy, case, duration):
        if not math.isfinite(duration) or duration < robot["dt_s"]:
            raise ValueError("Episode duration must contain at least one finite physical step")
        self.robot, self.policy, self.case, self.duration = robot, policy, case, duration
        self.dt = robot["dt_s"]
        self.max_steps = round(duration / self.dt)
        self.model, self.data, self.qadr, self.vadr = load_plant(model_path, robot)
        _, self.physical = sample_case(case)
        self.full = case["mode"] == "full"
        if case["mode"] != "none":
            body = self.model.body(robot["body"]).id
            mass = self.physical["mass_scale"]
            self.model.body_mass[body] *= mass
            self.model.body_inertia[body] *= mass
            self.model.body_ipos[body] += self.physical["com_shift_m"]
            friction = self.physical["friction_scales"]
            self.model.dof_damping[self.vadr] *= friction[0]
            self.model.dof_frictionloss[self.vadr] *= friction[1]
            mujoco.mj_setConst(self.model, self.data)
        self.sensor_delay = self.physical["sensor_delay_ms"]
        self.motor_delay = self.physical["actuator_delay_ms"]
        self.gain = self.physical["motor_gain"]
        self.noise = np.asarray(self.physical["noise_std"])
        self.rows: list[list[float]] = []
        self.failure: str | None = None
        self.reset()

    def reset(self):
        # Restart the same seeded physical case, including sensor noise history.
        self.rng, _ = sample_case(self.case)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.initial = 0.0
        c = self.robot["calibration"]
        self.data.qpos[self.qadr] = c["cad_zero_rad"] + self.initial / c["joint_sign"]
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        self.sensors = [self.measure()] * 3
        self.motors = [0.0] * 3
        self.previous = 0.0
        self.rows = []
        self.failure = None

    def measure(self):
        value = sensor_truth(self.model, self.data, self.robot)
        p = self.robot["protocol"]
        c = self.robot["calibration"]
        if self.full:
            value[1] = (
                quantize(
                    value[1] + c["firmware_zero_rad"], p["position_range_rad"], p["position_bits"]
                )
                - c["firmware_zero_rad"]
            )
            value[3] = quantize(value[3], p["velocity_range_rad_s"], p["velocity_bits"])
        return value + self.rng.normal(size=4) * self.noise

    @property
    def finished(self):
        return self.failure is not None or len(self.rows) >= self.max_steps

    def current_reference(self):
        """World-frame position, velocity and acceleration at the current tick."""
        pva = reference_at(
            self.case["kind"],
            len(self.rows) * self.dt,
            self.initial,
            self.case["target"],
            self.robot["reference_rad"],
        )
        return (pva[0] + self.robot["calibration"]["world_offset_rad"], pva[1], pva[2])

    def step(self):
        if self.finished:
            return None
        t = len(self.rows) * self.dt
        c = self.robot["calibration"]
        ref = self.current_reference()
        truth = sensor_truth(self.model, self.data, self.robot)
        self._check_protection(truth)
        if self.failure:
            return None
        raw = observation(self.sensors[self.sensor_delay], ref, self.previous)
        command = self.policy(raw)
        if not np.isfinite(command) or abs(command) > 2.000001:
            self.failure = "invalid_command"
            return None
        self.motors = [command, *self.motors[:2]]
        applied = self.motors[self.motor_delay]
        if self.full:
            p = self.robot["protocol"]
            applied = quantize(applied, p["torque_range_nm"], p["torque_bits"])
        applied = np.clip(
            applied * self.gain, -self.robot["torque_limit_nm"], self.robot["torque_limit_nm"]
        )
        row = [
            t,
            ref[0],
            truth[0],
            self.sensors[self.sensor_delay][0],
            ref[1],
            ref[2],
            command,
            applied,
            (command - self.previous) / self.dt,
            truth[2],
            truth[1],
            *raw,
        ]
        self.rows.append(row)
        self.previous = command
        self.data.ctrl[0] = c["joint_sign"] * applied
        mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        # The terminal tick is protected too; it must not be labelled complete
        # merely because there is no next policy call to check its new state.
        self._check_protection(sensor_truth(self.model, self.data, self.robot))
        if self.failure is None:
            self.sensors = [self.measure(), *self.sensors[:2]]
        return row

    def _check_protection(self, truth):
        if not np.isfinite(truth).all():
            self.failure = "nonfinite"
        elif not self.robot["protection_rad"][0] <= truth[1] <= self.robot["protection_rad"][1]:
            self.failure = "joint_limit"
        elif max(abs(truth[2:])) > self.robot["max_actual_velocity_rad_s"]:
            self.failure = "overspeed"

    def result(self):
        array = np.asarray(self.rows, dtype=float).reshape(-1, len(TRACE_COLUMNS))
        metrics = {
            **self.case,
            **tracking_metrics(
                array,
                self.case,
                self.duration,
                self.dt,
                self.robot["calibration"]["world_offset_rad"],
            ),
            "failure": self.failure,
            "sensor_delay_ms": self.sensor_delay,
            "actuator_delay_ms": self.motor_delay,
            "motor_gain": self.gain,
            "noise_std": self.noise.tolist(),
            "physical": self.physical,
        }
        return metrics, array


def episode(model_path, robot, policy, case, duration):
    run = CpuEpisode(model_path, robot, policy, case, duration)
    while not run.finished:
        run.step()
    return run.result()


def evaluate(model_path, robot, policy, config, directory, smoke=False):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    metrics = []
    with (directory / "pitch_tracking.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["case", *TRACE_COLUMNS])
        for case in cases_for(config, smoke):
            result, rows = episode(model_path, robot, policy, case, config["duration_s"])
            result["passed"] = passed_metrics(result, case, config, result["failure"])
            metrics.append(result)
            writer.writerows([[case["name"], *row] for row in rows.tolist()])
    report = {
        "schema": 1,
        "kind": "smoke" if smoke else "independent",
        "mujoco_version": mujoco.__version__,
        "policy_sha256": policy.data["policy_sha256"],
        "passed": all(x["passed"] for x in metrics),
        "cases": metrics,
        "adopted": False,
        "formal_pid_baseline": "not_run_requires_explicit_firmware",
        "random_episodes": sum(x["name"].startswith("random_") for x in metrics),
        "config": config,
    }
    json_write(directory / "pitch_metrics.json", report)
    return report
