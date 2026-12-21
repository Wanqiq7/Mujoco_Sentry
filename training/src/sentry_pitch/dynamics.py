"""Open-loop Warp/core comparison at the same coordinates and physical timestep."""

from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np
import torch
from mjlab.sim import MujocoCfg, Simulation, SimulationCfg

from .model import load_plant, sensor_truth


def compare(model_path, robot):
    model, data, qadr, vadr = load_plant(model_path, robot)
    sim = Simulation(
        1,
        SimulationCfg(
            nconmax=1,
            njmax=128,
            mujoco=MujocoCfg(
                timestep=0.001, iterations=80, tolerance=1e-9, disableflags=("contact",)
            ),
        ),
        model=model,
        device="cuda:0",
    )
    initial = data.qpos.copy()
    warp_data: Any = sim.data  # Runtime-generated Warp tensor fields.
    errors = []
    for joint, torque in ((0.0, 0.0), (0.0, -0.2), (0.0, 0.2), (-0.3, 0.2), (0.4, -0.2)):
        data.qpos[:] = initial
        data.qpos[qadr] = (
            robot["calibration"]["cad_zero_rad"] + joint / robot["calibration"]["joint_sign"]
        )
        data.qvel[:] = 0
        data.ctrl[:] = robot["calibration"]["joint_sign"] * torque
        mujoco.mj_forward(model, data)
        sim.reset()
        warp_data.qpos[:] = torch.tensor(data.qpos, dtype=torch.float32, device="cuda:0")
        warp_data.qvel[:] = 0
        warp_data.ctrl[:] = float(data.ctrl[0])
        sim.forward()
        qerror = verror = 0.0
        for _ in range(50):
            sim.step()
            mujoco.mj_step(model, data)
            qerror = max(qerror, abs(float(warp_data.qpos[0, qadr].item()) - data.qpos[qadr]))
            verror = max(verror, abs(float(warp_data.qvel[0, vadr].item()) - data.qvel[vadr]))
        errors.append(
            {
                "initial_joint_rad": joint,
                "torque_nm": torque,
                "max_position_error_rad": qerror,
                "max_velocity_error_rad_s": verror,
            }
        )
    passed = all(
        x["max_position_error_rad"] < 1e-3 and x["max_velocity_error_rad_s"] < 0.02 for x in errors
    )
    return {
        "passed": passed,
        "duration_s": 0.05,
        "cases": errors,
        "core_version": mujoco.__version__,
        "note": "Open-loop FP32 Warp vs native core; not a policy or hardware acceptance",
    }


def compare_policy(model_path, robot, policy, config):
    """Deterministic nominal closed loops with equal initial states and PVA.

    Each engine uses its own evolving sensor state and previous command. This
    checks the closed loop, not replay of CPU actions into Warp.
    """
    from .evaluate_cpu import cases_for
    from .export import DeployedActor
    from .mdp.observations import truth
    from .trajectory import Quintic, reference_at

    torch.backends.cuda.matmul.allow_tf32 = False
    cases = [case for case in cases_for(config) if case["mode"] == "none"]
    model, initial, qadr, vadr = load_plant(model_path, robot)
    count = len(cases)
    sim = Simulation(
        count,
        SimulationCfg(
            nconmax=1,
            njmax=128,
            mujoco=MujocoCfg(
                timestep=robot["dt_s"], iterations=80, tolerance=1e-9, disableflags=("contact",)
            ),
        ),
        model=model,
        device="cuda:0",
    )
    data: Any = sim.data
    data.qpos[:] = torch.as_tensor(initial.qpos, dtype=torch.float32, device="cuda:0")
    data.qvel[:] = 0
    sim.forward()
    native = [mujoco.MjData(model) for _ in cases]
    for item in native:
        mujoco.mj_resetDataKeyframe(model, item, 0)
        mujoco.mj_forward(model, item)
    view = SimpleNamespace(
        sim=sim,
        robot=robot,
        qadr=qadr,
        vadr=vadr,
        site_id=model.site(robot["imu_site"]).id,
        gyro_adr=int(model.sensor("gimbal_imu_gyro").adr[0]),
    )
    actor = DeployedActor(policy).eval().to("cuda:0")
    steps = round(config["duration_s"] / robot["dt_s"])
    cpu_previous = np.zeros(count, dtype=np.float32)
    gpu_previous = torch.zeros(count, device="cuda:0")
    traces = np.zeros((steps, count, 7))  # ref, CPU theta, GPU theta, both commands, both speeds
    failures = np.zeros((count, 2), dtype=bool)
    with torch.inference_mode():
        for step in range(steps):
            pva = np.asarray(
                [
                    reference_at(
                        c["kind"], step * robot["dt_s"], 0, c["target"], robot["reference_rad"]
                    )
                    for c in cases
                ],
                dtype=np.float32,
            )
            pva[:, 0] += robot["calibration"]["world_offset_rad"]
            cpu = np.asarray(
                [sensor_truth(model, item, robot) for item in native], dtype=np.float32
            )
            gpu = truth(view)
            reference = torch.as_tensor(pva, device="cuda:0")
            gpu_raw = torch.cat(
                (
                    gpu,
                    (reference[:, 0] - gpu[:, 0])[:, None],
                    reference[:, 1:],
                    gpu_previous[:, None],
                ),
                dim=1,
            )
            gpu_command = actor(gpu_raw).squeeze(1)
            cpu_raw = np.column_stack((cpu, pva[:, 0] - cpu[:, 0], pva[:, 1:], cpu_previous))
            cpu_command = policy.layers_for(cpu_raw)[-1][:, 0]
            gpu_cpu = gpu.cpu().numpy()
            gpu_torque = gpu_command.cpu().numpy()
            traces[step] = np.column_stack(
                (
                    pva[:, 0],
                    cpu[:, 0],
                    gpu_cpu[:, 0],
                    cpu_command,
                    gpu_torque,
                    cpu[:, 2],
                    gpu_cpu[:, 2],
                )
            )
            for engine, values in enumerate((cpu, gpu_cpu)):
                failures[:, engine] |= (
                    ~np.isfinite(values).all(axis=1)
                    | (values[:, 1] < robot["protection_rad"][0])
                    | (values[:, 1] > robot["protection_rad"][1])
                    | (np.abs(values[:, 2:]).max(axis=1) > 4)
                )
            data.ctrl[:, 0] = gpu_command * robot["calibration"]["joint_sign"]
            sim.step()
            sim.forward()
            for index, item in enumerate(native):
                item.ctrl[0] = cpu_command[index] * robot["calibration"]["joint_sign"]
                mujoco.mj_step(model, item)
                mujoco.mj_forward(model, item)
            cpu_previous = cpu_command
            gpu_previous = gpu_command
    reports = []
    for index, case in enumerate(cases):
        start = Quintic(0, case["target"]).duration + 1 if case["kind"] == "hold" else 1.0
        selected = traces[int(np.ceil(start / robot["dt_s"])) :, index]
        threshold = config["thresholds"]["nominal"]
        engines = {}
        for engine_name, column, torque_column in (("cpu", 1, 3), ("warp", 2, 4)):
            error = np.rad2deg(selected[:, 0] - selected[:, column])
            slew = np.diff(selected[:, torque_column]) / robot["dt_s"]
            result = {
                "rms_deg": float(np.sqrt(np.mean(error**2))),
                "p99_deg": float(np.quantile(abs(error), 0.99)),
                "slew_rms_nm_s": float(np.sqrt(np.mean(slew**2))),
                "delta_p99_nm": float(np.quantile(abs(slew) * robot["dt_s"], 0.99)),
                "failure": bool(failures[index, column - 1]),
            }
            result["passed"] = (
                not result["failure"]
                and result["rms_deg"]
                <= threshold["hold_rms_deg" if case["kind"] == "hold" else "tracking_rms_deg"]
                and result["p99_deg"] <= threshold["p99_deg"]
                and result["slew_rms_nm_s"] <= threshold["slew_rms_nm_s"]
                and result["delta_p99_nm"] <= threshold["delta_p99_nm"]
            )
            engines[engine_name] = result
        reports.append(
            {
                **case,
                **engines,
                "max_engine_position_difference_rad": float(
                    np.max(abs(traces[:, index, 1] - traces[:, index, 2]))
                ),
            }
        )
    return {
        "schema": 1,
        "kind": "deterministic_closed_loop",
        "duration_s": config["duration_s"],
        "config": config,
        "open_loop": compare(model_path, robot),
        "policy_sha256": policy.data["policy_sha256"],
        "cases": reports,
        "passed": all(c["cpu"]["passed"] and c["warp"]["passed"] for c in reports),
        "adopted": False,
    }
