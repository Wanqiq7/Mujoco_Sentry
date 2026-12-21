"""Explicit formal-firmware adapter, imported only by validate-cpp."""

import json
import math
import re
import subprocess
from pathlib import Path

import mujoco
import numpy as np
import yaml

from .config import INTEGRATIONS, PROJECT, digest, json_write, read_config, unique_dir
from .evaluate_cpu import cases_for
from .evaluation_inputs import sample_case
from .firmware_sources import controller_sources
from .metrics import passed_metrics, tracking_metrics
from .model import build_model
from .policy import Policy
from .trajectory import reference_at


def config_header(firmware, directory, policy):
    source = firmware / "User/RobotConfig/sentry.yaml"
    config = yaml.safe_load(source.read_text())
    modules = config["modules"] if isinstance(config, dict) and "modules" in config else config
    if isinstance(modules, dict):
        modules = modules.get("modules", modules)
    module = next(x for x in modules if x.get("id") == "gimbal")
    p = module["args"] if "args" in module else module["constructor_args"]
    if isinstance(p, list):
        p = next(x["param"] for x in p if "param" in x)
    else:
        p = p.get("param", p)
    c = policy.data["robot"]["calibration"]
    for key, expected in (
        ("pit_zero", c["firmware_zero_rad"]),
        ("pitch_min_rad", policy.data["robot"]["protection_rad"][0]),
        ("pitch_max_rad", policy.data["robot"]["protection_rad"][1]),
    ):
        if not math.isclose(float(p[key]), expected, abs_tol=1e-6):
            raise ValueError(f"Formal firmware {key} differs from policy contract")
    lines = [
        "#pragma once",
        '#include "Gimbal.hpp"',
        "inline Gimbal::Param ValidationParam() {",
        "Gimbal::Param p{};",
        "p.task_stack_depth=65536;",
        "p.thread_priority=LibXR::Thread::Priority::LOW;",
    ]
    fields = (
        "pit_zero",
        "pitch_min_rad",
        "pitch_max_rad",
        "pit_lc",
        "pit_theta",
        "j_pit",
        "fold_bottom_rad",
        "fold_top_rad",
        "fold_tolerance_rad",
        "small_yaw_min_rad",
        "small_yaw_max_rad",
        "auto_aim_recenter_trigger_min_rad",
        "auto_aim_recenter_trigger_max_rad",
    )
    for key in fields:
        lines.append(f"p.{key}={float(p[key]):.10e}f;")
    for group in ("manual", "auto_aim"):
        for key in ("pid_pit_angle", "pid_pit_omega"):
            lines.append(f"p.{group}.{key}={p[group][key]};")
    lines += [
        'p.euler_topic_name="gimbal_euler";',
        'p.gyro_topic_name="gimbal_gyro";',
        'p.gimbal_cmd_topic_name="gimbal_cmd";',
        'p.patrol.big_yaw_euler_topic_name="big_yaw_euler";',
        'p.patrol.big_yaw_gyro_topic_name="base_gyro";',
        "p.neural.calibration_confirmed=true;",
        f"p.neural.world_offset_rad={c['world_offset_rad']:.10e}f;",
        "return p; }",
        "inline constexpr Plant::Calibration PLANT_CALIBRATION = {"
        f"{c['cad_zero_rad']}, {c['joint_sign']}, {c['control_pitch_sign']}, "
        f'"{policy.data["robot"]["joint"]}", "{policy.data["robot"]["imu_site"]}"' + "};",
        f'inline constexpr char PITCH_BODY[] = "{policy.data["robot"]["body"]}";',
    ]
    path = directory / "pitch_validation_config.hpp"
    path.write_text("\n".join(lines) + "\n")
    return path, {
        "source": str(source),
        "sha256": digest(source),
        "gimbal_param": p,
        "calibration_override": "simulation-only verified CAD map",
        "controllers": controller_sources(firmware),
    }


def validate_cpp(args):
    firmware = args.firmware_root.resolve(strict=True)
    policy_path = args.policy.resolve(strict=True)
    policy = Policy(json.loads(policy_path.read_text()))
    run = policy_path.parents[2]
    if not (run / "pitch_run.json").is_file():
        raise ValueError("Policy must belong to an explicit Pitch run")
    directory = unique_dir(run / "cpp_validation", "cpp")
    config, _ = read_config(args.eval_config, "pitch_eval_suite.yaml")
    header, source = config_header(firmware, directory, policy)
    json_write(directory / "pitch_firmware_source.json", source)
    # Fresh build is owned by this integration run and never calls root CMake.
    build = PROJECT / "build" / directory.name
    mujoco_root = Path(mujoco.__file__).parent
    command = [
        "cmake",
        "-S",
        str(INTEGRATIONS / "firmware"),
        "-B",
        str(build),
        "-G",
        "Ninja",
        f"-DFIRMWARE_ROOT={firmware}",
        f"-DPOLICY_HEADER={policy_path.parent / 'PitchPolicyWeights.hpp'}",
        f"-DCONFIG_HEADER={header}",
        f"-DMUJOCO_ROOT={mujoco_root}",
        f"-DVECTOR_FILE={policy_path.parent / 'pitch_inference_vectors.csv'}",
        f"-DPOLICY_DIGEST={policy.data['policy_sha256']}",
        "-DCMAKE_BUILD_TYPE=Release",
    ]

    def run_command(argv, log):
        with (directory / log).open("w") as stream:
            subprocess.run(argv, check=True, stdout=stream, stderr=subprocess.STDOUT)

    run_command(command, "pitch_configure.log")
    run_command(["cmake", "--build", str(build), "-j", "4"], "pitch_build.log")
    run_command(["ctest", "--test-dir", str(build), "--output-on-failure"], "pitch_tests.log")
    tests = json.loads(
        subprocess.check_output(
            ["ctest", "--test-dir", str(build), "--show-only=json-v1"], text=True
        )
    )
    exe = build / "pitch_firmware_validate"
    robot = policy.data["robot"]
    protocol = json.loads(subprocess.check_output([str(exe), "protocol"], text=True))
    for key, expected in (
        ("position_max", robot["protocol"]["position_range_rad"][1]),
        ("velocity_max", robot["protocol"]["velocity_range_rad_s"][1]),
        ("torque_max", robot["protocol"]["torque_range_nm"][1]),
    ):
        if not math.isclose(protocol[key], expected, rel_tol=1e-6):
            raise ValueError(f"Driver {key} does not match policy contract")
    json_write(directory / "pitch_protocol.json", protocol)
    if args.robot_assets:
        robot["assets"] = str(args.robot_assets.resolve(strict=True))
    model, model_metadata = build_model(robot, directory / "models")
    results = []
    for case in cases_for(config, args.smoke):
        case_dir = directory / case["name"]
        case_dir.mkdir()
        rng, inputs = sample_case(case)
        full = case["mode"] == "full"
        physical = [
            inputs["mass_scale"],
            *inputs["com_shift_m"],
            *inputs["friction_scales"],
            inputs["motor_gain"],
            inputs["sensor_delay_ms"],
            inputs["actuator_delay_ms"],
            int(full),
        ]
        (case_dir / "physical.txt").write_text(" ".join(map(str, physical)))
        noise = np.asarray(inputs["noise_std"])
        rows = []
        for t in np.arange(0, config["duration_s"], robot["dt_s"]):
            pva = reference_at(case["kind"], t, 0.0, case["target"], robot["reference_rad"])
            rows.append(
                [
                    t,
                    pva[0] + robot["calibration"]["world_offset_rad"],
                    *pva[1:],
                    *rng.normal(size=4) * noise,
                ]
            )
        np.savetxt(case_dir / "input.csv", rows, delimiter=",")
        for baseline in (False, True):
            label = "pid" if baseline else "neural"
            trace = case_dir / f"{label}.csv"
            run_command(
                [
                    str(exe),
                    "rollout",
                    str(model),
                    str(case_dir / "input.csv"),
                    str(trace),
                    str(int(baseline)),
                    policy.data["policy_sha256"],
                    str(case_dir / "physical.txt"),
                ],
                f"{case['name']}_{label}.log",
            )
            text = trace.read_text()
            array = np.genfromtxt(trace, delimiter=",", skip_header=1, comments="#", ndmin=2)
            match = re.search(r"^# fault=(\d+)$", text, flags=re.MULTILINE)
            fault_code = int(match.group(1)) if match else 0
            result = {
                **case,
                **tracking_metrics(
                    array,
                    case,
                    config["duration_s"],
                    robot["dt_s"],
                    robot["calibration"]["world_offset_rad"],
                ),
                "controller": label,
                "fault": fault_code != 0,
                "fault_code": fault_code,
                "inputs": inputs,
            }
            result["passed"] = passed_metrics(result, case, config, fault_code)
            results.append(result)
    report = {
        "schema": 1,
        "kind": "smoke" if args.smoke else "independent",
        "directory": str(directory),
        "policy_sha256": policy.data["policy_sha256"],
        "boundaries": "passed",
        "boundary_tests": [test["name"] for test in tests["tests"]],
        "numerics": "passed",
        "adopted": False,
        "cases": results,
        "neural_passed": all(x["passed"] for x in results if x["controller"] == "neural"),
        "config": config,
        "model": model_metadata,
        "firmware": source,
    }
    json_write(directory / "pitch_cpp_metrics.json", report)
    return report
