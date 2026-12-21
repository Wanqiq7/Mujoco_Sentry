"""Explicit software acceptance gate and ordinary-file firmware installation."""

import json
import os
import shutil
import tempfile
from pathlib import Path

from .config import digest, json_write, read_config
from .evaluate_cpu import cases_for
from .evaluation_inputs import sample_case
from .firmware_sources import controller_sources
from .policy import Policy


def suite_errors(report, config, name):
    """Reject renamed/easier suites, including mismatched baseline physical inputs."""
    reasons = []
    expected = {case["name"]: case for case in cases_for(config)}
    if report.get("kind") != "independent" or report.get("config") != config:
        reasons.append(f"{name}: complete independent suite required")
    controllers = ("neural", "pid") if name == "cpp" else (None,)
    for controller in controllers:
        cases = [
            c
            for c in report.get("cases", [])
            if controller is None or c.get("controller") == controller
        ]
        if len(cases) != len(expected) or {c.get("name") for c in cases} != set(expected):
            reasons.append(f"{name}: complete independent suite required")
        for case in cases:
            canonical = expected.get(case.get("name"))
            if canonical is None:
                continue
            if any(case.get(key) != value for key, value in canonical.items()) or (
                "corner" not in canonical and "corner" in case
            ):
                reasons.append(f"{name}: {case['name']} canonical descriptor mismatch")
            physical = case.get("inputs" if name == "cpp" else "physical")
            if physical != sample_case(canonical)[1]:
                reasons.append(f"{name}: {case['name']} randomized inputs mismatch")
            if controller == "pid":
                continue  # Record the same baseline suite; PID need not beat NN or pass its gates.
            limits = config["thresholds"]["full" if canonical["mode"] == "full" else "nominal"]
            criteria = {
                "rms_deg": limits[
                    "hold_rms_deg" if canonical["kind"] == "hold" else "tracking_rms_deg"
                ],
                "p99_deg": limits["p99_deg"],
                "slew_rms_nm_s": limits["slew_rms_nm_s"],
                "delta_p99_nm": limits["delta_p99_nm"],
            }
            if (
                case.get("passed") is not True
                or case.get("failure")
                or case.get("fault_code", 0) != 0
                or case.get("steps", 0) != round(config["duration_s"] / 0.001)
                or any(
                    not 0 <= case.get(key, float("inf")) <= limit for key, limit in criteria.items()
                )
            ):
                reasons.append(f"{name}: {case['name']} failed fixed thresholds or duration")
    return reasons


def dynamics_errors(report, config):
    reasons = []
    expected = [case for case in cases_for(config) if case["mode"] == "none"]
    cases = report.get("cases", [])
    if (
        report.get("kind") != "deterministic_closed_loop"
        or report.get("config") != config
        or report.get("duration_s") != config["duration_s"]
        or len(cases) != len(expected)
    ):
        reasons.append("dynamics: complete deterministic closed-loop evidence required")
    for case, canonical in zip(cases, expected):
        if any(case.get(key) != value for key, value in canonical.items()) or any(
            case.get(engine, {}).get("passed") is not True for engine in ("cpu", "warp")
        ):
            reasons.append("dynamics: canonical case or CPU/Warp acceptance failed")
    open_loop = report.get("open_loop", {})
    probes = ((0.0, 0.0), (0.0, -0.2), (0.0, 0.2), (-0.3, 0.2), (0.4, -0.2))
    evidence = open_loop.get("cases", [])
    if (
        open_loop.get("passed") is not True
        or open_loop.get("duration_s") != 0.05
        or len(evidence) != len(probes)
    ):
        reasons.append("dynamics: complete open-loop evidence required")
    for case, (joint, torque) in zip(evidence, probes):
        if (
            case.get("initial_joint_rad") != joint
            or case.get("torque_nm") != torque
            or not 0 <= case.get("max_position_error_rad", float("inf")) < 1e-3
            or not 0 <= case.get("max_velocity_error_rad_s", float("inf")) < 0.02
        ):
            reasons.append("dynamics: open-loop probe mismatch or tolerance failure")
    return reasons


def check_evidence(policy_path, cpu_path, cpp_path, dynamics_path, arm_path):
    policy_path = Path(policy_path).resolve(strict=True)
    policy = Policy(json.loads(policy_path.read_text()))
    expected_digest = policy.data["policy_sha256"]
    config, _ = read_config(name="pitch_eval_suite.yaml")
    reasons = []
    reports = {}
    loaded = {}
    for name, path in (
        ("cpu", cpu_path),
        ("cpp", cpp_path),
        ("dynamics", dynamics_path),
        ("arm", arm_path),
    ):
        path = Path(path).resolve(strict=True)
        report = json.loads(path.read_text())
        loaded[name] = report
        reports[name] = {"path": str(path), "sha256": digest(path)}
        if report.get("policy_sha256") != expected_digest:
            reasons.append(f"{name}: policy digest mismatch")
        passed = report.get("neural_passed") if name == "cpp" else report.get("passed")
        if passed is not True:
            reasons.append(f"{name}: acceptance did not pass")
        if name in ("cpu", "cpp", "dynamics"):
            expected_inputs = policy.data.get("provenance", {}).get("public_inputs", {})
            evaluated_inputs = report.get("model", {}).get("public_inputs", {})
            if not expected_inputs or sorted(expected_inputs.values()) != sorted(
                evaluated_inputs.values()
            ):
                reasons.append(f"{name}: evaluated public assets differ from the training inputs")
        if name in ("cpu", "cpp"):
            reasons.extend(suite_errors(report, config, name))
            if name == "cpp" and (
                report.get("numerics") != "passed" or report.get("boundaries") != "passed"
            ):
                reasons.append("cpp: numerical/boundary acceptance missing")
            if name == "cpp":
                required = {
                    "pitch_no_model",
                    "pitch_numerics",
                    "pitch_nonfinite_weights",
                    "pitch_command_rejected",
                    "pitch_selftest",
                    "pitch_driver_frames",
                    "pitch_stale_selftest",
                    "pitch_queued_before_stop",
                    "pitch_simulation_reset",
                    "pitch_initial_fault",
                    "pitch_selftest_after_exit",
                    "pitch_selftest_after_fault",
                    "pitch_prepare_upper_gap",
                    "pitch_prepare_lower_gap",
                    "pitch_rm_stop_failed_entry",
                    "pitch_rm_loaded_entry",
                    "pitch_lost_entry_disable",
                    "pitch_lost_exit_disable",
                    "pitch_enabled_auxiliary",
                    "pitch_ack_fixture",
                    "pitch_ack_timing",
                    "pitch_upper",
                    "pitch_lower",
                    "pitch_upper_outward",
                    "pitch_lower_outward",
                    "pitch_stale",
                    "pitch_future",
                    "pitch_nan",
                    "pitch_timing",
                    "pitch_drive",
                    "pitch_temperature",
                    "pitch_fixture",
                    "pitch_rc",
                    "pitch_abort",
                    "pitch_mode",
                    "pitch_recover",
                    "pitch_clear",
                    "pitch_complete",
                    "pitch_prepare_timeout",
                    "pitch_speed",
                }
                if not required.issubset(report.get("boundary_tests", [])):
                    reasons.append("cpp: required protection/driver boundary cases missing")
        if name == "dynamics":
            reasons.extend(dynamics_errors(report, config))
        if name == "arm":
            elf = Path(report.get("elf", ""))
            if (
                report.get("kind") != "full_arm_link"
                or report.get("rebuild_performed") is not True
                or not elf.is_file()
                or digest(elf) != report.get("elf_sha256")
                or expected_digest.encode() not in elf.read_bytes()
            ):
                reasons.append("arm: matching linked firmware artifact required")
    if not loaded["cpp"].get("firmware", {}).get("controllers") or loaded["cpp"]["firmware"][
        "controllers"
    ] != loaded["arm"].get("sources"):
        reasons.append("cpp/arm: formal controller source hashes differ or are missing")
    firmware = loaded["cpp"].get("firmware", {})
    if not firmware.get("sha256") or firmware["sha256"] != loaded["arm"].get(
        "configuration_sha256"
    ):
        reasons.append("cpp/arm: formal sentry configuration hashes differ or are missing")
    manifest_path = policy_path.with_name("pitch_export_manifest.json")
    manifest = json.loads(manifest_path.read_text())
    if manifest.get("policy_sha256") != expected_digest:
        reasons.append("export: policy digest mismatch")
    for filename, checksum in manifest["files"].items():
        artifact = policy_path.parent / filename
        if not artifact.is_file() or artifact.is_symlink() or digest(artifact) != checksum:
            reasons.append(f"export: changed/missing artifact {filename}")
    return {
        "schema": 1,
        "policy_sha256": expected_digest,
        "passed": not reasons,
        "reasons": reasons,
        "evidence": reports,
        "adopted": False,
        "hardware_verified": False,
        "firmware": {
            "controllers": firmware.get("controllers", {}),
            "configuration_sha256": firmware.get("sha256"),
        },
    }


def destination_errors(root, approved):
    """Check the installation checkout, even when the caller only requests a preview."""
    reasons = []
    if not (root / "Modules/GUET-PLDX/Gimbal/PitchNeural.hpp").is_file():
        reasons.append("destination: formal neural controller is missing")
    if not approved.get("controllers") or controller_sources(root) != approved["controllers"]:
        reasons.append("destination: controller sources differ from the accepted firmware")
    configuration = root / "User/RobotConfig/sentry.yaml"
    if not configuration.is_file() or digest(configuration) != approved.get("configuration_sha256"):
        reasons.append("destination: sentry configuration differs from the accepted firmware")
    return reasons


def adopt(args):
    report = check_evidence(
        args.policy, args.cpu_report, args.cpp_report, args.dynamics_report, args.arm_report
    )
    firmware = args.firmware_root.resolve(strict=True)
    report["reasons"].extend(destination_errors(firmware, report["firmware"]))
    report["passed"] = not report["reasons"]
    if not args.apply:
        return report
    if not report["passed"]:
        raise ValueError("Candidate cannot be adopted: " + "; ".join(report["reasons"]))
    root = firmware / "Modules/GUET-PLDX/Gimbal"
    target = root / "pitch_policy"
    if target.is_symlink():
        raise ValueError("Adopted model directory must not be a symbolic link")
    # Replacing an adopted set requires a separate, explicit removal/review.
    if (target / "PitchPolicyWeights.hpp").exists():
        raise ValueError("An adopted model already exists; preserve/review it before replacement")
    source = args.policy.resolve(strict=True).parent
    stage = Path(tempfile.mkdtemp(prefix=".pitch-policy-", dir=root))
    try:
        for name in ("PitchPolicyWeights.hpp", "PitchPolicyInterface.hpp", "pitch_policy.json"):
            shutil.copyfile(source / name, stage / name)
        report["adopted"] = True
        json_write(stage / "pitch_acceptance.json", report)
        (stage / "README.md").write_text(
            f"# Adopted build model\n\nPolicy: `{report['policy_sha256']}`.\n\n"
            "Software acceptance passed; see pitch_acceptance.json. Files are independent copies. "
            "Hardware timing, calibration and mechanical tests remain unverified. "
            "The product calibration gate remains disabled until separately verified.\n"
        )
        if target.exists():
            backup = root / ".pitch-policy-before-adoption"
            if backup.exists():
                raise ValueError("Previous adoption backup exists; preserve/review it first")
            os.rename(target, backup)
            try:
                os.rename(stage, target)
            except BaseException:
                os.rename(backup, target)
                raise
        else:
            os.rename(stage, target)
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    return report
