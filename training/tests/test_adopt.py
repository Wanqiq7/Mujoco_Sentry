import json
from types import SimpleNamespace

import pytest
from test_policy import synthetic_policy

from sentry_pitch.adopt import adopt, suite_errors
from sentry_pitch.config import digest, read_config
from sentry_pitch.evaluate_cpu import cases_for
from sentry_pitch.evaluation_inputs import sample_case
from sentry_pitch.firmware_sources import controller_sources


def test_smoke_report_cannot_install_a_model(tmp_path):
    data = synthetic_policy()
    policy = tmp_path / "pitch_policy.json"
    policy.write_text(json.dumps(data))
    (tmp_path / "PitchPolicyWeights.hpp").write_text("test candidate")
    (tmp_path / "pitch_export_manifest.json").write_text(
        json.dumps(
            {
                "policy_sha256": data["policy_sha256"],
                "files": {"PitchPolicyWeights.hpp": digest(tmp_path / "PitchPolicyWeights.hpp")},
            }
        )
    )
    paths = {}
    for name in ("cpu", "cpp", "dynamics", "arm"):
        paths[name] = tmp_path / f"{name}.json"
        paths[name].write_text(
            json.dumps(
                {
                    "policy_sha256": data["policy_sha256"],
                    "kind": "smoke",
                    "passed": True,
                    "neural_passed": True,
                    "cases": [],
                }
            )
        )
    firmware = tmp_path / "firmware"
    firmware.mkdir()
    sentinel = firmware / "operator-notes.txt"
    sentinel.write_text("preserve")
    args = SimpleNamespace(
        policy=policy,
        firmware_root=firmware,
        apply=False,
        cpu_report=paths["cpu"],
        cpp_report=paths["cpp"],
        dynamics_report=paths["dynamics"],
        arm_report=paths["arm"],
    )
    report = adopt(args)
    assert not report["passed"]
    assert "cpu: complete independent suite required" in report["reasons"]
    args.apply = True
    with pytest.raises(ValueError, match="cannot be adopted"):
        adopt(args)
    assert sentinel.read_text() == "preserve"
    assert sorted(p.name for p in firmware.iterdir()) == ["operator-notes.txt"]


def test_same_named_easier_cases_cannot_satisfy_adoption():
    config, _ = read_config(name="pitch_eval_suite.yaml")
    cases = []
    for case in cases_for(config):
        cases.append(
            {
                **case,
                "physical": sample_case(case)[1],
                "passed": True,
                "steps": 10000,
                "failure": None,
                "rms_deg": 0.0,
                "p99_deg": 0.0,
                "slew_rms_nm_s": 0.0,
                "delta_p99_nm": 0.0,
            }
        )
    report = {"kind": "independent", "config": config, "cases": cases}
    assert suite_errors(report, config, "cpu") == []
    cases[12]["mode"] = "none"
    cases[12]["seed"] = 1
    errors = suite_errors(report, config, "cpu")
    assert any("canonical descriptor" in error for error in errors)
    cases[12].update(cases_for(config)[12])
    cases[12]["physical"]["motor_gain"] = 1.0
    assert any("randomized inputs" in error for error in suite_errors(report, config, "cpu"))


@pytest.mark.parametrize("changed", ["controller", "configuration"])
def test_changed_destination_cannot_install_an_accepted_model(tmp_path, monkeypatch, changed):
    firmware = tmp_path / "firmware"
    controller = firmware / "Modules/GUET-PLDX/Gimbal/PitchNeural.hpp"
    controller.parent.mkdir(parents=True)
    controller.write_text("accepted controller")
    configuration = firmware / "User/RobotConfig/sentry.yaml"
    configuration.parent.mkdir(parents=True)
    configuration.write_text("accepted configuration")
    approved = {
        "controllers": controller_sources(firmware),
        "configuration_sha256": digest(configuration),
    }
    (controller if changed == "controller" else configuration).write_text("different checkout")
    monkeypatch.setattr(
        "sentry_pitch.adopt.check_evidence",
        lambda *args: {"passed": True, "reasons": [], "firmware": approved},
    )
    args = SimpleNamespace(
        firmware_root=firmware,
        policy=None,
        cpu_report=None,
        cpp_report=None,
        dynamics_report=None,
        arm_report=None,
        apply=False,
    )
    preview = adopt(args)
    assert not preview["passed"]
    assert any("destination:" in reason for reason in preview["reasons"])
    args.apply = True
    with pytest.raises(ValueError, match="cannot be adopted"):
        adopt(args)
    assert not (controller.parent / "pitch_policy").exists()
    assert not list(controller.parent.glob(".pitch-policy-*"))
