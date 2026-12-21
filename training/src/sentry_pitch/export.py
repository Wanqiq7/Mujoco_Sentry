"""All generated representations originate in the portable policy description."""

import json
from pathlib import Path

import numpy as np
import torch

from .config import digest, json_write
from .policy import Policy


class DeployedActor(torch.nn.Module):
    def __init__(self, policy):
        super().__init__()
        self.register_buffer("offset", torch.tensor(policy.contract.offset))
        self.register_buffer("scale", torch.tensor(policy.contract.scale))
        self.network = torch.nn.Sequential(
            torch.nn.Linear(8, 32),
            torch.nn.ReLU(),
            torch.nn.Linear(32, 32),
            torch.nn.ReLU(),
            torch.nn.Linear(32, 1),
        )
        with torch.no_grad():
            for index, (weight, bias) in zip((0, 2, 4), policy.layers):
                layer = self.network[index]
                assert isinstance(layer, torch.nn.Linear)
                layer.weight.copy_(torch.tensor(weight))
                layer.bias.copy_(torch.tensor(bias))

    def forward(self, raw_observations):
        return 2 * self.network((raw_observations - self.offset) / self.scale).clamp(-1, 1)


def cpp_values(array):
    return ", ".join(f"{float(x):.9e}f" for x in np.asarray(array, dtype=np.float32).flat)


def export_policy(policy, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    json_write(directory / "pitch_policy.json", policy.data)
    policy = Policy(json.loads((directory / "pitch_policy.json").read_text()))
    interface = policy.data["interface"]
    c = policy.data["robot"]["calibration"]
    header = '#pragma once\n#include "PitchNeural.hpp"\nnamespace PitchPolicy {\n'
    header += f'inline constexpr char DIGEST[] = "{policy.data["policy_sha256"]}";\n'
    header += f'inline constexpr char CALIBRATION[] = "{c["version"]}";\n'
    header += "inline constexpr PitchNeural::Model MODEL = {\n"
    header += (
        "{"
        + cpp_values(policy.contract.offset)
        + "},\n{"
        + cpp_values(policy.contract.scale)
        + "},\n"
    )
    for weight, bias in policy.layers:
        header += "{" + cpp_values(weight) + "},\n{" + cpp_values(bias) + "},\n"
    header += (
        f"{interface['dt_s']:.9e}f, {interface['torque_limit_nm']:.9e}f, DIGEST, CALIBRATION, "
        f"{c['firmware_zero_rad']:.9e}f, {c['world_offset_rad']:.9e}f\n}};\n"
    )
    selftest_raw = np.array([0.1, 0.08726646, 0.2, -0.1, 0.02, 0.3, -2, 0.5], dtype=np.float32)
    header += "inline constexpr float SELFTEST_RAW[8] = {" + cpp_values(selftest_raw) + "};\n"
    header += f"inline constexpr float SELFTEST_TORQUE = {policy(selftest_raw):.9e}f;\n}}\n"
    (directory / "PitchPolicyWeights.hpp").write_text(header)
    (directory / "PitchPolicyInterface.hpp").write_text(
        "#pragma once\nnamespace PitchPolicyInterface {\n"
        f"inline constexpr float PERIOD_S = {interface['dt_s']:.9e}f;\n"
        f"inline constexpr float TORQUE_NM = {interface['torque_limit_nm']:.9e}f;\n"
        f"inline constexpr float FIRMWARE_ZERO = {c['firmware_zero_rad']:.9e}f;\n"
        f"inline constexpr float WORLD_OFFSET = {c['world_offset_rad']:.9e}f;\n"
        f'inline constexpr char CALIBRATION[] = "{c["version"]}";\n}}\n'
    )
    generator = np.random.default_rng(19707)
    raw = generator.uniform(-2, 2, (1024, 8)).astype(np.float32)
    raw[0] = 0
    raw[1] = policy.contract.offset
    raw[2:4, 1] = policy.data["robot"]["protection_rad"]
    layers = policy.layers_for(raw)
    np.savez(
        directory / "pitch_inference_vectors.npz",
        raw=raw,
        normalized=layers[0],
        hidden1=layers[1],
        hidden2=layers[2],
        action=layers[3],
        torque=layers[4],
    )
    np.savetxt(
        directory / "pitch_inference_vectors.csv",
        np.concatenate([raw, *layers], axis=1),
        delimiter=",",
    )
    actor = DeployedActor(policy).eval()
    torch.onnx.export(
        actor,
        (torch.zeros(1, 8),),
        str(directory / "pitch_actor.onnx"),
        input_names=["raw_observations"],
        output_names=["torque_nm"],
        dynamic_axes={"raw_observations": {0: "batch"}, "torque_nm": {0: "batch"}},
        opset_version=18,
        dynamo=False,
    )
    import onnx
    import onnxruntime as ort

    graph = onnx.load(directory / "pitch_actor.onnx")
    onnx.helper.set_model_props(
        graph,
        {
            "units": "N*m",
            "policy_sha256": policy.data["policy_sha256"],
            "contract": json.dumps(interface, sort_keys=True),
        },
    )
    onnx.checker.check_model(graph)
    onnx.save(graph, directory / "pitch_actor.onnx")
    session = ort.InferenceSession(
        str(directory / "pitch_actor.onnx"), providers=["CPUExecutionProvider"]
    )
    actual = session.run(None, {"raw_observations": raw})[0]
    error = float(np.max(abs(actual - layers[-1])))
    if not np.allclose(actual, layers[-1], atol=1e-5, rtol=1e-5):
        raise ValueError(f"ONNX/Numpy disagreement: {error}")
    files = [p for p in directory.iterdir() if p.is_file()]
    result = {
        "schema": 1,
        "policy_sha256": policy.data["policy_sha256"],
        "status": "candidate",
        "adopted": False,
        "onnx_max_error_nm": error,
        "files": {p.name: digest(p) for p in files},
    }
    json_write(directory / "pitch_export_manifest.json", result)
    return result
