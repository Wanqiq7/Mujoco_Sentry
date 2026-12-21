"""Portable FP32 actor description consumed identically by CPU evaluation/export."""

import hashlib
import json
from pathlib import Path

import numpy as np

from .config import digest, validate_robot
from .contract import Contract


def policy_digest(data):
    payload = {k: v for k, v in data.items() if k != "policy_sha256"}
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


class Policy:
    def __init__(self, data):
        self.data = data
        if "robot" in data:
            validate_robot(data["robot"])
        if data["policy_sha256"] != policy_digest(data):
            raise ValueError("Policy checksum mismatch")
        self.contract = Contract(data["interface"])
        self.layers = [
            (np.array(x["weight"], dtype=np.float32), np.array(x["bias"], dtype=np.float32))
            for x in data["layers"]
        ]
        if [w.shape for w, _ in self.layers] != [(32, 8), (32, 32), (1, 32)]:
            raise ValueError("Policy architecture mismatch")
        if [b.shape for _, b in self.layers] != [(32,), (32,), (1,)]:
            raise ValueError("Policy bias shape mismatch")
        if not all(np.isfinite(w).all() and np.isfinite(b).all() for w, b in self.layers):
            raise ValueError("Nonfinite policy weights")
        if data["interface"] != Contract.default().description:
            raise ValueError("Incompatible policy observation/action contract")

    def layers_for(self, raw):
        x = self.contract.normalize(raw)
        result = [x]
        for index, (weight, bias) in enumerate(self.layers):
            x = np.asarray(x @ weight.T + bias, dtype=np.float32)
            if index < 2:
                x = np.maximum(x, np.float32(0))
            result.append(x)
        result.append(np.float32(2) * np.clip(x, -1, 1))
        return result

    def __call__(self, raw):
        return float(self.layers_for(raw)[-1].item())

    @classmethod
    def from_checkpoint(cls, path):
        import torch

        state = torch.load(path, map_location="cpu", weights_only=False)
        actor = state["actor_state_dict"]
        keys = sorted(k for k in actor if k.startswith("mlp.") and k.endswith("weight"))
        if len(keys) != 3:
            raise ValueError(f"Expected three actor matrices, found {keys}")
        layers = [
            {
                "weight": actor[k].detach().float().numpy().tolist(),
                "bias": actor[k.replace("weight", "bias")].detach().float().numpy().tolist(),
            }
            for k in keys
        ]
        infos = state["infos"]["pitch"]
        metadata_path = Path(path).parent.parent / "pitch_run.json"
        metadata = json.loads(metadata_path.read_text()) if metadata_path.is_file() else {}
        data = {
            "schema": 1,
            "status": "candidate",
            "adopted": False,
            "interface": infos["interface"],
            "robot": infos["robot"],
            "layers": layers,
            "provenance": {
                "checkpoint": str(path),
                "iteration": state["iter"],
                "run_id": infos["run_id"],
                "seed": infos["seed"],
                "checkpoint_sha256": digest(path),
                "public_inputs": metadata.get("model", {}).get("public_inputs", {}),
                "source": metadata.get("source", {}),
                "training_inputs": metadata.get("inputs", {}),
            },
        }
        data["policy_sha256"] = policy_digest(data)
        return cls(data)
