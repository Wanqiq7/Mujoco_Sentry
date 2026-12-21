from dataclasses import dataclass

import numpy as np

from .config import read_config


@dataclass(frozen=True)
class Contract:
    description: dict

    @classmethod
    def default(cls):
        return cls(read_config(name="pitch_policy_interface.yaml")[0])

    @property
    def offset(self):
        return np.array([v["offset"] for v in self.description["observations"]], dtype=np.float32)

    @property
    def scale(self):
        return np.array([v["scale"] for v in self.description["observations"]], dtype=np.float32)

    def normalize(self, raw):
        raw = np.asarray(raw, dtype=np.float32)
        if raw.shape[-1] != 8 or not np.isfinite(raw).all():
            raise ValueError("Eight finite raw observations required")
        return (raw - self.offset) / self.scale


def submitted_torque(action):
    if not np.isfinite(action):
        raise ValueError("Action must be finite")
    return float(np.float32(2) * np.clip(np.float32(action), -1, 1))


def observation(sensor, reference, previous):
    theta, joint, world_rate, joint_rate = sensor
    return np.array(
        [
            theta,
            joint,
            world_rate,
            joint_rate,
            reference[0] - theta,
            reference[1],
            reference[2],
            previous,
        ],
        dtype=np.float32,
    )
