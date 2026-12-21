import json

import numpy as np
import pytest

from sentry_pitch.contract import Contract
from sentry_pitch.policy import Policy, policy_digest


def synthetic_policy():
    data = {
        "interface": Contract.default().description,
        "layers": [
            {"weight": np.zeros((out, width)).tolist(), "bias": np.zeros(out).tolist()}
            for width, out in ((8, 32), (32, 32), (32, 1))
        ],
    }
    data["layers"][0]["weight"][0][0] = 1
    data["layers"][1]["weight"][0][0] = 1
    data["layers"][2]["weight"][0][0] = 1
    data["policy_sha256"] = policy_digest(data)
    return data


def test_saved_policy_preserves_full_nm_contract_and_rejects_tampering():
    data = json.loads(json.dumps(synthetic_policy()))
    policy = Policy(data)
    raw = np.zeros(8)
    raw[0] = 0.25
    assert policy(raw) == 0.5
    raw[0] = 3
    assert policy(raw) == 2.0
    raw[0] = -3
    assert policy(raw) == 0.0
    data["layers"][2]["bias"][0] = 0.1
    with pytest.raises(ValueError, match="checksum"):
        Policy(data)


def test_policy_rejects_broadcastable_but_wrong_bias_shape():
    data = synthetic_policy()
    data["layers"][0]["bias"] = [0.0]
    data["policy_sha256"] = policy_digest(data)
    with pytest.raises(ValueError, match="bias shape"):
        Policy(data)
