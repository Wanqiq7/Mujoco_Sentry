import numpy as np
import pytest

from sentry_pitch.contract import Contract, submitted_torque
from sentry_pitch.trajectory import Quintic, reference_at


def test_physical_observation_contract_and_no_silent_clipping():
    contract = Contract.default()
    raw = np.array([1, np.deg2rad(35), 2, -2, np.deg2rad(30), -2, 20, 2])
    np.testing.assert_allclose(contract.normalize(raw), [1, 1, 1, -1, 1, -1, 1, 1])
    with pytest.raises(ValueError, match="finite"):
        contract.normalize(np.full(8, np.nan))
    assert submitted_torque(7) == 2
    assert submitted_torque(-7) == -2


def test_quintic_preserves_endpoints_and_envelope():
    trajectory = Quintic(-0.4188790205, 0.5934119457)
    start = trajectory.at(0)
    end = trajectory.at(trajectory.duration)
    np.testing.assert_allclose(start, [-0.4188790205, 0, 0], atol=1e-10)
    np.testing.assert_allclose(end, [0.5934119457, 0, 0], atol=1e-10)
    pva = np.array([trajectory.at(t) for t in np.linspace(0, trajectory.duration, 1001)])
    assert abs(pva[:, 1]).max() <= 2.00001
    assert abs(pva[:, 2]).max() <= 20.00001


@pytest.mark.parametrize("kind", ["sweep", "sine", "reversal"])
def test_continuous_references_obey_position_velocity_acceleration_envelope(kind):
    bounds = np.deg2rad([-24, 34])
    pva = np.asarray([reference_at(kind, t, 0, 0, bounds) for t in np.arange(0, 10, 0.001)])
    assert pva[:, 0].min() >= bounds[0] - 1e-12
    assert pva[:, 0].max() <= bounds[1] + 1e-12
    assert abs(pva[:, 1]).max() <= 2.00001
    assert abs(pva[:, 2]).max() <= 20.00001
    assert abs(np.diff(pva[:, 0]) / 0.001 - pva[:-1, 1]).max() <= 0.011
