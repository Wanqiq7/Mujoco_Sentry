import math

import numpy as np
import pytest

from sentry_pitch.metrics import tracking_metrics


def test_startup_metrics_exclude_later_tracking_and_keep_full_peak():
    rows = np.zeros((2000, 11))
    rows[:, 0] = np.arange(2000) * 0.001
    rows[1000:, 2] = math.radians(10)
    rows[:1000, 9] = 0.5
    rows[1000:, 9] = 3.0
    case = {"kind": "sine", "mode": "none", "target": 0}
    result = tracking_metrics(rows, case, 2.0)
    assert result["startup_max_error_deg"] == 0.0
    assert result["startup_max_speed_rad_s"] == 0.5
    assert result["max_speed_rad_s"] == 3.0
    assert result["rms_deg"] == pytest.approx(10.0)
    assert result["arrival_time_s"] is None
