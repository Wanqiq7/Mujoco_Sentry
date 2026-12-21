"""Check the MuJoCo posture channel at simulated reset boundaries."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from mujoco_tunnel_navigation import MujocoTunnelNavigation


class FeedbackCheck(unittest.TestCase):
    def setUp(self):
        self.tunnel = object.__new__(MujocoTunnelNavigation)
        self.tunnel._gimbal = None

    def receive(self, ready=True, **fields):
        message = SimpleNamespace(data=json.dumps(dict(
            target="folded", ready=ready, front_yaw_in_chassis=0., **fields)))
        self.tunnel._gimbal_cb(message)

    def test_missing_and_invalid_stamps_are_not_measurements(self):
        for bad in ({}, {"sim_time_s": -1.}, {"sim_time_s": True}, {"sim_time_s": float("nan")}):
            self.receive(**bad)
            self.assertIsNone(self.tunnel._gimbal)
        self.receive(sim_time_s=.01)
        self.assertTrue(self.tunnel._gimbal["ready"])

    def test_delayed_ready_cannot_overwrite_newer_posture(self):
        self.receive(sim_time_s=1., ready=False)
        self.receive(sim_time_s=.95)
        self.assertFalse(self.tunnel._gimbal["ready"])

    def test_reset_rejects_old_epoch_even_at_same_time(self):
        with patch.dict(os.environ, SENTRY_SIM_EPOCH="second"):
            self.receive(sim_epoch="first", sim_time_s=1.)
            self.assertIsNone(self.tunnel._gimbal)
            self.receive(sim_time_s=1.)
            self.assertIsNone(self.tunnel._gimbal)
            self.receive(sim_epoch="second", sim_time_s=1.)
            self.assertTrue(self.tunnel._gimbal["ready"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
