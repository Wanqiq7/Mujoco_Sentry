"""Synthetic 1 kHz evidence for offline scoring, independent of ROS."""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from score import HEADER, score


class ScoreTest(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.out = Path(folder.name)
        self.trace = self.out / "convoy-test.csv"
        self.mission = dict(
            scenario="ne",
            goals={"5": [1, 0, 0], "6": [0, 0, 0]},
            sent={"5": 0.001, "6": 0.006},
            reached={"5": 0.005, "6": 0.015},
            reason="complete",
            returncode=0,
        )
        self.rows = np.zeros((20, 14))
        self.rows[:, 0] = np.arange(1, 21) / 1000
        self.rows[:, 1] = 0.03
        self.rows[:, 3:11] = 5
        self.rows[:, 7] = -1 + self.rows[:, 0] * 1.2
        self.rows[:, 8] = 0
        (self.out / "audit-result.json").write_text('{"unchanged":true}')

    def run_score(self, footer="#end,20"):
        (self.out / "mission.json").write_text(json.dumps(self.mission))
        np.savetxt(
            self.trace,
            self.rows,
            header=HEADER,
            delimiter=",",
            comments="",
            footer=footer,
        )
        with redirect_stdout(StringIO()):
            result = score(self.out)
        self.assertEqual(result, json.loads((self.out / "summary.json").read_text()))
        return result

    def test_moving_encounter_and_endpoint(self):
        result = self.run_score()
        self.assertTrue(result["passed"])
        self.assertEqual(result["endpoint_error_m"], 0.03)
        self.assertEqual(result["encounters"]["6"]["cyan"]["speed_m_s"], 1.2)

    def test_overlap_counts_once(self):
        self.rows[2:5, 11] = 3
        self.rows[5, 11] = 2
        result = self.run_score()
        self.assertFalse(result["passed"])
        self.assertEqual(result["primary_contact_ms"], 4)
        self.assertEqual(result["primary_by_car_ms"]["red"], 3)
        self.assertEqual(result["primary_by_car_ms"]["blue"], 4)

    def test_cart_contact_also_fails(self):
        self.rows[0, 12] = 5
        self.assertFalse(self.run_score()["passed"])

    def test_no_inferred_success_on_missing_evidence(self):
        for footer in ("", "#end,21"):
            result = self.run_score(footer)
            self.assertFalse(result["passed"])
            self.assertNotIn("primary_contact_ms", result)
        self.rows[5, 13] = 1
        self.assertFalse(self.run_score()["passed"])
        self.rows[5, 13] = 0
        self.rows[5, 0] = 0.015
        self.assertFalse(self.run_score()["passed"])

    def test_no_meeting_if_parked_reversed_or_far(self):
        for x in (-1, -1 - self.rows[:, 0], -3 + self.rows[:, 0]):
            self.rows[:, 7] = x
            self.assertIn("missing encounters", self.run_score()["failures"])

    def test_incomplete_route_has_no_endpoint(self):
        self.mission["reached"].pop("6")
        self.mission["reason"] = "timeout"
        result = self.run_score()
        self.assertFalse(result["passed"])
        self.assertIsNone(result["endpoint_error_m"])

    def test_requires_clean_shutdown_and_audit(self):
        self.mission["returncode"] = 1
        self.assertFalse(self.run_score()["passed"])
        self.mission["returncode"] = 0
        (self.out / "audit-result.json").write_text('{"unchanged":false}')
        self.assertFalse(self.run_score()["passed"])

    def test_gui_requires_field_and_trail(self):
        self.mission.update(
            gui=True,
            trail_samples=1,
            diagnostics={"tracks": 1, "speeds": 1, "velocity": 1},
        )
        self.assertFalse(self.run_score()["passed"])
        self.mission["diagnostics"]["velocity_delta"] = 1
        self.assertTrue(self.run_score()["passed"])


if __name__ == "__main__":
    unittest.main()
