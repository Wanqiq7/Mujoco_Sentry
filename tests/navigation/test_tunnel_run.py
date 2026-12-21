import json
from pathlib import Path
import unittest

from tunnel_run import score_run


HISTORY = Path(__file__).resolve().parents[2] / "output/tunnel-check"


class RecordedRun(unittest.TestCase):
    @unittest.skipUnless((HISTORY / "current/upper_right/obs.json").exists(), "local recording")
    def test_upper_right(self):
        result = score_run(HISTORY / "current/upper_right", "upper_right", 1, [19.25, 14.05], 34)
        self.assertEqual(result["outcome"], "success")
        self.assertAlmostEqual(result["passage_s"], 2.280, delta=.005)
        self.assertEqual(result["slow_s"], 0)
        self.assertAlmostEqual(result["task_s"], 8.645)

    @unittest.skipUnless((HISTORY / "close2/home_left/obs.json").exists(), "local recording")
    def test_near_start_times_out_after_crossing(self):
        result = score_run(HISTORY / "close2/home_left", "home_left", 1, [17.1, 13.41], 34)
        self.assertEqual(result["state"], "timeout")
        self.assertTrue(result["crossed"])
        self.assertIsNone(result["passage_s"])
        self.assertIsNone(result["slow_s"])


class PassageTest(unittest.TestCase):
    def setUp(self):
        from tempfile import TemporaryDirectory
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.rows = [(0, 11.8, 13.4, .1, 0), (.005, 11.9, 13.4, .1, 0),
                     (.01, 12.9, 13.4, 0, .2), (.014, 16.41, 13.4, .05, 0),
                     (.014, 16.41, 13.4, .05, 0), (.017, 16.76, 13.4, .1, 0)]

    def run_case(self, state="succeeded", x=17.1, direction=1):
        (self.folder / "obs.json").write_text(json.dumps(dict(
            start=[0], states=[[.02, state]], status=dict(state=state, goal=dict(x=x, y=13.41, yaw=0)),
            posture=[[0, "folded", False], [.003, "folded", True], [.016, "normal", False]])))
        (self.folder / "simulation.csv").write_text(
            "t_s,chassis_x_m,chassis_y_m,meas_vx_world_mps,meas_vy_world_mps\n" +
            "".join(",".join(map(str, row)) + "\n" for row in self.rows))
        return score_run(self.folder, "home_left", direction, [17.1, 13.41], .03)

    def test_pause_and_sideways_motion(self):
        run = self.run_case()
        self.assertAlmostEqual(run["slow_s"], .003)
        self.assertEqual(run["axial_mps"]["entry"], 0)

    def test_rejected_and_canceled_are_not_missing_results(self):
        for state in ("rejected", "canceled"):
            with self.subTest(state=state):
                result = self.run_case(state)
                self.assertEqual(result["outcome"], "failed")
                self.assertEqual(result["state"], state)
                self.assertIsNone(result["task_s"])

    def test_replacement_goal_cannot_win(self):
        self.assertEqual(self.run_case(x=16.4)["outcome"], "insufficient")

    def test_lateral_detour_cannot_join_entry_and_exit(self):
        self.rows.insert(3, (.012, 14., 14., .2, 0))
        result = self.run_case()
        self.assertFalse(result["crossed"])
        self.assertEqual(result["outcome"], "failed")
        self.assertIsNone(result["passage_s"])

    def test_gap_cannot_prove_zero_slow_time(self):
        del self.rows[2]
        result = self.run_case()
        self.assertEqual(result["outcome"], "insufficient")
        self.assertIsNone(result["slow_s"])
        self.assertEqual(result["gaps_s"], [[.005, .014]])

    def test_retreat_before_entry_restarts_approach(self):
        self.rows[1:2] = [(.001, 11.9, 13.4, 0, 0), (.003, 11.8, 13.4, -1, 0),
                          (.005, 11.9, 13.4, .1, 0)]
        result = self.run_case()
        self.assertAlmostEqual(result["passage_s"], .009)
        self.assertAlmostEqual(result["slow_s"], .003)

    def test_wrong_direction_is_not_a_pass(self):
        result = self.run_case(direction=-1)
        self.assertEqual(result["outcome"], "failed")

    def test_truncated_trajectory_cannot_rule_out_passage(self):
        self.rows = self.rows[:2]
        self.assertEqual(self.run_case()["outcome"], "insufficient")

    def test_reverse_run_observes_forward_axis_speed(self):
        self.rows = [(0, 17.4, 13.4, 0, 0), (.005, 17.2, 13.4, -1, 0),
                     (.01, 16.2, 13.4, -2, 0), (.014, 12.8, 13.4, -1, 0),
                     (.017, 12.4, 13.4, -1, 0)]
        result = self.run_case(direction=-1)
        self.assertTrue(result["crossed"])
        self.assertEqual(result["axial_mps"]["entry"], 2)

    def test_recording_must_match_manifest(self):
        (self.folder / "case.json").write_text(json.dumps(
            dict(goal=[17.1, 13.41], tunnel="lower_right", direction=1, limit=.03)))
        with self.assertRaisesRegex(ValueError, "case.json"):
            self.run_case()

    def test_missing_posture_can_still_recover_timing(self):
        self.run_case()
        path = self.folder / "obs.json"
        obs = json.loads(path.read_text())
        del obs["posture"]
        path.write_text(json.dumps(obs))
        result = score_run(self.folder, "home_left", 1, [17.1, 13.41], .03)
        self.assertEqual(result["outcome"], "insufficient")
        self.assertAlmostEqual(result["passage_s"], .009)

    def test_replacement_does_not_end_localization_window(self):
        from tunnel_localization import replay
        self.run_case(x=16.4)
        for name, data in {
                "case": dict(tunnel="home_left", direction=1, goal=[17.1, 13.41], limit=.03),
                "run": dict(command=["--duration", ".03"])}.items():
            (self.folder / (name + ".json")).write_text(json.dumps(data))
        from tunnel_run import ROOT, WORLD
        (self.folder / "world.yaml").write_bytes((ROOT / WORLD / "world.yaml").read_bytes())
        (self.folder / "console.log").touch()
        (self.folder / "gicp-results.csv").touch()
        path = self.folder / "obs.json"
        path.write_text(json.dumps(dict(json.loads(path.read_text()), pos=[])))
        csv = self.folder / "simulation.csv"
        rows = csv.read_text().splitlines()
        csv.write_text(rows[0] + ",tilt_deg\n" + "".join(r+",0\n" for r in rows[1:]))
        self.assertEqual(replay(self.folder)["end_s"], .03)
