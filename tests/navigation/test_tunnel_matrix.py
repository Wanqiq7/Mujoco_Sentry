import unittest

from tunnel_matrix import CASES
from tunnel_run import ROOT, WORLD, sections


class MatrixTest(unittest.TestCase):
    def test_each_route_spans_entire_scoring_window(self):
        self.assertEqual(len(CASES), 8)
        for (name, direction), (spawn, goal) in CASES.items():
            axis, lo, hi, lines = sections(ROOT / WORLD / "world.yaml", name, direction)
            i = "xy".index(axis)
            self.assertIn((name, -direction), CASES)
            self.assertLess(direction * (spawn[i] - lines["approach"]), 0)
            self.assertGreater(direction * (goal[i] - lines["clear"]), 0)
            for xy in [spawn, goal]:
                self.assertTrue(lo < xy[1-i] < hi)

    def test_each_inward_crossing_needs_current_feedback(self):
        from tunnel_summary import entries
        trace = [(0, -.1, 0), (.005, .1, 0), (.01, -.1, 0), (.015, .1, 0)]
        result = entries(trace, [[0, "folded", True], [.015, "normal", True]], 1, 0, -1, 1)
        self.assertEqual([e["ready"] for e in result], [True, False])
        self.assertIsNone(entries(trace, [], 1, 0, -1, 1)[0]["ready"])
        self.assertEqual(entries(trace, [], -1, 0, 1, 2), [])

    def test_first_attempt_cannot_be_replaced_by_retry(self):
        from tunnel_summary import summarize
        from tunnel_matrix import plan
        import json
        from tempfile import TemporaryDirectory
        from pathlib import Path
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            job = next(plan(CASES))
            (folder / "plan.json").write_text(json.dumps([job, job, job]))
            (folder / "0.log").touch()
            (folder / "0.exit").write_text("-2")
            (folder / "1.exit").touch()
            result = summarize(folder)
            self.assertFalse(result["passed"])
            self.assertEqual(len(result["runs"]), 3)
            self.assertEqual(result["runs"][0]["exit_code"], -2)
            self.assertIn("incomplete", result["runs"][1])
            self.assertIsNone(result["runs"][2]["exit_code"])

    def test_wrong_direction_bypass_and_timeout_differ(self):
        from tunnel_summary import route_result
        row = dict(crossed=False, state="succeeded", outcome="failed")
        self.assertEqual(route_result(row, []), "bypass")
        self.assertEqual(route_result(row, [["home_left", -1]]), "wrong_route")
        self.assertEqual(route_result(dict(row, crossed=True, state="timeout"), []), "exit_only")

    def test_provisional_or_missing_evidence_cannot_certify_a_task(self):
        from tunnel_summary import failures
        row = dict(task=dict(outcome="success", continuity_ok=True), exit_code=0, bounds_valid=True,
                   entries=[dict(ready=True)], contacts=dict(complete=True, roof_events=1),
                   localization=dict(verified=False, screen="clear"), external_unchanged=True,
                   route="crossed")
        self.assertEqual(failures(row), ["localization", "roof"])
        row.update(entries=[dict(ready=None)], contacts=dict(complete=False))
        self.assertEqual(failures(row), ["readiness", "contact_coverage", "localization"])
