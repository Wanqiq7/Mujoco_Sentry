import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

from tunnel_batch import schedule
from tunnel_run import ROOT, WORLD, sections


class FixedPlan(unittest.TestCase):
    def test_twenty_independent_starts_per_direction(self):
        jobs = schedule()
        self.assertEqual([r["id"] for r in jobs], [f"{i:03}" for i in range(1, 161)])
        self.assertEqual(jobs, schedule())
        keys = Counter((r["tunnel"], r["direction"]) for r in jobs)
        self.assertEqual(list(keys.values()), [20]*8)
        for name, sign in keys:
            axis, lo, hi, lines = sections(ROOT / WORLD / "world.yaml", name, sign)
            i = "xy".index(axis)
            routes = [j for j in jobs if (j["tunnel"], j["direction"]) == (name, sign)]
            self.assertEqual(len(set(r["seed"] for r in routes)), 20)
            for k in (i, 1-i, 3):
                self.assertGreaterEqual(len(set(r["spawn"][k] for r in routes)), 3)
            for r in routes:
                self.assertTrue(lo < r["spawn"][1-i] < hi)
                self.assertLess(sign * (r["spawn"][i] - lines["approach"]), 0)
                self.assertGreater(sign * (r["goal"][i] - lines["clear"]), 0)

    def test_interrupted_attempt_keeps_its_number_on_resume(self):
        from tunnel_batch import pending
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"001").mkdir()
            (root/"002").mkdir()
            (root/"002"/"exit").write_text("1")
            self.assertEqual([r["id"] for r in pending(root, schedule())][:2], ["003", "004"])
            (root/"999").mkdir()
            with self.assertRaises(ValueError):
                pending(root, schedule())

    def test_rejects_cross_batch_and_tampered_inputs(self):
        from tunnel_batch import freeze, verify
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            freeze(root, {"build": "A"}, 2)
            verify(root, {"build": "A"})
            with self.assertRaises(ValueError):
                verify(root, {"build": "B"})
            with self.assertRaises(FileExistsError):
                freeze(root, {"build": "A"}, 2)
            manifest = root/"manifest.json"
            manifest.write_text(manifest.read_text().replace('"seed": 1,', '"seed": 99,', 1))
            with self.assertRaises(ValueError):
                verify(root, {"build": "A"})

    def test_old_results_cannot_replace_a_missing_case(self):
        from tunnel_batch import validate_case
        job = schedule()[0]
        metadata = dict(job, run_id="other-001", contacts=True)
        with self.assertRaises(ValueError):
            validate_case(metadata, job, "candidate-001")
        metadata.update(run_id="candidate-001", seed=7)
        with self.assertRaises(ValueError):
            validate_case(metadata, job, "candidate-001")
        metadata["seed"] = 1
        validate_case(metadata, job, "candidate-001")


class Acceptance(unittest.TestCase):
    def test_one_missed_goal_can_pass_only_with_all_safety_evidence(self):
        from tunnel_batch_report import totals
        rows = [dict(r, success=True, stage="success", status="succeeded", events=[], missing=[],
                     route="crossed", slow_s=0.) for r in schedule()]
        rows[0].update(success=False, status="failed", stage="after_exit")
        self.assertEqual(totals(rows)["verdict"], "pass")
        rows[0]["missing"] = ["localization"]
        self.assertEqual(totals(rows)["verdict"], "insufficient")
        rows[1]["events"] = ["low_speed"]
        result = totals(rows)
        self.assertEqual(result["verdict"], "fail")
        self.assertEqual(result["tasks"], 159)
        self.assertEqual(result["violations"]["low_speed"], ["002"])
        rows[1].update(success=False, status="timeout", events=[])
        self.assertEqual(totals(rows)["verdict"], "fail")

    def test_unstarted_and_abandoned_attempts_are_both_in_denominator(self):
        from tunnel_batch import freeze, verify
        from tunnel_batch_report import report
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            freeze(root, {}, 2)
            (root/"001").mkdir()
            summary = report(root, verify(root))
            self.assertEqual(summary["verdict"], "insufficient")
            self.assertEqual(summary["total"], 160)
            self.assertEqual(summary["terminal"], {"interrupted": 1, "not_run": 159})
            self.assertEqual(len(summary["by_direction"]), 8)

    def test_wrong_portal_and_reentry_still_require_fresh_ready_feedback(self):
        from tunnel_batch_report import all_entries
        trace = [(0., 19.25, 11.8), (.005, 19.25, 11.95), (.01, 19.25, 11.8),
                 (.015, 19.25, 11.95)]
        hits = all_entries(trace, [[.005, "folded", False]], ROOT / WORLD / "world.yaml")
        self.assertEqual([(e["tunnel"], e["direction"], e["ready"]) for e in hits],
                         [("upper_right", 1, False), ("upper_right", 1, None)])

    def test_running_worker_is_not_an_interrupted_attempt(self):
        import fcntl
        from tunnel_batch import freeze, verify
        from tunnel_batch_report import report
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            freeze(root, {}, 2)
            (root/"001").mkdir()
            with (root/"manifest.json").open() as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                self.assertEqual(report(root, verify(root))["runs"][0]["status"], "in_progress")
