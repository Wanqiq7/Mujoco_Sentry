"""Integration tests for the native, per-step RMUC evidence trace."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tunnel_contacts import report

ROOT = Path(__file__).resolve().parents[2]
PROBE = None


# Copy of a solved underside contact, with the other contacts omitted.
HEADER = """period_s\t0.001
geom\t17\tMID360_world_collision\t1\t2
flex\t0\trmuc_2026_collision\t2\t1\t0.0005
"""
PAIR = ("pair\t17\t-1\t-1\t0\t-1\t5504\t-1\t-1\t0\t34\t-0.000423"
        "\t13.531\t13.3266\t0.192902\t0\t0.0264\t0.99965\n")


class Coverage(unittest.TestCase):
    def summarize(self, body, header=HEADER):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.tsv"
            path.write_text(header + body)
            return report(path, "home_left")["rounds"][0]

    def test_post_step_ticks_preserve_time_and_require_every_sample(self):
        valid = "step\t1\t1\t1\t0\n" + PAIR + "step\t1\t2\t0\t0\nend\t1\t2\n"
        result = self.summarize(valid)
        self.assertTrue(result["complete"])
        self.assertEqual(result["events"][0]["first_step"], 1)
        self.assertEqual(result["roof_steps"], 1)
        for broken in (
            valid.replace("step\t1\t2", "step\t1\t3"),
            valid.replace("step\t1\t2", "step\t1\t1"),
            valid.replace("step\t1\t1", "step\t1\t2").replace("step\t1\t2\t0", "step\t1\t3\t0"),
            valid.replace("end\t1\t2", "end\t1\t3"),
        ):
            self.assertFalse(self.summarize(broken)["complete"])

    def test_missing_frame_pair_footer_or_collision_layer_is_not_zero(self):
        for trace in ("step\t1\t1\t0\t0\nend\t1\t2\n",
                      "step\t1\t0\t1\t0\nend\t1\t1\n",
                      "step\t1\t0\t0\t0\n", ""):
            with self.subTest(trace=trace):
                result = self.summarize(trace)
                self.assertFalse(result["complete"])
                self.assertIsNone(result["roof_steps"])
        disabled = HEADER.replace("collision\t2\t1", "collision\t0\t0")
        self.assertFalse(self.summarize("step\t1\t0\t0\t0\nend\t1\t1\n", disabled)["complete"])

    def test_batch_counts_impacts_even_outside_the_planned_route(self):
        other = PAIR.replace("13.531\t13.3266\t0.192902", "15.5\t1.4812\t0.191054")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.tsv"
            path.write_text(HEADER + "step\t1\t0\t1\t0\n" + other + "end\t1\t1\n")
            self.assertEqual(report(path, "home_left")["rounds"][0]["roof_steps"], 0)
            self.assertEqual(report(path, None)["rounds"][0]["roof_steps"], 1)

    def test_missing_surface_reference_is_incomplete(self):
        pair = PAIR.replace("\t-1\t0\t-1\t5504", "\t-1\t1\t-1\t5504")
        result = self.summarize("step\t1\t0\t1\t0\n" + pair + "end\t1\t1\n")
        self.assertIsNone(result["roof_steps"])
        self.assertEqual(result["raw_pairs"], 1)

    def test_inactive_and_positive_gap_candidates_do_not_count(self):
        pairs = PAIR.replace("\t0\t34", "\t1\t-1") + PAIR.replace("-0.000423", "0.0001")
        result = self.summarize("step\t1\t0\t2\t0\n" + pairs + "end\t1\t1\n")
        self.assertEqual(result["candidate_only"], 2)
        self.assertEqual(result["roof_steps"], 0)


@unittest.skipUnless(__name__ == "__main__", "run via CTest tunnel-contact-rmuc-2026")
class NativeTrace(unittest.TestCase):
    def test_observation_is_read_only(self):
        with tempfile.TemporaryDirectory() as directory:
            command = [PROBE, "--assets", ROOT / "assets", "--config",
                       ROOT / "config/simulation.yaml", "--scene", "rmuc-2026",
                       "--xml", Path(directory) / "model.xml", "--no-lidar", "--headless"]
            env = os.environ.copy()
            env.pop("SENTRY_CONTACT_DIR", None)
            off = subprocess.check_output(command + ["--rebuild-xml"], env=env)
            self.assertFalse(list(Path(directory).glob("contacts-*")))
            model = (Path(directory) / "model.xml").read_bytes()
            on = subprocess.check_output(command + ["--rebuild-xml"],
                                         env=dict(env, SENTRY_CONTACT_DIR=directory))
            self.assertEqual(model, (Path(directory) / "model.xml").read_bytes())
            self.assertEqual(off, on)
            self.assertEqual(len(on.splitlines()), 315)
            trace, = Path(directory).glob("contacts-*.tsv")
            first, second = report(trace, "home_left")["rounds"]
            self.assertTrue(first["complete"])
            self.assertEqual(first["expected_steps"], 301)
            self.assertEqual(first["roof_steps"], 0)
            self.assertEqual(set(first["observed_steps_by_surface"]), {"wheel_ground"})
            self.assertEqual(second["expected_steps"], 7)
            self.assertEqual(second["roof_steps"], 4)
            self.assertEqual(second["observed_steps_by_surface"]["side"], 1)
            self.assertEqual(second["raw_pairs"], sum(map(int, on.splitlines()[302::2])))
            roof = [e for e in second["events"] if e["surface"] == "roof"]
            self.assertEqual([(e["first_step"], e["last_step"]) for e in roof],
                             [(1, 1), (3, 5)])
            self.assertEqual(roof[1]["parts"], ["MID360_world_collision"])
            self.assertAlmostEqual(roof[1]["min_distance_m"], -.0003322, places=5)


if __name__ == "__main__":
    PROBE = sys.argv.pop(1)
    unittest.main()
