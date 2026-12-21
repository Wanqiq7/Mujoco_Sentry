"""Geometry controls using measured RMUC vertices. No ROS process required."""
import math
import unittest

from tunnel_clearance import roof_box


class Survey(unittest.TestCase):
    def test_finite_underside_from_two_triangles(self):
        a = (13.4787188, 13.8060904, .18052758)
        b = (13.8287191, 13.8060904, .18052758)
        c = (13.4787188, 13.0088873, .20158102)
        d = (13.8287191, 13.0088873, .20158102)
        x, y, z, tilt, half_x, half_y = roof_box([a, b, c, c, b, d])
        self.assertAlmostEqual(x, 13.653719, places=6)
        self.assertAlmostEqual(y, 13.407489, places=6)
        self.assertAlmostEqual(z, .1910543)
        self.assertAlmostEqual(tilt, -.026403, delta=.000001)
        self.assertAlmostEqual(half_x, .175, places=6)
        self.assertAlmostEqual(math.cos(tilt) * half_y, .39860155)

    def test_replay_matches_reference_in_both_overlap_and_clearance(self):
        import importlib.util
        from pathlib import Path
        history = Path(__file__).resolve().parents[2] / "output/tunnel-check"
        if not importlib.util.find_spec("mujoco") or not history.is_dir():
            self.skipTest("needs MuJoCo 4.1 and the local historical samples")
        from tunnel_clearance import survey
        for case, expected in (("current/home_left", -1.31), ("current/upper_right", 15.90)):
            record = history / case
            result = survey(record, record.name)
            self.assertAlmostEqual(result["legacy"]["mm"], expected, delta=.01)
            self.assertIsNone(result["observed"])

    def test_unobserved_contacts_do_not_count_as_clear(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from tunnel_clearance import observed
        with TemporaryDirectory() as path:
            self.assertIsNone(observed(Path(path), "home_left"))
            (Path(path) / "contacts-a.tsv").write_text("step\t1\t0\t0\t0\n")
            result = observed(Path(path), "home_left")
            self.assertFalse(result["complete"])
            self.assertIsNone(result["roof_steps"])

    def test_half_millimetre_layer_counted_once_for_interior_corner(self):
        from tunnel_clearance import corner_gap_mm
        surface = (0., 0., .2, 0., .175, .39)
        self.assertAlmostEqual(corner_gap_mm((0., 0., .199), surface, .0005), .5)
        self.assertAlmostEqual(corner_gap_mm((0., 0., .201), surface, .0005), -1.5)
        self.assertIsNone(corner_gap_mm((.18, 0., .201), surface, .0005))
