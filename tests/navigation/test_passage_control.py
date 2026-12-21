"""Exercise the RMUC approach and stopping rules without ROS transport."""

import math
from pathlib import Path
import sys
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros"))
from sentry_sim_runtime.passage_control import PassageControl, approach_distances, should_fold
from sentry_sim_runtime.tunnel_geometry import PassageFailed, Tunnel


class PassageControlTest(unittest.TestCase):
    def test_rmuc_both_directions(self):
        config = yaml.safe_load((ROOT / "assets/worlds/rmuc-2026/world.yaml").read_text())
        for name, spec in config["autonomous_tunnel"].items():
            axis = spec.get("axis", "x")
            start, end, low, high = (("south", "north", "west", "east") if axis == "y"
                                     else ("west", "east", "south", "north"))
            tunnel = Tunnel(spec[start + "_entry"], spec[end + "_entry"],
                            spec[start + "_clear"], spec[end + "_clear"],
                            spec["roof_" + start], spec["roof_" + end],
                            spec[low], spec[high], axis=axis)
            for direction in (-1, 1):
                with self.subTest(tunnel=name, direction=direction):
                    entry = tunnel.west_entry if direction == 1 else tunnel.east_entry
                    _, clear, roof = approach_distances(tunnel, direction, entry - direction * .4)
                    self.assertTrue(should_fold(roof, clear, .05, 1.5))
                    control = PassageControl(2.)
                    vx, vy, wz = control.command(.18, -.13, direction * 1.5,
                                                  along=entry, now=0., roof=roof)
                    self.assertEqual(vx, direction * 1.5)
                    self.assertLess(vy, -.35)
                    self.assertGreater(wz, .4)

    def test_early_fold_uses_speed_and_clearance(self):
        self.assertFalse(should_fold(3., 2.3, 0., .5))
        self.assertTrue(should_fold(3., 2.3, 0., 2.5))
        self.assertTrue(should_fold(4., 1.5, 0., .5))
        self.assertFalse(should_fold(1., .5, 5., 1.5))

    def test_steering_keeps_passage_speed_at_the_roof(self):
        control = PassageControl(2.)
        for heading, lateral in ((.2, 0.), (0., -.2)):
            vx, vy, wz = control.command(heading, lateral, 1.5, along=1., now=0., roof=.34)
            self.assertEqual(vx, 1.5)
            self.assertLessEqual(abs(vy), .35)
            self.assertLessEqual(abs(wz), .4)

    def test_stuck_recovery_remains_bounded(self):
        control = PassageControl(2.)
        for i in range(5):
            along = -i * .55
            control.command(0., 0., 1.5, along=along, now=i * 3., roof=1.)
            command = control.command(0., 0., 1.5, along=along, now=i * 3. + 2.1, roof=1.)
            self.assertEqual(command[0], -.45)
            control.command(0., 0., 1.5, along=along - .55, now=i * 3. + 2.2, roof=1.)
        with self.assertRaisesRegex(PassageFailed, 'traction recovery limit'):
            control.command(0., 0., 1.5, along=-2.75, now=18., roof=1.)


if __name__ == "__main__":
    unittest.main()
