from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from sentry_sim_runtime.tunnel_geometry import PassageTunnel, next_planned_crossing, select_crossing


class TunnelCrossingTest(unittest.TestCase):
    def setUp(self):
        self.tunnel = PassageTunnel(12.25, 16.9, 12.85, 16.4, 13.478719, 13.828719,
                                    13.05, 13.8)
        self.tunnels = {"home_left": self.tunnel}
        self.apron = (16.26, 13.40)
        self.goal = (13.0, 11.0)

    def crossing(self, start, path=()):
        return select_crossing(self.tunnels, start, self.goal, path)

    def test_route_turning_away_in_approach_needs_no_handoff(self):
        path = (self.apron, (15.8, 13.0), (14.9, 12.6), self.goal)
        self.assertIsNone(self.crossing(self.apron, path))

    def test_route_through_roof_uses_planned_exit_from_approach(self):
        path = (self.apron, (13.5, 13.40), (12.6, 13.40), self.goal)
        self.assertEqual(self.crossing(self.apron, path), ("home_left", self.tunnel, -1))

    def test_incomplete_route_under_roof_exits_via_approach(self):
        path = (self.apron, (13.6, 13.40), (15.0, 12.7), self.goal)
        self.assertEqual(self.crossing(self.apron, path), ("home_left", self.tunnel, 1))

    def test_new_goal_without_a_path_still_clears_approach(self):
        self.assertEqual(self.crossing(self.apron), ("home_left", self.tunnel, 1))

    def test_continues_to_the_next_nearby_tunnel_on_the_plan(self):
        left = PassageTunnel(0.8, 4.35, 1.45, 3.2, 2.021, 2.374, 9.48, 10.24, axis="y")
        right = PassageTunnel(12.35, 17.1, 13.2, 16.35, 15.332, 15.682, 1.15, 1.9)
        tunnels = {"lower_left": left, "lower_right": right}
        start, exit_left = (9.9, 5.2), (9.9, 1.45)
        path = (start, exit_left, (12.35, 1.48), (17.95, 1.48))
        completed = {("lower_left", -1)}
        self.assertEqual(next_planned_crossing(tunnels, exit_left, path, completed),
                         ("lower_right", right, 1))
        self.assertIsNone(next_planned_crossing(tunnels, start, path, completed))
        completed.add(("lower_right", 1))
        self.assertIsNone(next_planned_crossing(tunnels, exit_left, path, completed))


if __name__ == "__main__":
    unittest.main()
