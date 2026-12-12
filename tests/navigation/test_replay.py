import unittest
from replay import first_difference


class TraceTest(unittest.TestCase):
    def test_same_observation(self):
        row = {"tick": 1, "source": 1, "vx": 0.5, "vy": -1.0, "wz": 0.0, "valid": False}
        trace = [row, dict(row, tick=2)]
        self.assertIsNone(first_difference(trace, [dict(row, vx=0.500009), trace[1]]))
        for change in (
            dict(vx=-1.0, vy=0.5),
            dict(source=0),
            dict(valid=True),
            dict(wz=float("nan")),
            dict(tick=0),
        ):
            self.assertEqual(
                first_difference(trace, [row, dict(trace[1], **change)])["index"], 1
            )
        self.assertIsNotNone(first_difference(trace, trace[:1]))
        self.assertIsNotNone(first_difference([], []))
        self.assertIsNotNone(first_difference([row], [dict(row, valid=0)]))

    def test_expiry_is_independent_of_axis_and_ramp(self):
        from replay import timing_difference, verify_reset

        moving = dict(tick=0, source=1, vx=1.0, vy=0.0, wz=0.0)
        stopped = dict(moving, tick=1, source=0, vx=0.0)
        actual = [dict(moving, vx=0.0, vy=0.006), dict(stopped, source=1)]
        self.assertEqual(timing_difference([moving, stopped], actual)["index"], 1)
        verify_reset([moving, stopped], 1)
        with self.assertRaises(ValueError):
            verify_reset([moving, stopped, moving], 1)
