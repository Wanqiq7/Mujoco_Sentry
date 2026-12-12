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
