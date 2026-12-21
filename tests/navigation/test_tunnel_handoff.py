import unittest

from tunnel_handoff import intervals


class Handoff(unittest.TestCase):
    def test_silence_and_zero_inputs_are_separate(self):
        result = intervals([[1., 0, 0, 0], [1.2, .5, 0, 0], [1.6, 0, 0, .3]], 2.)
        self.assertEqual(result["zero_requests_s"], [[1., 1.2]])
        self.assertEqual(result["silence_after_deadline_s"], [[1.45, 1.6], [1.85, 2.]])
        self.assertAlmostEqual(result["max_gap_s"], .4)
