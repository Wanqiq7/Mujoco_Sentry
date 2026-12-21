import unittest


class SuspensionRegression(unittest.TestCase):
    def test_incomplete_contact_stream_and_partial_crossing_do_not_pass(self):
        from tunnel_suspension_regression import classify

        complete = dict(complete=True, roof_steps=0, sampled_steps=3000)
        self.assertEqual(classify(complete, .2, 3000, crossed=True), "clear")
        self.assertEqual(classify(complete, .2, 3000, crossed=False), "incomplete")
        self.assertEqual(classify(complete, .2, 3100, crossed=True), "incomplete")
        self.assertEqual(classify(dict(complete, complete=False), .2, 3000, crossed=True), "incomplete")
        self.assertEqual(classify(dict(complete, roof_steps=1), .2, 3000, crossed=True), "contact")
        self.assertEqual(classify(complete, -.2, 3000, crossed=True), "overlap")

    def test_retreat_and_terminal_sample(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from tunnel_suspension_regression import crossing

        lines = dict(approach=1., entry=2., exit=3., clear=4.)
        with TemporaryDirectory() as tmp:
            poses = Path(tmp) / "poses.txt"
            positions = [0, 1, 2, 0, 1, 2, 3]
            poses.write_text("".join(f"pose {700+i} {x} 0 0\n" for i, x in enumerate(positions)))
            end = dict(step=707, along=4., across=0.)
            times, ok = crossing(poses, end, "x", 1, -1, 1, lines)
            self.assertTrue(ok)
            self.assertAlmostEqual(times["approach"], .704)
            end["across"] = 1.1
            self.assertFalse(crossing(poses, end, "x", 1, -1, 1, lines)[1])
