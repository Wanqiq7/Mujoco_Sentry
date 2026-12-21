import unittest
from operator_report import evaluate


class OperatorEvidence(unittest.TestCase):
    def test_reauthorization_requires_manual_then_a_fresh_command(self):
        events = [dict(event="manual", t=1.), dict(event="auto", t=2.)]
        controls = [dict(t_s=1.02, source="manual", online=1, vx=0, vy=.1)]
        report = evaluate("inside", events, controls)
        self.assertFalse(report["checks"]["navigation_resumed"])
        self.assertEqual(report["manual_s"], 1.02)

    def test_cancel_confirmation_does_not_hide_restarted_goal(self):
        events = [dict(event="cancel", t=1.),
                  dict(event="after_cancel", t=2., state="canceled", pending=1)]
        self.assertFalse(evaluate("cancel", events, [])["checks"]["remained_canceled"])

    def test_no_evidence_cannot_be_a_pass(self):
        for phase in ("approach", "exit", "inside", "direct", "managed", "reset", "fresh"):
            self.assertFalse(evaluate(phase, [], [])["passed"])

    def crossing(self, xs, feedback, skip=()):
        events = [dict(event="goal", t=0.)]
        events.extend(dict(event="posture", t=t, stamp=t, ready=ready, target="folded")
                      for t, ready in feedback)
        events.append(dict(event="finished", t=.1))
        trace = [(i*.005, x, 13.41, .2, .2) for i, x in enumerate(xs) if i not in skip]
        return evaluate("direct", events, [], trace)["checks"]

    def test_stale_feedback_and_repeated_crossings(self):
        xs = [12., 12.6, 13., 12., 13., 16.5, 17.]
        self.assertFalse(self.crossing(xs, [(0., True)])["folded_at_entry"])
        self.assertFalse(self.crossing(xs, [(.01, False), (.02, True)])["folded_at_entry"])
        self.assertTrue(self.crossing(xs, [(.01, True), (.02, True)])["folded_at_entry"])

    def test_gap_before_approach_does_not_certify_continuity(self):
        xs = [11., 11.2, 11.5, 12.6, 13., 16.5, 17.]
        self.assertFalse(self.crossing(xs, [(.02, True)], (1,))["continuous"])
        self.assertTrue(self.crossing(xs, [(.02, True)])["continuous"])
