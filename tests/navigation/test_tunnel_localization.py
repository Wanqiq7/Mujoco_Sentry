import math
import unittest

from tunnel_localization import analyze


def frame(t, truth=(0, 0, 0), estimate=(0, 0, 0), **values):
    return dict(t=t, truth=truth, estimate=estimate, epoch=0, **values)


class LocalizationTest(unittest.TestCase):
    def test_real_motion_and_yaw_wrap_do_not_trigger_jump(self):
        rows = [
            frame(1, (0, 0, 3.13), (0.02, 0, -3.13)),
            frame(1.05, (0.2, 0, -2.7), (0.22, 0, -2.7)),
            frame(1.1, (0.2, 0, -2.7), (0.22, 0, -2.7)),
        ]
        report = analyze(rows, 1, 1.1)
        self.assertEqual(report["verdict"], "clear")
        self.assertAlmostEqual(report["comparisons"][0]["yaw_rad"], 2 * math.pi - 6.26)

    def test_jump_then_correction_are_both_retained(self):
        rows = [frame(.95), frame(1), frame(1.05, estimate=(.6, 0, 0)), frame(1.1)]
        result = analyze(rows, 1, 1.1)
        self.assertEqual(result["verdict"], "jump")
        self.assertEqual(result["onset"]["phase"], "after_exit")
        self.assertEqual(result["onset"]["before"]["t"], 1)
        self.assertEqual(result["recovered_s"], 1.1)
        self.assertEqual([j["kind"] for j in result["jumps"]], ["divergence", "correction"])

    def test_startup_error_persists_without_new_jump(self):
        rows = [frame(t, estimate=(0, 0, 1.5)) for t in (.95, 1, 1.05)]
        result = analyze(rows, 1, 1.05)
        self.assertEqual(result["onset"]["phase"], "first_fix")
        self.assertTrue(result["offset_at_exit"])
        self.assertEqual(result["jumps"], [])

    def test_missing_samples_epoch_boundary_and_stale_data_cannot_clear_window(self):
        for bad in [dict(epoch=1), dict(age_s=.2), dict(estimate=None), dict(t=1.2)]:
            with self.subTest(bad=bad):
                final = dict(frame(1.05, estimate=(2, 0, 0)), **bad)
                result = analyze([frame(1), final], 1, final["t"])
                self.assertEqual(result["verdict"], "insufficient")
                self.assertEqual(result["jumps"], [])
        self.assertEqual(analyze([], 1, 2)["verdict"], "insufficient")
        self.assertEqual(analyze([frame(1)], None, 2)["verdict"], "insufficient")

    def test_historical_gicp_output_alone_cannot_supply_body_pose(self):
        from tunnel_localization import aligned
        obs = dict(states=[[1, "executing"]], pos=[[1, 1, 0, 0, 1, 0, 0, 0]])
        gicp = [dict(t=1, epoch=0, tx=1, ty=0, yaw=0, status="NORMAL")]
        frames = aligned(obs, [], gicp, [], [])
        self.assertIsNone(frames[0]["estimate"])
        self.assertEqual(frames[0]["truth"], [1, 0, 0])
        self.assertEqual(analyze(frames, 1, 2)["verdict"], "insufficient")

    def test_first_offset_after_gap_is_not_labelled_startup(self):
        result = analyze([frame(.2), frame(.5, estimate=(.5, 0, 0))], 1, 2)
        self.assertEqual(result["onset"]["phase"], "after_gap")

    def test_growing_offset_under_jump_threshold_is_drift(self):
        result = analyze([frame(.5), frame(.6, estimate=(.3, 0, 0)),
                          frame(.7, estimate=(.6, 0, 0))], 1, 2)
        self.assertEqual(result["onset"]["phase"], "drift")
        self.assertEqual(result["jumps"], [])

    def test_explicit_tf_outage_makes_window_incomplete_even_between_close_poses(self):
        from tunnel_localization import aligned
        obs = dict(states=[], pos=[[t, 0, 0, 0, 1, 0, 0, 0] for t in (1, 1.1)])
        fixes = [dict(t=1, estimate=[0, 0, 0], observed_s=1.01),
                 dict(missing="no transform", observed_s=1.05),
                 dict(t=1.1, estimate=[0, 0, 0], observed_s=1.12)]
        rows = aligned(obs, fixes, [dict(t=.9, epoch=0)], [], [])
        self.assertEqual(analyze(rows, 1, 1.1)["verdict"], "insufficient")

    def test_edges_of_window_cannot_hide_outages_or_resets(self):
        from tunnel_localization import aligned
        obs = dict(states=[], pos=[[t, 0, 0, 0, 1, 0, 0, 0] for t in (1.05, 1.15)])
        fixes = [dict(t=t, observed_s=t, estimate=[0, 0, 0]) for t in (1.05, 1.15)]
        for observations, resets in (([dict(observed_s=1.01, missing="no transform"), *fixes], []),
                                     (fixes, [(1.16, 1)])):
            with self.subTest(resets=resets):
                rows = aligned(obs, observations, [dict(t=.95, epoch=0)], [], resets)
                self.assertEqual(analyze(rows, 1, 1.2)["verdict"], "insufficient")
