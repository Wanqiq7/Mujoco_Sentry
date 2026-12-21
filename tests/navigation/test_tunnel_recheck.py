import unittest

from tunnel_recheck import first_fix


class ColdStart(unittest.TestCase):
    def test_registration_may_finish_after_measurement_but_before_observation(self):
        frames = [dict(t=10.285, observed_s=10.341, epoch=0, age_s=.056,
                       truth=[11.244, 13.458, 1.555], estimate=[2.092, 9.733, 3.086])]
        fixes = [dict(t=10.333, epoch=0, status="NORMAL", accepted=True)]
        result = first_fix(frames, fixes)
        self.assertEqual(result["first_normal"]["t"], 10.285)
        self.assertAlmostEqual(result["first_normal"]["error_m"], 9.881, delta=.002)
        self.assertIsNone(result["first_trusted"])

    def test_unknown_or_stale_registration_cannot_establish_trust(self):
        rows = [dict(t=t, observed_s=t + .01, epoch=0, age_s=.01, truth=[0, 0, 0],
                     estimate=[0, 0, 0]) for t in (1., 1.5, 2.)]
        results = [dict(t=1.02, epoch=0, status="NORMAL", accepted=True),
                   dict(t=2., epoch=0, status="NORMAL", accepted=True)]
        self.assertEqual(first_fix(rows, results)["first_trusted"]["t"], 2.)

    def test_overshoot_and_recovery_are_not_erased_by_later_correction(self):
        from tunnel_recheck import jump_recovery
        frames = [dict(t=t, epoch=0, age_s=.01, truth=[0, 0, 0], estimate=[x, 0, 0])
                  for t, x in ((1., 0), (1.1, 1.), (1.2, 1.2), (1.3, .1))]
        from tunnel_localization import analyze
        events = jump_recovery(analyze(frames, 1., 1.3), frames)
        self.assertEqual([e["kind"] for e in events], ["divergence", "correction"])
        self.assertAlmostEqual(events[0]["recovery_s"], .2)

    def test_endpoint_is_aligned_to_original_terminal_not_last_record(self):
        from tunnel_recheck import endpoint
        samples = [[1., 3., 4.], [2., 0., 0.]]
        self.assertEqual(endpoint(samples, 1.002, [0., 0.])["error_m"], 5.)
        self.assertIsNone(endpoint(samples, 1.5, [0., 0.]))

    def test_solver_pose_lower_bound_includes_full_odometry_and_mount(self):
        from tunnel_recheck import separation_bound
        self.assertAlmostEqual(separation_bound([0., 0.], [3., 4.], [0., 0., 1.], [0., 0., .4]), 3.6)
        self.assertEqual(separation_bound([0., 0.], [0., .2], [0., 0., .15], [.1, 0., 0.]), 0)
