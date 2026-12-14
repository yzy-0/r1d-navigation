from pathlib import Path
import math
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "command" / "g1"))
from r1d_path_tracker import PathTracker


class PoseStamp(float):
    def to_sec(self):
        return float(self)


class PathTrackerTest(unittest.TestCase):
    def setUp(self):
        self.tracker = PathTracker()
        self.path = SimpleNamespace(length=4., lookahead=lambda *_: (3.8, (-.2, -.1)))

    def command(self, distance, stamp, trajectory=401, goal=1, yaw=0., final_yaw=1.):
        return self.tracker.command(goal, trajectory, self.path, (0., 0.), yaw, final_yaw,
                                    distance, True, PoseStamp(stamp))

    def test_return_turn_uses_final_projection_even_across_replans(self):
        self.path.lookahead = lambda *_: (3.8, (0., 0.))
        for i, yaw in enumerate((2.53, 2., 1.5, 1., .5, .09)):
            x = .303 * math.cos(yaw) + .024 * math.sin(yaw) - .303
            y = .303 * math.sin(yaw) - .024 * math.cos(yaw) + .024
            vx, wz = self.tracker.command(1, i, self.path, (x, y), yaw, 0.,
                                          math.hypot(x, y), True, PoseStamp(i+1),
                                          home=(0., 0.))
            self.assertEqual(vx, 0.)
            self.assertEqual(wz < 0., yaw > .12)
            self.assertTrue(self.tracker.goal_alignment)

    def test_raw_near_home_is_not_enough_to_turn_if_projected_position_is_far(self):
        self.path.lookahead = lambda *_: (3.8, (0., 0.))
        vx, _ = self.tracker.command(1, 2, self.path, (-.18, 0.), 0., math.pi,
                                     .18, True, PoseStamp(1.),
                                     home=(0., 0.))
        self.assertGreater(vx, 0.)
        self.assertFalse(self.tracker.goal_alignment)

    def test_endpoint_only_cannot_translate_or_turn_away_from_home(self):
        self.assertEqual(self.tracker.command(1, 1, None, (-.18, 0.), 0., math.pi,
                                              .18, True, PoseStamp(1.), home=(0., 0.)), (0., 0.))
        self.assertEqual(self.tracker.diagnostic_state, 'WAIT_RETURN_POSITION')

    def test_distance_jitter_does_not_reverse_final_turn_after_a_replan(self):
        self.assertGreater(self.command(.11, 1.)[1], 0.)
        self.assertEqual(self.tracker.diagnostic_values['state'], 'FINAL_ALIGNMENT_TURN')
        self.assertEqual(self.command(.46, 1.08, trajectory=402), (0., 0.))
        self.assertEqual(self.tracker.diagnostic_values['state'], 'FINAL_ALIGNMENT_OUTSIDE_HOLD')
        self.assertAlmostEqual(self.tracker.diagnostic_values['outside_duration_s'], 0.)
        self.assertEqual(self.command(.46, 1.08, trajectory=402), (0., 0.))
        self.assertEqual(self.command(.46, 1.16, trajectory=402), (0., 0.))
        vx, wz = self.command(.30, 1.24, trajectory=402)
        self.assertEqual(vx, 0.)
        self.assertGreater(wz, 0.)

    def test_sustained_distance_increase_releases_final_alignment(self):
        self.command(.11, 1.)
        self.assertEqual(self.command(.46, 1.08), (0., 0.))
        self.assertEqual(self.command(.46, 1.24), (0., 0.))
        self.assertLess(self.command(.46, 1.90)[1], 0.)
        self.assertFalse(self.tracker.goal_alignment)
        self.assertEqual(self.tracker.diagnostic_values['state'], 'PATH_TURN')
        self.assertAlmostEqual(self.tracker.diagnostic_events[0]['outside_duration_s'], .82)
        self.assertEqual(
            [(event['from'], event['to']) for event in self.tracker.diagnostic_events],
            [('FINAL_ALIGNMENT_OUTSIDE_HOLD', 'FINAL_ALIGNMENT_EXIT'),
             ('FINAL_ALIGNMENT_EXIT', 'PATH_TURN')],
        )

    def test_new_goal_clears_final_alignment(self):
        self.command(.11, 1.)
        self.command(.30, 1.08, goal=2)
        self.assertFalse(self.tracker.goal_alignment)

    def test_terminal_alignment_starts_before_path_tracking_reaches_the_goal(self):
        vx, wz = self.command(.20, 1.)
        self.assertEqual(vx, 0.)
        self.assertGreater(wz, 0.)
        self.assertEqual(self.tracker.diagnostic_values['state'], 'FINAL_ALIGNMENT_TURN')

    def test_final_alignment_uses_a_low_rate_near_the_heading_tolerance(self):
        vx, wz = self.command(.20, 1., yaw=0., final_yaw=.13)
        self.assertEqual(vx, 0.)
        self.assertAlmostEqual(wz, .091)

    def test_replan_releases_the_old_heading_when_new_path_is_already_aligned(self):
        position = (-3.88, 1.38)
        yaw = -2.63
        self.path.lookahead = lambda *_: (0., (-4.38, 1.35))
        self.tracker.command(1, 30, self.path, position, -2., 0., 7., False)
        self.assertIsNotNone(self.tracker.turn_heading)
        self.path.lookahead = lambda *_: (0., (-4.35, 1.20))

        vx, wz = self.tracker.command(1, 34, self.path, position, yaw, 0., 7., False)

        self.assertGreater(vx, 0.)
        self.assertIsNone(self.tracker.turn_heading)
        self.assertEqual(self.tracker.diagnostic_values['state'], 'PATH_TRACKING')
        self.assertEqual(self.tracker.diagnostic_events[0]['event'], 'PATH_TURN_REPLAN')

    def test_replan_updates_the_heading_while_a_large_turn_is_still_needed(self):
        self.path.lookahead = lambda *_: (0., (0., 1.))
        self.tracker.command(1, 30, self.path, (0., 0.), 0., 0., 7., False)
        self.path.lookahead = lambda *_: (0., (0., -1.))

        vx, wz = self.tracker.command(1, 32, self.path, (0., 0.), 0., 0., 7., False)

        self.assertEqual(vx, 0.)
        self.assertLess(wz, 0.)
        self.assertAlmostEqual(self.tracker.turn_heading, -1.5707963267948966)


if __name__ == "__main__":
    unittest.main()
