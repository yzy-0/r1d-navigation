import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'command' / 'g1'))
from edge_follow import EdgeRun, Surface, fit_surface


class EdgeFollowTest(unittest.TestCase):
    def test_supported_line_survives_floor_returns_and_scattered_points(self):
        x = np.linspace(-.68, .80, 100)
        wall = np.column_stack((x, np.full(100, .42), np.full(100, .4)))
        floor = np.column_stack((x, np.full(100, .34), np.zeros(100)))
        sparse = np.array([[.15, .31, .4], [.16, .31, .42], [.17, .31, .44]])
        surface = fit_surface(np.vstack((wall, floor, sparse)), (0., 0.), 0., .10, 1.)
        self.assertIsNotNone(surface)
        self.assertAlmostEqual(surface.gap((0., 0.), 0.), .177, places=3)
        self.assertIsNone(fit_surface(np.vstack((floor, sparse)), (0., 0.), 0., .10, 1.))

    def test_startup_prefers_surface_consistent_with_the_inspection_target(self):
        x = np.linspace(-.70, .85, 130)
        crossing = np.column_stack((x, .64 + .26*x, np.full(len(x), .4)))
        x = np.linspace(-.40, .35, 32)
        box = np.column_stack((x, np.full(len(x), .42), np.full(len(x), .4)))
        target = (5.53, 0.)
        points = np.vstack((box, crossing))

        self.assertGreater(abs(fit_surface(points, (0., 0.), 0., .10, 1.).distance(target)), .80)
        surface = fit_surface(points, (0., 0.), 0., .10, 1., target=target)
        self.assertIsNotNone(surface)
        self.assertAlmostEqual(surface.gap((0., 0.), 0.), .177, delta=.015)
        self.assertIsNone(fit_surface(crossing, (0., 0.), 0., .10, 1., target=target))

    def test_initial_heading_is_corrected_while_moving(self):
        surface = Surface((0., .42), 0., 1.)
        for yaw in (-.12, .12):
            pose = (1., (0., 0.), yaw)
            run = EdgeRun((5.53, .0), pose, surface, 1.)
            speed, turn = run.motion(pose, surface, 1., 1.)
            self.assertEqual(speed, .08)
            self.assertLess(yaw * turn, 0.)

    def test_field_gap_mode_holds_clearance_and_limits_heading_drift(self):
        start = (0., 0.)
        surface = Surface((0., .553), 0., 1.)
        run = EdgeRun((5.53, 0.), (1., start, 0.), surface, 1., target_gap=.30)
        self.assertEqual(run.motion((1., start, 0.), surface, 1., 1.), (.08, 0.))

        # Nearer returns tilted the fitted surface toward the left in the live run.
        later = (1.1, (.10, .02), .05)
        shifted = Surface((.10 - .47*np.sin(.11), .02 + .47*np.cos(.11)), .11, 1.1)
        run.motion(later, shifted, 1.1, 1.1)
        speed, turn = run.motion((1.2, later[1], later[2]), shifted._replace(stamp=1.2), 1.2, 1.2)
        self.assertEqual(speed, .08)
        self.assertEqual(turn, 0.)

    def test_field_gap_rejects_one_noisy_scan_and_tracks_chassis_motion(self):
        position = (0., 0.)
        surface = Surface((0., .543), 0., 1.)
        run = EdgeRun((5.53, 0.), (1., position, 0.), surface, 1., target_gap=.30)
        run.motion((1.08, position, 0.), surface._replace(stamp=1.08), 1.08, 1.08)
        noisy = Surface((0., .44), 0., 1.16)
        self.assertEqual(run.motion((1.16, position, 0.), noisy, 1.16, 1.16), (.08, 0.))
        self.assertAlmostEqual(run.control_gap, .30)
        speed, turn = run.motion((1.20, (.015, .08), 0.), noisy, 1.20, 1.20)
        self.assertEqual(speed, .08)
        self.assertEqual(turn, 0.)
        self.assertAlmostEqual(run.control_gap, .22)

    def test_inspection_gap_and_heading_corrections_do_not_abort(self):
        surface = Surface((0., .55), 0., 1.)
        run = EdgeRun((6., 0.), (1., (0., 0.), 0.), surface, 1., target_gap=.30,
                      gap_band=(.18, .34), strict=False)
        speed, turn = run.motion((1.1, (.4, -.16), .04), surface, 1.1, 1.1)
        self.assertGreater(speed, .15)
        self.assertLessEqual(speed, .25)
        self.assertGreater(turn, 0.)

    def test_large_inspection_correction_keeps_forward_speed_continuous(self):
        surface = Surface((0., .55), 0., 1.)
        run = EdgeRun((6., 0.), (1., (0., 0.), 0.), surface, 1., target_gap=.30,
                      gap_band=(.18, .34), strict=False)
        speed, turn = run.motion((1.1, (.10, -.15), .60), surface, 1.1, 1.1)
        self.assertGreaterEqual(speed, .25 * .65)
        self.assertLess(speed, .25)
        self.assertNotEqual(turn, 0.)
        self.assertEqual(run.motion((1.2, (6., 0.), 0.), surface, 1.2, 1.2), (0., 0.))

    def test_inspection_stops_forward_motion_after_large_yaw_divergence(self):
        surface = Surface((0., .55), 0., 1.)
        pose = (1., (0., 0.), 0.)
        run = EdgeRun((6., 0.), pose, surface, 1., target_gap=.30,
                      gap_band=(.18, .34), strict=False)

        speed, turn = run.motion((1.1, (1., 0.), 2.1), surface, 1.1, 1.1)

        self.assertEqual(speed, 0.)
        self.assertLess(turn, 0.)

    def test_short_dropout_reduces_speed_and_long_dropout_stops(self):
        surface = Surface((0., .42), 0., 1.)
        run = EdgeRun((5.53, 0.), (1., (0., 0.), 0.), surface, 1.)
        self.assertEqual(run.motion((1.5, (.04, 0.), 0.), surface, 1.5, 1.5), (.08, 0.))
        with self.assertRaisesRegex(ValueError, 'surface lost'):
            run.motion((1.7, (.06, 0.), 0.), surface, 1.7, 1.7)

    def test_stop_uses_projected_station(self):
        surface = Surface((0., .42), 0., 1.)
        run = EdgeRun((5.53, -.10), (1., (0., 0.), 0.), surface, 1.)
        run.previous_pose = (50., (5.49, .03), 0.)
        self.assertEqual(run.motion((50.1, (5.51, .03), 0.), surface, 50.1, 50.1), (0., 0.))
