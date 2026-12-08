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

    def test_initial_heading_is_corrected_while_moving(self):
        surface = Surface((0., .42), 0., 1.)
        for yaw in (-.12, .12):
            pose = (1., (0., 0.), yaw)
            run = EdgeRun((5.53, .0), pose, surface, 1.)
            speed, turn = run.motion(pose, surface, 1., 1.)
            self.assertEqual(speed, .08)
            self.assertLess(yaw * turn, 0.)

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
