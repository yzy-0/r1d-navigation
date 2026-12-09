import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "command"))
from costmap_guard import (
    CHASSIS_HALF_WIDTH_M, navigation_sweep, rotation_sweep_obstacle, straight_sweep_obstacle,
    sweep_obstacle,
)


def single_cell(x, y, occupancy=100):
    resolution = .05
    size = 40
    index = size // 2
    offset = (index + .5) * resolution
    data = [0] * (size * size)
    data[index * size + index] = occupancy
    return NS(info=NS(width=size, height=size, resolution=resolution,
                      origin=NS(position=NS(x=x - offset, y=y - offset))), data=data)


class RotationSweepTest(unittest.TestCase):
    def test_short_turn_uses_the_requested_direction(self):
        grid = single_cell(.16, .31)
        self.assertIsNone(rotation_sweep_obstacle(grid, (0., 0.), 0., -.24))
        self.assertIsNotNone(rotation_sweep_obstacle(grid, (0., 0.), 0., .24))

    def test_recorded_turn_still_detects_a_cell_touching_the_chassis(self):
        position = (.793467, 6.421927)
        yaw = .760373
        for occupancy in (100, -1):
            self.assertIsNotNone(rotation_sweep_obstacle(
                single_cell(.725, 6.675, occupancy), position, yaw, -.20,
            ))

    def test_reported_right_turn_clears_forward_cell(self):
        position, yaw = (4.66291615, .47845375), -1.85529990
        grid = single_cell(4.375, .175)
        centers, radius = navigation_sweep(position, yaw, 0., -.24, 0.)
        self.assertIsNone(sweep_obstacle(grid, centers, radius))

    def test_turn_keeps_clearance_behind_the_axle(self):
        for occupancy in (100, -1):
            centers, radius = navigation_sweep((0., 0.), math.pi / 2, 0., .24, 0.)
            self.assertIsNotNone(sweep_obstacle(single_cell(0., -.409, occupancy), centers, radius))

    def test_logged_turn_cell_outside_revised_envelope(self):
        grid = single_cell(.3666, .2396)
        for direction in (-1., 1.):
            centers, radius = navigation_sweep((0., 0.), 0., 0., direction * .24, 0.)
            self.assertIsNotNone(sweep_obstacle(grid, centers, .45))
            self.assertIsNone(sweep_obstacle(grid, centers, radius))

    def test_close_and_unknown_cells_still_block(self):
        centers, radius = navigation_sweep((0., 0.), 0., 0., .24, 0.)
        for occupancy in (100, -1):
            self.assertIsNotNone(sweep_obstacle(single_cell(.335, 0., occupancy), centers, radius))

    def test_translating_sweeps_keep_their_envelopes(self):
        self.assertTrue(math.isclose(navigation_sweep((0., 0.), 0., .10, .20, .30)[1], .3125))
        self.assertTrue(math.isclose(navigation_sweep((0., 0.), 0., .01, .20, .12)[1], .462))


class StraightSweepTest(unittest.TestCase):
    def test_inspection_forward_clearance_follows_the_checked_correction(self):
        position = (-1.5838401930149142, 3.9034832777150887)
        yaw = .8656699880452919
        side = single_cell(-1.575, 4.375)
        curvature = -.006648424176534858 / .14
        self.assertIsNotNone(straight_sweep_obstacle(side, position, yaw, .59))
        self.assertIsNone(straight_sweep_obstacle(side, position, yaw, .59, curvature))
        ahead = single_cell(position[0] + .76 * math.cos(yaw), position[1] + .76 * math.sin(yaw))
        self.assertIsNotNone(straight_sweep_obstacle(ahead, position, yaw, .59, curvature))

    def test_latest_inspection_stop_allows_the_checked_heading_correction(self):
        position = (-1.5894996778525463, 3.891899481730822)
        yaw = .866949644380758
        grid = single_cell(-1.575, 4.375)
        self.assertIsNone(straight_sweep_obstacle(grid, position, yaw, .30, -.01573760203901121 / .14))
        self.assertIsNone(straight_sweep_obstacle(grid, position, yaw, .59))

    def test_reported_side_cells_clear_both_straight_checks(self):
        for position, yaw, wz, cell_position in (
            ((-3.33398462, 1.79346373), .89659712, .00829379, (-3.375, 2.275)),
            ((-3.19773222, 1.97342244), .89541759, -.00054467, (-3.275, 2.425)),
        ):
            with self.subTest(cell=cell_position):
                grid = single_cell(*cell_position)
                self.assertIsNotNone(sweep_obstacle(grid, *navigation_sweep(position, yaw, .14, wz, .30)))
                self.assertIsNone(straight_sweep_obstacle(grid, position, yaw, .30, wz / .14))
                self.assertIsNone(straight_sweep_obstacle(grid, position, yaw, .59))

    def test_edge_side_margin_clears_field_stop_without_admitting_a_forward_hit(self):
        position = (-3.39796711380975, 1.905614194440067)
        yaw = .8617319875024002
        cell = single_cell(-3.3749999623745683, 2.3750000443309545)
        self.assertIsNotNone(straight_sweep_obstacle(cell, position, yaw, .30))
        self.assertIsNone(straight_sweep_obstacle(cell, position, yaw, .0874))
        self.assertIsNone(straight_sweep_obstacle(cell, position, yaw, .59, half_width=CHASSIS_HALF_WIDTH_M))
        ahead = single_cell(position[0] + .70 * math.cos(yaw), position[1] + .70 * math.sin(yaw))
        self.assertIsNotNone(straight_sweep_obstacle(ahead, position, yaw, .59, half_width=CHASSIS_HALF_WIDTH_M))
        near_side = single_cell(position[0] - .27 * math.sin(yaw), position[1] + .27 * math.cos(yaw))
        self.assertIsNotNone(straight_sweep_obstacle(near_side, position, yaw, .59, half_width=CHASSIS_HALF_WIDTH_M))

    def test_logged_braking_hit_is_outside_the_actual_chassis(self):
        position = (-3.3077328161828, 1.9944449267721684)
        yaw = .845421104401783
        distance = .09544289129339248
        side = single_cell(-3.3249999623745685, 2.4250000443309547)
        self.assertIsNotNone(straight_sweep_obstacle(side, position, yaw, distance))
        self.assertIsNone(straight_sweep_obstacle(side, position, yaw, distance,
                                                  half_width=CHASSIS_HALF_WIDTH_M))
        ahead = single_cell(position[0] + .31 * math.cos(yaw), position[1] + .31 * math.sin(yaw))
        self.assertIsNotNone(straight_sweep_obstacle(ahead, position, yaw, distance,
                                                     half_width=CHASSIS_HALF_WIDTH_M))

    def test_occupied_and_unknown_cells_in_the_driving_strip_block(self):
        for occupancy in (100, -1):
            with self.subTest(occupancy=occupancy):
                self.assertIsNotNone(straight_sweep_obstacle(single_cell(.78, 0., occupancy), (0., 0.), 0., .59))
                self.assertIsNotNone(straight_sweep_obstacle(single_cell(.1, .28, occupancy), (0., 0.), 0., 0.))

    def test_turning_sweep_checks_the_outside_corner(self):
        grid = single_cell(.61, .32)
        self.assertIsNone(straight_sweep_obstacle(grid, (0., 0.), 0., .5))
        self.assertIsNotNone(straight_sweep_obstacle(grid, (0., 0.), 0., .5, .7))
