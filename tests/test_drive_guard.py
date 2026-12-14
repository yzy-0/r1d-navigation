import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'command'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'command/g1'))

from test_rotation_sweep import single_cell


class Twist:
    def __init__(self):
        self.linear = NS(x=0., y=0., z=0.)
        self.angular = NS(x=0., y=0., z=0.)


def load_guard():
    messages = NS(PoseStamped=object, Twist=Twist, TwistStamped=object)
    sensor_messages = NS(PointCloud2=object)
    stubs = {
        'rosgraph': NS(), 'rospy': NS(),
        'geometry_msgs': NS(msg=messages), 'geometry_msgs.msg': messages,
        'nav_msgs': NS(msg=NS(OccupancyGrid=object, Odometry=object)),
        'nav_msgs.msg': NS(OccupancyGrid=object, Odometry=object),
        'sensor_msgs': NS(msg=sensor_messages, point_cloud2=NS()),
        'sensor_msgs.msg': sensor_messages,
        'std_msgs': NS(msg=NS(Bool=object, String=object)),
        'std_msgs.msg': NS(Bool=object, String=object),
        'inspection_mission': NS(InspectionMission=object, check_route=None),
    }
    path = Path(__file__).resolve().parents[1] / 'command/g1/drive_guard.py'
    spec = importlib.util.spec_from_file_location('guard_under_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


class DriveGuardTurnTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_guard()

    def setUp(self):
        self.guard = self.module.DriveGuard.__new__(self.module.DriveGuard)

    def test_recorded_side_cell_does_not_stop_requested_or_measured_rotation(self):
        position = (-3.8661634445774777, 1.3675144382125057)
        yaw = -2.4063369648211586
        grid = single_cell(-4.024999965354799, 1.725000042840838)
        requested = Twist()
        requested.angular.z = -.24
        feedback = Twist()
        feedback.angular.z = .20560301542282103

        for age in (.054702281, .18, .35):
            with self.subTest(perception_age=age):
                problem = self.guard.navigation_clearance_problem(
                    grid, None, position, yaw, requested, feedback, age,
                )
                self.assertIsNone(problem)

    def test_rotation_still_detects_a_real_obstacle_and_unknown_cell(self):
        requested = Twist()
        requested.angular.z = .24
        for occupancy in (100, -1):
            with self.subTest(occupancy=occupancy):
                problem = self.guard.navigation_clearance_problem(
                    single_cell(.16, .31, occupancy), None, (0., 0.), 0.,
                    requested, Twist(), .5,
                )
                self.assertIsNotNone(problem)

    def test_empty_local_grid_does_not_prove_a_static_rotation_hit_is_clear(self):
        requested = Twist()
        requested.angular.z = .24
        problem = self.guard.navigation_clearance_problem(
            single_cell(.16, .31, 0), single_cell(.16, .31), (0., 0.), 0.,
            requested, Twist(), .5)
        self.assertEqual(problem[1]['grid'], 'static')

    def test_field_curved_turn_ignores_local_side_cell_outside_chassis(self):
        # Captured from r1d-g1-drive.6EXfPK: the old circular 0.3125 m
        # envelope hit this local cell although the R1-D chassis centreline
        # stayed outside it during the requested arc.
        position = (-6.021663887172828, 2.5343995489361615)
        yaw = 2.3326869164234902
        grid = single_cell(-5.924999961629496, 3.025000044330951)
        requested = Twist()
        requested.linear.x = .07806881334722682
        requested.angular.z = -.18
        feedback = Twist()
        feedback.linear.x = .043839555233716965
        feedback.angular.z = -.03446524142218994

        problem = self.guard.navigation_clearance_problem(
            grid, None, position, yaw, requested, feedback, .03,
        )
        self.assertIsNone(problem)

    def test_field_curved_turn_still_blocks_cells_inside_measured_chassis_sweep(self):
        position = (-6.021663887172828, 2.5343995489361615)
        yaw = 2.3326869164234902
        requested = Twist()
        requested.linear.x = .07806881334722682
        requested.angular.z = -.18
        feedback = Twist()
        feedback.linear.x = .043839555233716965
        feedback.angular.z = -.03446524142218994

        for occupancy in (100, -1):
            grid = single_cell(position[0] + .20 * math.cos(yaw),
                               position[1] + .20 * math.sin(yaw), occupancy)
            with self.subTest(occupancy=occupancy):
                problem = self.guard.navigation_clearance_problem(
                    grid, None, position, yaw, requested, feedback, .03,
                )
                self.assertIsNotNone(problem)


if __name__ == '__main__':
    unittest.main()
