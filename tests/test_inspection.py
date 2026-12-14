import ast
import json
import math
import sys
import importlib
from types import SimpleNamespace
from unittest.mock import Mock, patch
import unittest
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'command' / 'g1'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'command'))

from edge_follow import BODY_HALF_WIDTH, Surface
from inspection import (
    BOX_FACE_GRID_TOLERANCE_M, GAP_RANGE_M, OFFSET_M, box_face_grid_hit, confirmed_corner,
    direction, face_approach_command, face_end, face_intersection, fit_face, heading, left,
    Container, InspectionSettings, face_stopping_distance, load_containers, load_inspection,
    load_inspection_route, outside_turn,
)


class InspectionGeometryTest(unittest.TestCase):
    def test_return_pose_defaults_to_start_and_accepts_fixed_map_pose(self):
        fixture = Path(__file__).resolve().parents[1] / 'command/g1/inspection-corners.json'
        route = json.loads(fixture.read_text(encoding='utf-8'))
        for configured, expected in ((None, None), ([0., 0., -18.], ((0., 0.), math.radians(342.)))):
            route['return_pose'] = configured
            with patch('builtins.open', unittest.mock.mock_open(read_data=json.dumps(route))):
                self.assertEqual(load_inspection_route(fixture)[2], expected)
        route['return_pose'] = [0., 0.]
        with patch('builtins.open', unittest.mock.mock_open(read_data=json.dumps(route))):
            with self.assertRaisesRegex(ValueError, 'return_pose'):
                load_inspection_route(fixture)

    def test_navigation_status_fields_exist_before_first_command_call(self):
        root = Path(__file__).resolve().parents[1] / 'command' / 'g1'
        tree = ast.parse((root / 'drive_guard.py').read_text(encoding='utf-8'))
        drive_guard = next(node for node in tree.body
                           if isinstance(node, ast.ClassDef) and node.name == 'DriveGuard')
        initializer = next(node for node in drive_guard.body
                           if isinstance(node, ast.FunctionDef) and node.name == '__init__')
        initialized = {
            target.attr
            for node in ast.walk(initializer)
            if isinstance(node, ast.Assign)
            for target in node.targets
            if isinstance(target, ast.Attribute) and isinstance(target.value, ast.Name)
            and target.value.id == 'self'
        }
        self.assertTrue({'nav_execution', 'nav_controller', 'nav_wait_reason'} <= initialized)

    def test_inspection_keywords_match_drive_guard_local_state_api(self):
        root = Path(__file__).resolve().parents[1] / 'command' / 'g1'
        guard_tree = ast.parse((root / 'drive_guard.py').read_text(encoding='utf-8'))
        mission_tree = ast.parse((root / 'inspection_mission.py').read_text(encoding='utf-8'))
        guard_class = next(node for node in guard_tree.body
                           if isinstance(node, ast.ClassDef) and node.name == 'DriveGuard')
        local_state = next(node for node in guard_class.body
                           if isinstance(node, ast.FunctionDef) and node.name == 'local_state')
        accepted = {argument.arg for argument in local_state.args.args + local_state.args.kwonlyargs}
        accepts_extra_keywords = local_state.args.kwarg is not None
        for call in ast.walk(mission_tree):
            if not isinstance(call, ast.Call):
                continue
            if not isinstance(call.func, ast.Attribute) or call.func.attr != 'local_state':
                continue
            keywords = {keyword.arg for keyword in call.keywords if keyword.arg is not None}
            self.assertTrue(accepts_extra_keywords or keywords <= accepted,
                            f'unsupported DriveGuard.local_state keywords: {keywords - accepted}')

    def test_gap_controller_stops_inside_the_previously_tested_range(self):
        for gap in (.21, .245, .30):
            self.assertEqual(face_approach_command(gap, math.pi / 2., 0.),
                             (0., 0., 'GAP_REACHED'))

    def test_gap_controller_turns_then_closes_and_backs_off_when_close(self):
        self.assertEqual(face_approach_command(.55, 0., 0.)[2], 'TURN_TO_FACE')
        self.assertEqual(face_approach_command(.55, math.pi / 2., 0.), (.12, 0., 'CLOSE_GAP'))
        self.assertEqual(face_approach_command(.17, math.pi / 2., 0.), (-.12, 0., 'INCREASE_GAP'))
        self.assertEqual(face_approach_command(None, math.pi / 2., 0.), (0., 0., 'NO_FACE'))
        self.assertEqual(GAP_RANGE_M, (.18, .34))

    def test_face_approach_uses_chassis_speed_and_feedback_braking_distance(self):
        self.assertEqual(face_approach_command(.56, math.pi / 2., 0.),
                         (.25, 0., 'CLOSE_GAP'))
        self.assertEqual(face_approach_command(.60, math.pi / 2., 0., .25),
                         (.25, 0., 'CLOSE_GAP'))
        self.assertEqual(face_approach_command(.50, math.pi / 2., 0., .25),
                         (0., 0., 'GAP_REACHED'))
        self.assertEqual(face_approach_command(.35, math.pi / 2., 0.),
                         (.12, 0., 'CLOSE_GAP'))
        self.assertEqual(face_approach_command(.35, math.pi / 2., 0., .12),
                         (0., 0., 'GAP_REACHED'))
        self.assertEqual(face_approach_command(.17, math.pi / 2., 0., -.12),
                         (0., 0., 'GAP_REACHED'))
        self.assertAlmostEqual(face_stopping_distance(.25), .25)
        self.assertAlmostEqual(face_stopping_distance(.12), .12)

    def test_face_turn_uses_available_turn_command(self):
        self.assertEqual(face_approach_command(.8, 0., 0.),
                         (0., .24, 'TURN_TO_FACE'))

    def test_face_normal_approach_uses_lidar_gap_and_the_confirmed_range(self):
        face_yaw = -.73
        outward_yaw = face_yaw + math.pi / 2.
        self.assertEqual(face_approach_command(.26, outward_yaw, face_yaw),
                         (0., 0., 'GAP_REACHED'))
        self.assertEqual(face_approach_command(.52, outward_yaw, face_yaw),
                         (.12, 0., 'CLOSE_GAP'))
        self.assertEqual(face_approach_command(.16, outward_yaw, face_yaw),
                         (-.12, 0., 'INCREASE_GAP'))

    def test_known_box_face_cell_is_ignored_at_a_confirmed_gap(self):
        yaw = -2.27
        surface = Surface((-2.2568, 7.2424), yaw, 1.)
        position = (-2.837, 7.728)
        hit = {'grid':'static', 'hit_occupancy':100, 'hit_xy_m':(-2.475,7.175)}
        gap = surface.gap(position, yaw)
        self.assertTrue(GAP_RANGE_M[0] <= gap <= .65)
        self.assertLess(abs(surface.distance(hit['hit_xy_m'])), BOX_FACE_GRID_TOLERANCE_M)
        self.assertTrue(box_face_grid_hit(hit, surface, position, yaw))
        farther = dict(hit, hit_xy_m=(-1.49, 6.60))
        self.assertFalse(box_face_grid_hit(farther, surface, position, yaw))
        self.assertFalse(box_face_grid_hit(dict(hit, grid='local', hit_occupancy=-1),
                                           surface, position, yaw))

    def test_config_follows_the_marked_corners_with_box_on_the_left(self):
        config = Path(__file__).resolve().parents[1] / 'command' / 'g1' / 'inspection-corners.json'
        box, = load_containers(config)
        self.assertLess(box.edge_heading(0), -math.pi / 2.)
        self.assertGreater(box.edge_heading(1), -math.pi / 2.)
        self.assertGreater(box.edge_heading(2), 0.)

    def test_live_intersection_follows_shifted_corners_on_both_box_sizes(self):
        def panel(length, axis, start):
            stations = np.linspace(.06, length - .06, 200)
            xy = start + stations[:, None] * axis
            return np.c_[xy, np.full(len(xy), .5)]

        yaw = .12
        axis = np.array((math.cos(yaw), math.sin(yaw)))
        for length in (6., 13.):
            actual = np.array((length + .27, .30))
            points = np.vstack((panel(2.1, -axis, actual), panel(1.75, left(yaw), actual)))
            seed = (length, 0.)
            first = fit_face(points, seed, 0., (-2.2, .5), 1.)
            second = fit_face(points, seed, math.pi / 2., (-.25, 2.1), 1.)
            self.assertIsNotNone(first)
            self.assertIsNotNone(second)
            corner = face_intersection(first, second)
            self.assertLess(math.dist(corner, actual), .09)
            turn = outside_turn(corner, first.yaw, second.yaw)
            self.assertAlmostEqual((np.asarray(turn) - corner) @ left(first.yaw), -OFFSET_M)
            self.assertAlmostEqual((np.asarray(turn) - corner) @ left(second.yaw), -OFFSET_M)

    def test_missing_wall_returns_alone_do_not_make_a_corner(self):
        surface = Surface((0., 0.), 0., 1.)
        x = np.linspace(-.9, .36, 180)
        wall = np.c_[x, np.zeros(len(x)), np.full(len(x), .5)]
        self.assertIsNone(face_end(wall, (0., -.55, -.047), surface, (0., 0.)))
        x = np.linspace(1.0, 1.6, 18)
        behind = np.c_[x, np.full(len(x), .35), np.full(len(x), .12)]
        corner = face_end(np.vstack((wall, behind)), (0., -.55, -.047), surface, (0., 0.))
        self.assertLess(math.dist(corner, (.36, 0.)), .10)

    def test_turn_advance_moves_eighteen_centimeters_in_the_incoming_heading(self):
        corner = (2., -3.)
        settings = InspectionSettings()
        for yaw in (0., .84, -2.27):
            original = np.asarray(outside_turn(corner, yaw, yaw + math.pi / 2., settings.offset))
            advanced = np.asarray(outside_turn(
                corner, yaw, yaw + math.pi / 2., settings.offset,
                advance_m=settings.corner_advance_m,
            ))
            displacement = advanced - original
            self.assertAlmostEqual(displacement @ direction(yaw), .18)
            self.assertAlmostEqual(displacement @ left(yaw), 0.)

    def test_requires_three_stable_observations(self):
        samples = deque([(0., (1., 1.)), (.10, (1.04, .98)), (.21, (2., 3.))], maxlen=3)
        self.assertIsNone(confirmed_corner(samples))
        samples[-1] = (.21, (1.02, 1.01))
        self.assertEqual(confirmed_corner(samples), (1.02, 1.))


class OfflineTwist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.)
        self.angular = SimpleNamespace(z=0.)


class OfflineStamp(float):
    def to_nsec(self):
        return round(float(self) * 1e9)

    def to_sec(self):
        return float(self)

    def __sub__(self, other):
        return OfflineStamp(float(self) - other)


class InspectionMissionTest(unittest.TestCase):
    def setUp(self):
        # The motion loop runs without ROS or a DDS publisher.
        geometry = SimpleNamespace(msg=SimpleNamespace(PoseStamped=object, Twist=OfflineTwist))
        ros = SimpleNamespace(Time=SimpleNamespace(now=lambda: OfflineStamp(self.now)),
                              is_shutdown=lambda: False, Publisher=lambda *args, **kwargs: None)
        with patch.dict(sys.modules, {'geometry_msgs': geometry, 'geometry_msgs.msg': geometry.msg,
                                      'rospy': ros}):
            self.module = importlib.import_module('inspection_mission')
        self.addCleanup(sys.modules.pop, 'inspection_mission', None)
        self.now = 10.
        self.position = np.array((0., -1.20))
        self.yaw = math.pi / 2.
        self.output = []
        self.scan_time = -math.inf
        self.feedback = SimpleNamespace(header=SimpleNamespace(), twist=OfflineTwist())
        self.grid = SimpleNamespace(header=SimpleNamespace(), info=SimpleNamespace(resolution=.05))
        self.guard = SimpleNamespace(
            output=SimpleNamespace(get_num_connections=lambda: 1, publish=self.publish),
            perception=self.perception, local_state=self.local_state, edge_surface=None,
            stationary=lambda sample: abs(sample.twist.linear.x) + abs(sample.twist.angular.z) < .035,
            cutoff=False, navigation_clearance_problem=lambda *args, **kwargs: None,
        )
        self.mission = self.module.InspectionMission(
            self.guard, SimpleNamespace(poll=lambda: None), None, InspectionSettings(),
        )
        self.addCleanup(patch.stopall)
        patch.object(self.module, 'time',
                     SimpleNamespace(monotonic=lambda: self.now, sleep=lambda _: None)).start()

    def test_only_current_live_start_may_overlap_static_return_footprint(self):
        allowed = self.module.live_start_return_overlap_allowed
        self.assertTrue(allowed(None, (1., 2.), (1.07, 2.)))
        self.assertFalse(allowed(None, (1., 2.), (1.09, 2.)))
        self.assertFalse(allowed(((1., 2.), 0.), (1., 2.), (1., 2.)))

    def perception(self):
        self.feedback.header.stamp = OfflineStamp(self.now)
        self.grid.header.stamp = OfflineStamp(self.now)
        return {'feedback': self.feedback, 'grid': self.grid}

    def local_state(self, _sensors, **_kwargs):
        return OfflineStamp(self.now), tuple(self.position), self.yaw

    def publish(self, command):
        speed, turn = command.linear.x, command.angular.z
        self.output.append((self.now, speed, turn))
        self.position += speed * .05 * direction(self.yaw + .025 * turn)
        self.yaw += .05 * turn
        self.feedback.twist = command
        self.now += .05
        if self.now > 250.:
            self.fail(f'inspection stuck in {self.mission.phase} at {self.position}')

    def test_return_wait_is_bounded_despite_new_trajectories_and_manual_pause(self):
        goal = SimpleNamespace(header=SimpleNamespace(), pose=SimpleNamespace(
            position=SimpleNamespace(), orientation=SimpleNamespace()))
        self.mission.goal_output = Mock(get_num_connections=lambda: 1)
        self.mission.ramp = Mock(step=lambda command, *_: command)
        self.guard.accept_goal = lambda msg: setattr(self.guard, 'goal', msg)
        self.guard.blocked_goal = self.guard.moving_goal = 0
        self.guard.samples = {'map': (self.now, object())}
        self.guard.tracker = SimpleNamespace(diagnostic_values={})
        self.guard.nav_controller = self.guard.tracker_context = None
        self.guard.log_published_command = self.guard.log_tracker_diagnostic = Mock()
        published = []
        self.mission.goal_output.publish.side_effect = lambda _: published.append(self.now)

        def wait():
            self.guard.teleop_state = ('MANUAL' if 12. <= self.now < 25.
                                       else 'WAIT_RESUME' if self.now >= 25. else 'AUTO')
            traj = int(self.now * 10)
            self.guard.nav_execution = dict(goal_source_stamp_ns=goal.header.stamp.to_nsec(),
                                            traj_id=traj, motion_clear=False, termination_reason='NONE')
            self.guard.nav_wait_reason = ('WAIT_EXECUTION_STATE', 'WAIT_BLOCKED',
                                          'WAIT_PLANNER_STATE')[traj % 3]
            return OfflineTwist()

        self.guard.command = wait
        with patch.object(self.module, 'PoseStamped', return_value=goal), patch('builtins.print'), \
                patch.object(self.module, 'static_clear', return_value=True), \
                patch.object(self.module, 'RETURN_RESUME_TIMEOUT_S', 1.):
            with self.assertRaisesRegex(RuntimeError, 'attempts exhausted'):
                self.mission.navigate((0., 0.), 0.)
        self.assertEqual(len(published), 3)
        self.assertGreater(published[1], 25.)
        self.assertLess(self.now, 40.)
        self.assertTrue(all(v == w == 0. for _, v, w in self.output))

    def test_preturn_planning_keeps_measured_home_and_checks_static_map(self):
        self.position = np.array((-.18, 0.))
        self.yaw = 0.
        goal = SimpleNamespace(header=SimpleNamespace(), pose=SimpleNamespace(
            position=SimpleNamespace(), orientation=SimpleNamespace()))
        self.mission.goal_output = Mock(get_num_connections=lambda: 1)
        self.guard.accept_goal = Mock()
        self.guard.samples = {'map': (self.now, object())}
        self.mission.follow_navigation = Mock(return_value=True)
        home = ((0., 0.), math.pi)
        for clear in (True, False):
            with patch.object(self.module, 'PoseStamped', return_value=goal), \
                    patch.object(self.module, 'static_clear', return_value=clear):
                self.mission.return_home(home)
            self.assertAlmostEqual(goal.pose.position.x, .606 if clear else 0., delta=.01)
            self.assertEqual(self.mission.follow_navigation.call_args.args[:2], home)
            self.assertIsNone(self.guard.return_target)

    def test_home_acceptance_rechecks_real_position_after_stop(self):
        self.mission.settle = Mock(return_value=(None, (.29, 0.), 0.))
        self.assertFalse(self.mission.finish_navigation((None, (.20, 0.), 0.), (0., 0.), 0., None))
        self.assertFalse(self.mission.finish_navigation((None, (0., .27), .11), (0., 0.), 0., None))

    def test_return_preflight_logs_static_map_at_home_and_live_pose(self):
        self.mission.goal_output = Mock(get_num_connections=lambda: 1)
        self.guard.samples = {'map': (self.now, object())}
        self.guard.accept_goal = Mock()
        self.mission.follow_navigation = Mock(return_value=True)
        with patch.object(self.module, 'PoseStamped', return_value=SimpleNamespace(
                header=SimpleNamespace(), pose=SimpleNamespace(
                    position=SimpleNamespace(), orientation=SimpleNamespace()))), \
                patch.object(self.module, 'static_clear', side_effect=[True, False]), \
                patch('builtins.print') as output:
            self.mission.navigate((0., 0.), 0.)
        record = next(c.args[0] for c in output.call_args_list
                      if 'G1_INSPECT_RETURN_PREFLIGHT' in c.args[0])
        self.assertIn('start_static_clear=True', record)
        self.assertIn('current_static_clear=False', record)

    def panel(self, start, end):
        fraction = np.linspace(.001, .999, max(60, int(math.dist(start, end) * 95)))
        points = np.asarray(start) + fraction[:, None] * (np.asarray(end) - start)
        return np.c_[points, np.full(len(points), .45)]

    def test_navigation_only_mission_visits_all_boxes_before_returning(self):
        boxes = [
            Container('box-a', (0., -1.), ((0., 0.), (2., 0.), (2., 1.), (0., 1.))),
            Container('box-b', (4., -1.), ((4., 0.), (6., 0.), (6., 1.), (4., 1.))),
        ]
        events = []
        self.mission.navigate = Mock(side_effect=lambda target, yaw, **kwargs:
                                     events.append(('navigate', kwargs.get('box').name
                                                    if kwargs.get('box') else 'return')))
        self.mission.find_start = Mock(return_value=((0., 0.), 0.))
        self.mission.align_start = Mock(return_value=0.)
        self.mission.edge = Mock(side_effect=lambda box, edge, corner, yaw:
                                 (events.append(('edge', box.name, edge + 1)) or ((0., 0.), yaw)))
        self.mission.on_box_finished = lambda box: events.append(('box_done', box.name))
        self.mission.return_home = lambda pose: events.append(('return_home', pose))
        self.mission.turn_to_next_face = Mock()
        self.mission.approach_box_face = Mock(return_value=0.)
        home = ((-2., 3.), .25)

        self.mission.run(boxes, home)

        self.assertEqual(events[0], ('navigate', 'box-a'))
        self.assertEqual(events[5], ('box_done', 'box-a'))
        self.assertEqual(events[6], ('navigate', 'box-b'))
        self.assertEqual(events[-2], ('box_done', 'box-b'))
        self.assertEqual(events[-1], ('return_home', home))
        self.assertEqual(sum(event[0] == 'edge' for event in events), 8)

    def test_approach_continues_between_frames_and_resumes_after_dropout(self):
        points = self.panel((-1.6, 0.), (1.6, 0.))
        first = self.now
        def scan():
            if first + .8 < self.now < first + 1.8 or self.now - self.scan_time < .20:
                return None
            self.scan_time = self.now
            return self.now, (*self.position, -.047), points
        self.mission.scan = scan
        self.mission.approach_box_face((0., 0.), 0.)
        self.assertTrue(all(vx > 0. for t, vx, _ in self.output if first + .50 < t < first + .78))
        self.assertTrue(all(vx == 0. for t, vx, _ in self.output if first + 1.50 < t < first + 1.79))
        self.assertTrue(any(vx > 0. for t, vx, _ in self.output if t >= first + 2.0))
        self.assertGreater(self.position[1] + 1.20, .50)
        self.assertAlmostEqual(self.yaw, 0., delta=.085)

    def test_stale_feedback_holds_until_distinct_stationary_samples(self):
        original = self.guard.perception
        def perception():
            if self.now < 10.25:
                raise ValueError('stale feedback')
            return original()
        self.guard.perception = perception
        self.mission.read()
        self.assertGreaterEqual(self.now, 10.34)
        self.assertTrue(all(vx == 0. and wz == 0. for _, vx, wz in self.output))

    def test_new_clear_grids_resume_after_obstacle_without_changing_phase(self):
        self.mission.phase = 'edge_1_2'
        self.guard.navigation_clearance_problem = lambda *args, **kwargs: (
            ('blocked', {}) if self.now < 10.12 else None
        )
        command = OfflineTwist()
        command.linear.x = .12
        for _ in range(5):
            sensors, pose = self.mission.read()
            self.mission.send_checked(command, sensors, pose)
        self.assertEqual([vx for _, vx, _ in self.output], [0., 0., 0., 0., .12])
        self.assertEqual(self.mission.phase, 'edge_1_2')

    def test_approach_sweep_ignores_only_cells_supported_by_the_measured_face(self):
        face = Surface((0., 0.), 0., self.now)
        position = (0., -.60)
        command = OfflineTwist()
        command.linear.x = .10
        seen = []

        def clearance(*_args, ignore_local_cell=None, **_kwargs):
            on_face = ignore_local_cell(.20, 0., 100)
            nearby = ignore_local_cell(.20, .10, 100)
            seen.append((on_face, nearby))
            return None if on_face and not nearby else ('sweep hit', {})

        self.guard.navigation_clearance_problem = clearance
        sensors = self.perception()
        pose = (OfflineStamp(self.now), position, math.pi / 2.)
        self.assertTrue(self.mission.send_checked(command, sensors, pose, face=face, wall_end=.8))
        self.assertEqual(seen[-1], (True, False))
        self.assertEqual(self.output[-1][1], .10)

    def test_confirmed_corner_allows_matching_cells_on_the_measured_next_face(self):
        first = Surface((0., 0.), 0., self.now)
        second = Surface((0., 0.), math.pi / 2., self.now)
        position = (0., -.60)
        command = OfflineTwist()
        command.linear.x = .10
        observed = []

        def clearance(*_args, ignore_local_cell=None, **_kwargs):
            observed.append((ignore_local_cell(.02, .50, 100),
                             ignore_local_cell(.30, .50, 100)))
            return None

        self.guard.navigation_clearance_problem = clearance
        sensors = self.perception()
        pose = (OfflineStamp(self.now), position, math.pi / 2.)
        self.assertTrue(self.mission.send_checked(
            command, sensors, pose, face=first, wall_end=.8,
            box_corner=(0., 0.), corner_face=second,
        ))
        self.assertEqual(observed, [(True, False)])

    def test_edge_finishes_at_confirmed_corner_during_face_fit_dropout(self):
        target = 1.50 + self.mission.settings.offset + self.mission.settings.corner_advance_m
        # Field run DfugJb lost the fit with 0.42–0.45 m still to the turn.
        self.position = np.array((target - .50, -.64))
        self.yaw = 0.
        self.guard.edge_surface = Surface((0., 0.), 0., self.now)
        box = Container('box', (0., -.50), ((8., 7.), (9.50, 7.), (9.50, 10.), (8., 10.)))
        points = self.panel((0., 0.), (1.50, 0.))
        last_face_at = self.now + .24

        def scan():
            if last_face_at + 2. < self.now < last_face_at + 3.3 or self.now - self.scan_time < .09:
                return None
            self.scan_time = self.now
            self.mission.last_scan_sample = self.now, (*self.position, -.047), points
            return self.mission.last_scan_sample

        def observe(_observations, sample, _seed, _yaw, _span, _pose, previous):
            if sample is not None and self.now <= last_face_at:
                return Surface((0., 0.), 0., sample[0])
            if self.now > last_face_at + 10.:
                self.fail('inspection missed the confirmed corner during loss of the face fit')
            return previous

        self.mission.scan = scan
        self.mission.observe_surface = observe
        self.guard.navigation_clearance_problem = lambda *_args, **_kwargs: (
            ('obstacle in sweep', {}) if last_face_at + 1. < self.now < last_face_at + 1.4 else None
        )
        with patch.object(self.module, 'supported_face_station',
                          side_effect=lambda *_args, **_kwargs: 1.50 - self.position[0]), \
             patch.object(self.module, 'fit_face', return_value=None), \
             patch.object(self.module, 'face_end', return_value=None):
            corner, _ = self.mission.edge(box, 0, (0., 0.), 0.)

        np.testing.assert_allclose(corner, (1.50, 0.))
        finishing_speeds = [vx for t, vx, _ in self.output if t > last_face_at + .65 and vx > 0.]
        self.assertTrue(finishing_speeds)
        self.assertLessEqual(max(finishing_speeds), .08)
        for start, end in ((1.05, 1.35), (2.8, 3.25)):
            speeds = [vx for t, vx, _ in self.output if last_face_at + start < t < last_face_at + end]
            self.assertTrue(speeds)
            self.assertTrue(all(vx == 0. for vx in speeds))
        self.assertAlmostEqual(self.position[0], target, delta=.035)

    def test_four_edges_use_actual_corners_when_map_lengths_are_wrong(self):
        # Generate returns from visible panels and a background beyond them.
        # There is no ROS, DDS, vehicle dynamics, or physical safety validation.
        for length in (6., 13.):
            self.now = 10.
            self.scan_time = -math.inf
            self.position = np.array((.03, -.95))
            self.yaw = math.pi / 2.
            self.feedback.twist = OfflineTwist()
            self.mission.previous_pose = None
            self.guard.edge_surface = None
            width = 2.85
            corners = [(0., 0.), (length, 0.), (length, width), (0., width)]
            panels = [self.panel(corners[i], corners[(i + 1) % 4]) for i in range(4)]
            background = np.concatenate([self.panel((a, b), (c, d))
                                         for a, b, c, d in [(-2,-2,length+2,-2),
                                                             (length+2,-2,length+2,5),
                                                             (length+2,5,-2,5),
                                                             (-2,5,-2,-2)]])
            def scan():
                if self.now - self.scan_time < .28:
                    return None
                self.scan_time = self.now
                x, y = self.position
                lid = self.position - .133184 * direction(self.yaw)
                visible = [panel for panel, outside in zip(panels, (y < 0., x > length,
                                                                   y > width, x < 0.)) if outside]
                delta = background[:, :2] - lid
                near = np.full(len(delta), -np.inf)
                far = np.full(len(delta), np.inf)
                for index, boundary in enumerate((length, width)):
                    along = delta[:, index]
                    with np.errstate(divide='ignore', invalid='ignore'):
                        a, b = -lid[index] / along, (boundary - lid[index]) / along
                    near = np.maximum(near, np.minimum(a, b))
                    far = np.minimum(far, np.maximum(a, b))
                hidden = (near < far) & (far > 0.) & (near < 1.)
                points = np.concatenate([*visible, background[~hidden]])
                return self.now, (*lid, -.047), points

            self.mission.scan = scan
            box = Container('box', (.03, -.95), ((0., 0.), (9.5, 0.), (9.5, 3.), (0., 3.)))
            self.mission.approach = lambda _: None
            self.mission.navigate = Mock()
            home = ((.03, -.95), math.pi / 2.)
            self.mission.run([box], home)
            self.assertAlmostEqual(self.position[0], -.30 - BODY_HALF_WIDTH, delta=.20)
            self.assertAlmostEqual(self.position[1], 0., delta=.20)
            self.mission.navigate.assert_called_once_with(*home)
            self.assertFalse(self.guard.inspection_direct_mode)
