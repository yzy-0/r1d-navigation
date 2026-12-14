"""Transfer one chassis session between G1 navigation and container inspection."""

from collections import deque
import json
import math
import time

from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
import rospy

from costmap_guard import static_clear
from edge_follow import BODY_FRONT, EdgeRun, Surface
from inspection import (
    BOX_FACE_GRID_TOLERANCE_M, FACE_BAND_M, confirmed_corner,
    direction, face_approach_command, face_end, face_intersection, face_stopping_distance,
    fit_face, left, outside_turn, supported_face_station,
)
from r1d_path_tracker import GOAL_ALIGNMENT_ENTRY_DISTANCE, GOAL_HEADING, angle_delta, return_vector


LOOP_S = .035
POSE_CHECK_S = 2.
APPROACH_STALL_S = 5.
APPROACH_LOCAL_END_GRACE_S = 1.25
RETURN_MAX_ATTEMPTS = 3
RETURN_NO_PROGRESS_S = 25.
RETURN_INPUT_TIMEOUT_S = 8.
RETURN_RESUME_TIMEOUT_S = 8.
MIN_CORNER_FINISH_DISTANCE_M = .30
CORNER_FINISH_SPEED_MPS = .08


def live_start_return_overlap_allowed(configured_return, return_xy, live_xy, tolerance=.08):
    """A measured, stationary start pose may overlap stale static footprint cells."""
    return configured_return is None and math.dist(return_xy, live_xy) <= tolerance


def check_route(guard, boxes, configured_return=None):
    grid = guard.samples['map'][1]
    for box in boxes:
        if not static_clear(grid, *box.approach):
            raise ValueError(f'{box.name} approach footprint is occupied')
        print(f'G1_INSPECT_ROUTE box={box.name} approach={box.approach} '
              f'first_yaw_rad={box.edge_heading(0):.3f}', flush=True)
    _, subscribers, _ = guard.master.getSystemState()
    if '/service_planner_node' not in dict(subscribers).get('/move_base_simple/goal', []):
        raise RuntimeError('G1 global planner is not subscribed to the approach goal')
    deadline = time.monotonic() + 5.
    start = None
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if guard.cutoff:
            raise RuntimeError('inspection cancelled by /task/stop')
        sensors = guard.perception()
        stamp, position, yaw = guard.local_state(sensors)
        if not guard.stationary(sensors['feedback']):
            raise RuntimeError('inspection preflight requires the chassis to be stationary')
        if start is None:
            start = stamp, position, yaw
        start_stamp, start_position, start_yaw = start
        drift = math.dist(position, start_position)
        yaw_drift = abs(angle_delta(yaw, start_yaw))
        if stamp < start_stamp or drift > .10 or yaw_drift > .10:
            raise RuntimeError(f'localization drift while stationary: position_m={drift:.3f} yaw_rad={yaw_drift:.3f}')
        if (stamp - start_stamp).to_sec() >= POSE_CHECK_S and guard.edge_scan() is not None:
            print(f'G1_INSPECT_LOCALIZATION_OK xy={position} yaw_rad={yaw:.3f}', flush=True)
            return_pose = configured_return if configured_return is not None else (position, yaw)
            return_xy, return_yaw = return_pose
            if not static_clear(grid, *return_xy):
                if live_start_return_overlap_allowed(configured_return, return_xy, position):
                    print(f'G1_INSPECT_RETURN_STATIC_OVERLAP xy={return_xy} '
                          f'action=trust_measured_start_keep_route_map_checks=true', flush=True)
                else:
                    raise ValueError(f'return pose {return_xy} is occupied or outside the map')
            source = 'route' if configured_return is not None else 'start_pose'
            print(f'G1_INSPECT_RETURN_TARGET source={source} xy={return_xy} '
                  f'yaw_rad={return_yaw:.3f}', flush=True)
            return return_pose
        time.sleep(LOOP_S)
    raise RuntimeError('no stable localization and fresh paired LiDAR scan for inspection')


class InspectionMission:
    def __init__(self, guard, bridge, ramp, settings):
        self.guard = guard
        self.bridge = bridge
        self.ramp = ramp
        self.settings = settings
        get_param = getattr(rospy, 'get_param', None)
        self.local_inflation_radius = float(get_param(
            '/r1d_g1_guard/costmap/inflation_layer/inflation_radius', BOX_FACE_GRID_TOLERANCE_M,
        )) if get_param else BOX_FACE_GRID_TOLERANCE_M
        self.goal_output = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        self.previous_pose = None
        self.pose_epoch = 0
        self.last_scan = None
        self.last_scan_sample = None
        self.teleop_state_seen = getattr(self.guard, 'teleop_state', 'AUTO')
        self.phase = 'navigation'
        self.holds = {}
        self.clear_grid_stamp = None
        self.clear_grid_frames = 0
        self.last_sweep_diag = -math.inf

    def check_session(self):
        if (rospy.is_shutdown() or self.guard.cutoff or self.bridge.poll() is not None
                or not self.guard.output.get_num_connections()):
            raise RuntimeError('inspection stopped or chassis bridge disconnected')

    def read(self, reset=False):
        teleop_state = getattr(self.guard, 'teleop_state', 'AUTO')
        if teleop_state != self.teleop_state_seen:
            self.pose_epoch += 1
            self.last_scan = None
            self.teleop_state_seen = teleop_state
        stable_frames = 0
        started = time.monotonic()
        if reset:
            self.previous_pose = None
        while True:
            self.check_session()
            if self.phase == 'return_home' and time.monotonic() - started >= RETURN_INPUT_TIMEOUT_S:
                self.send(Twist())
                raise RuntimeError('return localization or feedback did not recover')
            try:
                sensors = self.guard.perception()
                pose = self.guard.local_state(sensors, max_feedback_speed=math.inf, max_feedback_yaw=math.inf)
                stamp, position, yaw = pose
                feedback = sensors['feedback'].twist
                if not all(map(math.isfinite, (yaw, feedback.linear.x, feedback.angular.z))):
                    raise ValueError('non-finite pose or wheel feedback')
            except ValueError as exc:
                stable_frames = 0
                self.hold('inputs', str(exc))
                continue
            old = self.previous_pose
            self.previous_pose = pose
            if old is not None:
                elapsed = max(0., (stamp - old[0]).to_sec())
                if (stamp < old[0] or math.dist(position, old[1]) > .13 + .4 * elapsed
                        or abs(angle_delta(yaw, old[2])) > .14 + .5 * elapsed):
                    stable_frames = 0
                    self.pose_epoch += 1
                    self.last_scan = None
                    self.hold('inputs', 'pose discontinuity')
                    continue
            if 'inputs' in self.holds:
                stable_frames += int(old is None or stamp > old[0])
                if stable_frames < 3 or not self.guard.stationary(sensors['feedback']):
                    self.send(Twist())
                    continue
                self.resume('inputs')
            return sensors, pose

    def send(self, command):
        self.check_session()
        teleop_gate = getattr(self.guard, 'teleop_command', None)
        if teleop_gate is not None:
            teleop_command = teleop_gate(update_planner=False)
            if teleop_command is not None:
                command = teleop_command
        self.guard.output.publish(command)
        time.sleep(LOOP_S)

    def hold(self, key, reason):
        now = time.monotonic()
        previous = self.holds.get(key)
        if previous is None or previous[0] != reason or now - previous[1] >= 2.:
            print(f'G1_INSPECT_HOLD phase={self.phase} reason={reason}', flush=True)
            self.holds[key] = reason, now
        self.send(Twist())

    def resume(self, key):
        previous = self.holds.pop(key, None)
        if previous is not None:
            print(f'G1_INSPECT_RESUME phase={self.phase} reason={previous[0]}', flush=True)

    def supported_wall_end(self, face, position):
        sample = self.last_scan_sample
        if sample is None:
            return None
        stamp, _, points = sample
        age = rospy.Time.now().to_sec() - stamp
        if not 0. <= age <= self.settings.scan_grace_s:
            return None
        return supported_face_station(points, face, position, direction(face.yaw))

    def send_checked(self, command, sensors, pose, *, face=None, wall_end=None, box_corner=None,
                     corner_face=None):
        if getattr(self.guard, 'teleop_state', 'AUTO') != 'AUTO':
            self.send(Twist())
            return False
        grid = sensors['grid']
        feedback = sensors['feedback'].twist
        _, position, yaw = pose
        speed = max(abs(command.linear.x), abs(feedback.linear.x))
        speed_yaw = max(abs(command.angular.z), abs(feedback.angular.z))
        # Only suppress cells on the measured part of this face and beyond the
        # physical reach of the current swept chassis. Other cells are checked.
        ignore = None
        wall_age = math.inf if face is None else rospy.Time.now().to_sec() - face.stamp
        grid_age = max(0., (rospy.Time.now() - grid.header.stamp).to_sec())
        if face is not None and wall_end is not None and 0. <= wall_age <= self.settings.scan_grace_s:
            surfaces = [(face, np.asarray(position), -.55, wall_end)]
            if (box_corner is not None and corner_face is not None
                    and 0. <= rospy.Time.now().to_sec() - corner_face.stamp <= self.settings.scan_grace_s):
                surfaces.append((corner_face, np.asarray(box_corner), -.10, .85))

            def ignore(x, y, value):
                if value != 100:
                    return False
                point = np.asarray((x, y))
                tolerance = max(FACE_BAND_M, BOX_FACE_GRID_TOLERANCE_M,
                                self.local_inflation_radius) + grid.info.resolution / 2.
                return any(
                    abs(surface.distance(point)) <= tolerance
                    and low <= float(np.dot(point - start, direction(surface.yaw))) <= high
                    for surface, start, low, high in surfaces
                )

        reverse_alignment = command.linear.x < 0. and face is not None and wall_end is not None
        problem = self.guard.navigation_clearance_problem(
            grid, None, position, yaw, command, feedback,
            perception_age=grid_age, requested_minimum=0. if reverse_alignment else .12,
            straight=True, ignore_local_cell=ignore,
        ) if speed or speed_yaw else None
        if problem is not None:
            self.clear_grid_frames = 0
            self.clear_grid_stamp = grid.header.stamp
            details = problem[1] if len(problem) > 1 else {}
            now = time.monotonic()
            if now - self.last_sweep_diag >= 1.:
                diagnostic = json.dumps({
                    'phase': self.phase, 'reason': problem[0], 'face_gap_m': None if face is None
                    else round(face.gap(position, yaw), 3), 'grid_age_s': round(grid_age, 3),
                    'box_face_filter': ignore is not None,
                    'hit': {key: details.get(key) for key in
                            ('grid', 'check', 'hit_xy_m', 'hit_occupancy', 'hit_state',
                             'hit_forward_m', 'hit_left_m', 'sweep_distance_m')},
                }, separators=(',', ':'))
                print('G1_INSPECT_SWEEP_DIAG ' + diagnostic, flush=True)
                self.last_sweep_diag = now
            self.hold('obstacle', problem[0])
            return False
        if 'obstacle' in self.holds:
            if grid.header.stamp != self.clear_grid_stamp:
                self.clear_grid_frames += 1
                self.clear_grid_stamp = grid.header.stamp
            if self.clear_grid_frames < 2:
                self.send(Twist())
                return False
            self.resume('obstacle')
        self.send(command)
        return True

    def settle(self):
        since = None
        started = time.monotonic()
        while not rospy.is_shutdown() and not self.guard.cutoff:
            if self.phase == 'return_home' and time.monotonic() - started >= 5.:
                raise RuntimeError('return chassis did not reach confirmed stop before timeout')
            sensors, pose = self.read()
            if self.guard.stationary(sensors['feedback']):
                stamp = sensors['feedback'].header.stamp
                if since is None or stamp < since:
                    since = stamp
                if (stamp - since).to_sec() >= .25:
                    return pose
            else:
                since = None
            self.send(Twist())
        raise RuntimeError('inspection cancelled while waiting for chassis stop')

    def approach(self, box):
        self.phase = 'navigation'
        corner_seed = box.corners[0]
        target_yaw = math.atan2(corner_seed[1] - box.approach[1],
                                corner_seed[0] - box.approach[0])
        self.navigate(box.approach, target_yaw, box=box)

    def navigate(self, target_xy, target_yaw, *, box=None):
        event = 'G1_INSPECT_APPROACH' if box is not None else 'G1_INSPECT_RETURN'
        label = f'box={box.name}' if box is not None else 'target=home'
        deadline = time.monotonic() + 5.
        while self.goal_output.get_num_connections() < 1:
            self.read()
            if time.monotonic() > deadline:
                raise RuntimeError(f'G1 planner is not subscribed to {event} goals')
            self.send(Twist())
        _, pose = self.read(reset=True)
        if self.finish_navigation(pose, target_xy, target_yaw, box):
            return
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = target_xy
        goal.pose.orientation.z = math.sin(target_yaw / 2.)
        goal.pose.orientation.w = math.cos(target_yaw / 2.)
        attempt = 0
        while True:
            attempt += 1
            _, (_, xy, yaw) = self.read()
            static = self.guard.samples['map'][1]
            start_clear = static_clear(static, *target_xy)
            pose_clear = static_clear(static, *xy)
            if box is None:
                print(f'{event}_PREFLIGHT attempt={attempt} start_xy={target_xy} '
                      f'current_xy={xy} start_static_clear={start_clear} '
                      f'current_static_clear={pose_clear}', flush=True)
            if box is None:
                plan_xy = target_xy
                delta = return_vector(xy, yaw, target_xy, target_yaw)
                if math.dist(xy, target_xy) < 1. and abs(delta) > .20:
                    # Ask G1 for a path to the pre-turn position, keeping the
                    # actual home and final heading unchanged for acceptance.
                    approach_yaw = math.atan2(delta.imag, delta.real)
                    offset = return_vector(target_xy, approach_yaw, target_xy, target_yaw)
                    candidate = (target_xy[0] + offset.real, target_xy[1] + offset.imag)
                    if static_clear(self.guard.samples['map'][1], *candidate):
                        plan_xy = candidate
                        print(f'{event}_PRETURN target={target_xy} plan_xy={plan_xy} '
                              f'projected_error_m={abs(delta):.3f}', flush=True)
                goal.pose.position.x, goal.pose.position.y = plan_xy
            goal.header.stamp = rospy.Time.now()
            stamp = goal.header.stamp.to_nsec()
            self.guard.previous_pose = None
            self.guard.accept_goal(goal)
            self.goal_output.publish(goal)
            print(f'{event} {label} goal={target_xy} yaw_rad={target_yaw:.3f} '
                  f'attempt={attempt} goal_stamp={stamp}', flush=True)
            if self.follow_navigation(target_xy, target_yaw, box, stamp, event, label):
                return
            self.guard.goal = None
            _, stopped_position, _ = self.settle()
            if box is None:
                self.ramp.reset()
                if attempt >= RETURN_MAX_ATTEMPTS:
                    raise RuntimeError(f'return attempts exhausted after {attempt} goals at {stopped_position}')
            print(f'{event}_REPLAN {label} previous_goal_stamp={stamp} '
                  f'next_attempt={attempt + 1} from_xy={stopped_position}', flush=True)
            retry_at = time.monotonic() + 1.
            while time.monotonic() < retry_at:
                self.send(Twist())

    def finish_navigation(self, pose, target_xy, target_yaw, box):
        _, position, yaw = pose
        distance = math.dist(position, target_xy)
        if box is not None:
            if distance > self.settings.approach_handoff_m:
                return False
            self.finish_approach(box)
            return True
        if (distance > GOAL_ALIGNMENT_ENTRY_DISTANCE or abs(angle_delta(target_yaw, yaw)) > GOAL_HEADING
                or getattr(self.guard, 'teleop_state', 'AUTO') != 'AUTO'):
            return False
        self.send(Twist())
        _, position, yaw = self.settle()
        distance = math.dist(position, target_xy)
        checked_distance = abs(return_vector(position, yaw, target_xy, target_yaw))
        heading_error = abs(angle_delta(target_yaw, yaw))
        if (distance > GOAL_ALIGNMENT_ENTRY_DISTANCE or heading_error > GOAL_HEADING
                or getattr(self.guard, 'teleop_state', 'AUTO') != 'AUTO'):
            return False
        self.guard.goal = None
        self.ramp.reset()
        print(f'G1_INSPECT_RETURN_DONE xy={position} error_m={distance:.3f} '
              f'projected_error_m={checked_distance:.3f} yaw_error_rad={heading_error:.3f}', flush=True)
        return True

    def finish_approach(self, box):
        self.guard.goal = None
        self.ramp.step(Twist(), self.guard.moving_goal, time.monotonic())
        self.send(Twist())
        _, stopped_position, yaw = self.settle()
        corner_seed = box.corners[0]
        target_yaw = math.atan2(corner_seed[1] - stopped_position[1],
                                corner_seed[0] - stopped_position[0])
        yaw_error = angle_delta(target_yaw, yaw)
        print(f'G1_INSPECT_APPROACH_FACE box={box.name} corner_seed={corner_seed} '
              f'target_yaw_rad={target_yaw:.3f} yaw_error_rad={yaw_error:.3f}', flush=True)
        if abs(yaw_error) > self.settings.turn_tolerance_rad:
            self.phase = 'face_corner_1'
            self.rotate(target_yaw)
            _, stopped_position, yaw = self.settle()
        remaining = math.dist(stopped_position, box.approach)
        print(f'G1_INSPECT_APPROACH_DONE box={box.name} xy={stopped_position} '
              f'remaining_m={remaining:.3f} yaw_rad={yaw:.3f} '
              f'corner_range_m={math.dist(stopped_position, corner_seed):.3f} next=find_corner_1', flush=True)

    def follow_navigation(self, target_xy, target_yaw, box, stamp, event, label):
        sent_at = time.monotonic()
        progress_at = sent_at
        best_distance = math.inf
        best_heading = math.inf
        waiting_since = None
        resume_since = None
        stalled_since = None
        stalled_trajectory = None
        local_end_since = None
        last_log = -math.inf
        last_state = None
        while True:
            if (self.guard.goal is not None
                    and self.guard.goal.header.stamp.to_nsec() != stamp):
                stamp = self.guard.goal.header.stamp.to_nsec()
                sent_at = time.monotonic()
                stalled_since = None
                stalled_trajectory = None
                local_end_since = waiting_since = None
                best_distance = best_heading = math.inf
                progress_at = sent_at
                last_state = None
                self.guard.previous_pose = None
                print(f'{event}_TELEOP_REPLAN {label} '
                      f'goal_stamp={stamp}', flush=True)
            sensors, pose = self.read()
            _, position, yaw = pose
            distance = math.dist(position, target_xy)
            if self.finish_navigation(pose, target_xy, target_yaw, box):
                return True
            requested = self.guard.command()
            teleop = getattr(self.guard, 'teleop_state', 'AUTO')
            if box is None and teleop != 'AUTO':
                self.ramp.reset()
                self.send(Twist())
                if teleop == 'MANUAL':
                    resume_since = None
                elif resume_since is None:
                    resume_since = time.monotonic()
                elif time.monotonic() - resume_since >= RETURN_RESUME_TIMEOUT_S:
                    execution = self.guard.nav_execution or {}
                    print(f'{event}_RESUME_RETRY state={teleop} '
                          f'planner_reason={self.guard.nav_wait_reason} '
                          f'planner_fsm={execution.get("fsm_state")} '
                          f'route_occupied={execution.get("route_occupied")} '
                          f'current_xy={position} target_xy={target_xy} '
                          f'static_clear={static_clear(self.guard.samples["map"][1], *position)} '
                          f'action=resend_goal', flush=True)
                    self.send(Twist())
                    return False
                sent_at = progress_at = time.monotonic()
                waiting_since = local_end_since = stalled_since = None
                best_distance = best_heading = math.inf
                continue
            resume_since = None
            if self.guard.blocked_goal == stamp:
                print(f'{event}_RETRY reason={self.guard.message}', flush=True)
                return False

            now = time.monotonic()
            command = self.ramp.step(requested, self.guard.moving_goal, now)
            execution = self.guard.nav_execution or {}
            controller = self.guard.nav_controller or {}
            feedback = sensors['feedback']
            requested_motion = bool(requested.linear.x or requested.angular.z)
            published_motion = bool(command.linear.x or command.angular.z)
            reason = self.guard.nav_wait_reason or self.guard.tracker.diagnostic_values.get('state')
            if requested_motion and not published_motion:
                reason = 'WAIT_VELOCITY_RAMP'
            same_goal = str(execution.get('goal_source_stamp_ns')) == str(stamp)
            terminal = execution.get('termination_reason') if same_goal else None
            trajectory = execution.get('traj_id')
            tracker = self.guard.tracker.diagnostic_values
            if box is None:
                # Count physical progress across planner state and trajectory changes.
                heading = abs(angle_delta(target_yaw, yaw))
                projected = abs(return_vector(position, yaw, target_xy, target_yaw))
                if (distance <= .32 and projected > GOAL_ALIGNMENT_ENTRY_DISTANCE and heading > GOAL_HEADING
                        and same_goal and self.guard.goal is not None
                        and not execution.get('temporary_goal_active')):
                    planned = self.guard.goal.pose.position
                    if math.dist((planned.x, planned.y), target_xy) < .01:
                        self.send(Twist())
                        print(f'{event}_RETRY reason=PRETURN_POSITION remaining_m={distance:.3f} '
                              f'projected_error_m={projected:.3f}', flush=True)
                        return False
                if projected < best_distance - .05:
                    best_distance = projected
                    progress_at = now
                if distance < 1. and heading < best_heading - .10:
                    best_heading = heading
                    progress_at = now
                if self.guard.stationary(feedback) and not published_motion:
                    if waiting_since is None:
                        waiting_since = now
                else:
                    waiting_since = None
                wait_s = now - waiting_since if waiting_since is not None else 0.
                if wait_s >= APPROACH_STALL_S or now - progress_at >= RETURN_NO_PROGRESS_S:
                    self.send(Twist())
                    print(f'{event}_TIMEOUT reason={reason} wait_s={wait_s:.2f} '
                          f'no_progress_s={now-progress_at:.2f} remaining_m={distance:.3f} '
                          f'goal_stamp={stamp} trajectory_id={trajectory}', flush=True)
                    return False
            local_path_end = (
                same_goal
                and tracker.get('path_remaining_m', math.inf) <= .12
                and distance > (self.settings.approach_handoff_m if box is not None
                                else GOAL_ALIGNMENT_ENTRY_DISTANCE)
                and execution.get('motion_clear') and execution.get('pose_valid')
                and execution.get('route_occupied') is False
                and not execution.get('hold_requested')
            )
            if local_path_end:
                if local_end_since is None:
                    local_end_since = now
                    print(f'{event}_LOCAL_END {label} remaining_m={distance:.3f} '
                          f'path_remaining_m={tracker.get("path_remaining_m", math.inf):.3f} '
                          f'trajectory_id={trajectory} action=wait_for_replan', flush=True)
            elif box is None or (abs(command.linear.x) > .04
                  or abs(feedback.twist.linear.x) > .025):
                local_end_since = None
            stalled = (not requested_motion and not published_motion and self.guard.stationary(feedback)
                       and same_goal and terminal == 'NONE' and execution.get('motion_clear')
                       and execution.get('route_observation_valid') and execution.get('route_occupied') is False
                       and not execution.get('hold_requested') and execution.get('pose_valid')
                       and execution.get('trajectory_goal_valid')
                       and execution.get('goal_key') == controller.get('goal_context_key')
                       and execution.get('traj_id') == controller.get('traj_id')
                       and controller.get('mode') in ('ROTATING', 'TRACKING')
                       and reason in ('PATH_END_STOP', 'NO_PATH_TARGET', 'WAIT_MATCHING_TRAJECTORY',
                                      'PATH_TURN_WAIT_POSE', 'WAIT_TRANSLATION_STOP', 'PATH_TURN_COMPLETE'))
            if not stalled:
                stalled_since = None
            elif stalled_since is None or trajectory != stalled_trajectory:
                stalled_since = now
                stalled_trajectory = trajectory

            state = (reason, published_motion, trajectory, terminal)
            if (state != last_state and now - last_log >= .25) or now - last_log >= 1.:
                tracking = self.guard.tracker_context or {}
                print(f'{event}_DIAG ' + json.dumps({
                    'box': box.name if box is not None else None, 'goal_stamp_ns': stamp, 'reason': reason,
                    'pose_xy_m': position, 'yaw_rad': yaw,
                    'remaining_m': distance,
                    'projected_error_m': projected if box is None else None,
                    'planner_fsm': execution.get('fsm_state'), 'controller_mode': controller.get('mode'),
                    'trajectory_id': trajectory, 'termination_reason': terminal,
                    'execution_progress': execution.get('execution_progress'),
                    'route_occupied': execution.get('route_occupied'),
                    'motion_block_reason': execution.get('motion_block_reason'),
                    'tracker_request': [tracking.get('requested_vx_mps'), tracking.get('requested_wz_rad_s')],
                    'guard_output': [requested.linear.x, requested.angular.z],
                    'published': [command.linear.x, command.angular.z],
                    'feedback': [feedback.twist.linear.x, feedback.twist.angular.z],
                    'stalled_s': (wait_s if box is None else
                                  0. if stalled_since is None else now - stalled_since),
                    'no_progress_s': now - progress_at if box is None else None,
                }, separators=(',', ':')), flush=True)
                last_state, last_log = state, now
            self.send(command)
            self.guard.log_published_command(command)
            self.guard.log_tracker_diagnostic(command)
            if terminal not in (None, 'NONE'):
                print(f'{event}_TERMINAL {label} reason={terminal} remaining_m={distance:.3f} '
                      f'action=resend_goal', flush=True)
                return False
            if not same_goal and now - sent_at >= APPROACH_STALL_S:
                return False
            if (local_end_since is not None
                    and now - local_end_since >= APPROACH_LOCAL_END_GRACE_S):
                print(f'{event}_LOCAL_RETRY {label} remaining_m={distance:.3f} '
                      f'action=resend_goal', flush=True)
                return False
            if stalled_since is not None and now - stalled_since >= APPROACH_STALL_S:
                return False

    def scan(self):
        sample = self.guard.edge_scan()
        if sample is None:
            return None
        stamp, (x, y, z), yaw, points = sample
        if self.last_scan is not None and stamp <= self.last_scan:
            return None
        self.last_scan = stamp
        points = points - (0., 0., z)
        lidar_xy = np.array((x, y)) - .133184 * direction(yaw) - .000016 * left(yaw)
        sample = stamp.to_sec(), (*lidar_xy, -.047115), points
        self.last_scan_sample = sample
        return sample

    def find_start(self, box):
        self.phase = 'find_corner_1'
        observations = deque(maxlen=3)
        faces = deque(maxlen=3)
        seed = box.corners[0]
        yaw = box.edge_heading(0)
        teleop_epoch = self.pose_epoch
        print(f'G1_INSPECT_FIND_START box={box.name} corner_seed={seed}', flush=True)
        while not rospy.is_shutdown() and not self.guard.cutoff:
            self.read()
            if teleop_epoch != self.pose_epoch:
                observations.clear()
                faces.clear()
                teleop_epoch = self.pose_epoch
            sample = self.scan()
            if sample is not None:
                stamp, origin, points = sample
                search = self.settings.initial_corner_search_m
                current = fit_face(points, seed, yaw, (-search, search + 1.), stamp,
                                   tolerance=self.settings.face_search_m)
                if current is not None:
                    prior = fit_face(points, seed, box.edge_heading(3), (-2.1, 1.2), stamp)
                    corner = face_intersection(prior, current) if prior is not None else None
                    if corner is None or math.dist(seed, corner) > search:
                        corner = face_end(points, origin, current, seed, start=True, search=search)
                    if corner is not None:
                        if observations and stamp - observations[-1][0] > self.settings.scan_grace_s:
                            observations.clear()
                            faces.clear()
                        observations.append((stamp, corner))
                        faces.append(current)
                    stable = confirmed_corner(observations) if corner is not None else None
                    if stable is not None:
                        self.guard.edge_surface = faces[-1]
                        self.resume('corner')
                        print(f'G1_INSPECT_CORNER number=1 xy={stable}', flush=True)
                        return stable, faces[-1].yaw
            self.hold('corner', 'waiting for confirmed start corner')
        raise RuntimeError('inspection cancelled while waiting for corner 1')

    def rotate(self, target):
        stationary_since = None
        braking = False
        last_log = -math.inf
        while not rospy.is_shutdown() and not self.guard.cutoff:
            sensors, pose = self.read()
            feedback = sensors['feedback']
            now = time.monotonic()
            error = angle_delta(target, pose[2])
            command = Twist()
            tolerance = self.settings.turn_tolerance_rad
            if abs(error) <= tolerance:
                braking = True
            if braking:
                if self.guard.stationary(feedback):
                    stamp = feedback.header.stamp
                    stationary_since = stamp if stationary_since is None else stationary_since
                    if (stamp - stationary_since).to_sec() >= .25:
                        if abs(error) <= 1.5 * tolerance:
                            return pose
                        braking = False
                        stationary_since = None
                else:
                    stationary_since = None
            else:
                command.angular.z = math.copysign(min(.24, max(.04, .65 * abs(error))), error)
            if now - last_log >= .5:
                print(f'G1_INSPECT_TURN_DIAG xy={pose[1]} yaw_error_rad={error:.3f} '
                      f'output_wz_rad_s={command.angular.z:.3f} '
                      f'feedback_wz_rad_s={feedback.twist.angular.z:.3f}', flush=True)
                last_log = now
            self.send_checked(command, sensors, pose)
        raise RuntimeError('inspection cancelled during turn')

    def fresh_surface(self, face):
        return face is not None and -.08 <= rospy.Time.now().to_sec() - face.stamp <= self.settings.scan_grace_s

    def observe_surface(self, observations, sample, seed, yaw, span, pose, previous=None):
        if sample is None:
            return previous
        stamp, _, points = sample
        face = fit_face(points, seed, yaw, span, stamp, tolerance=self.settings.face_search_m)
        if face is None:
            return previous
        recent = observations[-1] if observations else None
        if recent is not None and (stamp - recent.stamp > self.settings.scan_grace_s
                                  or abs(angle_delta(face.yaw, recent.yaw)) > .17
                                  or abs(face.distance(pose[1]) - recent.distance(pose[1])) > .16):
            observations.clear()
        observations.append(face)
        if len(observations) < 2:
            return previous
        face_yaw = yaw + float(np.median([angle_delta(item.yaw, yaw) for item in observations]))
        normal = left(face_yaw)
        position = np.asarray(pose[1])
        gap_to_line = float(np.median([item.distance(position) for item in observations]))
        return Surface(tuple(position + gap_to_line * normal), face_yaw, stamp)

    def wait_for_surface(self, face, sensors, *, corner_finish=False,
                         reason='waiting for fresh and consistent box face'):
        if not corner_finish and not self.fresh_surface(face):
            self.hold('surface', reason)
            return False
        if 'surface' in self.holds and not self.guard.stationary(sensors['feedback']):
            self.send(Twist())
            return False
        self.resume('surface')
        return True

    def approach_box_face(self, corner, expected_yaw, previous=None, *, align=True):
        if align:
            self.phase = 'approach_face'
        observations = deque(maxlen=3)
        face = previous
        epoch = self.pose_epoch
        last_diag = -math.inf
        while True:
            sensors, pose = self.read()
            if epoch != self.pose_epoch:
                observations.clear()
                face = None
                epoch = self.pose_epoch
            face = self.observe_surface(
                observations, self.scan(), corner, expected_yaw, (-1.7, 1.9), pose, face,
            )
            if not self.wait_for_surface(face, sensors):
                continue
            gap = face.gap(pose[1], pose[2])
            if not align:
                self.guard.edge_surface = face
                print(f'G1_INSPECT_NEXT_FACE gap_m={gap:.3f} face_yaw_rad={face.yaw:.3f}', flush=True)
                return face.yaw
            feedback = sensors['feedback']
            feedback_vx = feedback.twist.linear.x
            vx, wz, state = face_approach_command(gap, pose[2], face.yaw, feedback_vx, self.settings)
            now = time.monotonic()
            if now - last_diag >= .5:
                print(f'G1_INSPECT_FACE_DIAG state={state} xy={pose[1]} gap_m={gap:.3f} '
                      f'face_yaw_rad={face.yaw:.3f} '
                      f'command=({vx:.3f},{wz:.3f}) feedback_vx_mps={feedback_vx:.3f}',
                      flush=True)
                last_diag = now
            if state == 'GAP_REACHED' and self.settings.gap_min_m <= gap <= self.settings.gap_max_m:
                self.send(Twist())
                stopped = self.settle()
                if not self.fresh_surface(face):
                    continue
                final_gap = face.gap(stopped[1], stopped[2])
                if not self.settings.gap_min_m <= final_gap <= self.settings.gap_max_m:
                    continue
                print(f'G1_INSPECT_FACE_DISTANCE gap_m={final_gap:.3f} '
                      f'pose_xy={stopped[1]} yaw_rad={stopped[2]:.3f}', flush=True)
                self.phase = 'turn_parallel'
                self.rotate(face.yaw)
                self.guard.edge_surface = face
                return face.yaw
            command = Twist()
            command.linear.x = vx
            command.angular.z = wz
            wall_end = self.supported_wall_end(face, pose[1])
            self.send_checked(command, sensors, pose, face=face, wall_end=wall_end)

    def align_start(self, corner, yaw):
        print(f'G1_INSPECT_ALIGN_START corner={corner} expected_gap_m={self.settings.gap_band} '
              f'expected_yaw_rad={yaw:.3f}', flush=True)
        face_yaw = self.approach_box_face(corner, yaw, self.guard.edge_surface)
        self.align_start_station(corner, face_yaw)
        print(f'G1_INSPECT_ALIGN_DONE face_yaw_rad={face_yaw:.3f} '
              f'target_gap_m={self.settings.gap_band}', flush=True)
        return face_yaw

    def align_start_station(self, corner, yaw):
        self.phase = 'station_1'
        axis = direction(yaw)
        observations = deque(maxlen=3)
        face = self.guard.edge_surface
        epoch = self.pose_epoch
        while True:
            sensors, pose = self.read()
            if epoch != self.pose_epoch:
                observations.clear()
                face = None
                epoch = self.pose_epoch
            remaining = float((np.asarray(corner) - pose[1]) @ axis)
            face = self.observe_surface(observations, self.scan(), corner, yaw, (-1.7, 1.9), pose, face)
            if not self.wait_for_surface(face, sensors):
                continue
            if abs(remaining) <= .10:
                self.settle()
                self.guard.edge_surface = face
                return
            command = Twist()
            command.linear.x = math.copysign(min(.10, self.settings.cruise_mps, abs(remaining)), remaining)
            command.angular.z = max(-.08, min(.08, .6 * angle_delta(face.yaw, pose[2])))
            wall_end = self.supported_wall_end(face, pose[1])
            self.send_checked(command, sensors, pose, face=face, wall_end=wall_end)

    def edge(self, box, index, start_corner, yaw):
        end_number = (index + 1) % len(box.corners) + 1
        last_edge = end_number == 1
        self.phase = f'edge_{index + 1}_{end_number}'
        axis = direction(yaw)
        surface = self.guard.edge_surface
        observations = deque(maxlen=3)
        corners = deque(maxlen=3)
        seeded_corners = deque(maxlen=3)
        wall_extent = None
        corner = None
        corner_face = None
        last_corner_surface = None
        finishing_corner = False
        next_heading = yaw + math.pi / 2.
        run = None
        epoch = self.pose_epoch
        last_log = -math.inf
        last_corner_candidate_log = -math.inf
        finish_speed = min(CORNER_FINISH_SPEED_MPS, self.settings.cruise_mps)
        print(f'G1_INSPECT_EDGE_START box={box.name} from={index + 1} to={end_number} '
              f'corner_advance_m={self.settings.corner_advance_m if not last_edge else 0.:.3f}', flush=True)
        while True:
            sensors, pose = self.read()
            if epoch != self.pose_epoch:
                observations.clear()
                corners.clear()
                seeded_corners.clear()
                surface = wall_extent = corner = run = None
                corner_face = last_corner_surface = None
                finishing_corner = False
                epoch = self.pose_epoch
            _, position, _ = pose
            station = float((np.asarray(position) - start_corner) @ axis)
            seed = np.asarray(start_corner) + station * axis
            sample = self.scan()
            surface = self.observe_surface(observations, sample, seed, yaw, (-1.4, 2.5), pose, surface)
            pose_time = rospy.Time.now().to_sec()
            remaining = math.inf
            finish_distance = MIN_CORNER_FINISH_DISTANCE_M
            if last_corner_surface is not None:
                remaining = run.remaining(position)
                # An outside turn parks the axle past the box corner. Cover that
                # offset and braking travel while the side panel leaves view.
                turn_offset = min(0. if last_edge else self.settings.offset + self.settings.corner_advance_m,
                                  run.remaining(corner))
                finish_distance = max(finish_distance, turn_offset + face_stopping_distance(finish_speed))
            near_corner = remaining <= finish_distance
            if near_corner and surface is not None:
                if (abs(angle_delta(surface.yaw, last_corner_surface.yaw)) > .17
                        or abs(surface.distance(position) - last_corner_surface.distance(position)) > .12):
                    surface = last_corner_surface
                    observations.clear()

            # The side panel can leave the fitting window just before an outside turn.
            # Finish only against confirmed geometry while paired scans and the live grid are available.
            corner_finish = False
            reason = 'waiting for fresh and consistent box face'
            if last_corner_surface is not None and not self.fresh_surface(surface):
                scan_age = math.inf if self.last_scan_sample is None else pose_time - self.last_scan_sample[0]
                surface_age = pose_time - last_corner_surface.stamp
                gap = last_corner_surface.gap(position, pose[2])
                finish_time = finish_distance / finish_speed + self.settings.scan_grace_s + 2.
                if not near_corner:
                    reason = 'box face lost before the confirmed corner approach'
                elif not -.08 <= scan_age <= self.settings.scan_grace_s:
                    reason = 'corner approach waiting for fresh pose-paired LiDAR'
                elif not 0. <= surface_age <= finish_time:
                    reason = 'corner approach waiting for an updated box face'
                elif (not self.settings.gap_min_m - .06 <= gap <= self.settings.gap_max_m + .15
                      or abs(angle_delta(last_corner_surface.yaw, pose[2])) > .20):
                    reason = 'corner approach outside the expected gap or heading'
                else:
                    corner_finish = True
            if not self.wait_for_surface(surface, sensors, corner_finish=corner_finish, reason=reason):
                wall_extent = None
                corners.clear()
                seeded_corners.clear()
                continue
            if corner_finish and not finishing_corner:
                print(f'G1_INSPECT_CORNER_FINISH phase={self.phase} remaining_m={remaining:.3f} '
                      f'limit_m={finish_distance:.3f} gap_m={gap:.3f} surface_age_s={surface_age:.3f} '
                      f'scan_age_s={scan_age:.3f}', flush=True)
            finishing_corner = corner_finish

            if not corner_finish and sample is not None and surface.stamp == sample[0]:
                stamp, origin, points = sample
                support = supported_face_station(points, surface, position, axis, start_ahead=max(0., -station))
                if support is not None:
                    observed_extent = station + support
                    wall_extent = observed_extent if wall_extent is None else max(wall_extent, observed_extent)
                if support is not None and corner is None:
                    # Use the end of the visible wall as the next search seed.
                    # Map length does not limit travel or define a corner.
                    reference = seed + support * axis
                    turn_yaw = yaw + math.pi / 2.
                    next_face = fit_face(points, reference, turn_yaw, (-.30, 2.3), stamp, tolerance=.45)
                    estimate = face_intersection(surface, next_face) if next_face is not None else None
                    if estimate is None or math.dist(estimate, reference) > .45:
                        next_face = None
                        estimate = face_end(points, origin, surface, reference, search=.45)
                    if estimate is not None:
                        if (corners and (stamp - corners[-1][0] > self.settings.scan_grace_s
                                        or math.dist(estimate, corners[-1][1]) > .30)):
                            corners.clear()
                        corners.append((stamp, estimate))
                        corner = confirmed_corner(corners)
                        if corner is not None:
                            seeded_corners.clear()
                            corner_face = next_face
                            next_heading = next_face.yaw if next_face is not None else turn_yaw
                            print(f'G1_INSPECT_CORNER number={end_number} xy={corner} '
                                  f'edge_length_m={math.dist(start_corner, corner):.3f} '
                                  f'next_yaw_rad={next_heading:.3f}', flush=True)
                    else:
                        # Keep map-seeded evidence separate. Clearing this
                        # ray-based queue must not erase stable wall-end samples.
                        corners.clear()

                    # When direct ray visibility of the corner is incomplete,
                    # estimate it from the measured wall endpoint across stable scans.
                    if corner is None and wall_extent is not None:
                        endpoint = np.asarray(start_corner) + wall_extent * axis
                        endpoint += surface.distance(endpoint) * left(surface.yaw)
                        robot_is_near_endpoint = wall_extent - station <= BODY_FRONT + .40
                        if robot_is_near_endpoint:
                            if (seeded_corners and
                                    (stamp - seeded_corners[-1][0] > self.settings.scan_grace_s
                                     or math.dist(endpoint, seeded_corners[-1][1]) > .60)):
                                seeded_corners.clear()
                            seeded_corners.append((stamp, tuple(endpoint)))
                            corner = confirmed_corner(seeded_corners)
                            if corner is not None:
                                turn_yaw = yaw + math.pi / 2.
                                next_heading = next_face.yaw if next_face is not None else turn_yaw
                                print(f'G1_INSPECT_CORNER_MEASURED number={end_number} xy={corner} '
                                      f'detection=supported_wall_endpoint '
                                      f'edge_length_m={math.dist(start_corner, corner):.3f}', flush=True)
                            elif time.monotonic() - last_corner_candidate_log >= 1.:
                                print(f'G1_INSPECT_CORNER_MEASUREMENT_CANDIDATE number={end_number} '
                                      f'observations={len(seeded_corners)} '
                                      f'robot_to_end_m={wall_extent - station:.3f}', flush=True)
                                last_corner_candidate_log = time.monotonic()

            if corner is not None:
                if not corner_finish:
                    last_corner_surface = surface
                target = (outside_turn(corner, yaw, next_heading, self.settings.offset,
                                       advance_m=self.settings.corner_advance_m) if not last_edge
                          else tuple(np.asarray(corner) - self.settings.offset * left(yaw)))
                self.resume('corner')
            elif wall_extent is not None and wall_extent - station > BODY_FRONT + .02:
                target = start_corner + (wall_extent - BODY_FRONT - .12) * axis
                self.resume('corner')
            else:
                self.hold('corner', f'waiting for wall support or confirmed corner {end_number}')
                continue

            now = time.monotonic()
            if run is None:
                run = EdgeRun(tuple(target), pose, Surface(tuple(start_corner), yaw, surface.stamp), now,
                              target_gap=self.settings.target_gap_m, gap_band=self.settings.gap_band,
                              strict=False, speed_limit=self.settings.cruise_mps)
            run.target = tuple(target)
            if corner is not None and not last_edge:
                if self.on_turn_approach(end_number, run.remaining(position)):
                    # Refresh pose and LiDAR after waiting for the scanner.
                    continue
            if corner is not None and run.remaining(position) <= .028:
                stopped_pose = self.settle()
                stop_error = run.remaining(stopped_pose[1])
                print(f'G1_INSPECT_EDGE_DONE from={index + 1} to={end_number} '
                      f'stop_error_m={stop_error:.3f}', flush=True)
                return corner, next_heading

            command = Twist()
            if corner_finish:
                surface = last_corner_surface
                remaining = run.remaining(position)
                heading_error = angle_delta(surface.yaw, pose[2])
                command.linear.x = min(finish_speed, max(.045, .75 * remaining))
                command.angular.z = max(-.08, min(.08, .75 * heading_error)) if abs(heading_error) > .025 else 0.
                run.control_gap = surface.gap(position, pose[2])
            else:
                command.linear.x, command.angular.z = run.motion(pose, surface, now, pose_time)
            if corner is None:
                command.linear.x = min(command.linear.x, max(0., run.remaining(position)))
            if now - last_log >= 1.:
                print(f'G1_INSPECT_EDGE_DIAG phase={self.phase} station_m={station:.3f} '
                      f'gap_m={run.control_gap:.3f} heading_error_rad={angle_delta(surface.yaw, pose[2]):.3f} '
                      f'surface_age_s={rospy.Time.now().to_sec() - surface.stamp:.3f} '
                      f'confirmed_corner={corner is not None} remaining_m={run.remaining(position):.3f} '
                      f'command=({command.linear.x:.3f},{command.angular.z:.3f}) '
                      f'feedback_vx_mps={sensors["feedback"].twist.linear.x:.3f}', flush=True)
                last_log = now
            self.send_checked(command, sensors, pose, face=surface,
                              wall_end=None if corner_finish or wall_extent is None else wall_extent - station,
                              box_corner=corner, corner_face=corner_face)

    def on_turn_approach(self, corner_number, remaining_m):
        return False

    def on_box_ready(self):
        pass

    def turn_to_next_face(self, corner_number, yaw):
        self.rotate(yaw)

    def on_box_finished(self, box):
        pass

    def run(self, boxes, return_pose):
        for box in boxes:
            self.guard.inspection_direct_mode = False
            self.approach(box)
            corner, yaw = self.find_start(box)
            self.guard.inspection_direct_mode = True
            yaw = self.align_start(corner, yaw)
            self.on_box_ready()
            for edge in range(len(box.corners)):
                corner, yaw = self.edge(box, edge, corner, yaw)
                next_index = edge + 1
                if next_index < len(box.corners):
                    corner_number = next_index + 1
                    next_end = (next_index + 1) % len(box.corners) + 1
                    self.phase = f'turn_corner_{corner_number}'
                    print(f'G1_INSPECT_TURN corner={corner_number} target_yaw_rad={yaw:.3f}', flush=True)
                    self.turn_to_next_face(corner_number, yaw)
                    self.phase = f'find_face_{corner_number}_{next_end}'
                    yaw = self.approach_box_face(corner, yaw, align=False)
            print(f'G1_INSPECT_BOX_1234_DONE box={box.name}', flush=True)
            self.on_box_finished(box)
        self.return_home(return_pose)

    def return_home(self, return_pose):
        self.phase = 'return_home'
        self.guard.inspection_direct_mode = False
        self.guard.return_target = return_pose
        try:
            self.navigate(*return_pose)
        finally:
            self.guard.return_target = None
