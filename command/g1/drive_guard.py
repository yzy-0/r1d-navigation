#!/usr/bin/env python3
"""Gate G1 preview commands before sending them to the R1-D chassis."""
import argparse
from collections import deque
import json
import math
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rosgraph
import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from costmap_guard import (
    CHASSIS_HALF_WIDTH_M, STRAIGHT_FRONT_M, STRAIGHT_HALF_WIDTH_M, cell, navigation_sweep,
    rotation_sweep_obstacle, static_clear, straight_sweep_obstacle, sweep_obstacle,
)
from edge_follow import EdgeRun, fit_surface
from inspection import load_inspection_route
from inspection_mission import InspectionMission, check_route
from r1d_path_tracker import (
    CRUISE_MPS, GOAL_ALIGNMENT_EXIT_DISTANCE, GOAL_DISTANCE, GOAL_HEADING, MOVING_YAW_LIMIT,
    TURN_YAW_LIMIT, ChassisPath, PathTracker, angle_delta,
)

COMMAND_TOPIC = '/r1d_g1/chassis_cmd'
BRIDGE_NAME = '/r1d_g1_drive_bridge'
TRAJECTORY_TOPIC = '/planning/bspline'
REPLAN_TOPIC = '/r1d_g1/guard_replan'
SENSORS = {'pose': .30, 'grid': .85, 'cloud': .45, 'feedback': .18}
MOTION_MODES = {'TRACKING', 'ROTATING', 'ENDPOINT_ALIGNMENT'}
MAX_VX = .14
NAV_FEEDBACK_MAX_MPS = .30
# Require a stable motion intent before releasing motion from rest.
START_SETTLE_S = .18
LINEAR_ACCEL = .35
ANGULAR_ACCEL = .50
NAV_SWEEP_DISTANCE_M = .30
STRAIGHT_FORWARD_CLEARANCE_M = .85
STRAIGHT_MAX_CORRECTION_HOLD_ERROR_M = .04
STRAIGHT_PREFLIGHT_FRAMES = 3
STRAIGHT_PREFLIGHT_SPAN_S = .60
STRAIGHT_PREFLIGHT_TIMEOUT_S = 4.
EDGE_PREFLIGHT_TIMEOUT_S = 6.
EDGE_SIDE_HOLD_S = 2.5
RETRY_SPEED_MPS = .10
RETRY_SWEEP_MIN_M = .12
REPLAN_CONFIRM_S = .35
REPLAN_RETRY_S = 1.
REPLAN_RESPONSE_S = 3.
SWEEP_LOG_INTERVAL_S = 1.
TRACKER_LOG_INTERVAL_S = 1.
TRACKER_TURN_LOG_INTERVAL_S = .20
BRIDGE_TIMEOUT_S = .16
GUARD_LOOP_S = .035
POSE_RECOVERY_S = 1.5
# The two earlier 0.50 m/s command runs traveled up to 0.37 m after braking.
BRAKE_REFERENCE_MPS = .50
BRAKE_REFERENCE_DISTANCE_M = .40
# Include angular braking, bridge watchdog time and the next control cycle.
TURN_COAST_S = .30
FOOTPRINT_OCCUPIED = 'robot footprint is occupied or outside the map'


def yaw_of(q):
    if not math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1., abs_tol=.03):
        raise ValueError('invalid orientation')
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def straight_distance(value):
    distance = float(value)
    if not .25 <= distance <= 15.:
        raise argparse.ArgumentTypeError('straight distance must be 0.25–15 m')
    return distance


def limit_acceleration(previous, requested, max_increase):
    if previous * requested < 0.:
        remaining = max(0., max_increase - abs(previous))
        return math.copysign(min(abs(requested), remaining), requested)
    return math.copysign(min(abs(requested), abs(previous) + max_increase), requested)


class NavigationRamp:
    def __init__(self):
        self.goal = None
        self.intent = None
        self.start_time = 0.
        self.updated = 0.
        self.output = Twist()

    def step(self, requested, goal, now):
        vx, wz = requested.linear.x, requested.angular.z
        if not (vx or wz):
            self.intent = None
            self.output = Twist()
            return self.output

        intent = 'forward' if vx > 0. else math.copysign(1., wz)
        idle = not (self.output.linear.x or self.output.angular.z)
        if goal != self.goal or (idle and intent != self.intent):
            self.goal, self.intent = goal, intent
            self.start_time = self.updated = now
            self.output = Twist()
        dt = min(.05, max(0., now - self.updated))
        self.updated = now
        if now - self.start_time < START_SETTLE_S:
            return self.output

        command = Twist()
        # Scale the two components together so the output follows the checked arc.
        linear = limit_acceleration(self.output.linear.x, vx, LINEAR_ACCEL * dt)
        angular = limit_acceleration(self.output.angular.z, wz, ANGULAR_ACCEL * dt)
        scale = min(linear / vx if vx else 1., angular / wz if wz else 1.)
        command.linear.x = vx * scale
        command.angular.z = wz * scale
        self.output = command
        return command

    def reset(self):
        self.goal = None
        self.intent = None
        self.start_time = 0.
        self.updated = 0.
        self.output = Twist()


def stopping_sweep_distance(speed, perception_age, minimum=NAV_SWEEP_DISTANCE_M):
    coast = BRAKE_REFERENCE_DISTANCE_M * speed / BRAKE_REFERENCE_MPS
    detection_and_output = max(0., perception_age) + BRIDGE_TIMEOUT_S + GUARD_LOOP_S
    return max(minimum, coast + speed * detection_and_output)


class StraightRun:
    def __init__(self, distance, pose, now):
        self.distance = distance
        self.previous_pose = pose
        _, self.start, self.heading = pose
        self.direction = math.cos(self.heading), math.sin(self.heading)
        self.best_station = 0.
        self.last_progress = now
        self.deadline = now + distance / .04 + 8.

    def errors(self, position, yaw):
        dx, dy = position[0] - self.start[0], position[1] - self.start[1]
        c, s = self.direction
        return c*dx + s*dy, -s*dx + c*dy, angle_delta(yaw, self.heading)

    def check_route(self, static):
        # Include the footprint at both ends, and room to brake after the endpoint.
        hit = straight_sweep_obstacle(static, self.start, self.heading, self.distance + .12)
        if hit is not None:
            raise ValueError(f'straight route footprint intersects static grid at ({hit.x:.2f},{hit.y:.2f})')

    def command(self, pose, now):
        stamp, position, yaw = pose
        old_stamp, old_position, old_yaw = self.previous_pose
        if stamp < old_stamp or math.dist(position, old_position) > .13:
            raise ValueError('position discontinuity')
        if abs(angle_delta(yaw, old_yaw)) > .12:
            raise ValueError('heading discontinuity')
        self.previous_pose = pose
        station, lateral, heading_error = self.errors(position, yaw)
        if abs(lateral) > .20 or abs(heading_error) > .35:
            raise ValueError(f'left straight line: lateral_m={lateral:.3f} heading_rad={heading_error:.3f}')
        if station < self.best_station - .06:
            raise ValueError('chassis moved backwards along straight line')
        remaining = self.distance - station
        command = Twist()
        if remaining <= .02:
            return command
        if station >= self.best_station + .025:
            self.best_station, self.last_progress = station, now
        if now > self.deadline or now - self.last_progress > 5.5:
            raise ValueError(f'straight run timed out at {station:.3f} m')

        # Steer toward the fixed reference line in the starting heading frame.
        heading_correction = -math.atan2(lateral, .65) - heading_error
        command.linear.x = min(MAX_VX, max(.08, .8 * remaining))
        command.angular.z = min(MOVING_YAW_LIMIT, max(-MOVING_YAW_LIMIT, 1.5 * heading_correction))
        return command


class StalePose(ValueError):
    pass


class EdgeSideGridBlocked(ValueError):
    pass


class DriveGuard:
    def __init__(self, straight=False, edge=False, inspection=False):
        self.samples = {}
        self.inspection = inspection
        self.inspection_direct_mode = False
        self.return_target = None
        self.goal = None
        self.cutoff = 0
        self.blocked_goal = 0
        self.obstacle_hold = None
        self.obstacle_hold_started = 0.
        self.last_replan_request = 0.
        self.replan_timeout_reported = False
        self.recovery_grid = None
        self.tracker = PathTracker()
        self.trajectories = ()
        self.goal_received = 0.
        self.previous_pose = None
        self.pose_hold = None
        self.recovery_pose_stamp = None
        self.moving_goal = 0
        self.message = None
        self.last_sweep_log = {}
        self.pending_sweep_log = None
        self.last_straight_correction_hold_log = None
        self.last_tracker_log = 0.
        self.previous_tracker_pose = None
        self.previous_tracker_command_sign = 0
        self.previous_tracker_identity = None
        self.tracker_context = None
        self.nav_execution = None
        self.nav_controller = None
        self.nav_wait_reason = None
        self.gear_vmax = 1.
        self.teleop_state = 'UNKNOWN'
        self.teleop_paused = False
        self.teleop_wait_started = 0.
        self.teleop_stationary_since = None
        self.teleop_wait_pose = None
        self.teleop_stable_pose_count = 0
        self.teleop_resume_goal = None
        self.teleop_resume_stamp = None
        self.teleop_planner_ready = False
        self.teleop_resume_requested = False
        self.teleop_resume_last_request = 0.
        self.navigation_ramp = None
        self.master = rosgraph.Master(rospy.get_name())
        self.output = rospy.Publisher(COMMAND_TOPIC, Twist, queue_size=1, tcp_nodelay=True)
        self.replan_output = None if straight else rospy.Publisher(REPLAN_TOPIC, String, queue_size=1)
        self.teleop_resume_output = None
        self.teleop_goal_output = None
        self.subscribers = []
        if edge:
            self.edge_poses = deque(maxlen=32)
            self.edge_cloud_stamp = None
            self.edge_surface = None
            self.paired_edge_scan = None
            self.edge_log_at = 0.
            self.edge_hold_since = None
            self.edge_resume_grid = None
            self.edge_side_log_at = -math.inf
        topics = (
            ('pose', '/r1d_calibrated/odom', Odometry),
            ('grid', '/r1d_g1_guard/costmap/costmap', OccupancyGrid),
            ('cloud', '/r1d_costmap_cloud_trial/cloud', PointCloud2),
            ('feedback', '/r1d_feedback/twist', TwistStamped),
            ('map', '/map', OccupancyGrid),
            ('execution', '/navigation/execution_status', String),
            ('controller', '/navigation/controller_status', String),
        )
        for key, topic, cls in topics:
            self.subscribers.append(rospy.Subscriber(topic, cls, self.receive, key, queue_size=1,
                                                     tcp_nodelay=True))
        if edge:
            self.subscribers.append(rospy.Subscriber('/lio/cloud_world', PointCloud2, self.receive,
                                                     'edge_cloud', queue_size=1, buff_size=2**20))
        if not inspection:
            self.subscribers.append(rospy.Subscriber('/move_base_simple/goal', PoseStamped,
                                                     self.accept_goal, queue_size=1, tcp_nodelay=True))
        self.subscribers.append(rospy.Subscriber('/task/stop', rospy.AnyMsg, self.stop, queue_size=1))
        if not straight:
            self.teleop_resume_output = rospy.Publisher('/r1d_g1/teleop/resume', Bool, queue_size=1)
            self.teleop_goal_output = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
            self.subscribers.append(rospy.Subscriber('/r1d_g1/teleop/state', String,
                                                     self.receive_teleop_state, queue_size=1,
                                                     tcp_nodelay=True))
            from scan_planner.msg import Bspline

            self.subscribers.append(rospy.Subscriber(TRAJECTORY_TOPIC, Bspline, self.receive_trajectory,
                                                     queue_size=2, tcp_nodelay=True))

    def receive(self, message, key):
        if key == 'pose' and hasattr(self, 'edge_poses'):
            self.edge_poses.append(message)
        self.samples[key] = (time.monotonic(), message)

    def receive_teleop_state(self, message):
        if message.data in ('AUTO', 'MANUAL', 'WAIT_RESUME'):
            if message.data != self.teleop_state:
                print(f'G1_TELEOP_STATE state={message.data}', flush=True)
            self.teleop_state = message.data

    def receive_trajectory(self, message):
        received = time.monotonic()
        try:
            path = ChassisPath(message)
        except ValueError as exc:
            rospy.logwarn_throttle(2., 'R1-D rejected trajectory %s: %s', message.traj_id, exc)
            path = None
        self.trajectories = ((message.traj_id, received, path),) + self.trajectories[:3]

    def accept_goal(self, message):
        stamp = message.header.stamp
        p, q = message.pose.position, message.pose.orientation
        try:
            yaw_of(q)
        except ValueError:
            return
        if (message.header.frame_id == 'map' and stamp.to_nsec() > self.cutoff
                and abs((rospy.Time.now() - stamp).to_sec()) <= 1.
                and math.isfinite(p.x) and math.isfinite(p.y)):
            if self.goal is None or stamp > self.goal.header.stamp:
                self.goal_received = time.monotonic()
                self.goal = message
                if self.teleop_paused:
                    self.teleop_resume_goal = message
                    self.teleop_resume_stamp = None
                    self.teleop_planner_ready = False
                    self.teleop_resume_requested = False
                    self.teleop_resume_last_request = 0.

    def _start_teleop_pause(self):
        if self.teleop_paused:
            return
        self.teleop_paused = True
        self.teleop_wait_started = time.monotonic()
        self.teleop_wait_pose = None
        self.teleop_stationary_since = None
        self.teleop_stable_pose_count = 0
        self.teleop_resume_goal = None
        self.teleop_resume_stamp = None
        self.teleop_planner_ready = False
        self.teleop_resume_requested = False
        self.teleop_resume_last_request = 0.
        if (self.goal is not None
                and self.goal.header.stamp.to_nsec() > max(self.cutoff, self.blocked_goal)):
            self.teleop_resume_goal = self.goal
        goal = None if self.teleop_resume_goal is None else self.teleop_resume_goal.pose.position
        label = 'none' if goal is None else f'({goal.x:.3f},{goal.y:.3f})'
        print(f'G1_TELEOP_PAUSE goal={label}', flush=True)

    def _teleop_stationary_pose(self):
        try:
            sensors = self.perception()
            pose = self.local_state(sensors, max_feedback_speed=math.inf,
                                    max_feedback_yaw=math.inf)
        except (StalePose, ValueError) as exc:
            self.teleop_wait_pose = None
            self.teleop_stable_pose_count = 0
            rospy.logwarn_throttle(1., 'G1_TELEOP_WAIT reason=%s', exc)
            return False
        if not self.stationary(sensors['feedback']):
            self.teleop_stationary_since = None
            self.teleop_wait_pose = None
            self.teleop_stable_pose_count = 0
            return False

        stamp, position, yaw = pose
        previous = self.teleop_wait_pose
        if previous is None:
            self.teleop_stationary_since = stamp
            self.teleop_stable_pose_count = 1
        else:
            old_stamp, old_position, old_yaw = previous
            if stamp == old_stamp:
                return (self.teleop_stable_pose_count >= 3
                        and self.teleop_stationary_since is not None
                        and (stamp - self.teleop_stationary_since).to_sec() >= .25)
            if (stamp < old_stamp or math.dist(position, old_position) > .08
                    or abs(angle_delta(yaw, old_yaw)) > .12):
                self.teleop_stationary_since = stamp
                self.teleop_stable_pose_count = 1
            else:
                self.teleop_stable_pose_count += 1
        self.teleop_wait_pose = pose
        return (self.teleop_stable_pose_count >= 3 and self.teleop_stationary_since is not None
                and (stamp - self.teleop_stationary_since).to_sec() >= .25)

    def _publish_teleop_resume_goal(self):
        if self.teleop_resume_goal is None or self.teleop_resume_stamp is not None:
            return
        if self.teleop_goal_output.get_num_connections() < 1:
            rospy.logwarn_throttle(2., 'G1_TELEOP_WAIT reason=global planner is disconnected')
            return
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = rospy.Time.now()
        goal.pose = self.teleop_resume_goal.pose
        self.goal = goal
        self.goal_received = time.monotonic()
        self.previous_pose = None
        self.tracker = PathTracker()
        self.previous_tracker_pose = None
        self.previous_tracker_command_sign = 0
        self.previous_tracker_identity = None
        self.last_tracker_log = 0.
        self.last_sweep_log = {}
        self.pending_sweep_log = None
        self.moving_goal = 0
        self.obstacle_hold = None
        self.pose_hold = self.recovery_pose_stamp = None
        self.recovery_grid = None
        self.last_replan_request = 0.
        self.replan_timeout_reported = False
        self.teleop_resume_stamp = goal.header.stamp.to_nsec()
        self.teleop_goal_output.publish(goal)
        print(f'G1_TELEOP_REPLAN goal_stamp={self.teleop_resume_stamp} '
              f'xy=({goal.pose.position.x:.3f},{goal.pose.position.y:.3f})', flush=True)

    def _teleop_plan_ready(self):
        if self.teleop_resume_stamp is None:
            return self.teleop_resume_goal is None
        execution = self.nav_execution or {}
        controller = self.nav_controller or {}
        if str(execution.get('goal_source_stamp_ns')) != str(self.teleop_resume_stamp):
            return False
        if (execution.get('termination_reason') == 'COMPLETED'
                or controller.get('mode') == 'GOAL_COMPLETED'):
            return True
        if self.obstacle_hold is not None:
            return False
        key = execution.get('goal_key')
        trajectory = execution.get('traj_id')
        if (not key or key != controller.get('goal_context_key')
                or not execution.get('pose_valid') or not execution.get('context_valid')
                or not execution.get('motion_clear') or execution.get('hold_requested')
                or controller.get('mode') not in MOTION_MODES):
            return False
        endpoint = execution.get('endpoint_alignment_only')
        if endpoint:
            return True
        if (not execution.get('trajectory_goal_valid') or type(trajectory) is not int
                or trajectory != controller.get('traj_id')):
            return False
        return any(number == trajectory and received >= self.goal_received and path is not None
                   for number, received, path in self.trajectories)

    def teleop_command(self, *, update_planner):
        """Hold autonomous output while teleop owns the base, then replan the stored goal."""
        if self.teleop_state not in ('AUTO', 'MANUAL', 'WAIT_RESUME'):
            return Twist()
        if self.teleop_state == 'AUTO':
            if not self.teleop_paused:
                return None
            self.teleop_paused = False
            self.teleop_stationary_since = None
            self.teleop_wait_pose = None
            self.teleop_stable_pose_count = 0
            self.teleop_resume_goal = None
            self.teleop_resume_stamp = None
            self.teleop_resume_requested = False
            self.teleop_resume_last_request = 0.
            self.teleop_planner_ready = False
            if self.navigation_ramp is not None:
                self.navigation_ramp.reset()
            print('G1_TELEOP_RESUME autonomous goal is active', flush=True)
            return Twist()

        self._start_teleop_pause()
        if self.teleop_state == 'MANUAL':
            return Twist()
        if not self._teleop_stationary_pose():
            return Twist()

        self._publish_teleop_resume_goal()
        if self.teleop_resume_stamp is not None:
            if update_planner:
                self._command_autonomous()
                self.teleop_planner_ready = self._teleop_plan_ready()
            if not self.teleop_planner_ready:
                return Twist()
        if not self.teleop_resume_requested:
            self.teleop_resume_requested = True
            print('G1_TELEOP_WAIT bridge_authorization_requested=true', flush=True)
        if time.monotonic() - self.teleop_resume_last_request >= .20:
            self.teleop_resume_output.publish(Bool(data=True))
            self.teleop_resume_last_request = time.monotonic()
        return Twist()

    def stop(self, _message):
        self.cutoff = rospy.Time.now().to_nsec()

    def fresh(self, key, limit):
        received, message = self.samples.get(key, (0., None))
        if time.monotonic() - received > limit:
            error = StalePose if key == 'pose' else ValueError
            raise error('stale ' + key)
        return received, message

    def perception(self):
        result = {}
        for key, limit in SENSORS.items():
            if self.inspection_direct_mode and key == 'cloud':
                continue
            _, message = self.fresh(key, limit)
            age = (rospy.Time.now() - message.header.stamp).to_sec()
            if key == 'pose' and age > limit:
                raise StalePose('stale source pose')
            if not -.08 <= age <= limit:
                raise ValueError('stale source ' + key)
            result[key] = message
        if (('grid' in result and result['grid'].header.frame_id != 'map')
                or result['pose'].header.frame_id != 'map'):
            raise ValueError('unexpected navigation frame')
        return result

    def local_state(self, sensors, max_feedback_speed=.24, max_feedback_yaw=.30):
        message = sensors['pose']
        pose = message.pose.pose
        position = (pose.position.x, pose.position.y)
        if not all(map(math.isfinite, position)):
            raise ValueError('invalid position')
        feedback = sensors['feedback'].twist
        if not abs(feedback.linear.x) <= max_feedback_speed or not abs(feedback.angular.z) <= max_feedback_yaw:
            raise ValueError(f'chassis feedback outside limits vx={feedback.linear.x:.3f} '
                             f'wz={feedback.angular.z:.3f}')
        return message.header.stamp, position, yaw_of(pose.orientation)

    def navigation_clearance_problem(self, grid, static, position, yaw, command, feedback,
                                     perception_age=0., requested_minimum=NAV_SWEEP_DISTANCE_M, *, straight=False,
                                     local_half_width=STRAIGHT_HALF_WIDTH_M, ignore_local_cell=None):
        measured_vx = feedback.linear.x if abs(feedback.linear.x) > .015 else 0.
        # The direct feedback node reports the DDS yaw sign on this chassis.
        measured_wz = -feedback.angular.z if abs(feedback.angular.z) > .02 else 0.
        turning = not command.linear.x and not measured_vx and bool(command.angular.z or measured_wz)
        if static is not None and not straight:
            clear = cell(static, *position) == 0 if turning else static_clear(static, *position)
            if not clear:
                return FOOTPRINT_OCCUPIED, {'grid': 'static', 'check': 'current_footprint'}
        sweeps = (
            ('requested', command.linear.x, command.angular.z, requested_minimum),
            ('measured', measured_vx, measured_wz, 0.),
        )
        for kind, vx, wz, minimum in sweeps:
            if not (vx or wz) and not (straight and kind == 'requested'):
                continue
            if kind == 'measured' and command.linear.x and command.angular.z and vx:
                # The feedback arc replaces the unexecuted requested arc in
                # the local grid, but retains the original look-ahead floor.
                minimum = requested_minimum
            distance = stopping_sweep_distance(abs(vx), perception_age, minimum) if vx else 0.
            # A command with both linear and angular velocity follows an arc.
            # The old circular envelope was wider than the R1-D chassis and
            # repeatedly stopped on side cells in the local costmap.  Use the
            # measured rectangular chassis sweep for every translating command;
            # only a pure in-place turn uses the signed rotation sweep.
            use_rectangle = bool(vx) or straight
            if not use_rectangle:
                centers, radius = navigation_sweep(position, yaw, vx, wz, distance)
            for name, source in (('local', grid), ('static', static)):
                if source is None:
                    continue
                ignore = ignore_local_cell if name == 'local' else None
                # Once the chassis is already translating, the feedback arc is
                # the realized R1-D motion.  The requested ROS yaw can have
                # the opposite DDS sign during the bridge ramp; checking that
                # unexecuted arc against the local grid creates a false hold.
                # The measured sweep below remains active and static-map checks
                # still use the requested path.
                if (name == 'local' and kind == 'requested' and bool(vx) and bool(wz)
                        and abs(measured_vx) > .015):
                    continue
                local_curved_center_check = (name == 'local' and bool(vx) and bool(wz)
                                             and not straight)
                turn_angle = None
                if turning and not straight:
                    turn_angle = wz * (TURN_COAST_S + BRIDGE_TIMEOUT_S + GUARD_LOOP_S
                                       + max(0., perception_age))
                    hit = rotation_sweep_obstacle(source, position, yaw, turn_angle)
                elif use_rectangle:
                    half_width = (CHASSIS_HALF_WIDTH_M if local_curved_center_check
                                  else local_half_width if name == 'local'
                                  else STRAIGHT_HALF_WIDTH_M)
                    hit = straight_sweep_obstacle(source, position, yaw, math.copysign(distance, vx),
                                                  wz / vx if vx else 0., half_width=half_width,
                                                  ignore=ignore, cell_extent=not local_curved_center_check)
                else:
                    hit = sweep_obstacle(source, centers, radius, details=True, ignore=ignore)
                if hit is not None:
                    dx, dy = hit.x - position[0], hit.y - position[1]
                    c, s = math.cos(yaw), math.sin(yaw)
                    arc_step = distance / (len(centers) - 1) if vx and not use_rectangle else 0.
                    return f'chassis sweep intersects {name} grid at ({hit.x:.2f},{hit.y:.2f})', {
                        'check': kind, 'grid': name, 'grid_resolution_m': source.info.resolution,
                        'vx_mps': vx, 'wz_rad_s': wz, 'minimum_m': minimum,
                        'braking_distance_m': stopping_sweep_distance(abs(vx), perception_age, 0.),
                        'sweep_distance_m': distance,
                        'sweep_radius_m': None if use_rectangle or turn_angle is not None else radius,
                        'sweep_angle_rad': turn_angle,
                        'sweep_model': ('signed_rotation_rectangle' if turn_angle is not None else
                                        'local_curved_chassis_cell_centers' if local_curved_center_check else
                                        'chassis_rectangle_cell_overlap' if use_rectangle else
                                        'circular_center_sweep'),
                        'footprint_half_width_m': half_width if use_rectangle else None,
                        'hit_xy_m': (hit.x, hit.y), 'hit_row_col': (hit.row, hit.col),
                        'hit_forward_m': c*dx + s*dy, 'hit_left_m': -s*dx + c*dy,
                        'hit_occupancy': hit.occupancy,
                        'hit_state': {None: 'out_of_map', -1: 'unknown', 100: 'occupied'}[hit.occupancy],
                        'hit_overlap_at_m': None if use_rectangle else arc_step * hit.center_index,
                    }
        return None

    def check_straight_clearance(self, sensors, static, pose, command, straight, *, phase='drive'):
        pose_stamp, position, yaw = pose
        grid = sensors['grid']
        feedback = sensors['feedback']
        now = rospy.Time.now()
        perception_age = max((now - sensors[key].header.stamp).to_sec() for key in ('grid', 'cloud'))
        corridor_distance = STRAIGHT_FORWARD_CLEARANCE_M - STRAIGHT_FRONT_M
        edge = isinstance(straight, EdgeRun)
        # Check the actual chassis width against live side returns during inspection.
        local_half_width = CHASSIS_HALF_WIDTH_M if edge else STRAIGHT_HALF_WIDTH_M
        if edge:
            brake = stopping_sweep_distance(max(abs(command.linear.x), abs(feedback.twist.linear.x)),
                                            perception_age, NAV_SWEEP_DISTANCE_M)
            corridor_distance = min(corridor_distance, max(brake, straight.remaining(position) + .12))

        def check(candidate):
            problem = self.navigation_clearance_problem(grid, static, position, yaw, candidate,
                                                        feedback.twist, perception_age, straight=True,
                                                        local_half_width=local_half_width)
            if problem is not None or not (candidate.linear.x > 0. or abs(feedback.twist.linear.x) > .015):
                return problem
            curvature = candidate.angular.z / candidate.linear.x if candidate.linear.x else 0.
            hit = straight_sweep_obstacle(grid, position, yaw, corridor_distance, curvature,
                                          half_width=local_half_width)
            if hit is None:
                return None
            return 'obstacle within forward stopping clearance', {
                'grid': 'local', 'check': 'forward_corridor', 'hit_xy_m': (hit.x, hit.y),
                'hit_row_col': (hit.row, hit.col), 'hit_occupancy': hit.occupancy,
                'forward_clearance_m': corridor_distance + STRAIGHT_FRONT_M,
                'curvature_per_m': curvature,
                'footprint_half_width_m': local_half_width,
            }

        checked = command
        problem = check(command)
        original_hit = None
        if problem is not None and command.linear.x > 0. and command.angular.z:
            hit = problem[1]
            scales = ()
            if hit['grid'] == 'local':
                if edge and hit['check'] in ('requested', 'forward_corridor') and hit['hit_occupancy'] == 100:
                    scales = (.5, 0.)
                elif not edge and hit['check'] == 'requested' and hit['hit_state'] == 'occupied':
                    _, lateral, heading_error = straight.errors(position, yaw)
                    predicted_lateral = lateral + corridor_distance * math.sin(heading_error)
                    if max(abs(lateral), abs(predicted_lateral)) <= STRAIGHT_MAX_CORRECTION_HOLD_ERROR_M:
                        scales = (0.,)
            for scale in scales:
                original_hit = hit
                checked = Twist()
                checked.linear.x = command.linear.x
                checked.angular.z = scale * command.angular.z
                problem = check(checked)
                if problem is None:
                    break
        monotonic = time.monotonic()
        correction_held = original_hit is not None and problem is None
        edge_side_hit = False
        if edge and problem is not None:
            _, blocked = problem
            if blocked['grid'] == 'local' and blocked['hit_occupancy'] == 100:
                hit_x, hit_y = blocked['hit_xy_m']
                left = -math.sin(yaw) * (hit_x - position[0]) + math.cos(yaw) * (hit_y - position[1])
                edge_side_hit = abs(left) >= CHASSIS_HALF_WIDTH_M - grid.info.resolution
        if ((problem is not None and (not edge_side_hit or
                monotonic - self.edge_side_log_at >= SWEEP_LOG_INTERVAL_S)) or (correction_held and
                (self.last_straight_correction_hold_log is None
                 or monotonic - self.last_straight_correction_hold_log >= SWEEP_LOG_INTERVAL_S))):
            reason, hit = problem if problem is not None else ('steering correction reduced', original_hit)
            print('G1_STRAIGHT_SWEEP_DIAG ' + json.dumps({
                'outcome': 'hold_correction' if correction_held else 'side_hold' if edge_side_hit else 'stop',
                'phase': phase, 'reason': reason, 'ros_time_ns': now.to_nsec(),
                'pose_stamp_ns': pose_stamp.to_nsec(), 'grid_stamp_ns': grid.header.stamp.to_nsec(),
                'cloud_stamp_ns': sensors['cloud'].header.stamp.to_nsec(),
                'pose_xy_m': position, 'pose_yaw_rad': yaw,
                'requested_vx_mps': command.linear.x, 'requested_wz_rad_s': command.angular.z,
                'output_vx_mps': checked.linear.x if correction_held else 0., 'output_wz_rad_s': checked.angular.z if correction_held else 0.,
                'feedback_vx_mps': feedback.twist.linear.x, 'feedback_dds_wz_rad_s': feedback.twist.angular.z,
                'original_steering_hit': original_hit if problem is not None else None,
                'hit': hit,
            }, separators=(',', ':')), flush=True)
            if correction_held:
                self.last_straight_correction_hold_log = monotonic
            if edge_side_hit:
                self.edge_side_log_at = monotonic
        if problem is not None:
            error = EdgeSideGridBlocked if edge_side_hit else ValueError
            raise error(problem[0])
        return checked

    def queue_sweep_log(self, outcome, stamp, trajectory, mode, route_occupied, position, yaw, now,
                        sensors, command, initial_hit, retry_command, retry_hit):
        monotonic = time.monotonic()
        last_goal, last_time = self.last_sweep_log.get(outcome, (None, 0.))
        if last_goal == stamp and monotonic - last_time < SWEEP_LOG_INTERVAL_S:
            return
        self.last_sweep_log[outcome] = (stamp, monotonic)
        feedback = sensors['feedback'].twist
        self.pending_sweep_log = {
            'outcome': outcome, 'ros_time_ns': now.to_nsec(), 'goal_stamp_ns': stamp,
            'traj_id': trajectory, 'controller_mode': mode, 'route_occupied': route_occupied,
            'pose_xy_m': position, 'pose_yaw_rad': yaw,
            'sample_stamp_ns': {key: msg.header.stamp.to_nsec() for key, msg in sensors.items()},
            'sample_age_s': {key: (now - msg.header.stamp).to_sec() for key, msg in sensors.items()},
            'requested_vx_mps': command.linear.x, 'requested_wz_rad_s': command.angular.z,
            'feedback_vx_mps': feedback.linear.x, 'feedback_dds_wz_rad_s': feedback.angular.z,
            'initial_hit': initial_hit,
            'retry': None if retry_command is None else {
                'vx_mps': retry_command.linear.x, 'wz_rad_s': retry_command.angular.z,
                'hit': retry_hit,
            },
        }

    def log_published_command(self, command):
        record = self.pending_sweep_log
        if record is None:
            return
        self.pending_sweep_log = None
        record['published_vx_mps'] = command.linear.x
        record['published_wz_rad_s'] = command.angular.z
        print('G1_SWEEP_DIAG ' + json.dumps(record, separators=(',', ':')), flush=True)

    def log_tracker_diagnostic(self, command):
        context = self.tracker_context
        if context is None:
            return
        now = time.monotonic()
        identity = (context['goal_stamp_ns'], context['traj_id'])
        if self.previous_tracker_identity is None or self.previous_tracker_identity[0] != identity[0]:
            self.previous_tracker_command_sign = 0
            self.previous_tracker_pose = None
        pose_stamp = context['pose_stamp_ns']
        yaw = context['pose_yaw_rad']
        previous = self.previous_tracker_pose
        odom_yaw_rate = None
        if previous is not None and pose_stamp > previous[0]:
            dt = (pose_stamp - previous[0]) * 1e-9
            if 1e-3 < dt <= SENSORS['pose']:
                odom_yaw_rate = angle_delta(yaw, previous[1]) / dt
        self.previous_tracker_pose = (pose_stamp, yaw)

        command_sign = 1 if command.angular.z > .01 else -1 if command.angular.z < -.01 else 0
        events = self.tracker.diagnostic_events
        if (command_sign and self.previous_tracker_command_sign
                and command_sign != self.previous_tracker_command_sign):
            events = [*events, {'event': 'ANGULAR_COMMAND_REVERSED',
                                'from_sign': self.previous_tracker_command_sign, 'to_sign': command_sign}]
        if command_sign:
            self.previous_tracker_command_sign = command_sign

        identity_changed = identity != self.previous_tracker_identity
        self.previous_tracker_identity = identity
        near_goal = context['goal_distance_m'] <= .50
        interval = TRACKER_TURN_LOG_INTERVAL_S if command_sign or near_goal else TRACKER_LOG_INTERVAL_S
        if not events and not identity_changed and now - self.last_tracker_log < interval:
            return
        record = {
            **context,
            **self.tracker.diagnostic_values,
            'events': events,
            'ros_time_ns': rospy.Time.now().to_nsec(),
            'odom_yaw_rate_rad_s': odom_yaw_rate,
            'published_vx_mps': command.linear.x,
            'published_wz_rad_s': command.angular.z,
        }
        print('G1_TRACKER_DIAG ' + json.dumps(record, separators=(',', ':')), flush=True)
        self.tracker.diagnostic_events.clear()
        self.last_tracker_log = now

    def request_obstacle_replan(self, stamp, key, boot, trajectory, hit):
        now = time.monotonic()
        blocked_s = now - self.obstacle_hold_started
        if (blocked_s < REPLAN_CONFIRM_S or now - self.last_replan_request < REPLAN_RETRY_S
                or hit.get('check') != 'requested' or hit.get('grid') != 'local'
                or hit.get('hit_state') != 'occupied'):
            return
        self.last_replan_request = now
        self.replan_output.publish(String(data=json.dumps({
            'goal_key': key, 'planner_boot_id': boot, 'traj_id': trajectory, 'source_monotonic_s': now,
        })))
        print(f'G1_REPLAN_REQUEST goal_stamp={stamp} traj_id={trajectory} elapsed_s={blocked_s:.2f}',
              flush=True)

    def request_tracking_replan(self, stamp, key, boot, trajectory):
        now = time.monotonic()
        if now - self.last_replan_request < REPLAN_RETRY_S:
            return
        self.last_replan_request = now
        self.replan_output.publish(String(data=json.dumps({
            'goal_key': key, 'planner_boot_id': boot, 'traj_id': trajectory,
            'source_monotonic_s': now,
        })))
        print(f'G1_REPLAN_REQUEST reason=TRACKING_WINDOW goal_stamp={stamp} '
              f'traj_id={trajectory}', flush=True)

    def edge_scan(self):
        sample = self.samples.get('edge_cloud')
        if sample is None:
            return
        _, cloud = sample
        stamp = cloud.header.stamp
        if cloud.header.frame_id != 'map' or stamp.is_zero():
            return
        if not -.08 <= (rospy.Time.now() - stamp).to_sec() <= SENSORS['cloud']:
            return
        if self.paired_edge_scan is not None and self.paired_edge_scan[0] == stamp:
            return self.paired_edge_scan
        # The calibrated base pose preserves the LIO scan timestamp.
        matched = next((pose for pose in reversed(self.edge_poses.copy())
                        if pose.header.stamp == stamp and pose.header.frame_id == 'map'), None)
        if matched is None:
            return
        base = matched.pose.pose
        points = np.asarray(list(point_cloud2.read_points(
            cloud, field_names=('x', 'y', 'z'), skip_nans=True)), dtype=float).reshape(-1, 3)
        position = base.position.x, base.position.y, base.position.z
        self.paired_edge_scan = stamp, position, yaw_of(base.orientation), points
        return self.paired_edge_scan

    def update_edge_surface(self, target=None):
        sample = self.edge_scan()
        if sample is None:
            return
        stamp, (x, y, z), yaw, points = sample
        if self.edge_cloud_stamp is not None and stamp <= self.edge_cloud_stamp:
            return
        self.edge_cloud_stamp = stamp
        surface = fit_surface(points, (x, y), yaw, z, stamp.to_sec(), self.edge_surface, target=target)
        if surface is not None:
            self.edge_surface = surface

    def prepare_straight(self, distance, edge_target=None, edge_gap=None):
        static = self.samples['map'][1]
        resolution = static.info.resolution
        if static.header.frame_id != 'map' or not math.isfinite(resolution) or resolution <= 0.:
            raise ValueError('invalid static map')
        command = Twist()
        command.linear.x = MAX_VX
        timeout = EDGE_PREFLIGHT_TIMEOUT_S if edge_target is not None else STRAIGHT_PREFLIGHT_TIMEOUT_S
        deadline = time.monotonic() + timeout
        first_grid = last_grid = last_cloud = last_surface_stamp = None
        frames = 0
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.cutoff:
                raise ValueError('straight run cancelled by /task/stop')
            sensors = self.perception()
            if not self.stationary(sensors['feedback']):
                raise ValueError('chassis is moving during straight preflight')
            grid_stamp = sensors['grid'].header.stamp
            cloud_stamp = sensors['cloud'].header.stamp
            if last_grid is not None and (grid_stamp <= last_grid or cloud_stamp <= last_cloud):
                time.sleep(GUARD_LOOP_S)
                continue
            pose = self.local_state(sensors)
            if edge_target is None:
                straight = StraightRun(distance, pose, time.monotonic())
            else:
                self.update_edge_surface(edge_target)
                if self.edge_surface is None or self.edge_surface.stamp == last_surface_stamp:
                    time.sleep(GUARD_LOOP_S)
                    continue
                straight = EdgeRun(edge_target, pose, self.edge_surface, time.monotonic(),
                                   target_gap=edge_gap)
                command = self.edge_command(straight, pose, 'preflight')
                last_surface_stamp = self.edge_surface.stamp
            try:
                self.check_straight_clearance(sensors, static, pose, command, straight, phase='preflight')
            except EdgeSideGridBlocked:
                last_grid, last_cloud = grid_stamp, cloud_stamp
                first_grid, frames = None, 0
                continue
            if first_grid is None:
                first_grid = grid_stamp
            last_grid, last_cloud = grid_stamp, cloud_stamp
            frames += 1
            span = (grid_stamp - first_grid).to_sec()
            print(f'G1_STRAIGHT_PREFLIGHT_CLEAR frame={frames} span_s={span:.3f} '
                  f'grid_stamp_ns={grid_stamp.to_nsec()} cloud_stamp_ns={cloud_stamp.to_nsec()} '
                  f'pose_stamp_ns={pose[0].to_nsec()}', flush=True)
            if frames >= STRAIGHT_PREFLIGHT_FRAMES and span >= STRAIGHT_PREFLIGHT_SPAN_S:
                if edge_target is None:
                    straight.check_route(static)
                if self.cutoff or rospy.is_shutdown():
                    raise ValueError('straight run cancelled during preflight')
                return straight
        raise ValueError(f'straight preflight timed out after {frames} clear costmap frames')

    def straight_command(self, straight):
        if self.cutoff:
            raise ValueError('straight run cancelled by /task/stop')
        sensors = self.perception()
        pose = self.local_state(sensors)
        command = (straight.command(pose, time.monotonic()) if isinstance(straight, StraightRun)
                   else self.edge_command(straight, pose, 'drive'))
        try:
            checked = self.check_straight_clearance(sensors, self.samples['map'][1], pose, command, straight)
        except EdgeSideGridBlocked as exc:
            if self.edge_hold_since is None:
                self.edge_hold_since = time.monotonic()
                print(f'G1_EDGE_SIDE_HOLD reason={exc}', flush=True)
            self.edge_resume_grid = None
            if time.monotonic() - self.edge_hold_since >= EDGE_SIDE_HOLD_S:
                raise ValueError(f'edge side obstruction persisted: {exc}') from exc
            return None
        if not isinstance(straight, EdgeRun) or self.edge_hold_since is None:
            return checked
        if time.monotonic() - self.edge_hold_since >= EDGE_SIDE_HOLD_S:
            raise ValueError('edge side obstruction did not clear in time')
        grid_stamp = sensors['grid'].header.stamp
        if self.edge_resume_grid is None:
            if self.stationary(sensors['feedback']):
                self.edge_resume_grid = grid_stamp
            return None
        if grid_stamp <= self.edge_resume_grid or not self.stationary(sensors['feedback']):
            return None
        print('G1_EDGE_SIDE_CLEAR', flush=True)
        self.edge_hold_since = self.edge_resume_grid = None
        return checked

    def edge_command(self, run, pose, phase):
        if phase == 'drive':
            self.update_edge_surface()
        surface = self.edge_surface
        stamp, position, yaw = pose
        now = time.monotonic()
        try:
            command = Twist()
            command.linear.x, command.angular.z = run.motion(pose, surface, now, rospy.Time.now().to_sec())
        except ValueError as exc:
            print(f'G1_EDGE_DIAG phase={phase} stop={exc}', flush=True)
            raise
        if phase == 'preflight' or now - self.edge_log_at >= .5:
            self.edge_log_at = now
            print(f'G1_EDGE_DIAG phase={phase} gap_m={surface.gap(position, yaw):.3f} '
                  f'control_gap_m={run.control_gap:.3f} heading_error_rad={angle_delta(surface.yaw, yaw):.3f} '
                  f'remaining_m={run.remaining(position):.3f} gap_band_m={run.gap_band} vx_mps={command.linear.x:.3f} '
                  f'wz_rad_s={command.angular.z:.3f} pose_stamp_ns={stamp.to_nsec()} '
                  f'surface_stamp_s={surface.stamp:.6f} '
                  f'surface_age_s={rospy.Time.now().to_sec() - surface.stamp:.3f}', flush=True)
        return command

    def report_straight_final(self, straight):
        try:
            _, message = self.fresh('pose', SENSORS['pose'])
            age = (rospy.Time.now() - message.header.stamp).to_sec()
            pose = message.pose.pose
            position = (pose.position.x, pose.position.y)
            if not -.08 <= age <= SENSORS['pose'] or not all(map(math.isfinite, position)):
                raise ValueError('invalid final pose')
            yaw = yaw_of(pose.orientation)
            if isinstance(straight, EdgeRun):
                remaining = straight.remaining(position)
                print(f'G1_EDGE_FINAL xy=({position[0]:.3f},{position[1]:.3f}) '
                      f'forward_m={straight.distance-remaining:.3f} remaining_m={remaining:.3f}', flush=True)
                return abs(remaining) <= .10
            station, lateral, heading = straight.errors(position, yaw)
        except ValueError:
            print('G1_STRAIGHT_FINAL pose unavailable', flush=True)
            return False
        print(f'G1_STRAIGHT_FINAL forward_m={station:.3f} lateral_m={lateral:.3f} '
              f'heading_error_rad={heading:.3f}', flush=True)
        return abs(station - straight.distance) <= .06 and abs(lateral) <= .06 and abs(heading) <= .12

    @staticmethod
    def stationary(feedback):
        return abs(feedback.twist.linear.x) + abs(feedback.twist.angular.z) < .035

    def planner_status(self, key, age):
        _, message = self.fresh(key, age)
        status = json.loads(message.data)
        if not 0. <= time.monotonic() - float(status['source_monotonic_s']) <= age:
            raise ValueError('stale source ' + key)
        return status

    def report(self, message, details=''):
        if message != self.message:
            print(message + details, flush=True)
            self.message = message

    def reject(self, stamp, reason):
        self.blocked_goal = stamp
        self.report('G1_STOP ' + reason + ' | select a new RViz goal')

    def command(self):
        teleop_hold = self.teleop_command(update_planner=True)
        if teleop_hold is not None:
            return teleop_hold
        return self._command_autonomous()

    def _command_autonomous(self):
        self.tracker_context = None
        self.nav_wait_reason = None
        self.nav_execution = self.nav_controller = None
        previous_clear_grid = self.recovery_grid
        self.recovery_grid = None
        goal = self.goal
        stamp = goal.header.stamp.to_nsec() if goal is not None else 0
        if self.obstacle_hold and self.obstacle_hold[0] != stamp:
            self.obstacle_hold = None
        if self.pose_hold and self.pose_hold[0] != stamp:
            self.pose_hold = self.recovery_pose_stamp = None
        if stamp <= max(self.cutoff, self.blocked_goal):
            self.nav_wait_reason = 'GOAL_INACTIVE'
            return Twist()
        now = time.monotonic()
        if self.obstacle_hold and not self.replan_timeout_reported:
            blocked_s = now - self.obstacle_hold_started
            if blocked_s >= REPLAN_RESPONSE_S:
                self.replan_timeout_reported = True
                print(f'G1_REPLAN_BLOCKED goal_stamp={stamp} traj_id={self.obstacle_hold[2]} '
                      f'elapsed_s={blocked_s:.2f}', flush=True)
        if self.pose_hold and now - self.pose_hold[1] > POSE_RECOVERY_S:
            self.nav_wait_reason = 'POSE_RECOVERY_TIMEOUT'
            self.reject(stamp, 'pose did not recover in time')
            return Twist()
        try:
            sensors = self.perception()
            pose_stamp, position, yaw = self.local_state(sensors, NAV_FEEDBACK_MAX_MPS)
            if self.previous_pose is not None:
                old_stamp, old_position, old_yaw = self.previous_pose
                if pose_stamp < old_stamp or math.dist(position, old_position) > .13:
                    raise ValueError('position discontinuity')
                if self.pose_hold and abs(angle_delta(yaw, old_yaw)) > .30:
                    raise ValueError('heading discontinuity after pose outage')
            self.previous_pose = (pose_stamp, position, yaw)
        except StalePose:
            self.nav_wait_reason = 'STALE_POSE'
            self.recovery_pose_stamp = None
            if self.moving_goal == stamp or self.obstacle_hold:
                if self.pose_hold is None:
                    self.pose_hold = (stamp, now, self.previous_pose[0])
                self.report('G1_HOLD stale pose | waiting for fresh localization')
            return Twist()
        except ValueError as exc:
            self.nav_wait_reason = str(exc)
            if self.moving_goal == stamp or self.obstacle_hold:
                self.reject(stamp, str(exc))
            return Twist()
        static = self.samples['map'][1]
        target = goal.pose.position
        if not static_clear(static, target.x, target.y):
            self.nav_wait_reason = 'GOAL_FOOTPRINT_OCCUPIED'
            self.reject(stamp, 'goal footprint is occupied or outside the map')
            return Twist()
        try:
            execution = self.planner_status('execution', .55)
            self.nav_execution = execution
            controller = self.planner_status('controller', .38)
            self.nav_controller = controller
        except (ValueError, TypeError, KeyError) as exc:
            self.nav_wait_reason = str(exc)
            return Twist()
        if str(execution.get('goal_source_stamp_ns')) != str(stamp):
            self.nav_wait_reason = 'WAIT_GOAL_ACK'
            return Twist()
        if execution.get('termination_reason') == 'COMPLETED' or controller.get('mode') == 'GOAL_COMPLETED':
            self.blocked_goal = stamp
            self.report('G1_GOAL_COMPLETED')
            return Twist()
        key = execution.get('goal_key')
        trajectory = execution.get('traj_id')
        planner_boot = execution.get('producer_boot_id')
        endpoint = execution.get('endpoint_alignment_only')
        if (not key or key != controller.get('goal_context_key')
                or not planner_boot or type(trajectory) is not int
                or execution.get('termination_reason') != 'NONE'
                or not execution.get('pose_valid') or not execution.get('context_valid')
                or not execution.get('motion_clear') or execution.get('hold_requested')
                or controller.get('mode') not in MOTION_MODES
                or (not endpoint and (not execution.get('trajectory_goal_valid')
                                     or trajectory != controller.get('traj_id')))):
            if execution.get('termination_reason') != 'NONE':
                self.nav_wait_reason = execution.get('termination_reason')
            elif not execution.get('motion_clear') or execution.get('hold_requested'):
                self.nav_wait_reason = execution.get('motion_block_reason') or 'PLANNER_HOLD'
            else:
                self.nav_wait_reason = 'WAIT_MATCHING_PLANNER_STATE'
            return Twist()
        if self.pose_hold:
            self.nav_wait_reason = 'WAIT_FRESH_POSE'
            _, stopped_at, last_pose_stamp = self.pose_hold
            if (pose_stamp <= last_pose_stamp
                    or min(float(execution['source_monotonic_s']),
                           float(controller['source_monotonic_s'])) <= stopped_at):
                return Twist()
            if self.recovery_pose_stamp is None:
                self.recovery_pose_stamp = pose_stamp
                return Twist()
            if pose_stamp <= self.recovery_pose_stamp:
                return Twist()
            self.pose_hold = self.recovery_pose_stamp = None
            self.nav_wait_reason = None
            self.report(f'G1_POSE_RECOVERED goal_stamp={stamp}')
        goal_xy = (target.x, target.y)
        goal_distance = math.dist(position, goal_xy)
        final_yaw = yaw_of(goal.pose.orientation)
        home = self.return_target[0] if self.return_target is not None else None
        if endpoint and home is not None:
            # Endpoint-only authorization never permits translation.
            motion = self.tracker.command((stamp, key, planner_boot), trajectory, None, position,
                                          yaw, final_yaw, math.dist(position, home), True,
                                          pose_stamp, home=home)
        elif endpoint:
            if goal_distance > .25:
                self.nav_wait_reason = 'WAIT_ENDPOINT_POSE'
                return Twist()
            self.tracker.diagnostic_events.clear()
            error = angle_delta(final_yaw, yaw)
            motion = self.tracker.turn(error, GOAL_HEADING)
            self.tracker.record_diagnostic('PLANNER_ENDPOINT_ALIGNMENT', target_heading_rad=final_yaw,
                                           target_error_rad=error, turn_sign=self.tracker.turn_sign)
        else:
            path = next((path for number, received, path in self.trajectories
                         if number == trajectory and received >= self.goal_received), None)
            if path is None:
                self.nav_wait_reason = 'WAIT_MATCHING_TRAJECTORY'
                self.report('G1_HOLD waiting for matching R1-D trajectory')
                return Twist()
            terminal = (not execution.get('temporary_goal_active')
                        and math.dist(path.samples[-1], goal_xy) <= .15)
            motion = self.tracker.command((stamp, key, planner_boot), trajectory, path, position,
                                          yaw, final_yaw, math.dist(position, home) if home is not None
                                          else goal_distance, terminal, pose_stamp, home=home)
        feedback_message = sensors['feedback']
        feedback = feedback_message.twist
        self.tracker_context = {
            'goal_stamp_ns': stamp, 'traj_id': trajectory, 'controller_mode': controller.get('mode'),
            'pose_stamp_ns': pose_stamp.to_nsec(), 'pose_xy_m': position, 'pose_yaw_rad': yaw,
            'goal_xy_m': goal_xy, 'goal_distance_m': goal_distance,
            'return_xy_m': home,
            'final_heading_rad': final_yaw, 'requested_vx_mps': motion[0] if motion else None,
            'requested_wz_rad_s': motion[1] if motion else None,
            'feedback_stamp_ns': feedback_message.header.stamp.to_nsec(),
            'feedback_vx_mps': feedback.linear.x, 'feedback_dds_wz_rad_s': feedback.angular.z,
            'feedback_chassis_wz_rad_s': -feedback.angular.z,
        }
        if motion is None:
            self.nav_wait_reason = 'NO_PATH_TARGET'
            self.request_tracking_replan(stamp, key, planner_boot, trajectory)
            self.report('G1_HOLD R1-D outside local trajectory tracking window')
            return Twist()

        command = Twist()
        command.linear.x, command.angular.z = motion
        if not command.linear.x and abs(feedback.linear.x) >= .035:
            command.angular.z = 0.
            self.nav_wait_reason = 'WAIT_TRANSLATION_STOP'
        now = rospy.Time.now()
        perception_age = max((now - sensors[key].header.stamp).to_sec() for key in ('grid', 'cloud'))
        clearance = self.navigation_clearance_problem(sensors['grid'], static, position, yaw,
                                                      command, feedback, perception_age)
        problem = None
        turn_heading = None
        if clearance is not None:
            problem, hit = clearance
            reduced = reduced_clearance = None
            outcome = 'hold'
            local_forward_hit = (command.linear.x > 0. and hit.get('check') == 'requested'
                                 and hit.get('grid') == 'local' and hit.get('hit_state') == 'occupied')
            if local_forward_hit and not endpoint and self.stationary(sensors['feedback']):
                alignment = self.tracker.path_alignment(path, position, yaw)
                if alignment is not None:
                    heading, turn_rate = alignment
                    turn = Twist()
                    turn.angular.z = turn_rate
                    if self.navigation_clearance_problem(sensors['grid'], static, position, yaw,
                                                         turn, feedback, perception_age) is None:
                        reduced = turn
                        turn_heading = heading
                        outcome = 'turn_clear'
            if reduced is None and (command.linear.x > RETRY_SPEED_MPS
                                    or (local_forward_hit and command.angular.z)):
                reduced = Twist()
                reduced.linear.x = min(command.linear.x, RETRY_SPEED_MPS)
                reduced.angular.z = reduced.linear.x * command.angular.z / command.linear.x
                reduced_clearance = self.navigation_clearance_problem(
                    sensors['grid'], static, position, yaw, reduced, feedback, perception_age,
                    requested_minimum=RETRY_SWEEP_MIN_M)
                if reduced_clearance is None:
                    outcome = 'retry_clear'
            retry_clear = reduced is not None and reduced_clearance is None
            if problem == FOOTPRINT_OCCUPIED:
                outcome = 'stop_static_footprint'
            self.queue_sweep_log(outcome, stamp, trajectory, controller.get('mode'),
                                 execution.get('route_occupied'), position, yaw, now, sensors,
                                 command, hit, reduced, reduced_clearance[1] if reduced_clearance else None)
            if retry_clear:
                command, problem = reduced, None
        if problem:
            self.nav_wait_reason = problem
            if problem == FOOTPRINT_OCCUPIED:
                self.reject(stamp, problem)
            else:
                if self.obstacle_hold is None:
                    grid_stamp = sensors['grid'].header.stamp
                    self.obstacle_hold = (stamp, planner_boot, trajectory, grid_stamp)
                    self.obstacle_hold_started = time.monotonic()
                    self.last_replan_request = 0.
                    self.replan_timeout_reported = False
                self.request_obstacle_replan(stamp, key, planner_boot, trajectory,
                                             reduced_clearance[1] if reduced_clearance else hit)
                self.report('G1_HOLD obstacle | waiting for clear sweep',
                            f' goal_stamp={stamp} traj_id={trajectory} reason={problem}')
            return Twist()
        if self.obstacle_hold:
            self.nav_wait_reason = 'WAIT_CLEAR_SWEEP'
            _, blocked_boot, blocked_trajectory, blocked_grid = self.obstacle_hold
            if (planner_boot != blocked_boot
                    or trajectory < blocked_trajectory or trajectory != controller.get('traj_id')
                    or not (command.linear.x or command.angular.z)
                    or not self.stationary(sensors['feedback'])):
                return Twist()

            # The current or a newer trajectory must clear two distinct costmaps.
            grid_stamp = sensors['grid'].header.stamp
            if grid_stamp <= blocked_grid:
                return Twist()
            self.recovery_grid = (trajectory, grid_stamp)
            if previous_clear_grid is None or previous_clear_grid[0] != trajectory:
                return Twist()
            if grid_stamp <= previous_clear_grid[1]:
                self.recovery_grid = previous_clear_grid
                return Twist()
            self.obstacle_hold = self.recovery_grid = None
            self.nav_wait_reason = None
            self.report(f'G1_RESUME goal_stamp={stamp} traj_id={trajectory}')
        if turn_heading is not None:
            self.tracker.start_path_turn(turn_heading, yaw)
            self.tracker.record_diagnostic(
                'SWEEP_ALIGNMENT_TURN', goal_distance_m=goal_distance, yaw_rad=yaw,
                target_heading_rad=turn_heading, target_error_rad=angle_delta(turn_heading, yaw),
                locked_heading_rad=turn_heading, turn_sign=self.tracker.turn_sign,
            )
            print(f'G1_TURN_AFTER_SWEEP goal_stamp={stamp} traj_id={trajectory} '
                  f'wz_rad_s={command.angular.z:.3f}', flush=True)
        if command.linear.x or command.angular.z:
            self.moving_goal = stamp
            state = 'G1_DRIVING' if command.linear.x else 'G1_TURN_TO_TRACK'
            self.report(f'{state} goal=({target.x:.2f},{target.y:.2f})')
        elif (home is None and (goal_distance <= GOAL_DISTANCE or
               (not endpoint and self.tracker.goal_alignment and goal_distance <= GOAL_ALIGNMENT_EXIT_DISTANCE))
              and abs(angle_delta(final_yaw, yaw)) <= GOAL_HEADING
              and self.stationary(sensors['feedback'])):
            self.blocked_goal = stamp
            self.report('G1_GOAL_COMPLETED')
        return command

    def wait_ready(self, straight):
        deadline = time.monotonic() + 25.
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                sensors = self.perception()
                if not straight:
                    self.planner_status('execution', .55)
                    self.planner_status('controller', .38)
                if 'map' in self.samples and self.stationary(sensors['feedback']):
                    return
            except (ValueError, TypeError, KeyError):
                pass
            time.sleep(.05)
        raise RuntimeError('G1 inputs are not ready or chassis is moving. Check the running stages and local costmap.')

    def load_speed_settings(self, straight):
        self.gear_vmax = rospy.get_param('/r1d_g1_feedback/gear_vmax', 1.)
        if self.gear_vmax not in (.5, 1., 1.5):
            raise ValueError('invalid G1 feedback gear speed; start 3output.sh with the current gear')
        if not straight and rospy.get_param('/scan_planner_node/manager/max_vel', None) != CRUISE_MPS:
            raise ValueError('G1 local planner is not configured for 0.25 m/s; restart 5local.sh')

    def check_command_channels(self, straight):
        publishers, subscribers, _ = self.master.getSystemState()
        if not straight and dict(publishers).get(TRAJECTORY_TOPIC) != ['/scan_planner_node']:
            raise RuntimeError('G1 trajectory must have one local planner')
        legacy = rosgraph.Master(rospy.get_name(), master_uri='http://127.0.0.1:11311')
        lp, ls, _ = legacy.getSystemState()
        if (any(topic == '/cmd_vel' and nodes for topic, nodes in lp + ls)
                or dict(subscribers).get(COMMAND_TOPIC)
                or set(dict(publishers).get(COMMAND_TOPIC, ())) - {rospy.get_name()}):
            raise RuntimeError('another chassis command channel is in use')
        code = subprocess.run(['pgrep', '-x', 'r1d_bridge'], stdout=subprocess.DEVNULL,
                              check=False).returncode
        if code != 1:
            raise RuntimeError('an existing R1-D DDS bridge is running or cannot be checked')

    def attach(self, bridge_path, run_directory, straight, *, log_name='bridge.log'):
        self.check_command_channels(straight)
        max_vx = MAX_VX if straight else CRUISE_MPS
        max_wz = MOVING_YAW_LIMIT if straight else TURN_YAW_LIMIT
        with open(os.path.join(run_directory, log_name), 'w') as log:
            return subprocess.Popen([
                bridge_path, '__name:=' + BRIDGE_NAME.lstrip('/'), '_iface:=eth10',
                f'_gear_vmax:={self.gear_vmax}', f'_max_vx:={max_vx}', f'_max_wz:={max_wz}',
                f'_cmd_timeout:={BRIDGE_TIMEOUT_S}',
                '/cmd_vel:=' + COMMAND_TOPIC, '/odom:=/r1d_g1/wheel_odom',
                '/velocity:=/r1d_g1/wheel_velocity',
            ], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop_bridge(self, bridge, verify=False):
        deadline = time.monotonic() + 1.35
        stationary_since = None
        while time.monotonic() < deadline and bridge.poll() is None:
            try:
                self.output.publish(Twist())
            except rospy.ROSException:
                break
            if verify:
                try:
                    received, feedback = self.fresh('feedback', SENSORS['feedback'])
                    age = (rospy.Time.now() - feedback.header.stamp).to_sec()
                    if not -.08 <= age <= SENSORS['feedback'] or not self.stationary(feedback):
                        stationary_since = None
                    elif stationary_since is None:
                        stationary_since = received
                except ValueError:
                    stationary_since = None
            time.sleep(.03)
        stopped = False
        if bridge.poll() is None:
            if stationary_since is not None:
                stopped = received - stationary_since >= .30
            bridge.send_signal(signal.SIGINT)
            try:
                bridge.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                bridge.terminate()
                bridge.wait(timeout=2.)
        return stopped


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('drive', 'check'))
    parser.add_argument('bridge_path')
    parser.add_argument('run_directory')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--straight', type=straight_distance, metavar='DISTANCE_M')
    mode.add_argument('--edge', nargs='+', type=float, metavar='VALUE', help='MAP_X MAP_Y [GAP_M]')
    mode.add_argument('--inspect', metavar='ROUTE_JSON')
    args = parser.parse_args()
    is_edge = args.edge is not None
    edge_target = edge_gap = None
    if is_edge:
        if len(args.edge) not in (2, 3) or not all(map(math.isfinite, args.edge)):
            parser.error('--edge requires MAP_X MAP_Y [GAP_M] as finite numbers')
        edge_target = args.edge[:2]
        if len(args.edge) == 3:
            edge_gap = args.edge[2]
            if not .10 <= edge_gap <= .40:
                parser.error('GAP_M must be between 0.10 and 0.40 metres')
    is_straight = args.straight is not None or is_edge
    inspection = args.inspect is not None
    try:
        if inspection:
            boxes, settings, configured_return = load_inspection_route(args.inspect)
    except (OSError, ValueError, TypeError) as exc:
        parser.error(str(exc))
    try:
        publishers, subscribers, _ = rosgraph.Master('/r1d_g1_drive_guard').getSystemState()
    except rosgraph.MasterException as exc:
        print(f'G1_DRIVE_EXIT cannot inspect ROS nodes: {exc}', file=sys.stderr, flush=True)
        return 1
    registered_nodes = {node for _, nodes in publishers + subscribers for node in nodes}
    if '/r1d_g1_drive_guard' in registered_nodes:
        print('G1_DRIVE_EXIT another R1-D drive guard is already active', file=sys.stderr, flush=True)
        return 1
    rospy.init_node('r1d_g1_drive_guard', disable_signals=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    guard = DriveGuard(is_straight, edge=is_edge or inspection, inspection=inspection)
    ramp = NavigationRamp()
    guard.navigation_ramp = ramp
    bridge = None
    straight = None
    reached = False
    stopped = False
    final_within_tolerance = False
    try:
        guard.wait_ready(is_straight)
        guard.load_speed_settings(is_straight)
        if inspection:
            return_pose = check_route(guard, boxes, configured_return)
        if args.mode == 'check':
            guard.check_command_channels(is_straight)
            if is_straight:
                guard.prepare_straight(args.straight, edge_target, edge_gap)
            print('G1_INSPECT_CHECK_OK' if inspection else 'G1_EDGE_CHECK_OK' if is_edge else
                  'G1_STRAIGHT_CHECK_OK' if is_straight else 'G1_DRIVE_CHECK_OK', flush=True)
            return 0
        bridge = guard.attach(args.bridge_path, args.run_directory, is_straight)
        deadline = time.monotonic() + 4.
        while not guard.output.get_num_connections():
            if bridge.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('chassis bridge connection failed')
            time.sleep(.04)
        if inspection:
            mission = InspectionMission(guard, bridge, ramp, settings)
            try:
                mission.run(boxes, return_pose)
            finally:
                bridge = mission.bridge
            reached = True
        elif is_straight:
            straight = guard.prepare_straight(args.straight, edge_target, edge_gap)
            x, y = straight.start
            start_label = 'G1_EDGE_START' if is_edge else 'G1_STRAIGHT_START'
            print(f'{start_label} distance_m={straight.distance:.2f} base=({x:.3f},{y:.3f}) '
                  f'yaw_rad={straight.heading:.3f}', flush=True)
        else:
            guard.cutoff = rospy.Time.now().to_nsec()
            while guard.teleop_state != 'AUTO' and not rospy.is_shutdown():
                if bridge.poll() is not None or not guard.output.get_num_connections():
                    raise RuntimeError('chassis bridge connection lost during teleop readiness')
                command = guard.teleop_command(update_planner=True)
                guard.output.publish(command if command is not None else Twist())
                time.sleep(GUARD_LOOP_S)
            print(f'G1_DRIVE_READY cruise_mps={CRUISE_MPS:.2f} tracker=r1d_path sweep_diag=on tracker_diag=on '
                  f'retry_sweep_min_m={RETRY_SWEEP_MIN_M:.2f} '
                  f'gear_vmax_mps={guard.gear_vmax:.2f} | select a new 2D Nav Goal in RViz', flush=True)
        while not inspection and not rospy.is_shutdown():
            if bridge.poll() is not None or not guard.output.get_num_connections():
                raise RuntimeError('chassis bridge connection lost')
            if is_straight:
                command = guard.straight_command(straight)
                if command is None:
                    guard.output.publish(Twist())
                    time.sleep(GUARD_LOOP_S)
                    continue
            else:
                requested = guard.command()
                if guard.tracker_context is not None:
                    guard.tracker_context['guard_vx_mps'] = requested.linear.x
                    guard.tracker_context['guard_wz_rad_s'] = requested.angular.z
                command = ramp.step(requested, guard.moving_goal, time.monotonic())
            guard.output.publish(command)
            if not is_straight:
                guard.log_published_command(command)
                guard.log_tracker_diagnostic(command)
            if is_straight and not command.linear.x:
                reached = True
                break
            time.sleep(GUARD_LOOP_S)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, OSError, ValueError) as exc:
        print('G1_INSPECT_ABORT' if inspection else 'G1_EDGE_ABORT' if is_edge else
              'G1_STRAIGHT_ABORT' if is_straight else 'G1_DRIVE_EXIT',
              exc, flush=True)
        return 1
    finally:
        if bridge is not None:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, signal.SIG_IGN)
            stopped = guard.stop_bridge(bridge, verify=is_straight or inspection)
            if is_straight or inspection:
                print('STOP_CONFIRMED' if stopped else 'STOP_UNCONFIRMED', flush=True)
                if straight is not None:
                    final_within_tolerance = guard.report_straight_final(straight)
    if (is_straight or inspection) and not (reached and stopped):
        return 1
    if inspection:
        print('G1_INSPECT_1234_SUCCEEDED', flush=True)
    if is_straight:
        if not final_within_tolerance:
            print('G1_STRAIGHT_OUTSIDE_TOLERANCE', flush=True)
            return 1
        print('G1_EDGE_SUCCEEDED' if is_edge else 'G1_STRAIGHT_SUCCEEDED', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
