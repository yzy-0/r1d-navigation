"""Forward-only path following in the R1-D base frame."""
import math

import numpy as np
from scipy.interpolate import BSpline


CRUISE_MPS = .25
MOVING_YAW_LIMIT = .18
TURN_YAW_LIMIT = .24
LATERAL_ACCEL_LIMIT = .025
GOAL_DISTANCE = .12
GOAL_ALIGNMENT_ENTRY_DISTANCE = .25
GOAL_ALIGNMENT_EXIT_DISTANCE = .45
GOAL_ALIGNMENT_EXIT_S = .80
GOAL_HEADING = .12
GOAL_TURN_MIN_RATE = .04
TURN_START_ERROR = .80
TURN_EXIT_ERROR = .28


def angle_delta(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def return_vector(position, yaw, home, final_yaw):
    """Remaining map displacement after turning to the requested yaw."""
    # Effective odometry offset fitted to R1-D turns, not a URDF axle.
    arm = complex(.303, -.024)
    return (complex(*home) - complex(*position)
            + arm * (complex(math.cos(yaw), math.sin(yaw))
                     - complex(math.cos(final_yaw), math.sin(final_yaw))))


class ChassisPath:
    def __init__(self, message):
        points = np.asarray([(p.x, p.y) for p in message.pos_pts], dtype=float)
        knots = np.asarray(message.knots, dtype=float)
        degree = message.order
        if (degree != 3 or not 4 <= len(points) <= 4096 or len(knots) != len(points) + degree + 1
                or not np.isfinite(points).all() or not np.isfinite(knots).all()
                or (np.diff(knots) < 0.).any()):
            raise ValueError('invalid G1 trajectory')
        begin, end = knots[degree], knots[len(points)]
        if not .001 <= end - begin <= 1200.:
            raise ValueError('invalid G1 trajectory duration')
        spline = BSpline(knots, points, degree, extrapolate=False)
        knots_in_range = np.unique(knots[degree:len(points) + 1])
        segment_samples = np.maximum(1, np.ceil(np.diff(knots_in_range) / .04).astype(int))
        if segment_samples.sum() > 35000:
            raise ValueError('G1 trajectory is too large')
        times = np.concatenate([
            np.linspace(a, b, count, endpoint=False)
            for a, b, count in zip(knots_in_range, knots_in_range[1:], segment_samples)
        ] + [np.asarray([end])])
        sampled = spline(times)
        lengths = np.linalg.norm(np.diff(sampled, axis=0), axis=1)
        if not np.isfinite(sampled).all() or lengths.max() > .15:
            raise ValueError('noncontinuous G1 trajectory')
        keep = np.r_[True, lengths > 1e-5]
        self.samples = sampled[keep]
        self.stations = np.r_[0., np.linalg.norm(np.diff(self.samples, axis=0), axis=1).cumsum()]
        self.length = float(self.stations[-1])
        self.last_tracking_error = None

    def lookahead(self, position, previous_station):
        if self.length < .035:
            return None
        begin, end = (0., 1.) if previous_station is None else (
            max(0., previous_station - .08), previous_station + .45)
        i = max(0, int(np.searchsorted(self.stations, begin, side='right')) - 1)
        j = min(len(self.samples) - 1, int(np.searchsorted(self.stations, end, side='right')))
        starts = self.samples[i:j]
        segments = self.samples[i + 1:j + 1] - starts
        lengths = np.diff(self.stations[i:j + 1])
        offsets = np.asarray(position) - starts
        lower = np.clip((begin - self.stations[i:j]) / lengths, 0., 1.)
        upper = np.clip((end - self.stations[i:j]) / lengths, 0., 1.)
        fractions = np.clip(np.einsum('ij,ij->i', segments, offsets) / lengths**2, lower, upper)
        errors = np.linalg.norm(offsets - segments * fractions[:, None], axis=1)
        minimum = float(errors.min())
        self.last_tracking_error = minimum
        if minimum > .40:
            return None
        # At a crossing, favor the earliest nearly equivalent projection.
        index = int(np.flatnonzero(errors <= minimum + .01)[0])
        station = float(self.stations[i + index] + lengths[index] * fractions[index])
        if previous_station is not None:
            station = max(previous_station, station)
        aim = min(station + .50, self.length)
        x, y = (float(np.interp(aim, self.stations, values)) for values in self.samples.T)
        return station, (x, y)


class PathTracker:
    def __init__(self):
        self.identity = None
        self.station = None
        self.turn_sign = 0.
        self.turn_heading = None
        self.aligned_pose_stamp = None
        self.goal_alignment = False
        self.goal_outside_since = None
        self.diagnostic_state = 'INITIALIZING'
        self.diagnostic_values = {}
        self.diagnostic_events = []

    def record_diagnostic(self, state, **values):
        if state != self.diagnostic_state:
            self.diagnostic_events.append({'from': self.diagnostic_state, 'to': state, **values})
            self.diagnostic_state = state
        self.diagnostic_values = {'state': state, **values}

    def command(self, goal, trajectory, path, position, yaw, final_yaw, goal_distance, terminal,
                pose_stamp=None, *, home=None):
        self.diagnostic_events = []
        identity = (goal, trajectory)
        if self.identity != identity:
            if self.identity is None or self.identity[0] != goal:
                self.reset_turn()
                self.goal_alignment = False
                self.goal_outside_since = None
            elif not self.goal_alignment:
                if self.turn_heading is not None:
                    self.diagnostic_events.append({
                        'event': 'PATH_TURN_REPLAN', 'previous_traj_id': self.identity[1],
                        'traj_id': trajectory, 'previous_heading_rad': self.turn_heading,
                    })
                self.reset_turn()
            self.identity, self.station = identity, None

        control_distance = goal_distance
        exit_distance = GOAL_ALIGNMENT_EXIT_DISTANCE
        if home is not None:
            control_distance = abs(return_vector(position, yaw, home, final_yaw))
            exit_distance = .30
            if abs(angle_delta(final_yaw, yaw)) <= GOAL_HEADING:
                control_distance = goal_distance
                exit_distance = GOAL_ALIGNMENT_ENTRY_DISTANCE
        if self.goal_alignment and control_distance > exit_distance:
            # A brief localization shift near the endpoint must not switch
            # from final yaw alignment back to steering toward the path.
            if pose_stamp is not None:
                pose_time = pose_stamp.to_sec()
                if self.goal_outside_since is None or pose_time < self.goal_outside_since:
                    self.goal_outside_since = pose_time
                if pose_time - self.goal_outside_since < GOAL_ALIGNMENT_EXIT_S:
                    self.record_diagnostic(
                        'FINAL_ALIGNMENT_OUTSIDE_HOLD', goal_distance_m=goal_distance,
                        projected_goal_distance_m=control_distance,
                        pose_stamp_s=pose_time, outside_duration_s=pose_time - self.goal_outside_since,
                        yaw_rad=yaw, target_heading_rad=final_yaw,
                        target_error_rad=angle_delta(final_yaw, yaw),
                    )
                    return 0., 0.
            outside_duration = (pose_time - self.goal_outside_since
                                if pose_stamp is not None and self.goal_outside_since is not None else None)
            self.reset_turn()
            self.goal_alignment = False
            self.record_diagnostic(
                'FINAL_ALIGNMENT_EXIT', goal_distance_m=goal_distance,
                projected_goal_distance_m=control_distance,
                pose_stamp_s=pose_stamp.to_sec() if pose_stamp is not None else None,
                outside_duration_s=outside_duration, yaw_rad=yaw,
                target_heading_rad=final_yaw, target_error_rad=angle_delta(final_yaw, yaw),
            )
        self.goal_outside_since = None
        entry_distance = .20 if home is not None and path is not None else GOAL_ALIGNMENT_ENTRY_DISTANCE
        if terminal and control_distance <= entry_distance and not self.goal_alignment:
            self.reset_turn()
            self.goal_alignment = True
        if self.goal_alignment:
            error = angle_delta(final_yaw, yaw)
            command = self.turn(error, GOAL_HEADING, GOAL_TURN_MIN_RATE)
            self.record_diagnostic(
                'FINAL_ALIGNMENT_TURN' if command[1] else 'FINAL_ALIGNMENT_COMPLETE',
                goal_distance_m=goal_distance, projected_goal_distance_m=control_distance,
                pose_stamp_s=pose_stamp.to_sec() if pose_stamp else None,
                yaw_rad=yaw, target_heading_rad=final_yaw, target_error_rad=error,
                turn_sign=self.turn_sign,
            )
            return command
        if path is None:
            self.record_diagnostic('WAIT_RETURN_POSITION', goal_distance_m=goal_distance,
                                   projected_goal_distance_m=control_distance)
            return 0., 0.
        target = path.lookahead(position, self.station)
        if target is None:
            self.record_diagnostic(
                'NO_PATH_TARGET', goal_distance_m=goal_distance, yaw_rad=yaw,
                path_length_m=path.length, path_station_m=self.station,
                cross_track_error_m=path.last_tracking_error,
            )
            return None
        station, (x, y) = target
        remaining = path.length - station
        if remaining <= .06:
            self.reset_turn()
            self.record_diagnostic('PATH_END_STOP', goal_distance_m=goal_distance,
                                   path_remaining_m=remaining, yaw_rad=yaw)
            return 0., 0.

        dx, dy = x - position[0], y - position[1]
        heading = math.atan2(dy, dx)
        error = angle_delta(heading, yaw)
        if self.turn_heading is None and abs(error) > TURN_START_ERROR:
            self.start_path_turn(heading, yaw)
        if self.turn_heading is not None:
            locked_error = angle_delta(self.turn_heading, yaw)
            if abs(locked_error) > TURN_EXIT_ERROR:
                self.aligned_pose_stamp = None
                command = 0., self.turn_sign * min(TURN_YAW_LIMIT, max(.10, .70 * abs(locked_error)))
                self.record_diagnostic(
                    'PATH_TURN', goal_distance_m=goal_distance, path_station_m=station,
                    path_remaining_m=remaining, yaw_rad=yaw, target_heading_rad=heading,
                    target_error_rad=error, locked_heading_rad=self.turn_heading,
                    locked_error_rad=locked_error, turn_sign=self.turn_sign,
                )
                return command
            if pose_stamp is not None and (
                    self.aligned_pose_stamp is None or pose_stamp <= self.aligned_pose_stamp):
                self.aligned_pose_stamp = pose_stamp
                self.record_diagnostic(
                    'PATH_TURN_WAIT_POSE', goal_distance_m=goal_distance, path_station_m=station,
                    yaw_rad=yaw, target_heading_rad=heading, target_error_rad=error,
                    locked_heading_rad=self.turn_heading, locked_error_rad=locked_error,
                    turn_sign=self.turn_sign,
                )
                return 0., 0.
            self.reset_turn()
            self.record_diagnostic(
                'PATH_TURN_COMPLETE', goal_distance_m=goal_distance, path_station_m=station,
                yaw_rad=yaw, target_heading_rad=heading, target_error_rad=error,
                locked_error_rad=locked_error,
            )
            if abs(error) > TURN_START_ERROR:
                return 0., 0.
        self.station = station

        curvature = 2. * math.sin(error) / max(.12, math.hypot(dx, dy))
        if abs(curvature) < .10:
            curvature = 0.
        speed = min(CRUISE_MPS, math.sqrt(.45 * remaining))
        if terminal:
            speed = min(speed, math.sqrt(.45 * max(0., control_distance - GOAL_DISTANCE / 2)))
        if abs(curvature) > 1e-6:
            speed = min(speed, MOVING_YAW_LIMIT / abs(curvature),
                        math.sqrt(LATERAL_ACCEL_LIMIT / abs(curvature)))
        command = speed, speed * curvature
        self.record_diagnostic(
            'PATH_TRACKING', goal_distance_m=goal_distance, path_station_m=station,
            path_remaining_m=remaining, target_xy_m=(x, y), yaw_rad=yaw,
            target_heading_rad=heading, target_error_rad=error, curvature_per_m=curvature,
            turn_sign=self.turn_sign,
        )
        return command

    def path_alignment(self, path, position, yaw):
        target = path.lookahead(position, self.station)
        if target is None:
            return None
        _, (x, y) = target
        heading = math.atan2(y - position[1], x - position[0])
        error = angle_delta(heading, yaw)
        if abs(error) <= TURN_EXIT_ERROR:
            return None
        return heading, self.path_turn_rate(error)

    @staticmethod
    def path_turn_rate(error):
        return math.copysign(min(TURN_YAW_LIMIT, max(.10, .70 * abs(error))), error)

    def start_path_turn(self, heading, yaw):
        self.turn_heading = heading
        self.turn_sign = math.copysign(1., angle_delta(heading, yaw))

    def reset_turn(self):
        self.turn_sign = 0.
        self.turn_heading = None
        self.aligned_pose_stamp = None

    def turn(self, error, tolerance, minimum_rate=.10):
        if abs(error) <= tolerance:
            self.turn_sign = 0.
            return 0., 0.
        if abs(error) < 2.8 or not self.turn_sign:
            self.turn_sign = math.copysign(1., error)
        return 0., self.turn_sign * min(TURN_YAW_LIMIT, max(minimum_rate, .70 * abs(error)))
