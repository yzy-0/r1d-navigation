"""Estimate a left-hand inspection surface and follow it at low speed."""

from collections import deque
import math
from statistics import median
from typing import NamedTuple

import numpy as np

from r1d_path_tracker import angle_delta


BODY_HALF_WIDTH = .243
BODY_FRONT = .228
BODY_REAR = .303
START_GAP = (.09, .42)
TRACK_GAP = (.10, .20)
GAP_RANGE_M = (.21, .30)
MAX_TARGET_OFFSET = .80
MAX_SURFACE_AGE = .65
MAX_SPEED = .12
FIELD_GAP_TOLERANCE = .04
FIELD_MAX_HEADING_CHANGE = .05
FIELD_SURFACE_WINDOW_S = .42
REALIGN_HEADING_ERROR_RAD = .70


class Surface(NamedTuple):
    point: tuple
    yaw: float
    stamp: float

    def distance(self, position):
        dx, dy = self.point[0] - position[0], self.point[1] - position[1]
        return -math.sin(self.yaw) * dx + math.cos(self.yaw) * dy

    def gap(self, position, yaw):
        error = angle_delta(self.yaw, yaw)
        end = BODY_REAR if error >= 0. else BODY_FRONT
        return self.distance(position) - BODY_HALF_WIDTH * math.cos(error) - end * abs(math.sin(error))


def fit_surface(points, position, yaw, height, stamp, previous=None, *, target=None):
    """Fit a supported local line from the crop, using the last line as a prior."""
    if not len(points):
        return None
    heading = previous.yaw if previous else yaw
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = points[:, 0] - position[0], points[:, 1] - position[1]
    forward, left = c*dx + s*dy, -s*dx + c*dy
    body_left = -math.sin(yaw)*dx + math.cos(yaw)*dy
    dz = points[:, 2] - height
    keep = ((forward >= -.75) & (forward <= 1.1) & (left >= .26) & (left <= .86)
            & (body_left > .26) & (dz >= .035) & (dz <= 1.10))
    x, y = forward[keep], left[keep]
    if len(x) < 12:
        return None

    # Prefer a line spanning several longitudinal bins to a cluster of returns.
    best = None
    expected = previous.distance(position) if previous else None
    for slope in np.linspace(-.4, .4, 17):
        intercepts = y - slope*x
        allowed = np.abs(intercepts - expected) <= .11 if previous else intercepts > .28
        counts, bounds = np.histogram(intercepts[allowed], bins=np.arange(.20, .91, .025))
        for index in np.argsort(counts)[-3:]:
            center = (bounds[index] + bounds[index+1]) / 2.
            inliers = np.abs(intercepts - center) <= .025
            if np.count_nonzero(inliers) < 12 or np.ptp(x[inliers]) < .55:
                continue
            coverage = len(np.unique(np.floor(x[inliers] / .12)))
            if coverage < 5:
                continue
            rank = (coverage, np.count_nonzero(inliers))
            if best is not None and rank <= best[0]:
                continue
            fit_slope, offset = np.polyfit(x[inliers], y[inliers], 1)
            line_yaw = heading + math.atan(fit_slope)
            distance = offset / math.hypot(1., fit_slope)
            if previous:
                turn = angle_delta(line_yaw, previous.yaw)
                if abs(turn) > .22 or abs(distance - expected) > .09:
                    continue
                line_yaw = previous.yaw + .30*turn
                distance = expected + .30*(distance - expected)
            point = (position[0] - distance*math.sin(line_yaw),
                     position[1] + distance*math.cos(line_yaw))
            surface = Surface(point, line_yaw, stamp)
            if target is not None and abs(surface.distance(target)) > MAX_TARGET_OFFSET:
                continue
            best = rank, surface
    return best[1] if best else None


class EdgeRun:
    def __init__(self, target, pose, surface, now, *, target_gap=None, max_distance=15.,
                 gap_band=None, strict=True, speed_limit=None):
        self.target = target
        self.strict = strict
        _, self.start, yaw = pose
        self.heading = surface.yaw
        self.target_gap = target_gap
        self.gap_band = (TRACK_GAP if target_gap is None else GAP_RANGE_M) if gap_band is None else gap_band
        self.speed_limit = (MAX_SPEED if strict else .25) if speed_limit is None else speed_limit
        self.angular_limit = .09 if strict else .24
        self.direction = math.cos(self.heading), math.sin(self.heading)
        self.distance = self.remaining(self.start)
        self.previous_pose = pose
        self.best_station = 0.
        self.last_progress = now
        self.deadline = now + self.distance / .04 + 8.
        gap = surface.gap(self.start, yaw)
        error = angle_delta(surface.yaw, yaw)
        self.surface_history = deque([surface], maxlen=5)
        self.control_gap = gap
        if strict and not .25 <= self.distance <= max_distance:
            raise ValueError('inspection target is outside the forward progress range')
        if strict and (not START_GAP[0] <= gap <= START_GAP[1] or abs(error) > .30):
            raise ValueError(f'inspection start outside range: gap_m={gap:.3f} heading_error_rad={error:.3f}')
        # The RViz point defines the stop station projected onto the box side.
        if strict and abs(surface.distance(target)) > MAX_TARGET_OFFSET:
            raise ValueError('inspection target is too far from the selected surface')

    def remaining(self, position):
        c, s = self.direction
        return c*(self.target[0] - position[0]) + s*(self.target[1] - position[1])

    def motion(self, pose, surface, now, pose_time):
        stamp, position, yaw = pose
        old_stamp, old_position, old_yaw = self.previous_pose
        if (self.strict and
                (stamp < old_stamp or math.dist(position, old_position) > .13
                 or abs(angle_delta(yaw, old_yaw)) > .12)):
            raise ValueError('inspection pose discontinuity')
        self.previous_pose = pose
        remaining = self.remaining(position)
        station = self.distance - remaining
        if self.strict and station < self.best_station - .10:
            raise ValueError('inspection progress reversed')
        if remaining <= .025:
            return 0., 0.
        if station >= self.best_station + .025:
            self.best_station, self.last_progress = station, now
        if self.strict and (now > self.deadline or now - self.last_progress > 6.):
            raise ValueError('inspection progress timed out')
        age = pose_time - surface.stamp
        gap = surface.gap(position, yaw)
        heading_error = angle_delta(surface.yaw, yaw)
        if self.strict and not -.08 <= age <= MAX_SURFACE_AGE:
            raise ValueError(f'inspection surface lost: age_s={age:.3f}')
        if self.strict and (not .06 <= gap <= .50 or abs(heading_error) > .40):
            raise ValueError(f'inspection pose outside range: gap_m={gap:.3f} heading_error_rad={heading_error:.3f}')

        if self.target_gap is not None:
            if surface.stamp > self.surface_history[-1].stamp:
                self.surface_history.append(surface)
            recent = [sample for sample in self.surface_history
                      if surface.stamp - sample.stamp <= FIELD_SURFACE_WINDOW_S]
            # Reproject each line at the current pose so motion toward the box
            # affects the estimate immediately, even between scans.
            gap = median(sample.gap(position, yaw) for sample in recent)
            change = median(angle_delta(sample.yaw, self.heading) for sample in recent)
            heading_limit = FIELD_MAX_HEADING_CHANGE if self.strict else .30
            heading = self.heading + max(-heading_limit, min(heading_limit, change))
            heading_error = angle_delta(heading, yaw)
        self.control_gap = gap
        if not self.strict and abs(heading_error) > REALIGN_HEADING_ERROR_RAD:
            angular = max(-self.angular_limit, min(self.angular_limit, .75 * heading_error))
            return 0., angular

        low_gap, high_gap = self.gap_band
        gap_error = gap - min(high_gap, max(low_gap, gap))
        is_recent = age <= .30
        approach = max(-.16, min(.16, gap_error / .65)) if is_recent else 0.
        error = heading_error + approach
        speed_limit = self.speed_limit if is_recent and (station >= .20 or not self.strict) else min(.08, self.speed_limit)
        speed = min(speed_limit, max(.06, .75 * remaining))
        if not self.strict:
            speed *= max(.65, math.cos(min(abs(error) * 1.5, math.pi / 2.)))
        angular = max(-self.angular_limit, min(self.angular_limit, .75 * error))
        if abs(error) <= .025:
            angular = 0.
        return speed, angular
