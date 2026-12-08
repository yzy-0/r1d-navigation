"""Estimate a left-hand inspection surface and follow it at low speed."""

import math
from typing import NamedTuple

import numpy as np

from r1d_path_tracker import angle_delta


BODY_HALF_WIDTH = .243
BODY_FRONT = .228
BODY_REAR = .303
START_GAP = (.09, .42)
TRACK_GAP = (.10, .20)
MAX_SURFACE_AGE = .65
MAX_SPEED = .12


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


def fit_surface(points, position, yaw, height, stamp, previous=None):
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
            if best is None or rank > best[0]:
                best = (rank, inliers)
    if best is None:
        return None
    x, y = x[best[1]], y[best[1]]
    slope, offset = np.polyfit(x, y, 1)
    line_yaw = heading + math.atan(slope)
    distance = offset / math.hypot(1., slope)
    if previous:
        turn = angle_delta(line_yaw, previous.yaw)
        if abs(turn) > .22 or abs(distance - expected) > .09:
            return None
        line_yaw = previous.yaw + .30*turn
        distance = expected + .30*(distance - expected)
    point = (position[0] - distance*math.sin(line_yaw), position[1] + distance*math.cos(line_yaw))
    return Surface(point, line_yaw, stamp)


class EdgeRun:
    def __init__(self, target, pose, surface, now):
        self.target = target
        _, self.start, yaw = pose
        self.heading = surface.yaw
        self.direction = math.cos(self.heading), math.sin(self.heading)
        self.distance = self.remaining(self.start)
        self.previous_pose = pose
        self.best_station = 0.
        self.last_progress = now
        self.deadline = now + self.distance / .04 + 8.
        gap = surface.gap(self.start, yaw)
        error = angle_delta(surface.yaw, yaw)
        if not .25 <= self.distance <= 15.:
            raise ValueError('inspection target is outside the forward progress range')
        if not START_GAP[0] <= gap <= START_GAP[1] or abs(error) > .30:
            raise ValueError(f'inspection start outside range: gap_m={gap:.3f} heading_error_rad={error:.3f}')
        # The RViz point defines the stop station projected onto the box side.
        if abs(surface.distance(target)) > .80:
            raise ValueError('inspection target is too far from the selected surface')

    def remaining(self, position):
        c, s = self.direction
        return c*(self.target[0] - position[0]) + s*(self.target[1] - position[1])

    def motion(self, pose, surface, now, pose_time):
        stamp, position, yaw = pose
        old_stamp, old_position, old_yaw = self.previous_pose
        if stamp < old_stamp or math.dist(position, old_position) > .13 or abs(angle_delta(yaw, old_yaw)) > .12:
            raise ValueError('inspection pose discontinuity')
        self.previous_pose = pose
        remaining = self.remaining(position)
        station = self.distance - remaining
        if station < self.best_station - .10:
            raise ValueError('inspection progress reversed')
        if remaining <= .025:
            return 0., 0.
        if station >= self.best_station + .025:
            self.best_station, self.last_progress = station, now
        if now > self.deadline or now - self.last_progress > 6.:
            raise ValueError('inspection progress timed out')
        age = pose_time - surface.stamp
        gap = surface.gap(position, yaw)
        heading_error = angle_delta(surface.yaw, yaw)
        if not -.08 <= age <= MAX_SURFACE_AGE:
            raise ValueError(f'inspection surface lost: age_s={age:.3f}')
        if not .06 <= gap <= .50 or abs(heading_error) > .40:
            raise ValueError(f'inspection pose outside range: gap_m={gap:.3f} heading_error_rad={heading_error:.3f}')

        gap_error = gap - min(TRACK_GAP[1], max(TRACK_GAP[0], gap))
        is_recent = age <= .30
        approach = max(-.16, min(.16, gap_error / .65)) if is_recent else 0.
        error = heading_error + approach
        speed_limit = MAX_SPEED if is_recent and station >= .20 else .08
        speed = min(speed_limit, max(.06, .75 * remaining))
        angular = max(-.09, min(.09, .75 * error))
        if abs(error) <= .025:
            angular = 0.
        return speed, angular
