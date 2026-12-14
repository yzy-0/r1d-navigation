"""Geometry for following the outside of a rectangular container."""

import json
import math
from dataclasses import dataclass
from statistics import median
from typing import NamedTuple

import numpy as np

from edge_follow import BODY_HALF_WIDTH, Surface
from r1d_path_tracker import angle_delta


GAP_M = .30
OFFSET_M = BODY_HALF_WIDTH + GAP_M
CORNER_SEARCH_M = 1.40
FACE_BIN_M = .10
FACE_BAND_M = .07
BOX_FACE_GRID_TOLERANCE_M = .22
GAP_RANGE_M = (.18, .34)
FACE_TARGET_GAP_M = .255
FACE_FAST_APPROACH_MPS = .25
FACE_SLOW_APPROACH_MPS = .12
FACE_FAST_APPROACH_RANGE_M = .55
FACE_BRAKE_REFERENCE_MPS = .50
FACE_BRAKE_REFERENCE_DISTANCE_M = .40
FACE_REACTION_S = .20


@dataclass(frozen=True)
class InspectionSettings:
    target_gap_m: float = GAP_M
    face_target_gap_m: float = FACE_TARGET_GAP_M
    gap_min_m: float = GAP_RANGE_M[0]
    gap_max_m: float = GAP_RANGE_M[1]
    cruise_mps: float = .25
    face_search_m: float = .95
    initial_corner_search_m: float = CORNER_SEARCH_M
    scan_grace_s: float = .65
    approach_handoff_m: float = .25
    turn_tolerance_rad: float = .055
    corner_advance_m: float = .18

    @property
    def gap_band(self):
        return self.gap_min_m, self.gap_max_m

    @property
    def offset(self):
        return BODY_HALF_WIDTH + self.target_gap_m


def direction(yaw):
    return np.array((math.cos(yaw), math.sin(yaw)))


def left(yaw):
    return direction(yaw + math.pi / 2.)


def heading(start, end):
    dx, dy = np.subtract(end, start)
    return math.atan2(dy, dx)


class Container(NamedTuple):
    name: str
    approach: tuple
    corners: tuple

    def edge_heading(self, index):
        return heading(self.corners[index], self.corners[(index + 1) % 4])


def load_inspection_route(path):
    with open(path, encoding='utf-8') as source:
        records = json.load(source)
    settings = InspectionSettings()
    return_pose = None
    if isinstance(records, dict):
        settings = InspectionSettings(**records.get('settings', {}))
        configured_pose = records.get('return_pose')
        if configured_pose is not None:
            if (not isinstance(configured_pose, list) or len(configured_pose) != 3
                    or not all(type(value) in (int, float) and math.isfinite(value)
                               for value in configured_pose)):
                raise ValueError('return_pose requires [map_x_m, map_y_m, yaw_deg]')
            x, y, yaw_deg = configured_pose
            return_pose = (x, y), math.radians(yaw_deg % 360.)
        records = records.get('containers')
    if (not all(type(value) in (int, float) and math.isfinite(value)
                and value >= 0. and (value > 0. or name == 'corner_advance_m')
                for name, value in vars(settings).items())
            or not .06 <= settings.gap_min_m <= settings.target_gap_m <= settings.gap_max_m
            or settings.cruise_mps > FACE_FAST_APPROACH_MPS or settings.scan_grace_s > 1.
            or settings.turn_tolerance_rad > .20):
        raise ValueError('invalid inspection settings: check gap band, speed and scan freshness')
    if not isinstance(records, list) or not records:
        raise ValueError('inspection route must contain at least one container')
    result = []
    for record in records:
        if not isinstance(record, dict) or set(record) != {'name', 'approach', 'corners'}:
            raise ValueError('each container requires name, approach and corners')
        name = record['name']
        approach = np.asarray(record['approach'], dtype=float)
        corners = np.asarray(record['corners'], dtype=float)
        if (not isinstance(name, str) or not name or any(box.name == name for box in result)
                or approach.shape != (2,) or corners.shape != (4, 2)
                or not np.isfinite(approach).all() or not np.isfinite(corners).all()):
            raise ValueError('invalid container name or map coordinates')
        box = Container(name, tuple(approach), tuple(map(tuple, corners)))
        for index in range(4):
            side = math.dist(corners[index], corners[(index + 1) % 4])
            turn = angle_delta(box.edge_heading((index + 1) % 4), box.edge_heading(index))
            if side <= 0. or abs(turn - math.pi / 2.) > .32:
                raise ValueError(f'{name} requires four corners with the container on the left')
        result.append(box)
    return result, settings, return_pose


def load_inspection(path):
    boxes, settings, _ = load_inspection_route(path)
    return boxes, settings


def load_containers(path):
    return load_inspection(path)[0]


def fit_face(points, seed, yaw, span, stamp, tolerance=.70):
    """Fit a vertical face near its map prior using longitudinal coverage."""
    relative = points[:, :2] - seed
    prior_s = relative @ direction(yaw)
    prior_n = relative @ left(yaw)
    crop = ((prior_s >= span[0]) & (prior_s <= span[1]) & (abs(prior_n) <= tolerance)
            & (points[:, 2] >= .08) & (points[:, 2] <= 1.35))
    relative = relative[crop]
    if len(relative) < 16:
        return None
    best = None
    bins = np.arange(-tolerance - .35, tolerance + .40, .05)
    for delta in np.linspace(-.18, .18, 13):
        angle = yaw + delta
        along = relative @ direction(angle)
        normal = relative @ left(angle)
        counts, limits = np.histogram(normal, bins=bins)
        for index in np.argsort(counts)[-4:]:
            offset = (limits[index] + limits[index + 1]) / 2.
            selected = abs(normal - offset) <= FACE_BAND_M / 2.
            if np.count_nonzero(selected) < 16:
                continue
            stations = np.unique(np.floor(along[selected] / FACE_BIN_M))
            if len(stations) < 6 or np.ptp(along[selected]) < .65:
                continue
            rank = (len(stations), np.count_nonzero(selected), -abs(offset))
            if best is None or rank > best[0]:
                best = rank, Surface(tuple(seed + np.median(normal[selected]) * left(angle)), angle, stamp)
    return best[1] if best else None


def face_stopping_distance(feedback_vx):
    speed = abs(feedback_vx)
    return (FACE_BRAKE_REFERENCE_DISTANCE_M * speed / FACE_BRAKE_REFERENCE_MPS
            + speed * FACE_REACTION_S)


def face_approach_command(gap, yaw, face_yaw, feedback_vx=0., settings=InspectionSettings()):
    if gap is None:
        return 0., 0., 'NO_FACE'
    target_yaw = face_yaw + math.pi / 2.
    error = angle_delta(target_yaw, yaw)
    if abs(error) > .28:
        return 0., math.copysign(min(.24, max(.075, .65 * abs(error))), error), 'TURN_TO_FACE'
    target = min(settings.gap_max_m, max(settings.gap_min_m, settings.face_target_gap_m))
    inward = gap > target
    closing_speed = max(0., feedback_vx if inward else -feedback_vx)
    stopping_distance = face_stopping_distance(closing_speed)
    if closing_speed > .015:
        stop_gap = target + stopping_distance if inward else target - stopping_distance
        if (inward and gap <= stop_gap) or (not inward and gap >= stop_gap):
            return 0., 0., 'GAP_REACHED'
    if settings.gap_min_m <= gap <= settings.gap_max_m:
        return 0., 0., 'GAP_REACHED'
    speed = (FACE_FAST_APPROACH_MPS if gap > FACE_FAST_APPROACH_RANGE_M
             else FACE_SLOW_APPROACH_MPS)
    if not inward:
        speed = -FACE_SLOW_APPROACH_MPS
    scale = math.cos(3. * error)
    angular = max(-.12, min(.12, .55 * error))
    speed = math.copysign(min(abs(speed), settings.cruise_mps) * scale, speed)
    return speed, angular, 'CLOSE_GAP' if inward else 'INCREASE_GAP'


def box_face_grid_hit(hit, surface, position, yaw):
    if (hit.get('grid') not in ('local', 'static') or hit.get('hit_occupancy') != 100
            or not GAP_RANGE_M[0] - .04 <= surface.gap(position, yaw) <= .65):
        return False
    point = hit.get('hit_xy_m')
    return point is not None and abs(surface.distance(point)) <= BOX_FACE_GRID_TOLERANCE_M


def face_intersection(first, second):
    turn = angle_delta(second.yaw, first.yaw)
    if abs(turn - math.pi / 2.) > .28:
        return None
    axes = np.array([left(first.yaw), left(second.yaw)])
    return tuple(np.linalg.solve(axes, [axes[0] @ first.point, axes[1] @ second.point]))


def face_end(points, origin, surface, reference, *, start=False, search=CORNER_SEARCH_M):
    """Find a face endpoint with returns demonstrating visibility beyond it."""
    axis = direction(surface.yaw) * (-1. if start else 1.)
    normal = left(surface.yaw)
    delta = points[:, :2] - reference
    station = delta @ axis
    across = (points[:, :2] - surface.point) @ normal
    height = points[:, 2]
    wall = station[(abs(across) <= FACE_BAND_M) & (height >= .09) & (height <= 1.28)]
    wall = wall[(wall > -search - 1.0) & (wall < search + .55)]
    if len(wall) < 16:
        return None
    cells, counts = np.unique(np.floor(wall / FACE_BIN_M).astype(int), return_counts=True)
    supported = cells[counts >= 2]
    if not len(supported):
        return None
    last = supported[-1]
    if np.count_nonzero((supported >= last - 9) & (supported <= last)) < 6:
        return None
    edge_s = last * FACE_BIN_M + FACE_BIN_M / 2.
    if abs(edge_s) > search:
        return None

    # Require actual rays beyond the wall end rather than inferring a corner from missing returns.
    origin_xy = np.asarray(origin[:2])
    origin_across = (origin_xy - surface.point) @ normal
    if origin_across >= -.22:
        return None
    behind = (across > .10) & (height >= -.35) & (height <= 1.40)
    ray_fraction = -origin_across / (across[behind] - origin_across)
    origin_station = (origin_xy - reference) @ axis
    crossing = origin_station + ray_fraction * (station[behind] - origin_station)
    crossing_height = origin[2] + ray_fraction * (height[behind] - origin[2])
    visible = crossing[(crossing >= edge_s + .11) & (crossing <= edge_s + .62) & (crossing_height >= -.07)]
    if len(visible) < 4 or np.ptp(visible) < .15:
        return None
    point = np.asarray(reference) + edge_s * axis
    return tuple(point + surface.distance(point) * normal)


def confirmed_corner(observations):
    if len(observations) < 3 or observations[-1][0] - observations[-3][0] < .16:
        return None
    points = [point for _, point in list(observations)[-3:]]
    midpoint = tuple(median(point[index] for point in points) for index in (0, 1))
    return midpoint if all(math.dist(point, midpoint) <= .18 for point in points) else None


def outside_turn(corner, current_yaw, next_yaw, offset=OFFSET_M, *, advance_m=0.):
    normals = np.array([left(current_yaw), left(next_yaw)])
    target = np.asarray(corner) + np.linalg.solve(normals, [-offset, -offset])
    return tuple(target + advance_m * direction(current_yaw))


def supported_face_station(points, surface, position, axis, *, start_ahead=0.):
    """Return the last supported station of the visible wall beside the chassis."""
    stations = (points[:, :2] - position) @ axis
    offsets = (points[:, :2] - surface.point) @ left(surface.yaw)
    keep = ((abs(offsets) <= FACE_BAND_M) & (stations >= -1.3) & (stations <= 2.5)
            & (points[:, 2] >= .08) & (points[:, 2] <= 1.35))
    cells, counts = np.unique(np.floor(stations[keep] / FACE_BIN_M).astype(int), return_counts=True)
    supported = cells[counts >= 2]
    for group in np.split(supported, np.flatnonzero(np.diff(supported) > 3) + 1):
        if len(group) >= 5 and group[0] * FACE_BIN_M <= start_ahead + .15 and group[-1] >= -7:
            return float((group[-1] + .5) * FACE_BIN_M)
    return None
