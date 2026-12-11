import math
from typing import NamedTuple, Optional


# The R1-D URDF places the wheel axle behind base_link. The chassis and wheel
# collision meshes fit within 0.323 m of the axle in the horizontal plane.
NAV_WHEEL_AXLE_X_M = -.037284
NAV_IN_PLACE_RADIUS_M = .35
# The URDF chassis and wheels occupy x=[-.303, .228] and |y|<=.243 m.
# Include approximately 3 cm fore and aft and 2 cm on each side.
STRAIGHT_REAR_M = .335
STRAIGHT_FRONT_M = .260
CHASSIS_HALF_WIDTH_M = .243
STRAIGHT_HALF_WIDTH_M = .264


class SweepHit(NamedTuple):
    x: float
    y: float
    row: int
    col: int
    occupancy: Optional[int]
    center_index: int


def cell(grid, x, y):
    info = grid.info
    col = math.floor((x - info.origin.position.x) / info.resolution)
    row = math.floor((y - info.origin.position.y) / info.resolution)
    if 0 <= col < info.width and 0 <= row < info.height:
        return grid.data[row * info.width + col]
    return -1


footprint_ring = [(0.34 * math.cos(k * math.pi / 8), 0.34 * math.sin(k * math.pi / 8))
                  for k in range(16)]


def static_clear(grid, x, y):
    return cell(grid, x, y) == 0 and all(cell(grid, x + u, y + v) == 0 for u, v in footprint_ring)


def obstacle_within_margin(grid, x, y, yaw, forward_distance=.84):
    # Distances are measured from the base center to marked grid cells.
    resolution = grid.info.resolution
    forward_cells = math.ceil(forward_distance / resolution)
    side_cells = math.ceil(.32 / resolution)
    c, s = math.cos(yaw), math.sin(yaw)
    for i in range(math.ceil(.30 / resolution), forward_cells + 1):
        for j in range(-side_cells, side_cells + 1):
            px = x + resolution * (i*c - j*s)
            py = y + resolution * (i*s + j*c)
            if cell(grid, px, py) in (-1, 100):
                return True
    return False


def turn_clear(grid, x, y):
    resolution = grid.info.resolution
    extent = math.ceil(.45 / resolution)
    return all(cell(grid, x + i*resolution, y + j*resolution) not in (-1, 100)
               for i in range(-extent, extent + 1) for j in range(-extent, extent + 1)
               if math.hypot(i, j)*resolution <= .45)


def straight_sweep_obstacle(grid, position, yaw, distance, curvature=0., *,
                            half_width=STRAIGHT_HALF_WIDTH_M, ignore=None,
                            cell_extent=True):
    """Check occupied cell squares against the padded chassis along the arc."""
    length = (STRAIGHT_FRONT_M + STRAIGHT_REAR_M) / 2.
    body_center = (STRAIGHT_FRONT_M - STRAIGHT_REAR_M) / 2.
    x, y = position
    if curvature:
        turn = abs(distance * curvature)
        steps = max(1, math.ceil(abs(distance) / .025), math.ceil(turn / .04))
        # Bound the corner motion between samples in the sampled body frame.
        # The axle travels mostly along the longitudinal axis.
        reach = math.hypot(max(STRAIGHT_FRONT_M, STRAIGHT_REAR_M) + abs(NAV_WHEEL_AXLE_X_M),
                           half_width)
        half_step = abs(distance) / (2. * steps)
        half_turn = turn / (2. * steps)
        corner_shift = reach * half_turn
        axle_x = x + NAV_WHEEL_AXLE_X_M * math.cos(yaw)
        axle_y = y + NAV_WHEEL_AXLE_X_M * math.sin(yaw)
        poses = []
        for index in range(steps + 1):
            arc = distance * index / steps
            angle = arc * curvature
            heading = yaw + angle
            chord = arc if abs(angle) < 1e-6 else arc * math.sin(angle / 2.) / (angle / 2.)
            offset = body_center - NAV_WHEEL_AXLE_X_M
            poses.append((axle_x + chord * math.cos(yaw + angle / 2.) + offset * math.cos(heading),
                          axle_y + chord * math.sin(yaw + angle / 2.) + offset * math.sin(heading),
                          heading))
        length += half_step + corner_shift
        width = half_width + half_step * half_turn + corner_shift
    else:
        # The union of a rectangle translated along its axis is a rectangle.
        offset = body_center + distance / 2.
        poses = [(x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw)]
        length += abs(distance) / 2.
        width = half_width

    return rectangle_sweep_hit(grid, poses, length, width, ignore,
                               cell_extent=cell_extent)


def rotation_sweep_obstacle(grid, position, yaw, angle):
    """Check the padded chassis as it rotates through a signed angle about the axle."""
    axle_x = position[0] + NAV_WHEEL_AXLE_X_M * math.cos(yaw)
    axle_y = position[1] + NAV_WHEEL_AXLE_X_M * math.sin(yaw)
    offset = (STRAIGHT_FRONT_M - STRAIGHT_REAR_M) / 2. - NAV_WHEEL_AXLE_X_M
    steps = max(1, math.ceil(abs(angle) / .04))
    margin = math.hypot(max(STRAIGHT_FRONT_M - NAV_WHEEL_AXLE_X_M,
                            STRAIGHT_REAR_M + NAV_WHEEL_AXLE_X_M),
                        STRAIGHT_HALF_WIDTH_M) * abs(angle) / (2. * steps)
    poses = []
    for index in range(steps + 1):
        heading = yaw + angle * index / steps
        poses.append((axle_x + offset * math.cos(heading), axle_y + offset * math.sin(heading), heading))
    return rectangle_sweep_hit(grid, poses, (STRAIGHT_FRONT_M + STRAIGHT_REAR_M) / 2. + margin,
                               STRAIGHT_HALF_WIDTH_M + margin)


def rectangle_sweep_hit(grid, poses, length, width, ignore=None, *, cell_extent=True):
    info = grid.info
    res = info.resolution
    if not math.isfinite(res) or res <= 0.:
        raise ValueError('invalid sweep grid resolution')
    origin = info.origin.position
    half_cell = res / 2.
    # Costmap cells are already an observation/inflation aggregate.  For the
    # live local grid during a curved chassis sweep, use the cell centre as the
    # measured obstacle location.  Expanding every cell by half a resolution
    # turns a side-adjacent cell into a false chassis collision.  Static maps
    # and pure in-place turns keep the conservative cell-square overlap.
    cell_margin = half_cell if cell_extent else 0.
    for index, (cx, cy, heading) in enumerate(poses):
        c, s = math.cos(heading), math.sin(heading)
        extent_x = abs(c)*length + abs(s)*width
        extent_y = abs(s)*length + abs(c)*width
        rotated_cell_extent = half_cell * (abs(c) + abs(s))
        axis_margin = rotated_cell_extent if cell_extent else 0.
        col_min = math.ceil((cx - extent_x - cell_margin - origin.x) / res) - 1
        col_max = math.floor((cx + extent_x + cell_margin - origin.x) / res)
        row_min = math.ceil((cy - extent_y - cell_margin - origin.y) / res) - 1
        row_max = math.floor((cy + extent_y + cell_margin - origin.y) / res)
        for row in range(row_min, row_max + 1):
            y = origin.y + (row + .5) * res
            for col in range(col_min, col_max + 1):
                occupancy = None
                if 0 <= col < info.width and 0 <= row < info.height:
                    occupancy = grid.data[row * info.width + col]
                    if occupancy not in (-1, 100):
                        continue
                x = origin.x + (col + .5) * res
                dx, dy = x - cx, y - cy
                if (abs(dx) <= extent_x + cell_margin and abs(dy) <= extent_y + cell_margin
                        and abs(c*dx + s*dy) <= length + axis_margin
                        and abs(-s*dx + c*dy) <= width + axis_margin):
                    if ignore is None or not ignore(x, y, occupancy):
                        return SweepHit(x, y, row, col, occupancy, index)
    return None


def navigation_sweep(position, yaw, forward, angular, distance):
    """Sample the chassis center along a constant body-frame twist."""
    x, y = position
    if not forward:
        if angular:
            axle = (x + NAV_WHEEL_AXLE_X_M * math.cos(yaw),
                    y + NAV_WHEEL_AXLE_X_M * math.sin(yaw))
            return (axle,), NAV_IN_PLACE_RADIUS_M
        return ((x, y),), .30
    body_radius = .45 if angular and abs(forward) <= .015 else .30

    steps = math.ceil(distance / .025)
    step = distance / steps
    direction = math.copysign(1., forward)
    centers = [(x, y)]
    for i in range(1, steps + 1):
        arc = step * i
        half_angle = .5 * angular * arc / abs(forward)
        chord = arc if abs(half_angle) < 1e-6 else arc * math.sin(half_angle) / half_angle
        centers.append((x + direction * chord * math.cos(yaw + half_angle),
                        y + direction * chord * math.sin(yaw + half_angle)))
    return centers, body_radius + step / 2


def sweep_obstacle(grid, centers, radius, *, details=False, ignore=None):
    """Return the first blocked cell in grid order, with optional overlap details."""
    info = grid.info
    res = info.resolution
    if not math.isfinite(res) or res <= 0.:
        raise ValueError('invalid sweep grid resolution')
    origin = info.origin.position
    reach = radius + res / math.sqrt(2)
    x0 = math.floor((min(x for x, _ in centers) - reach - origin.x) / res)
    x1 = math.floor((max(x for x, _ in centers) + reach - origin.x) / res)
    y0 = math.floor((min(y for _, y in centers) - reach - origin.y) / res)
    y1 = math.floor((max(y for _, y in centers) + reach - origin.y) / res)
    half_cell = .5 * res
    radius_squared = radius * radius
    for row in range(y0, y1 + 1):
        y = origin.y + (row + .5) * res
        for col in range(x0, x1 + 1):
            x = origin.x + (col + .5) * res
            occupancy = None
            if 0 <= col < info.width and 0 <= row < info.height:
                occupancy = grid.data[row * info.width + col]
                if occupancy not in (-1, 100):
                    continue
            for index, (cx, cy) in enumerate(centers):
                if (max(0., abs(x - cx) - half_cell)**2 + max(0., abs(y - cy) - half_cell)**2
                        <= radius_squared):
                    if ignore is None or not ignore(x, y, occupancy):
                        return SweepHit(x, y, row, col, occupancy, index) if details else (x, y)
    return None
