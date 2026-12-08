import math
from typing import NamedTuple, Optional


# The R1-D URDF places the wheel axle behind base_link. The chassis and wheel
# collision meshes fit within 0.323 m of the axle in the horizontal plane.
NAV_WHEEL_AXLE_X_M = -.037284
NAV_IN_PLACE_RADIUS_M = .35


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


def sweep_obstacle(grid, centers, radius, *, details=False):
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
                    return SweepHit(x, y, row, col, occupancy, index) if details else (x, y)
    return None
