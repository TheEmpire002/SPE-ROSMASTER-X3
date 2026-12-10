"""Where the healthbot looks: viewpoints around a spot, search points on a map.

Pure functions without hardware, so the tests can check them directly. All
positions are in the frame the healthbot drives in (map or odometry), angles
of poses in radians, bearings in degrees (0 = front, 90 = left).
"""

from __future__ import annotations

import math

import numpy as np

from .. import config


def position(pose: tuple[float, float, float], bearing_deg: float, distance_m: float) -> tuple[float, float]:
    """The point ``distance_m`` away in direction ``bearing_deg`` seen from ``pose``."""
    a = pose[2] + math.radians(bearing_deg)
    return pose[0] + distance_m * math.cos(a), pose[1] + distance_m * math.sin(a)


def _room(occ_map, x: float, y: float, clearance: float) -> bool:
    if occ_map is None:
        return True
    if not occ_map.is_free(x, y):
        return False
    return float(occ_map.distance_at(x, y)) >= clearance


def viewpoints(target, robot_xy, radius: float, count: int, step_deg: float,
               occ_map=None, clearance: float = 0.3) -> list[tuple[float, float]]:
    """Points on a circle around ``target`` to look at it from other sides.

    Starts next to where the robot already is and goes on around the circle
    in one direction, so it drives around the table instead of across it.
    With a map only points with room to the walls count.
    """
    tx, ty = float(target[0]), float(target[1])
    start = math.atan2(robot_xy[1] - ty, robot_xy[0] - tx)
    result = []
    k = 1
    # at most one round, also when points are dropped for lack of room
    while len(result) < count and k * step_deg < 360.0:
        a = start + math.radians(k * step_deg)
        p = (tx + radius * math.cos(a), ty + radius * math.sin(a))
        if _room(occ_map, p[0], p[1], clearance):
            result.append(p)
        k += 1
    return result


def room_field(occ_map, maximum: float):
    """Distance of each cell (m) to the nearest wall or unknown cell.

    the map's own field only knows walls; a free spot at the edge of the
    mapped area may have a wall right behind the unknown part
    """
    from ..mapping.occ_map import distance_field

    # the map edge counts as a wall too
    blocked = np.pad(np.asarray(occ_map.occupied | occ_map.unknown, dtype=bool), 1, constant_values=True)
    return distance_field(blocked, occ_map.resolution, maximum)[1:-1, 1:-1]


def _coarse_free(occ_map, step_m: float):
    """Free grid of ``step_m`` cells for path lengths, and the factor to the map.

    a coarse cell counts as free only without any wall cell in it, so the
    coarse grid never connects two rooms through a wall
    """
    k = max(1, int(round(step_m / occ_map.resolution)))
    h, w = occ_map.height, occ_map.width
    hh, ww = -(-h // k), -(-w // k)
    free = np.zeros((hh * k, ww * k), dtype=bool)
    wall = np.zeros((hh * k, ww * k), dtype=bool)
    free[:h, :w] = np.asarray(occ_map.free, dtype=bool)
    wall[:h, :w] = np.asarray(occ_map.occupied, dtype=bool)
    free = free.reshape(hh, k, ww, k).any(axis=(1, 3))
    wall = wall.reshape(hh, k, ww, k).any(axis=(1, 3))
    return free & ~wall, k


def _path_steps(free, src) -> np.ndarray:
    """Steps from ``src`` (row, col) over free cells, -1 where unreachable.

    straight steps every round, diagonal ones every other round: close to the
    real path length without a priority queue
    """
    dist = np.full(free.shape, -1, dtype=np.int32)
    if not (0 <= src[0] < free.shape[0] and 0 <= src[1] < free.shape[1]) or not free[src]:
        return dist
    front = np.zeros_like(free)
    front[src] = True
    reached = front.copy()
    dist[src] = 0
    k = 0
    while front.any():
        k += 1
        grow = front.copy()
        grow[1:] |= front[:-1]
        grow[:-1] |= front[1:]
        grow[:, 1:] |= front[:, :-1]
        grow[:, :-1] |= front[:, 1:]
        if k % 2:
            grow[1:, 1:] |= front[:-1, :-1]
            grow[1:, :-1] |= front[:-1, 1:]
            grow[:-1, 1:] |= front[1:, :-1]
            grow[:-1, :-1] |= front[1:, 1:]
        new = grow & free & ~reached
        dist[new] = k
        reached |= new
        front = new
    return dist


def _coarse_cell(occ_map, free, k: int, xy):
    """The coarse cell of ``xy``, or the nearest free one within 1 m (robot by a wall)."""
    ix, iy = occ_map.cell(xy[0], xy[1]) if hasattr(occ_map, "cell") else (
        int(math.floor((xy[0] - occ_map.origin[0]) / occ_map.resolution)),
        int(math.floor((xy[1] - occ_map.origin[1]) / occ_map.resolution)))
    cy, cx = int(iy) // k, int(ix) // k
    reach = max(1, int(round(1.0 / (occ_map.resolution * k))))
    best = None
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            y, x = cy + dy, cx + dx
            if 0 <= y < free.shape[0] and 0 <= x < free.shape[1] and free[y, x]:
                d = dx * dx + dy * dy
                if best is None or d < best[0]:
                    best = (d, (y, x))
    return None if best is None else best[1]


def _tour(dist: np.ndarray, first_fixed: bool) -> list[int]:
    """Order of points 1..n (0 is the start) with a short open path.

    nearest neighbour, then 2-opt; with ``first_fixed`` point 1 stays first
    """
    n = dist.shape[0]
    rest = list(range(2 if first_fixed else 1, n))
    order = [1] if first_fixed else []
    here = 1 if first_fixed else 0
    while rest:
        nxt = min(rest, key=lambda j: dist[here, j])
        rest.remove(nxt)
        order.append(nxt)
        here = nxt
    path = [0] + order
    lo = 2 if first_fixed else 1
    better = True
    while better:
        better = False
        for i in range(lo, len(path) - 1):
            for j in range(i + 1, len(path)):
                a, b = path[i - 1], path[i]
                c = path[j]
                d = path[j + 1] if j + 1 < len(path) else None
                old = dist[a, b] + (dist[c, d] if d is not None else 0.0)
                new = dist[a, c] + (dist[b, d] if d is not None else 0.0)
                if new < old - 1e-9:
                    path[i:j + 1] = reversed(path[i:j + 1])
                    better = True
    return path[1:]


def search_points(occ_map, start, spacing: float, clearance: float,
                  max_count: int, avoid=None, avoid_m: float = 0.0,
                  min_clearance: float | None = None, offset=(0.0, 0.0),
                  first=None, step_m: float | None = None) -> list[tuple[float, float]]:
    """One free point per grid cell over the map, in the order of a short drive.

    Each cell takes its spot farthest from walls and unknown areas (the
    middle of the room), and only if it has ``clearance`` there; a cell
    without such a spot takes one with ``min_clearance`` (narrow hall, only
    used when smaller than ``clearance``). Points closer than ``avoid_m`` to
    ``avoid`` (the person on the floor) are left out.

    The order follows the path lengths around walls (not straight lines):
    the nearest points, a nearest-neighbour tour, then 2-opt. Points the
    robot cannot reach on the map are dropped. ``offset`` (share of a cell
    in x and y) shifts the grid, so each search looks at other spots.
    ``first`` (e.g. where the check started, someone reported from there)
    is visited first if it is free, reachable and away from the person.
    """
    if occ_map is None:
        return []
    need = clearance if min_clearance is None else min(clearance, min_clearance)
    # capped at half a cell: lower caps tie whole room middles and argmax
    # would take the corner of the cell
    field = room_field(occ_map, max(clearance, spacing / 2))
    field = np.where(occ_map.free, field, -1.0)
    if avoid is not None and avoid_m > 0.0:
        ix = np.arange(occ_map.width)
        iy = np.arange(occ_map.height)
        wx, wy = occ_map.world(ix, iy)
        near = np.hypot(wx[None, :] - avoid[0], wy[:, None] - avoid[1]) < avoid_m
        field = np.where(near, -1.0, field)
    cells = max(1, int(round(spacing / occ_map.resolution)))
    oy = -int(round((float(offset[1]) % 1.0) * cells))
    ox = -int(round((float(offset[0]) % 1.0) * cells))
    # the field is capped, so in a wide room a whole cell ties: a tiny pull
    # to the cell centre keeps argmax out of the corner (two corners of
    # neighbouring cells would end up side by side)
    gy, gx = np.mgrid[0:cells, 0:cells]
    pull = 1e-4 * np.hypot(gy - (cells - 1) / 2, gx - (cells - 1) / 2) / cells
    candidates = []
    for y0 in range(oy, occ_map.height, cells):
        for x0 in range(ox, occ_map.width, cells):
            ya, xa = max(0, y0), max(0, x0)
            block = field[ya:y0 + cells, xa:x0 + cells]
            if block.size == 0:
                continue
            centred = block - pull[ya - y0:ya - y0 + block.shape[0], xa - x0:xa - x0 + block.shape[1]]
            j = int(np.argmax(centred))
            by, bx = divmod(j, block.shape[1])
            if float(block[by, bx]) < need:
                continue
            wx, wy = occ_map.world(xa + bx, ya + by)
            candidates.append((float(block[by, bx]), float(wx), float(wy)))
    # a shifted grid cuts slivers at cell edges: of two points closer than
    # half the spacing only the freer one stays
    candidates.sort(key=lambda c: -c[0])
    kept: list[tuple[float, float]] = []
    for _, wx, wy in candidates:
        if all(math.dist((wx, wy), q) >= spacing / 2 for q in kept):
            kept.append((wx, wy))
    candidates = kept
    here = (float(start[0]), float(start[1]))
    if first is not None:
        first = (float(first[0]), float(first[1]))
        if (not occ_map.is_free(*first) or math.dist(first, here) < 0.5
                or (avoid is not None and math.dist(first, avoid) < avoid_m)):
            first = None
    step = config.HEALTH_HELPER_PATH_STEP_M if step_m is None else step_m
    free, k = _coarse_free(occ_map, step)
    src = _coarse_cell(occ_map, free, k, here)
    from_start = _path_steps(free, src) if src is not None else None

    def cell_of(p):
        return _coarse_cell(occ_map, free, k, p)

    cand_cells = [cell_of(p) for p in candidates]
    reach = []
    if from_start is not None:
        for p, c in zip(candidates, cand_cells):
            if c is not None and from_start[c] >= 0:
                reach.append((float(from_start[c]), p, c))
    if not reach:
        # map and pose disagree (robot off the map): straight lines then
        reach = [(math.dist(p, here), p, None) for p in candidates]
        reach.sort(key=lambda r: r[0])
        points = [r[1] for r in reach]
        if first is not None:
            points.insert(0, first)
        return _straight_order(points, here, max_count, first is not None)
    reach.sort(key=lambda r: r[0])
    room = max_count - (1 if first is not None else 0)
    # the nearest ones by path, a few more than needed for a good tour
    pool = reach[:max(0, 2 * room)]
    points = [r[1] for r in pool]
    pcells = [r[2] for r in pool]
    if first is not None:
        fc = cell_of(first)
        if fc is not None and from_start[fc] >= 0:
            points.insert(0, first)
            pcells.insert(0, fc)
        else:
            first = None
    if not points:
        return []
    nodes = [src] + pcells
    n = len(nodes)
    dist = np.zeros((n, n))
    for i, c in enumerate(nodes):
        steps = _path_steps(free, c)
        for j, d in enumerate(nodes):
            v = steps[d]
            dist[i, j] = float(v) if v >= 0 else 1e6
    order = _tour(dist, first is not None)
    # cut to max_count along the tour, then tighten the shorter tour again
    keep = order[:max_count]
    sub = [0] + keep
    order = _tour(dist[np.ix_(sub, sub)], first is not None)
    return [points[sub[i] - 1] for i in order]


def _straight_order(points, here, max_count: int, first_fixed: bool) -> list[tuple[float, float]]:
    order = []
    rest = list(points)
    if first_fixed and rest:
        here = rest.pop(0)
        order.append(here)
    while rest and len(order) < max_count:
        i = min(range(len(rest)), key=lambda j: math.dist(rest[j], here))
        here = rest.pop(i)
        order.append(here)
    return order


def sight_near(pose: tuple[float, float, float], bearing_deg: float, point, radius: float) -> bool:
    """Is ``bearing_deg`` (seen from ``pose``) in the direction of ``point``?

    The direction counts within the angle a circle of ``radius`` around the
    point covers, at least 60° to each side when the robot is right next to it.
    """
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return True
    off = math.atan2(dy, dx) - (pose[2] + math.radians(bearing_deg))
    off = abs(math.atan2(math.sin(off), math.cos(off)))
    return off <= max(math.atan2(radius, d), math.radians(60.0) if d <= radius else 0.0)


def _someone_towards(points, toward_deg: float, body_m: float, max_m: float, half_deg: float,
                     min_points: int) -> bool:
    """Something within ``max_m`` in the direction ``toward_deg`` (lidar,
    robot frame x forward), beyond the robot's own body ``body_m``."""
    if points is None or len(points) == 0:
        return False
    p = np.asarray(points, dtype=float)
    angle = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    diff = np.abs((angle - toward_deg + 180.0) % 360.0 - 180.0)
    r = np.hypot(p[:, 0], p[:, 1])
    near = (diff <= half_deg) & (r > body_m + 0.05) & (r <= max_m)
    return int(np.count_nonzero(near)) >= min_points


def someone_behind(points, max_m: float, half_deg: float, min_points: int = 3) -> bool:
    """Something within ``max_m`` behind the robot (lidar, robot frame x forward)."""
    return _someone_towards(points, 180.0, config.ROBOT_REAR_M, max_m, half_deg, min_points)


def someone_ahead(points, max_m: float, half_deg: float, min_points: int = 3) -> bool:
    """Something within ``max_m`` in front of the robot: the helper while it
    leads them in reverse."""
    return _someone_towards(points, 0.0, config.ROBOT_FRONT_M, max_m, half_deg, min_points)
