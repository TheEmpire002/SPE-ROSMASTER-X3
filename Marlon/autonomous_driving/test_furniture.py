"""Checks the furniture layer of the path planner -- without robot and without ROS.

    python Marlon/autonomous_driving/test_furniture.py

The 2d lidar map only sees table and chair legs, so a seating row looks free.
The 3d map knows the table tops and seats; the planner keeps clear of them
like of walls where there is a choice (``furniture=`` in ``plan_path``).

Room for the cases: 8 m x 4 m, free inside, a "table row" from x = 3.5 to
4.5 m and y = 0.3 to 3.0 m that the 2d map does not know; the aisle at the
top (y = 3.0 to 4.0 m) is free.

Cases:

* Planning: the 2d route runs straight through the row, the route with
  furniture takes the aisle and stays clear of it;
* furniture is soft: a goal inside the row is still reached, a row across
  the whole room still has a path (through it);
* single stray blocks (fewer than NAV_FURNITURE_MIN_BLOCKS per cell) are
  ignored;
* background planner: furniture is fetched there, a broken source plans
  from the 2d map alone;
* Room3D.furniture(): only blocks at table and chair height, only for the
  map the robot is localized in, cached until the 3d map changes.
"""

import math
import pathlib
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.mapping.occ_map import OccupancyMap  # noqa: E402
from rosmaster_assist.mapping.room3d import Room3D, pack  # noqa: E402
from rosmaster_assist.navigation import path_planning as pp  # noqa: E402

errors = 0


def check(name: str, condition: bool, info: str = "") -> None:
    global errors
    print(("OK    " if condition else "FEHLER") + "  " + name + (f"  ({info})" if info else ""))
    if not condition:
        errors += 1


ROOM = (0.0, 0.0, 8.0, 4.0)
ROW = (3.5, 0.3, 4.5, 3.0)          # x0, y0, x1, y1 of the table row
START = (0.8, 1.6)
GOAL = (7.2, 1.6)


def room(resolution=0.05):
    """Free room with walls all round; the table row is not in it."""
    origin = (ROOM[0] - 0.5, ROOM[1] - 0.5)
    width = int((ROOM[2] - ROOM[0] + 1.0) / resolution)
    height = int((ROOM[3] - ROOM[1] + 1.0) / resolution)
    iy, ix = np.mgrid[0:height, 0:width]
    x = origin[0] + (ix + 0.5) * resolution
    y = origin[1] + (iy + 0.5) * resolution
    inside = (x > ROOM[0]) & (x < ROOM[2]) & (y > ROOM[1]) & (y < ROOM[3])
    wall = ((x > ROOM[0] - 2 * resolution) & (x < ROOM[2] + 2 * resolution)
            & (y > ROOM[1] - 2 * resolution) & (y < ROOM[3] + 2 * resolution) & ~inside)
    occupancy = np.full((height, width), -1, dtype=np.int8)
    occupancy[inside] = 0
    occupancy[wall] = 100
    return OccupancyMap(occupancy, resolution, origin)


def blocks_in(box, step=None):
    """Block centres (as from the 3d map) filling a rectangle."""
    step = step or config.MAP3D_VOXEL_M
    xs = np.arange(box[0] + step / 2, box[2], step)
    ys = np.arange(box[1] + step / 2, box[3], step)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack((gx.ravel(), gy.ravel()))


def samples(path, start, step=0.02):
    """Points along the path from the start, every ``step`` metres."""
    points = [start] + [tuple(p) for p in path.points]
    out = []
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        n = max(2, int(math.dist((x1, y1), (x2, y2)) / step) + 1)
        out += [(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t) for t in np.linspace(0.0, 1.0, n)]
    return np.array(out)


def inside_row(path, start, margin=0.0):
    """How many path samples lie in the table row (grown by ``margin``)."""
    s = samples(path, start)
    return int(((s[:, 0] > ROW[0] - margin) & (s[:, 0] < ROW[2] + margin)
                & (s[:, 1] > ROW[1] - margin) & (s[:, 1] < ROW[3] + margin)).sum())


occ_map = room()
furniture = blocks_in(ROW)

# --- Planning --------------------------------------------------------------------------

flat = pp.plan_path(occ_map, START, GOAL)
check("planning: 2d route found", flat is not None)
if flat is not None:
    check("planning: 2d route runs through the table row (the map does not know it)",
          inside_row(flat, START) > 0, f"{flat.length:.1f} m")

around = pp.plan_path(occ_map, START, GOAL, furniture=furniture)
check("planning: route with furniture found", around is not None)
if around is not None:
    check("planning: route with furniture takes the aisle, not the row",
          inside_row(around, START) == 0,
          f"{around.length:.1f} m, highest point y = {samples(around, START)[:, 1].max():.2f}")
    s = samples(around, START)
    near = s[(s[:, 0] > ROW[0] - 0.3) & (s[:, 0] < ROW[2] + 0.3)]
    check("planning: route passes the row in the aisle",
          len(near) > 0 and near[:, 1].min() > ROW[3], f"lowest y next to the row "
          f"{near[:, 1].min():.2f}" if len(near) else "")
    check("planning: route keeps some distance to the row", inside_row(around, START, 0.1) == 0)
    check("planning: detour stays reasonable", around.length < 1.6 * math.dist(START, GOAL),
          f"{around.length:.1f} m against {math.dist(START, GOAL):.1f} m straight")

grid = pp.Grid(occ_map, furniture=furniture)
check("grid: furniture does not make cells undrivable",
      bool((grid.drivable == pp.Grid(occ_map).drivable).all()))
cx, cy = grid.cell(4.0, 1.6)
check("grid: inside the row costs more than in the open",
      grid.cost[cy, cx] > pp.Grid(occ_map).cost[cy, cx] + 1.0,
      f"{grid.cost[cy, cx]:.1f} against {pp.Grid(occ_map).cost[cy, cx]:.1f}")

# --- Soft obstacle ---------------------------------------------------------------------

path = pp.plan_path(occ_map, START, (4.0, 1.6), furniture=furniture)
check("soft: goal inside the row is still reached",
      path is not None and math.dist(path.target, (4.0, 1.6)) < 0.15,
      "" if path is None else f"target ({path.target[0]:.2f}, {path.target[1]:.2f})")

wall_to_wall = blocks_in((3.5, 0.0, 4.5, 4.0))
path = pp.plan_path(occ_map, START, GOAL, furniture=wall_to_wall)
check("soft: row across the whole room still leaves a path", path is not None)
if path is not None:
    check("soft: that path crosses the row once and short",
          path.length < math.dist(START, GOAL) + 1.0, f"{path.length:.1f} m")

# --- Stray blocks ----------------------------------------------------------------------

res = config.NAV_PLAN_RESOLUTION_M
stray = blocks_in(ROW, step=res)            # one block per plan cell
grid = pp.Grid(occ_map, furniture=stray)
check("stray: one block per cell is not furniture",
      config.NAV_FURNITURE_MIN_BLOCKS <= 1 or grid.furniture is None)
path = pp.plan_path(occ_map, START, GOAL, furniture=stray)
check("stray: route as without furniture",
      path is not None and flat is not None and abs(path.length - flat.length) < 0.05)
check("stray: no points at all is no furniture",
      pp.Grid(occ_map, furniture=np.zeros((0, 2))).furniture is None)
check("stray: points outside the map are ignored",
      pp.Grid(occ_map, furniture=blocks_in((20.0, 20.0, 21.0, 21.0))).furniture is None)

# --- Background planner ----------------------------------------------------------------

planner = pp.BackgroundPlanner()
path = planner.path(occ_map, START, GOAL, furniture=lambda: furniture).result(timeout=30)
check("background: furniture fetched in the planner thread",
      path is not None and inside_row(path, START) == 0)


def broken():
    raise RuntimeError("3d map gone")


path = planner.path(occ_map, START, GOAL, furniture=broken).result(timeout=30)
check("background: broken furniture source still gives the 2d route", path is not None)
path = planner.path(occ_map, START, GOAL, furniture=lambda: None).result(timeout=30)
check("background: no 3d map gives the 2d route",
      path is not None and flat is not None and abs(path.length - flat.length) < 0.05)

# --- Room3D.furniture() ----------------------------------------------------------------


class FakeLocalization:
    def __init__(self, name, frame_id, source="dauer"):
        self.occ_map = room()
        self.occ_map.name = name
        self.occ_map.frame_id = frame_id
        self.source = source


size = config.MAP3D_VOXEL_M


def z_index(z):
    return int(z / size)


def fill(r3d, entries):
    """``entries``: (x, y, z, hits) per block; sets the 3d map as if loaded."""
    hits = {}
    for x, y, z, n in entries:
        key = int(pack(np.array([int(x / size)]), np.array([int(y / size)]),
                       np.array([z_index(z)]))[0])
        hits[key] = n
    r3d._hits = hits
    r3d.stand += 1


loc = FakeLocalization("raum", "f1")
r3d = Room3D(pathlib.Path(tempfile.mkdtemp()), loc, depth=None)
r3d._map = ("raum", "f1")
fill(r3d, [
    (1.0, 1.0, 0.02, 10),      # floor: no furniture
    (1.0, 1.1, 0.20, 10),      # seat height: furniture
    (1.0, 1.2, 0.35, 10),      # still in the band
    (1.0, 1.3, 0.75, 10),      # table top above the band (the 2d lidar height is in between)
    (1.0, 1.4, 0.20, 1),       # seen once: not shown, not furniture
])
points = r3d.furniture()
check("room3d: furniture comes back", points is not None and len(points) > 0)
if points is not None:
    check("room3d: only blocks at table and chair height with enough hits",
          len(points) == 2 and set(np.round(points[:, 1], 1)) == {1.1, 1.2},
          f"{len(points)} points, y {sorted(np.round(points[:, 1], 2).tolist())}")
    check("room3d: points as (x, y) in metres", points.shape[1] == 2
          and abs(points[0][0] - 1.0) < size)

again = r3d.furniture()
check("room3d: unchanged 3d map comes from the cache", again is points)
fill(r3d, [(2.0, 2.0, 0.20, 10)])
check("room3d: a change within the refresh time still uses the cache",
      config.NAV_FURNITURE_REFRESH_S <= 0 or r3d.furniture() is points)
refresh = config.NAV_FURNITURE_REFRESH_S
config.NAV_FURNITURE_REFRESH_S = 0.0
try:
    fresh = r3d.furniture()
finally:
    config.NAV_FURNITURE_REFRESH_S = refresh
check("room3d: after the refresh time the change is taken",
      fresh is not None and len(fresh) == 1 and abs(fresh[0][0] - 2.0) < size)

loc.occ_map.name = "flur"
check("room3d: other map than the 3d map -- no furniture", r3d.furniture() is None)
loc.occ_map.name = "raum"
loc.occ_map.frame_id = "f2"
check("room3d: same map in another frame -- no furniture", r3d.furniture() is None)
loc.occ_map.frame_id = "f1"
loc.source = "frei"
check("room3d: not localized in a stored map -- no furniture", r3d.furniture() is None)
loc.source = "dauer"
check("room3d: back in the map -- furniture again", r3d.furniture() is not None)

print()
print("All OK" if not errors else f"{errors} error(s)")
sys.exit(1 if errors else 0)
