"""Render an occupancy map as a png (for telegram and other image clients).

Plain numpy plus a minimal png encoder, so it works without opencv or pillow
(both are optional on the robot and missing in some laptop setups).
"""

from __future__ import annotations

import math
import struct
import zlib

import numpy as np

from .. import config
from .occ_map import OccupancyMap

_FREE = (255, 255, 255)
_UNKNOWN = (205, 205, 205)
_OCCUPIED = (30, 30, 30)
_TRAIL = (80, 140, 230)
_ROBOT = (220, 40, 40)
_START = (40, 170, 70)
_PERSON = (255, 140, 0)
_PERSON_RING = (90, 30, 0)


def render_png(
    occ_map: OccupancyMap,
    pose: tuple[float, float, float] | None = None,
    trail: list[list[float]] | None = None,
    start: tuple[float, float, float] | None = None,
    person: tuple[float, float] | None = None,
) -> bytes:
    """Map as png, x to the right and y up (like the /map page).

    ``person`` (map frame, m) is drawn as a large orange marker on top.
    """
    image = np.empty((occ_map.height, occ_map.width, 3), dtype=np.uint8)
    image[:] = _UNKNOWN
    image[occ_map.free] = _FREE
    image[occ_map.occupied] = _OCCUPIED

    # small maps would be a few dozen pixels, so scale up by whole cells
    longest = max(occ_map.width, occ_map.height, 1)
    scale = max(1, min(config.MAP_IMAGE_MAX_SCALE, config.MAP_IMAGE_TARGET_PX // longest))
    if scale > 1:
        image = image.repeat(scale, axis=0).repeat(scale, axis=1)

    def to_px(x: float, y: float) -> tuple[float, float]:
        # pixel column/row in the scaled image before the vertical flip
        return ((x - occ_map.origin[0]) / occ_map.resolution * scale,
                (y - occ_map.origin[1]) / occ_map.resolution * scale)

    radius = max(2, scale * 2)
    if trail:
        points = [to_px(p[0], p[1]) for p in trail if len(p) >= 2]
        for a, b in zip(points, points[1:]):
            _line(image, a, b, _TRAIL, max(1, scale // 2))
    if start is not None:
        _dot(image, to_px(start[0], start[1]), radius, _START)
    if pose is not None:
        centre = to_px(pose[0], pose[1])
        tip = (centre[0] + math.cos(pose[2]) * radius * 3, centre[1] + math.sin(pose[2]) * radius * 3)
        _line(image, centre, tip, _ROBOT, max(1, radius // 2))
        _dot(image, centre, radius, _ROBOT)
    if person is not None:
        # last and largest: it is what the reader looks for
        spot = to_px(person[0], person[1])
        _dot(image, spot, radius * 3, _PERSON_RING)
        _dot(image, spot, radius * 2, _PERSON)

    # row 0 is the smallest y, images start at the top
    return encode_png(image[::-1])


def encode_png(image: np.ndarray) -> bytes:
    """Minimal rgb png encoder (8 bit, no interlacing)."""
    height, width = image.shape[:2]
    rows = np.ascontiguousarray(image, dtype=np.uint8).reshape(height, width * 3)
    # filter byte 0 (none) in front of every row
    raw = np.hstack([np.zeros((height, 1), dtype=np.uint8), rows]).tobytes()

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def _dot(image: np.ndarray, centre: tuple[float, float], radius: int, colour) -> None:
    height, width = image.shape[:2]
    cx, cy = centre
    x0, x1 = max(0, int(cx - radius)), min(width, int(cx + radius) + 1)
    y0, y1 = max(0, int(cy - radius)), min(height, int(cy + radius) + 1)
    if x0 >= x1 or y0 >= y1:
        return
    ys, xs = np.mgrid[y0:y1, x0:x1]
    mask = (xs + 0.5 - cx) ** 2 + (ys + 0.5 - cy) ** 2 <= radius ** 2
    image[y0:y1, x0:x1][mask] = colour


def _line(image: np.ndarray, a, b, colour, width: int) -> None:
    steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    for t in np.linspace(0.0, 1.0, steps):
        _dot(image, (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t), width, colour)
