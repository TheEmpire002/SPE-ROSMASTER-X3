"""Room and corridor labels on the map, drawn afterwards on the /map page.

A label is a polygon in the map frame (``punkte``, tapped corner by corner
on /map; new 10.12.) with a name ("3.18", "Flur 3. OG") and a kind
(``raum`` or ``flur``). ``x0``/``y0``/``x1``/``y1`` stay as its bounding box;
older labels were rectangles and get their four corners when loaded. The
healthbot and the telegram report name the place of an emergency with it
("Notfall in 3.18"); where labels overlap (a room inside a corridor) the
smallest area wins.

Per map one file ``<name>_beschriftungen.json`` beside the map files, with
the map's frame id: when the main map is replaced the old rectangles no
longer fit, so the file is set aside as ``....<stamp>.alt`` (as the photos
in mapping/photos.py). Only maps the robot is localized in from a file
(``dauer``, ``geladen``) can be labelled, not the live slam map.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from pathlib import Path
from typing import Any

from .. import config
from .photos import safe_name

log = logging.getLogger(__name__)

KINDS = ("raum", "flur")
# reason when no stored map is loaded; the web route answers 409 for it
NO_MAP = "Keine gespeicherte Karte, in der er seine Lage kennt -- erst eine Karte laden"


def _corners(b: dict[str, Any]) -> list[list[float]]:
    """The polygon of a label; a rectangle from before 10.12. gives its four corners."""
    pts = b.get("punkte")
    if isinstance(pts, list) and len(pts) >= 3:
        return pts
    return [[b["x0"], b["y0"]], [b["x1"], b["y0"]], [b["x1"], b["y1"]], [b["x0"], b["y1"]]]


def area(pts) -> float:
    """Shoelace area of a polygon (m²), whatever the order of the corners."""
    n = len(pts)
    s = sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
    return abs(s) / 2.0


def contains(pts, x: float, y: float) -> bool:
    """Is (x, y) inside the polygon or on its edge (ray casting)."""
    n = len(pts)
    inside = False
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        # on the edge counts as inside, as with the rectangles before
        cross = (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        if (abs(cross) < 1e-9 and min(ax, bx) - 1e-9 <= x <= max(ax, bx) + 1e-9
                and min(ay, by) - 1e-9 <= y <= max(ay, by) + 1e-9):
            return True
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def _crossing(pts) -> bool:
    """Do two edges that are not neighbours cross? (corners tapped out of order)"""
    n = len(pts)

    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue  # these two share the first corner
            c, d = pts[j], pts[(j + 1) % n]
            if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
                return True
    return False


class MapLabels:
    def __init__(self, storage_dir: Path, localization) -> None:
        self._dir = Path(storage_dir)
        self._localization = localization
        self._lock = threading.Lock()
        self._map: tuple[str, str | None] | None = None   # (name, frame id) of the file
        self._labels: list[dict[str, Any]] = []
        # bumped on every change; the /map page reloads the list when it moves
        self.stand = 0

    # --- which map ---

    def _current_map(self) -> tuple[str, str | None] | None:
        """Name and frame id of the map the pose refers to; None for the live slam map."""
        loc = self._localization
        occ_map = getattr(loc, "occ_map", None)
        if occ_map is None or getattr(loc, "source", None) not in ("dauer", "geladen"):
            return None
        name = getattr(occ_map, "name", None)
        if not name or not safe_name(str(name)):
            return None
        return str(name), getattr(occ_map, "frame_id", None)

    def _file(self, name: str) -> Path:
        return self._dir / f"{name}_beschriftungen.json"

    def _switch(self) -> tuple[str, str | None] | None:
        """Load the labels of the current map; set them aside if they belong to another frame."""
        current = self._current_map()
        if current is None or current == self._map:
            return current
        name, frame_id = current
        path = self._file(name)
        labels: list[dict[str, Any]] = []
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            saved_frame = data.get("frame_id")
            labels = [b for b in data.get("beschriftungen", []) if isinstance(b, dict)]
            for b in labels:
                # rectangles from before 10.12. become four-corner polygons
                b["punkte"] = _corners(b)
            if labels and frame_id and saved_frame and saved_frame != frame_id:
                aside = path.with_name(f"{path.name}.{time.strftime('%Y%m%d-%H%M%S')}.alt")
                os.replace(path, aside)
                log.warning("Map labels of '%s' belong to an older map -- moved to %s", name, aside.name)
                labels = []
        except FileNotFoundError:
            pass
        except (OSError, ValueError):
            log.warning("Map labels of '%s' unreadable -- starting new ones", name, exc_info=True)
        with self._lock:
            self._map = current
            self._labels = labels
            self.stand += 1
        return current

    def _write(self) -> None:
        if self._map is None:  # only after _switch() found a stored map
            raise OSError("no stored map")
        name, frame_id = self._map
        path = self._file(name)
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_text(json.dumps({"frame_id": frame_id, "beschriftungen": self._labels},
                                  ensure_ascii=False, indent=1), encoding="utf-8")
        os.replace(tmp, path)

    # --- for the page ---

    def listing(self) -> dict[str, Any]:
        current = self._switch()
        with self._lock:
            labels = [dict(b) for b in self._labels] if current is not None else []
        return {"karte": current[0] if current is not None else None, "beschriftungen": labels,
                "stand": self.stand}

    def brief(self) -> dict[str, Any]:
        current = self._switch()
        return {"karte": current[0] if current is not None else None,
                "anzahl": len(self._labels) if current is not None else 0, "stand": self.stand}

    def add(self, name: str, kind: str, x0: float | None = None, y0: float | None = None,
            x1: float | None = None, y1: float | None = None, points=None) -> dict | str:
        """A new label from ``points`` (polygon corners) or a rectangle (two corners);
        a German reason instead when it cannot be stored."""
        current = self._switch()
        if current is None:
            return NO_MAP
        name = " ".join(str(name or "").split())
        if not name:
            return "Name fehlt"
        if len(name) > config.MAP_LABEL_NAME_MAX:
            return f"Name zu lang (höchstens {config.MAP_LABEL_NAME_MAX} Zeichen)"
        if kind not in KINDS:
            return "Art muss raum oder flur sein"
        if points is not None:
            try:
                pts = [[float(p[0]), float(p[1])] for p in points]
            except (TypeError, ValueError, IndexError):
                return "Punkte müssen Paare aus x und y sein"
            if not all(math.isfinite(v) for p in pts for v in p):
                return "Punkte müssen Zahlen sein"
            # a closing tap on the first corner may arrive as a last point
            if len(pts) > 3 and math.dist(pts[0], pts[-1]) < 1e-6:
                pts.pop()
            if len(pts) < 3:
                return "Mindestens 3 Punkte"
            if len(pts) > config.MAP_LABEL_POINTS_MAX:
                return f"Höchstens {config.MAP_LABEL_POINTS_MAX} Punkte"
            # crossing first: a bow tie has no area and would read as "too small"
            if _crossing(pts):
                return "Die Linien kreuzen sich -- die Ecken der Reihe nach antippen"
            if area(pts) < config.MAP_LABEL_MIN_SIZE_M ** 2:
                return f"Fläche zu klein (mindestens {config.MAP_LABEL_MIN_SIZE_M ** 2:.2f} m²)"
        else:
            if None in (x0, y0, x1, y1):
                return "Punkte oder zwei Ecken (x0, y0, x1, y1) fehlen"
            xa, xb = sorted((float(x0), float(x1)))
            ya, yb = sorted((float(y0), float(y1)))
            if min(xb - xa, yb - ya) < config.MAP_LABEL_MIN_SIZE_M:
                return f"Rechteck zu klein (mindestens {config.MAP_LABEL_MIN_SIZE_M:.1f} m je Seite)"
            pts = [[xa, ya], [xb, ya], [xb, yb], [xa, yb]]
        pts = [[round(x, 3), round(y, 3)] for x, y in pts]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        xa, xb, ya, yb = min(xs), max(xs), min(ys), max(ys)
        with self._lock:
            if len(self._labels) >= config.MAP_LABEL_MAX:
                return f"Höchstens {config.MAP_LABEL_MAX} Beschriftungen pro Karte"
            number = max((int(b["id"][1:]) for b in self._labels
                          if str(b.get("id", "")).startswith("b") and str(b["id"])[1:].isdigit()),
                         default=0) + 1
            entry = {"id": f"b{number}", "name": name, "art": kind, "punkte": pts,
                     "x0": round(xa, 3), "y0": round(ya, 3), "x1": round(xb, 3), "y1": round(yb, 3)}
            self._labels.append(entry)
            self.stand += 1
            try:
                self._write()
            except OSError as exc:
                self._labels.remove(entry)
                log.warning("Map labels not saved: %s", exc)
                return f"Speichern fehlgeschlagen: {exc}"
        return dict(entry)

    def delete(self, label_id: str) -> bool:
        if self._switch() is None:
            return False
        with self._lock:
            entry = next((b for b in self._labels if b.get("id") == label_id), None)
            if entry is None:
                return False
            self._labels.remove(entry)
            self.stand += 1
            try:
                self._write()
            except OSError:
                log.warning("Map labels: deletion not saved", exc_info=True)
        return True

    # --- for the reports ---

    def label_at(self, x: float, y: float) -> dict[str, Any] | None:
        """The smallest label containing (x, y) in the map frame, None outside all."""
        if self._switch() is None:
            return None
        with self._lock:
            # the bounding box first: cheap, and most labels are far away
            inside = [b for b in self._labels if b["x0"] <= x <= b["x1"] and b["y0"] <= y <= b["y1"]
                      and contains(_corners(b), x, y)]
        if not inside:
            return None
        return dict(min(inside, key=lambda b: area(_corners(b))))

    def name_at(self, x: float, y: float) -> str | None:
        b = self.label_at(x, y)
        return None if b is None else b["name"]
