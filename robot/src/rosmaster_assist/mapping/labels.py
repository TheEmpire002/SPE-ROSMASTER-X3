"""Room and corridor labels on the map, drawn afterwards on the /map page.

A label is a rectangle in the map frame with a name ("3.18", "Flur 3. OG")
and a kind (``raum`` or ``flur``). The healthbot and the telegram report
name the place of an emergency with it ("Notfall in 3.18"); where labels
overlap (a room inside a corridor rectangle) the smallest one wins.

Per map one file ``<name>_beschriftungen.json`` beside the map files, with
the map's frame id: when the main map is replaced the old rectangles no
longer fit, so the file is set aside as ``....<stamp>.alt`` (as the photos
in mapping/photos.py). Only maps the robot is localized in from a file
(``dauer``, ``geladen``) can be labelled, not the live slam map.
"""

from __future__ import annotations

import json
import logging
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

    def add(self, name: str, kind: str, x0: float, y0: float, x1: float, y1: float) -> dict | str:
        """A new label; a German reason instead when it cannot be stored."""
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
        xa, xb = sorted((float(x0), float(x1)))
        ya, yb = sorted((float(y0), float(y1)))
        if min(xb - xa, yb - ya) < config.MAP_LABEL_MIN_SIZE_M:
            return f"Rechteck zu klein (mindestens {config.MAP_LABEL_MIN_SIZE_M:.1f} m je Seite)"
        with self._lock:
            if len(self._labels) >= config.MAP_LABEL_MAX:
                return f"Höchstens {config.MAP_LABEL_MAX} Beschriftungen pro Karte"
            number = max((int(b["id"][1:]) for b in self._labels
                          if str(b.get("id", "")).startswith("b") and str(b["id"])[1:].isdigit()),
                         default=0) + 1
            entry = {"id": f"b{number}", "name": name, "art": kind,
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
            inside = [b for b in self._labels if b["x0"] <= x <= b["x1"] and b["y0"] <= y <= b["y1"]]
        if not inside:
            return None
        return dict(min(inside, key=lambda b: (b["x1"] - b["x0"]) * (b["y1"] - b["y0"])))

    def name_at(self, x: float, y: float) -> str | None:
        b = self.label_at(x, y)
        return None if b is None else b["name"]
