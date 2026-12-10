"""Checks the room and corridor labels on the map -- without robot and without ROS.

    python Marlon/autonomous_driving/test_map_labels.py

A label is a rectangle in the map frame with a name ("3.18") drawn on the
/map page afterwards; the emergency report names the place with it.

Cases:

* add: name cleaned up, corners sorted, ids counted up; bad name, kind,
  too small rectangle and too many labels are refused with a reason;
* label_at / name_at: inside, outside, the smallest rectangle wins where a
  room lies inside a corridor;
* stored beside the map and loaded again after a restart;
* the main map replaced (other frame id): the old labels are set aside;
* only stored maps: the live slam map and an unknown pose refuse labels;
* delete, and the web routes (list, add, 409 without map, 400, 404).
"""

import asyncio
import pathlib
import sys
import tempfile
from typing import Any, cast

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from fastapi import HTTPException  # noqa: E402

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.mapping import labels as lb  # noqa: E402
from rosmaster_assist.mapping.web import LabelRequest, create_mapping_router  # noqa: E402

errors = 0


def check(name: str, condition: bool, info: str = "") -> None:
    global errors
    print(("OK    " if condition else "FEHLER") + "  " + name + (f"  ({info})" if info else ""))
    if not condition:
        errors += 1


class FakeMap:
    def __init__(self, name: str, frame_id: str) -> None:
        self.name = name
        self.frame_id = frame_id


class FakeLocalization:
    def __init__(self) -> None:
        self.occ_map: FakeMap | None = FakeMap("etage3", "f1")
        self.source = "dauer"


tmp = pathlib.Path(tempfile.mkdtemp())
loc = FakeLocalization()
labels = lb.MapLabels(tmp, loc)

# --- add ---
corridor = labels.add("  Flur   3. OG ", "flur", 10.0, 4.0, 0.0, 0.0)
check("corridor added", isinstance(corridor, dict), str(corridor))
room = labels.add("3.18", "raum", 2.0, 1.0, 5.0, 3.5)
check("room added", isinstance(room, dict), str(room))
if isinstance(corridor, dict) and isinstance(room, dict):
    check("name cleaned up", corridor["name"] == "Flur 3. OG", corridor["name"])
    check("corners sorted", (corridor["x0"], corridor["y0"], corridor["x1"], corridor["y1"]) == (0.0, 0.0, 10.0, 4.0),
          str(corridor))
    check("ids counted up", (corridor["id"], room["id"]) == ("b1", "b2"), f"{corridor['id']} {room['id']}")
check("empty name refused", isinstance(labels.add("   ", "raum", 0, 0, 2, 2), str))
check("long name refused", isinstance(labels.add("x" * (config.MAP_LABEL_NAME_MAX + 1), "raum", 0, 0, 2, 2), str))
check("unknown kind refused", isinstance(labels.add("Küche", "kueche", 0, 0, 2, 2), str))
small = labels.add("Ecke", "raum", 0, 0, 2, config.MAP_LABEL_MIN_SIZE_M / 2)
check("too small refused", isinstance(small, str) and "klein" in small, str(small))
check("refusals stored nothing", len(labels.listing()["beschriftungen"]) == 2)

# --- where ---
check("in the room: the room wins over the corridor", labels.name_at(3.0, 2.0) == "3.18", str(labels.name_at(3.0, 2.0)))
check("in the corridor only", labels.name_at(8.0, 1.0) == "Flur 3. OG", str(labels.name_at(8.0, 1.0)))
check("on the edge counts as inside", labels.name_at(2.0, 1.0) == "3.18")
check("outside all", labels.name_at(12.0, 1.0) is None)
check("label_at gives the whole entry", (labels.label_at(3.0, 2.0) or {}).get("art") == "raum")

# --- stored and loaded again ---
path = tmp / "etage3_beschriftungen.json"
check("file beside the map", path.is_file())
again = lb.MapLabels(tmp, loc)
check("loaded after a restart", [b["name"] for b in again.listing()["beschriftungen"]] == ["Flur 3. OG", "3.18"],
      str(again.listing()))
check("restart: room found again", again.name_at(3.0, 2.0) == "3.18")
third = again.add("3.19", "raum", 5.5, 1.0, 8.0, 3.5)
check("restart: ids go on", isinstance(third, dict) and third["id"] == "b3", str(third))

# --- brief and stand ---
brief = again.brief()
check("brief: map and count", brief["karte"] == "etage3" and brief["anzahl"] == 3, str(brief))
before = again.stand
check("delete", again.delete("b3") and again.brief()["anzahl"] == 2)
check("delete moves the stand", again.stand > before)
check("delete unknown", not again.delete("b99"))
check("deleted also in the file", len(lb.MapLabels(tmp, loc).listing()["beschriftungen"]) == 2)

# --- limit ---
old_max = config.MAP_LABEL_MAX
config.MAP_LABEL_MAX = 2
try:
    full = again.add("3.20", "raum", 0, 0, 1, 1)
    check("limit per map", isinstance(full, str) and "Höchstens" in full, str(full))
finally:
    config.MAP_LABEL_MAX = old_max

# --- only stored maps ---
loc.source = "frei"
check("live map: no labels", again.listing()["karte"] is None and again.name_at(3.0, 2.0) is None)
check("live map: add refused", again.add("3.20", "raum", 0, 0, 2, 2) == lb.NO_MAP)
loc.source = "geladen"
check("loaded map: labels again", again.name_at(3.0, 2.0) == "3.18")
loc.occ_map = None
check("no map: nothing", again.brief() == {"karte": None, "anzahl": 0, "stand": again.stand}, str(again.brief()))

# --- other map, then the main map replaced ---
loc.occ_map = FakeMap("keller", "k1")
loc.source = "dauer"
check("other map: own (empty) labels", again.listing()["beschriftungen"] == [] and again.name_at(3.0, 2.0) is None)
loc.occ_map = FakeMap("etage3", "f2")
check("main map replaced: old labels not used", again.name_at(3.0, 2.0) is None)
aside = list(tmp.glob("etage3_beschriftungen.json.*.alt"))
check("old labels set aside, not deleted", len(aside) == 1 and not path.exists(), str(aside))
fresh = again.add("3.18", "raum", 2.0, 1.0, 5.0, 3.5)
check("new labels in the new map", isinstance(fresh, dict) and fresh["id"] == "b1", str(fresh))

# --- polygons (new 10.12.) ---
loc.occ_map = FakeMap("vieleck", "p1")
poly = lb.MapLabels(tmp, loc)
# an L: 4 m x 4 m with the top right 2 m x 2 m cut away
ell = [[0, 0], [4, 0], [4, 2], [2, 2], [2, 4], [0, 4]]
shape = poly.add("Labor", "raum", points=ell)
check("polygon added", isinstance(shape, dict) and len(shape["punkte"]) == 6, str(shape))
if isinstance(shape, dict):
    check("polygon: bounding box kept as x0..y1",
          (shape["x0"], shape["y0"], shape["x1"], shape["y1"]) == (0, 0, 4, 4), str(shape))
check("polygon: inside the arm", poly.name_at(3.0, 1.0) == "Labor")
check("polygon: in the cut-away corner is outside", poly.name_at(3.0, 3.0) is None)
check("polygon: on an edge counts as inside", poly.name_at(2.0, 3.0) == "Labor")
check("polygon: a closing repeat of the first corner is dropped",
      isinstance(r := poly.add("Zu", "flur", points=[[5, 0], [7, 0], [7, 2], [5, 0]]), dict)
      and len(r["punkte"]) == 3, str(r))
check("polygon: fewer than 3 points refused", isinstance(poly.add("Strich", "raum", points=[[0, 0], [1, 1]]), str))
check("polygon: crossing edges refused",
      "kreuzen" in str(poly.add("Fliege", "raum", points=[[0, 0], [2, 2], [2, 0], [0, 2]])))
check("polygon: tiny area refused", "klein" in str(poly.add("Fleck", "raum", points=[[0, 0], [0.3, 0], [0, 0.3]])))
check("polygon: bad numbers refused", isinstance(poly.add("Text", "raum", points=[["a", 0], [1, 0], [0, 1]]), str))
check("polygon: neither points nor corners refused", isinstance(poly.add("Nichts", "raum"), str))
small_room = poly.add("Kammer", "raum", points=[[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]])
check("polygon: the smaller area wins inside a bigger one", poly.name_at(1.0, 1.0) == "Kammer",
      str(poly.name_at(1.0, 1.0)))
check("polygon: stored and loaded with its corners",
      next(b for b in lb.MapLabels(tmp, loc).listing()["beschriftungen"] if b["name"] == "Labor")["punkte"] == ell)

# a label file from before 10.12. (rectangles only) still works
loc.occ_map = FakeMap("alt", "a1")
(tmp / "alt_beschriftungen.json").write_text(
    '{"frame_id": "a1", "beschriftungen": [{"id": "b1", "name": "3.18", "art": "raum",'
    ' "x0": 0, "y0": 0, "x1": 2, "y1": 3}]}', encoding="utf-8")
old = lb.MapLabels(tmp, loc)
first = old.listing()["beschriftungen"][0]
check("old rectangle label gets its four corners", first.get("punkte") == [[0, 0], [2, 0], [2, 3], [0, 3]],
      str(first))
check("old rectangle label: still found", old.name_at(1.0, 1.5) == "3.18")

# --- unreadable file ---
loc.occ_map = FakeMap("kaputt", "x1")
(tmp / "kaputt_beschriftungen.json").write_text("{nicht json", encoding="utf-8")
check("unreadable file: starts empty", lb.MapLabels(tmp, loc).listing()["beschriftungen"] == [])


# --- web routes ---
class FakeControl:
    def __init__(self, store) -> None:
        self.labels = store


def route(router, path: str, method: str):
    return next(r.endpoint for r in router.routes if getattr(r, "path", None) == path and method in r.methods)


async def web_cases() -> None:
    loc.occ_map = FakeMap("etage3", "f2")
    loc.source = "dauer"
    router = create_mapping_router(manager=cast(Any, object()), drive=FakeControl(lb.MapLabels(tmp, loc)))
    listing = route(router, "/api/mapping/beschriftungen", "GET")
    add = route(router, "/api/mapping/beschriftungen", "POST")
    delete = route(router, "/api/mapping/beschriftungen/{label_id}", "DELETE")
    data = await listing()
    check("web: list", data["karte"] == "etage3" and len(data["beschriftungen"]) == 1, str(data))
    new = await add(LabelRequest(name="Teeküche", art="raum", x0=6, y0=1, x1=8, y1=3))
    check("web: add", new["name"] == "Teeküche" and new["id"] == "b2", str(new))
    tri = await add(LabelRequest(name="Nische", art="raum", punkte=[[9, 1], [11, 1], [10, 3]]))
    check("web: add a polygon", tri["punkte"] == [[9, 1], [11, 1], [10, 3]] and tri["id"] == "b3", str(tri))
    check("web: delete the polygon", (await delete("b3")) == {"geloescht": "b3"})
    try:
        await add(LabelRequest(name="Ecke", art="raum", x0=0, y0=0, x1=0.1, y1=0.1))
        check("web: too small is 400", False)
    except HTTPException as exc:
        check("web: too small is 400", exc.status_code == 400 and "klein" in str(exc.detail), str(exc.detail))
    loc.source = "frei"
    try:
        await add(LabelRequest(name="3.21", art="raum", x0=0, y0=0, x1=2, y1=2))
        check("web: no stored map is 409", False)
    except HTTPException as exc:
        check("web: no stored map is 409", exc.status_code == 409, str(exc.status_code))
    loc.source = "dauer"
    check("web: delete", (await delete("b2")) == {"geloescht": "b2"})
    try:
        await delete("b2")
        check("web: delete twice is 404", False)
    except HTTPException as exc:
        check("web: delete twice is 404", exc.status_code == 404, str(exc.status_code))
    bare = create_mapping_router(manager=cast(Any, object()), drive=FakeControl(None))
    try:
        await route(bare, "/api/mapping/beschriftungen", "GET")()
        check("web: not set up is 503", False)
    except HTTPException as exc:
        check("web: not set up is 503", exc.status_code == 503, str(exc.status_code))


asyncio.run(web_cases())

print()
print("All OK" if not errors else f"{errors} error(s)")
sys.exit(1 if errors else 0)
