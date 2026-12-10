"""Link to the wifi CSI fall detection (separate Raspberry Pi with an ESP32).

That Pi runs its own HTTP server (port 8080, ``/api/v1/fall``). This module
polls it, keeps the last values for the presentation and, when the "Sturz-
Wache" is on and a room is set, sends the healthbot into that room on a new
alarm. There is only one detector, so there is only one room: a point on the
main map, set by hand in advance.

The link is optional: without an address it does nothing (on the robot) or
simulates quiet values with a test fall (``--mock``). A detector that drops
out is reported and polled again; it never stops the robot.
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import random
import time
import urllib.error
import urllib.request
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Awaitable, Callable

from .. import config
from ..protocol import alert_message

log = logging.getLogger(__name__)

#: activity classes of the detector, with the German labels for users
CLASSES = {
    "empty": "leer", "still": "ruhig", "walking": "gehen", "movement": "Bewegung",
    "sitting": "sitzen", "lying": "liegen", "fall": "Sturz",
}

Fetch = Callable[[str, str, dict[str, Any] | None], dict[str, Any]]


def _http(method: str, url: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
    """One JSON request to the detector; raises on any error."""
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=config.FALL_LINK_TIMEOUT_S) as resp:
        raw = resp.read()
    return json.loads(raw) if raw else {}


def clean_url(url: Any) -> str | None:
    """Address without trailing slash, None for empty; ValueError if it is no http url."""
    if url is None or (isinstance(url, str) and not url.strip()):
        return None
    if not isinstance(url, str):
        raise ValueError("Adresse muss Text sein")
    url = url.strip().rstrip("/")
    if not url.startswith(("http://", "https://")) or not url.split("://", 1)[1]:
        raise ValueError("Adresse muss mit http:// beginnen, z. B. http://10.42.0.80:8080")
    return url


def clean_room(room: Any) -> dict[str, Any] | None:
    """Room {name, x, y} in the map frame, None to clear; ValueError if malformed."""
    if room is None:
        return None
    if not isinstance(room, dict):
        raise ValueError("raum muss {name, x, y} sein")
    try:
        x, y = float(room.get("x")), float(room.get("y"))
    except (TypeError, ValueError):
        raise ValueError("raum: x und y müssen Zahlen sein (Meter im Kartenrahmen)") from None
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError("raum: x und y müssen endlich sein")
    name = str(room.get("name") or "").strip()[:config.FALL_LINK_ROOM_NAME_MAX] or "Sturzraum"
    return {"name": name, "x": round(x, 3), "y": round(y, 3)}


class FallLink:
    """Polls the fall detector and starts the healthbot check in its room."""

    def __init__(
        self,
        check: Callable[[float, float], str | None],
        report: Callable[[dict[str, Any]], Awaitable[None]],
        mock: bool = False,
        state_path: Path | None = None,
        fetch: Fetch | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._check = check  # starts the check at a map point, returns an error text or None
        self._report = report
        self._mock = mock
        self._path = state_path if state_path is not None else config.FALL_LINK_STATE_PATH
        self._fetch = fetch or _http
        self._clock = clock
        self.url: str | None = config.FALL_LINK_URL
        self.room: dict[str, Any] | None = None
        # off at every start: a robot that drives off by itself must be armed on purpose
        self.armed = False
        self._load()

        self.connected = False
        self.error: str | None = None
        self.data: dict[str, Any] = {}
        self._history: deque[tuple[float, float]] = deque()
        # (clock, alarm confidence or None, test) per new alarm, for the chart: a
        # fall triggered by hand on the detector leaves the confidence low,
        # so the curve alone would not show it
        self._marks: deque[tuple[float, float | None, bool]] = deque()
        self._marked_id: Any = None
        self.events: deque[dict[str, Any]] = deque(maxlen=config.FALL_LINK_EVENTS)
        # alarm ids already handled, oldest first (dict keeps the order)
        self._seen: dict[Any, None] = {}
        self._warned: set[Any] = set()
        self._retry_at = 0.0
        self._first_poll = True
        self._sim_alert: dict[str, Any] | None = None
        self._sim_until = 0.0
        self._sim_id = 0
        self._task: asyncio.Task | None = None

    # --- settings -------------------------------------------------------------------

    def _load(self) -> None:
        try:
            saved = json.loads(Path(self._path).read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as exc:
            log.warning("Fall link settings unreadable (%s): %s", self._path, exc)
            return
        try:
            if "url" in saved:
                self.url = clean_url(saved.get("url"))
            self.room = clean_room(saved.get("raum"))
        except ValueError as exc:
            log.warning("Fall link settings ignored (%s): %s", self._path, exc)

    def _save(self) -> None:
        try:
            path = Path(self._path)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({"url": self.url, "raum": self.room}, ensure_ascii=False),
                            encoding="utf-8")
        except OSError as exc:
            log.warning("Fall link settings not saved (%s): %s", self._path, exc)

    def configure(self, body: dict[str, Any]) -> str | None:
        """Change url and/or room (keys that are missing stay). Error text or None."""
        try:
            url = clean_url(body["url"]) if "url" in body else self.url
            room = clean_room(body["raum"]) if "raum" in body else self.room
        except ValueError as exc:
            return str(exc)
        if url != self.url:
            self.url = url
            self.connected, self.error, self.data = False, None, {}
            self._history.clear()
            self._marks.clear()
            self._marked_id = None
            self._first_poll = True
            # another detector may count its ids from 1 again
            self._seen.clear()
            self._warned.clear()
        self.room = room
        self._save()
        return None

    def arm(self, on: bool) -> str | None:
        """Switch the Sturz-Wache. Error text or None."""
        if on and self.room is None:
            return "erst den Raum festlegen (auf der Karte oder „Raum = hier“)"
        if on and not self.armed:
            # an alarm that was already there before arming is not a reason to drive off
            alert = self.data.get("active_alert")
            if isinstance(alert, dict):
                self._mark_seen(alert.get("id"))
        self.armed = bool(on)
        log.info("Fall watch %s", "on" if self.armed else "off")
        return None

    @property
    def ignored_alarm(self) -> bool:
        """The detector reports an alarm the watch does not act on (it was there before arming)."""
        alert = self.data.get("active_alert")
        return isinstance(alert, dict) and alert.get("id") in self._seen

    def _mark_seen(self, event_id: Any) -> None:
        self._seen[event_id] = None
        while len(self._seen) > config.FALL_LINK_SEEN_MAX:
            del self._seen[next(iter(self._seen))]

    # --- polling --------------------------------------------------------------------

    @property
    def simulated(self) -> bool:
        return self.url is None and self._mock

    def start(self) -> None:
        if self._task is None:
            self._task = asyncio.create_task(self.run())

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def run(self) -> None:
        while True:
            try:
                await self.poll()
            except asyncio.CancelledError:
                raise
            except Exception:
                log.exception("Fall link poll failed")
            await asyncio.sleep(config.FALL_LINK_POLL_S)

    async def poll(self) -> None:
        """One round: fetch the state, keep it, react to a new alarm."""
        if self.simulated:
            data = self._simulate()
        elif self.url is None:
            self.connected, self.error = False, None
            return
        else:
            try:
                data = await asyncio.to_thread(self._fetch, "GET", f"{self.url}/api/v1/fall", None)
            except (urllib.error.URLError, OSError, ValueError) as exc:
                if self.connected or self.error is None:
                    log.warning("Fall detector at %s unreachable: %s", self.url, exc)
                self.connected = False
                self.error = f"nicht erreichbar ({getattr(exc, 'reason', exc)})"
                return
            if not isinstance(data, dict):
                self.connected, self.error = False, "unerwartete Antwort"
                return
            if not self.connected:
                log.info("Fall detector at %s connected", self.url)
        self.connected, self.error, self.data = True, None, data
        now = self._clock()
        conf = data.get("current_confidence")
        if isinstance(conf, (int, float)) and math.isfinite(conf):
            self._history.append((now, float(conf)))
        while self._history and now - self._history[0][0] > config.FALL_LINK_HISTORY_S:
            self._history.popleft()
        alert = data.get("active_alert")
        first, self._first_poll = self._first_poll, False
        self._mark(alert, now, first)
        if isinstance(alert, dict) and alert.get("id") not in self._seen and now >= self._retry_at:
            self._mark_seen(alert.get("id"))
            if first:
                # an alarm still latched from before the server started is old news
                log.info("Fall detector reports an older alarm %s -- ignored", alert.get("id"))
            else:
                await self._on_fall(alert)

    def _mark(self, alert: Any, now: float, first: bool) -> None:
        """Remember each new alarm for the chart, armed or not."""
        alert_id = alert.get("id") if isinstance(alert, dict) else None
        if alert_id is not None and alert_id != self._marked_id:
            self._marked_id = alert_id
            if not first:  # latched from before the start: old news, like in poll()
                conf = alert.get("confidence")
                ok = isinstance(conf, (int, float)) and math.isfinite(conf)
                self._marks.append((now, float(conf) if ok else None, bool(alert.get("simulated"))))
        while self._marks and now - self._marks[0][0] > config.FALL_LINK_HISTORY_S:
            self._marks.popleft()

    async def _on_fall(self, alert: dict[str, Any]) -> None:
        event_id = alert.get("id")
        retry = event_id in self._warned
        room = self.room
        where = f" im Raum „{room['name']}“" if room else ""
        conf = alert.get("confidence")
        conf_text = f" ({conf * 100:.0f} %)" if isinstance(conf, (int, float)) else ""
        event = {
            "id": alert.get("id"), "zeit": time.time(),
            "konfidenz": conf if isinstance(conf, (int, float)) else None,
            "test": bool(alert.get("simulated")), "reaktion": "",
        }
        if not self.armed:
            event["reaktion"] = "Wache aus"
            text = f"Sturz erkannt{where}{conf_text} -- Sturz-Wache ist aus, Robi bleibt stehen"
            level = "warning"
        elif room is None:
            event["reaktion"] = "kein Raum"
            text = f"Sturz erkannt{conf_text}, aber kein Raum festgelegt -- Robi weiß nicht wohin"
            level = "warning"
        else:
            error = self._check(room["x"], room["y"])
            if error:
                # still latched at the detector: try again shortly (healthbot busy,
                # pose not found yet), report it only the first time
                self._seen.pop(event_id, None)
                self._retry_at = self._clock() + config.FALL_LINK_RETRY_S
                if retry:
                    return
                self._warned.add(event_id)
                event["reaktion"] = f"nicht gestartet: {error}"
                text = (f"Sturz erkannt{where}{conf_text}, Healthbot startet nicht: {error}"
                        " -- versucht es weiter, solange der Alarm anliegt")
                level = "warning"
            else:
                event["reaktion"] = "Healthbot fährt hin"
                text = f"Sturz erkannt{where}{conf_text} -- Robi fährt hin und schaut nach"
                level = "emergency"
                await self._acknowledge(event_id)
        log.warning("Fall alarm %s: %s", event_id, event["reaktion"])
        if retry and self.events and self.events[0]["id"] == event_id:
            self.events.popleft()  # the retry replaces the "nicht gestartet" entry
        self.events.appendleft(event)
        await self._report(alert_message(level, text))

    async def _acknowledge(self, event_id: Any) -> None:
        """Tell the detector the robot is on its way (best effort)."""
        if self.simulated:
            self._sim_alert = None
            return
        if self.url is None or event_id is None:
            return
        try:
            await asyncio.to_thread(self._fetch, "POST", f"{self.url}/api/v1/fall/acknowledge",
                                    {"event_id": event_id, "by": config.FALL_LINK_BY})
        except (urllib.error.URLError, OSError, ValueError) as exc:
            log.warning("Fall alarm %s not acknowledged: %s", event_id, exc)

    async def test_alert(self) -> str | None:
        """Trigger a test fall on the detector (or in the simulation). Error text or None."""
        if self.simulated:
            self._sim_id += 1
            self._sim_alert = {
                "id": f"sim-{self._sim_id}", "confidence": config.FALL_LINK_TEST_CONFIDENCE,
                "simulated": True,
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            }
            self._sim_until = self._clock() + config.FALL_LINK_SIM_LATCH_S
            return None
        if self.url is None:
            return "keine Adresse der Sturzerkennung eingestellt"
        try:
            await asyncio.to_thread(self._fetch, "POST", f"{self.url}/api/v1/fall/test-alert",
                                    {"confidence": config.FALL_LINK_TEST_CONFIDENCE,
                                     "note": "Test aus der Präsentation"})
        except (urllib.error.URLError, OSError, ValueError) as exc:
            return f"Sturzerkennung nicht erreichbar ({getattr(exc, 'reason', exc)})"
        return None

    def _simulate(self) -> dict[str, Any]:
        """Quiet room with a walking person; a test fall raises the curve and latches."""
        now = self._clock()
        if self._sim_alert is not None and now > self._sim_until:
            self._sim_alert = None
        if self._sim_alert is not None:
            conf = min(0.97, 0.85 + random.uniform(-0.04, 0.08))
            probs = {"fall": conf, "lying": 0.9 - conf + 0.05}
            activity = "fall"
        else:
            walking = (now // config.FALL_LINK_SIM_PERIOD_S) % 2 == 0
            conf = max(0.0, random.gauss(0.06, 0.03))
            probs = {"walking": 0.7, "movement": 0.15} if walking else {"still": 0.75, "sitting": 0.1}
            probs["fall"] = conf
            activity = "walking" if walking else "still"
        total = sum(probs.values())
        rest = max(0.0, 1.0 - total) / max(1, len(CLASSES) - len(probs))
        class_probs = {k: round(probs.get(k, rest), 3) for k in CLASSES}
        return {
            "fall_detected": self._sim_alert is not None,
            "active_alert": dict(self._sim_alert) if self._sim_alert else None,
            "current_confidence": round(conf, 3), "activity": activity,
            "class_probs": class_probs, "warmed_up": True,
            "threshold": config.FALL_LINK_SIM_THRESHOLD,
            "alert_latch_s": config.FALL_LINK_SIM_LATCH_S,
        }

    # --- state ----------------------------------------------------------------------

    def status(self) -> dict[str, Any]:
        """Everything the presentation shows, for GET /sturz/status."""
        now = self._clock()
        d = self.data
        alert = d.get("active_alert") if isinstance(d.get("active_alert"), dict) else None
        activity = d.get("activity")
        return {
            "url": self.url,
            "kamera_url": f"{self.url}/api/v1/camera/stream" if self.url else None,
            "simulation": self.simulated,
            "verbunden": self.connected,
            "fehler": self.error,
            "aktiv": self.armed,
            "raum": self.room,
            "konfidenz": d.get("current_confidence"),
            "schwelle": d.get("threshold"),
            "aktivitaet": activity,
            "aktivitaet_text": CLASSES.get(activity, activity),
            "klassen": d.get("class_probs") or {},
            "klassen_text": CLASSES,
            "warm": d.get("warmed_up"),
            "alarm": alert,
            "verlauf": [[round(t - now, 2), round(c, 3)] for t, c in self._history],
            "alarm_marken": [[round(t - now, 2), None if c is None else round(c, 3), test]
                             for t, c, test in self._marks],
            "ereignisse": list(self.events),
        }

    def brief(self) -> dict[str, Any]:
        """Short form for state.sturz."""
        last = self.events[0] if self.events else None
        return {
            "aktiv": self.armed,
            "verbunden": self.connected,
            "raum": self.room["name"] if self.room else None,
            "alarm": isinstance(self.data.get("active_alert"), dict),
            "konfidenz": self.data.get("current_confidence"),
            "aktivitaet": self.data.get("activity"),
            "letzter": {"id": last["id"], "zeit": last["zeit"], "reaktion": last["reaktion"]}
            if last else None,
        }
