"""Checks the link to the wifi CSI fall detection -- without the detector.

    python Marlon/health/test_fall_link.py

Cases:

* settings: url and room checked, kept in the state file and read back;
  the watch is off after a restart and cannot be armed without a room;
* alarm while armed: the healthbot check starts at the room point, the alarm
  is acknowledged, an emergency alert goes out; the same alarm twice drives once;
* alarm with the watch off, or a check that refuses: warning, no ack; a
  refused check is tried again while the alarm stays latched and then drives;
* an alarm already latched at the first poll or before arming is ignored;
* detector unreachable: reported, polled again, nothing raised;
* simulation (--mock without url): quiet values, the test fall triggers;
* every new alarm is marked for the chart (also with the watch off), an old
  latched one is not.
"""

import asyncio
import json
import pathlib
import sys
import tempfile
import urllib.error

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.health.fall_link import FallLink  # noqa: E402

error = 0


def check(name: str, condition: bool, info: str = "") -> None:
    global error
    if condition:
        print(f"  ok    {name}")
    else:
        error += 1
        print(f"  FEHLER {name} {info}")


class Detector:
    """Fake detector: answers GET /api/v1/fall and records POSTs."""

    def __init__(self):
        self.alert = None
        self.down = False
        self.posts = []

    def __call__(self, method, url, body):
        if self.down:
            raise urllib.error.URLError("timed out")
        if method == "POST":
            self.posts.append((url, body))
            return {}
        return {"fall_detected": self.alert is not None, "active_alert": self.alert,
                "current_confidence": 0.9 if self.alert else 0.05, "activity": "walking",
                "class_probs": {"walking": 0.8}, "warmed_up": True, "threshold": 0.6}


def make(tmp, detector, check_result=None, mock=False, clock=None):
    started, alerts = [], []
    results = list(check_result) if isinstance(check_result, list) else None

    def start(x, y):
        started.append((x, y))
        if results is not None:
            return results.pop(0) if results else None
        return check_result

    async def report(msg):
        alerts.append(msg)

    link = FallLink(start, report, mock=mock, state_path=pathlib.Path(tmp) / "sturz.json",
                    fetch=detector, **({"clock": clock} if clock else {}))
    return link, started, alerts


async def main():
    with tempfile.TemporaryDirectory() as tmp:
        det = Detector()
        link, started, alerts = make(tmp, det)
        check("settings: bad url refused", link.configure({"url": "10.0.0.1"}) is not None)
        check("settings: bad room refused", link.configure({"raum": {"x": "a", "y": 1}}) is not None)
        check("arm without room refused", link.arm(True) is not None and not link.armed)
        check("settings: accepted",
              link.configure({"url": "http://10.42.0.80:8080/", "raum": {"name": "Küche", "x": 2, "y": -1}}) is None)
        check("settings: trailing slash dropped", link.url == "http://10.42.0.80:8080", link.url)
        saved = json.loads((pathlib.Path(tmp) / "sturz.json").read_text(encoding="utf-8"))
        check("settings: saved", saved["raum"]["name"] == "Küche" and saved["url"] == link.url, str(saved))
        again, _, _ = make(tmp, det)
        check("settings: read back, watch off after restart",
              again.room == link.room and again.url == link.url and not again.armed)

        # an alarm latched from before the start is old news
        det.alert = {"id": 1, "confidence": 0.8}
        await link.poll()
        check("old alarm at first poll ignored", not started and not alerts and link.connected)
        det.alert = None
        await link.poll()

        check("arm with room", link.arm(True) is None and link.armed)
        det.alert = {"id": 2, "confidence": 0.91}
        await link.poll()
        await link.poll()
        check("alarm: check started once at the room", started == [(2.0, -1.0)], str(started))
        check("alarm: acknowledged",
              det.posts and det.posts[-1][0].endswith("/acknowledge") and det.posts[-1][1]["event_id"] == 2,
              str(det.posts))
        check("alarm: emergency alert with the room",
              alerts and alerts[-1]["level"] == "emergency" and "Küche" in alerts[-1]["text"], str(alerts))
        check("alarm: event kept", link.events[0]["reaktion"] == "Healthbot fährt hin")
        marks = link.status()["alarm_marken"]
        check("chart: one mark for the alarm, none for the old one",
              len(marks) == 1 and marks[0][1] == 0.91 and marks[0][2] is False and marks[0][0] <= 0, str(marks))
        check("brief: alarm and room", link.brief()["alarm"] and link.brief()["raum"] == "Küche")

        # alarm while the watch is off
        link.arm(False)
        det.alert = {"id": 3, "confidence": 0.7}
        await link.poll()
        check("watch off: no drive, warning", len(started) == 1 and alerts[-1]["level"] == "warning")
        check("chart: alarm marked with the watch off", len(link.status()["alarm_marken"]) == 2)

        # a check that refuses
        link2, started2, alerts2 = make(tmp, det, check_result="Keine Karte geladen")
        await link2.poll()  # first poll: alarm 3 is old
        det.alert = None
        await link2.poll()
        link2.arm(True)
        det.alert = {"id": 4, "confidence": 0.7}
        posts = len(det.posts)
        await link2.poll()
        check("check refused: warning with the reason, no ack",
              started2 and alerts2[-1]["level"] == "warning" and "Keine Karte" in alerts2[-1]["text"]
              and len(det.posts) == posts, str(alerts2))

        # healthbot busy at first: tried again after FALL_LINK_RETRY_S, warned once
        now = [1000.0]
        link4, started4, alerts4 = make(tmp, det, check_result=["Healthbot prüft schon", "Healthbot prüft schon"],
                                        clock=lambda: now[0])
        det.alert = None
        await link4.poll()
        link4.arm(True)
        det.alert = {"id": 40, "confidence": 0.8}
        await link4.poll()
        await link4.poll()
        check("busy: warned once, not tried again at once", len(started4) == 1 and len(alerts4) == 1, str(alerts4))
        now[0] += config.FALL_LINK_RETRY_S + 0.1
        await link4.poll()
        check("busy: tried again quietly", len(started4) == 2 and len(alerts4) == 1, str(alerts4))
        now[0] += config.FALL_LINK_RETRY_S + 0.1
        await link4.poll()
        check("busy: drives once the healthbot is free",
              len(started4) == 3 and alerts4[-1]["level"] == "emergency"
              and det.posts[-1][1]["event_id"] == 40 and len(link4.events) == 1
              and link4.events[0]["reaktion"] == "Healthbot fährt hin", str(list(link4.events)))
        now[0] += config.FALL_LINK_RETRY_S + 0.1
        await link4.poll()
        check("busy: handled alarm not started again", len(started4) == 3)

        # arming while an alarm is latched does not drive off
        link3, started3, _ = make(tmp, det)
        det.alert = None
        await link3.poll()
        det.alert = {"id": 5}
        link3.data = det("GET", "", None)
        link3.arm(True)
        await link3.poll()
        check("alarm latched before arming ignored", not started3 and link3.ignored_alarm)

        # detector gone
        det.down = True
        await link.poll()
        check("unreachable: reported, nothing raised", not link.connected and "erreichbar" in (link.error or ""))
        det.down = False
        await link.poll()
        check("reachable again", link.connected and link.error is None)
        check("status: curve and classes", len(link.status()["verlauf"]) >= 3 and link.status()["klassen"])

    # simulation
    with tempfile.TemporaryDirectory() as tmp:
        link, started, alerts = make(tmp, None, mock=True)
        link.configure({"raum": {"name": "Wohnzimmer", "x": 1, "y": 1}})
        await link.poll()
        check("simulation: quiet values", link.simulated and link.connected and not link.brief()["alarm"])
        link.arm(True)
        check("simulation: test fall accepted", await link.test_alert() is None)
        await link.poll()
        check("simulation: test fall drives to the room", started == [(1.0, 1.0)], str(started))
        marks = link.status()["alarm_marken"]
        check("simulation: test fall marked as test", len(marks) == 1 and marks[0][2] is True, str(marks))
        await link.poll()
        check("simulation: acknowledged, alarm gone", not link.brief()["alarm"])

    # no url on the robot: nothing to do, test refused
    with tempfile.TemporaryDirectory() as tmp:
        link, _, _ = make(tmp, None)
        await link.poll()
        check("no url: not connected, test refused", not link.connected and await link.test_alert())


asyncio.run(main())
print()
print("all cases pass" if not error else f"{error} error(s)")
sys.exit(1 if error else 0)
