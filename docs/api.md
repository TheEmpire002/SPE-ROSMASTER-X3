# Robot API

Everything you need to connect your own user interface, autonomy block or
script to the robot, without reading the server code.

The robot offers two channels:

| Channel       | Address                   | Used for                                             |
| ------------- | ------------------------- | ---------------------------------------------------- |
| **WebSocket** | `ws://<Pi-IP>:8000/ws`    | Driving, homing, settings; live state from the robot |
| **HTTP**      | `http://<Pi-IP>:8000/...` | Camera image, lidar scan, diagnostics                |

`hostname -I` on the Pi shows the IP. Port 8000 is the default
(`--port` at startup, `PORT` in `config.py`).

There is no authentication: anyone on the same Wi-Fi can control the robot.
HTTP endpoints allow all origins via CORS, so a browser app does not have to
be served by the robot.

---

## Rules you need to know

These five points determine the behavior. Overlook them and you will wonder
why the robot keeps stopping.

1. **Repeat drive commands continuously.** If no `drive` arrives for
   `COMMAND_TIMEOUT_S` (0.5 s), the robot stops on its own. This is the
   dead man's switch for Wi-Fi dropouts and crashed apps. The web app
   sends at **10 Hz**, and that is also the recommendation. A single
   `drive` therefore moves the robot only for a moment.
   Multiple clients: whoever is currently steering (a `drive` other than 0)
   has priority. Zeros from other connections only count again
   `DRIVE_PRIORITY_S` (0.5 s) after that client's last real command;
   otherwise the idle zeros of a second open app would slow it down.
   `stop` always works, from any connection.
2. **Last client gone means stop.** When the last WebSocket connection
   closes, the robot stops and cancels any homing in progress.
3. **The server limits, not the client.** Every command is clamped to the
   values from the `limits` message. Physically the chassis only manages
   about 1 m/s anyway.
4. **Collision avoidance can intervene.** When it is enabled, the drive
   guard checks whether the robot's footprint would touch anything with
   this command. It then brakes smoothly so that the robot, accounting for
   reaction time and braking distance, stops in time, and finally blocks
   the motion. Driving away and turning without any corner hitting
   something remain allowed. `distance` is measured forward from the lidar
   center; all around, the robot's edge keeps `distance - ROBOT_FRONT_M`
   of clearance. What the robot actually executes is in the `state`
   message, not necessarily what you sent. Autonomous drives (explore,
   mapping drive, homing, interaction, precise drive commands) are always
   checked by the drive guard, with `GUARD_MARGIN_M`, and they do not move
   without a fresh lidar scan.
5. **All clients are equal.** There is no control ownership. If two clients
   drive at the same time, the most recent command wins. State and
   messages go to everyone.

---

## Conventions

The same everywhere, for drive commands, position and lidar:

| Quantity          | Unit           | Direction                                                                       |
| ----------------- | -------------- | ------------------------------------------------------------------------------- |
| `vx`              | m/s            | forward positive                                                                |
| `vy`              | m/s            | **left** positive (mecanum: strafe sideways without turning)                    |
| `omega`           | rad/s          | counterclockwise positive (= turn left)                                         |
| Lidar angle       | degrees, 0–360 | 0° = front (camera), 90° = left, 180° = rear, 270° = right                      |
| Lidar distance    | meters         | only 0.15–8 m, everything else is already discarded                             |
| Position `x`, `y` | meters         | relative to the start point: `x` in the heading at start, `y` to the left of it |
| Position `winkel` | **degrees**    | counterclockwise, 0 = heading at start                                          |

The start point is where the server was started or where `set_home` was
last sent.

---

## Quick start

### Python: drive one meter forward, then query the lidar

```python
import asyncio, json, urllib.request
import websockets  # pip install websockets

ROBOT = "192.168.1.50:8000"   # enter the Pi's IP

async def main():
    async with websockets.connect(f"ws://{ROBOT}/ws") as ws:
        limits = json.loads(await ws.recv())          # always the first message
        print("Limits:", limits)

        # 0.2 m/s for 5 s = 1 m. Repeat at 10 Hz, otherwise the watchdog kicks in.
        for _ in range(50):
            await ws.send(json.dumps({"type": "drive", "vx": 0.2, "vy": 0, "omega": 0}))
            await asyncio.sleep(0.1)
        await ws.send(json.dumps({"type": "stop"}))

asyncio.run(main())

scan = json.load(urllib.request.urlopen(f"http://{ROBOT}/lidar/scan"))
front = [m for deg, m in scan["punkte"] if deg < 15 or deg > 345]
print("Nearest obstacle in front:", min(front) if front else "nothing", "m")
```

### Browser (JavaScript)

```js
const ROBOT = "192.168.1.50:8000";
const ws = new WebSocket(`ws://${ROBOT}/ws`);

ws.onmessage = (e) => {
  const msg = JSON.parse(e.data);
  if (msg.type === "state") console.log("Position", msg.pose);
  if (msg.type === "alert") console.log(msg.level, msg.text);
};

// Driving: send at a steady rate for as long as the robot should move.
let motion = { vx: 0, vy: 0, omega: 0 };
setInterval(() => {
  if (ws.readyState === WebSocket.OPEN)
    ws.send(JSON.stringify({ type: "drive", ...motion }));
}, 100);

// Camera image: simply embed as <img>.
// <img src="http://192.168.1.50:8000/camera/stream">
```

### Command line

```bash
curl http://<IP>:8000/lidar/scan
curl http://<IP>:8000/lidar/status
curl -o image.jpg http://<IP>:8000/camera/snapshot
```

FastAPI provides an automatically generated overview of all HTTP endpoints
(without WebSocket) at `http://<IP>:8000/docs`.

---

## WebSocket `/ws`

All messages are JSON objects with a `type` field. The binding contract is
in
[`robot/src/rosmaster_assist/protocol.py`](../robot/src/rosmaster_assist/protocol.py),
the handling in `_handle()` in
[`api/server.py`](../robot/src/rosmaster_assist/api/server.py).

### Sequence on connect

Right after connecting, the robot sends on its own, in this order:

1. `limits`
2. `collision` (current setting)
3. then `state` every 0.5 s, plus `alert`, `vitals` and `collision` as needed

### To the robot

| `type`              | Fields                                                                                                          | Effect                                                                                                                                                                                                                                                                                            | Response                                                                                                                                                       |
| ------------------- | --------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `drive`             | `vx`, `vy`, `omega` (numbers, missing = 0)                                                                      | Drive. See rules 1, 3, 4. Cancels a running homing as soon as a value is ≠ 0; zero commands are ignored during homing.                                                                                                                                                                            | none; `error` for invalid values                                                                                                                               |
| `stop`              | –                                                                                                               | Stop immediately; cancel homing, autonomous driving and interaction.                                                                                                                                                                                                                              | none                                                                                                                                                           |
| `explore`           | –                                                                                                               | Start autonomous driving (see below). Needs the lidar; cancels homing.                                                                                                                                                                                                                            | `alert` to all; without lidar `alert` (warning)                                                                                                                |
| `explore_stop`      | –                                                                                                               | End autonomous driving and stop.                                                                                                                                                                                                                                                                  | `alert` to all                                                                                                                                                 |
| `move`              | `richtung`: `"vor"` (forward) / `"zurueck"` (back) / `"links"` (left) / `"rechts"` (right), `meter` (0 < m ≤ 5) | Drive exactly this far; left/right strafes sideways (see "Precise drive commands in detail"). Needs the lidar; cancels homing, autonomous driving and interaction. Cancel with `stop` or a drive input ≠ 0.                                                                                       | `alert` to all, at the end an `alert` with the result (warning if not achieved); otherwise `alert` (warning)                                                   |
| `turn`              | `grad` (+ = left, − = right, magnitude 1–720)                                                                   | Turn on the spot by exactly this angle (degrees). Otherwise like `move`.                                                                                                                                                                                                                          | like `move`                                                                                                                                                    |
| `home`              | –                                                                                                               | Drive back to the start point autonomously (see below). With a map and a confident pose in it: along a planned path to the map's origin.                                                                                                                                                          | `alert` to all                                                                                                                                                 |
| `home_cancel`       | –                                                                                                               | Cancel homing and stop.                                                                                                                                                                                                                                                                           | `alert` to all                                                                                                                                                 |
| `goto`              | `x`, `y` (m in the map frame), `winkel` (degrees, optional: heading at the goal)                                | Drive to this point of the map, along a planned path around walls (new 04.11., see "Using the map" under Mapping). Needs a map and a confident pose in it; cancels other drives. Technically runs as homing with a goal: `state.homing` is `true`; `stop`, `home_cancel` and drive inputs end it. | `alert` to all; without map/pose `alert` (warning) with reason                                                                                                 |
| `goto_cancel`       | –                                                                                                               | Cancel the goal drive and stop (like `home_cancel`).                                                                                                                                                                                                                                              | –                                                                                                                                                              |
| `map_pose`          | `x`, `y` (m), `winkel` (degrees, optional)                                                                      | "I am here": localization searches for the robot's pose around this point (narrower with `winkel`). For the case where it does not find itself after loading a map.                                                                                                                               | `alert` (info); without map `alert` (warning)                                                                                                                  |
| `map_load`          | `name` (saved map)                                                                                              | Load a saved map to drive in it. Localization then searches for the pose at the map's origin. Not during mapping. With always-on mapping (new 05.11.) the loaded map becomes the main map and keeps growing; the pose is searched at its last saved pose first.                                   | `alert` (info/warning)                                                                                                                                         |
| `mission_start`     | –                                                                                                               | „Missionsstart hier“ (new 05.11.): the current pose becomes the anchor `mission` in the main map; the way back leads here. Needs a confident pose in the main map.                                                                                                                                | `alert` (info); otherwise `alert` (warning) with reason                                                                                                        |
| `return`            | `ziel`: `"mission"` (default) / `"home"`                                                                        | Drive back to the mission start (or the map's origin) along the trail driven (see "Way back" under Mapping). Runs as homing with a goal (`state.homing` is `true`, `state.karte.fahrt.art` is `"zurueck"`); cancel with `goto_cancel`, `stop` or a drive input.                                   | `alert` (info); otherwise `alert` (warning) with reason                                                                                                        |
| `map_live`          | `aktiv` (bool)                                                                                                  | Always-on mapping on/off. Off: the map stays as it is, the pose is still tracked. On: it confirms the pose first, then writes again.                                                                                                                                                              | `alert` (info/warning)                                                                                                                                         |
| `interaction_start` | –                                                                                                               | Interaction mode on: the robot waits for hand signals (see "Interaction in detail"). Needs lidar and pose detection; cancels homing and autonomous driving.                                                                                                                                       | `alert` to all; otherwise `alert` (warning)                                                                                                                    |
| `interaction_stop`  | –                                                                                                               | Interaction mode off and stop.                                                                                                                                                                                                                                                                    | `alert` to all                                                                                                                                                 |
| `follow`            | `ziel_id` (optional, number)                                                                                    | "Follow me" without a gesture. Turns interaction mode on if needed. It follows the person in view, the largest one if there are several. `ziel_id` (the `id` from `/interaktion/pose`) makes that person the starting target; the app no longer sends it since 04.11., an unknown ID is ignored.  | `alert` to all                                                                                                                                                 |
| `follow_pause`      | –                                                                                                               | Stop, the target stays remembered (new 03.11.). Only in `folgen`, `herkommen`, `weggehen`, `sucht`.                                                                                                                                                                                               | –                                                                                                                                                              |
| `follow_resume`     | –                                                                                                               | After `follow_pause`, continue to the same target.                                                                                                                                                                                                                                                | –                                                                                                                                                              |
| `follow_stop`       | –                                                                                                               | End following, stop, release the target; interaction mode stays on.                                                                                                                                                                                                                               | `alert` to all                                                                                                                                                 |
| `record_save`       | `notiz` (string, optional, at most 200 characters; a note)                                                      | Save the last minute of the drive recorder to a file (new 03.11., see "Drive recorder" under HTTP). Does not drive.                                                                                                                                                                               | `alert` (info) „Fahrt gespeichert: <name>“ (drive saved); when disabled `alert` (warning)                                                                      |
| `say`               | `text` (string, at most 300 characters), `vorrang` (bool, optional)                                             | Speak through the loudspeaker (see "Voice in detail"). `vorrang: true` (priority) interrupts the current sentence and clears the queue.                                                                                                                                                           | none; without `text` `error`, without loudspeaker/synthesis `alert` (warning)                                                                                  |
| `say_stop`          | –                                                                                                               | Go silent immediately, clear the queue.                                                                                                                                                                                                                                                           | none                                                                                                                                                           |
| `speech`            | `text` (string)                                                                                                 | Treat the text as if it had been spoken into the microphone (see "Speech commands in detail"). For trying things out without a microphone and in `--mock`.                                                                                                                                        | `alert` „Sprachbefehl: …“ to all if a command was recognized; otherwise `alert` (info) „Kein Befehl erkannt …“ (no command recognized); without `text` `error` |
| `set_home`          | –                                                                                                               | The current position becomes the new start point (0, 0, 0°), the lidar reference is re-recorded. With a map and a confident pose, the position also becomes the map's origin (and is remembered in its file).                                                                                     | `alert` to all                                                                                                                                                 |
| `collision`         | `enabled` (bool, optional), `distance` (m, optional)                                                            | Collision avoidance on/off, minimum distance. `distance` is clamped to 0.15–1.5 m.                                                                                                                                                                                                                | `collision` to all                                                                                                                                             |
| `health_check` | `x`, `y` (m in the odometry frame like homing; optional: both or neither); `rahmen` optional: `"odom"` (default) or `"karte"` (new 23.11.: x/y in the map frame, needs a confident map pose; drives by map and only checks a person within `HEALTH_AREA_RADIUS_M` of the point) | Healthbot check (new 05.11., see "Healthbot" under HTTP): drive to the spot, look at the person, address them, call for help if they do not answer. Without `x`/`y` it checks a person near the robot. **Drives, only on the floor.** Cancels homing, autonomous driving, interaction and precise drive commands. Any drive input ≠ 0, `stop`, `move`/`turn`, `explore`, `home`, `interaction_start` or a voice „Robi stopp“ cancels it. | `alert` to all; otherwise `alert` (warning) with reason |
| `health_stop` | – | Cancel the check, stop alarm music, stop. | none |
| `health_wache` | `an` (bool) | Watch: look out for a lying person on its own and then start a check. Does not drive off as long as nobody is seen. | none; `alert` (warning) if not possible |
| `sturz_wache` | `an` (bool) | Fall watch (new 03.12., see "Fall detection (wifi CSI)" under HTTP): on a new alarm of the fall detection pi the healthbot drives into the set room (map point) and checks. Needs a room. Off after every server start. | `alert` (info) to all; `alert` (warning) without a room |
| `beep`              | `ms` (int, default 100)                                                                                         | Buzzer.                                                                                                                                                                                                                                                                                           | none                                                                                                                                                           |
| `vitals`            | `bpm` (number/null), `motion` (bool/null)                                                                       | Readings from the ESP32, relayed to all.                                                                                                                                                                                                                                                          | `vitals` to all                                                                                                                                                |
| `box`               | `action`: `"open"` / `"close"`                                                                                  | Not built yet.                                                                                                                                                                                                                                                                                    | `alert` „Box ist noch nicht angebaut“ (box not attached yet)                                                                                                   |
| `camera_tilt`       | `winkel` (degrees, 0 = horizontal, + = up) or `schritt` (tilt by this much), and/or `auto` (`true`/`false`)     | Tilt the person camera (C270) with its servo (new 18.11., see "Camera tilt in detail"). `winkel`/`schritt` switch auto off.                                                                                                                                                                       | without servo `alert` (warning); without any field or with a non-number `error`                                                                                |
| `ping`              | –                                                                                                               | Check the connection.                                                                                                                                                                                                                                                                             | `pong`                                                                                                                                                         |

An unknown `type` returns `{"type": "error", "text": "Unbekannter Nachrichtentyp: …"}`.

### From the robot

**`limits`**: once on connect.

```json
{ "type": "limits", "max_vx": 1.0, "max_vy": 1.0, "max_omega": 3.0 }
```

These are the limits for manual control (`MAX_SPEED_*`). Following, exploring
and homing are additionally limited to `AUTONOMOUS_MAX_SPEED` (0.35 m/s) and
`AUTONOMOUS_MAX_OMEGA` (1.2 rad/s), halved when the battery is low.
In addition, the robot slows autonomous driving so that it can stop before
the nearest lidar point in the direction of travel; without fresh lidar data
it only turns.

**`state`**: every 0.5 s to all clients.

```json
{
  "type": "state",
  "driver": "rosmaster",
  "connected": true,
  "homing": false,
  "vx": 0.2,
  "vy": 0.0,
  "omega": 0.0,
  "pose": { "x": 1.234, "y": -0.05, "winkel": 12.5, "gemessen": true },
  "collision": {
    "enabled": false,
    "distance": 0.35,
    "verfuegbar": true,
    "blockiert": false
  },
  "autonomie": {
    "aktiv": false,
    "verfuegbar": true,
    "zustand": null,
    "...": "siehe unten"
  },
  "interaktion": {
    "aktiv": false,
    "verfuegbar": true,
    "modus": null,
    "...": "siehe unten"
  },
  "stimme": { "verfuegbar": true, "spricht": false, "text": "Ich bin bereit." },
  "sprache": {
    "verfuegbar": true,
    "geweckt": false,
    "gehoert": "robi folgen",
    "befehl": "folgen"
  },
  "karte": {
    "name": "hauptkarte",
    "live": false,
    "pose": { "x": 2.1, "y": -0.4, "winkel": 87.0 },
    "sicher": true,
    "text": "Lage in der Karte bekannt",
    "fahrt": {
      "aktiv": true,
      "art": "ziel",
      "ziel": [3.5, -1.0],
      "rest_m": 2.4,
      "grund": null,
      "wartet": null
    },
    "kartieren": { "aktiv": true, "zustand": "integriert", "grund": null },
    "mission": [0.4, 1.2, 1.571],
    "spur_m": 6.3
  }
}
```

| Field                  | Meaning                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ---------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `driver`               | `"rosmaster"` = real motors, `"mock"` = simulation                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| `connected`            | Connection to the motor board is up. `false` after a USB dropout; the server reconnects on its own.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| `homing`               | Homing is running                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| `vx`, `vy`, `omega`    | what the robot is **currently executing**, after limiting and collision avoidance. Since the acceleration ramp in the watchdog (29.10.), the value rises gradually after a drive command (`RAMP_*` in `config.py`, can be turned off and adjusted under Settings → „Fahren & Motoren“); a stop takes effect immediately.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| `pose`                 | estimated position, see Conventions. `gemessen: false` (not measured) means: computed from the commands only, considerably less accurate.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| `collision.verfuegbar` | whether a lidar is present that can see obstacles (available)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| `collision.blockiert`  | collision avoidance is currently holding back a motion (blocked)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| `autonomie`            | autonomous driving and detected obstacles, see "Autonomous driving in detail"                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| `interaktion`          | interaction mode (hand signals, following), see "Interaction in detail". Missing on older servers.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| `stimme`               | voice output: `verfuegbar` (sound comes out), `spricht` (speaking a sentence right now), `text` (last sentence spoken, or `null`). See "Voice in detail". Missing on older servers.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| `sprache`              | speech commands: `verfuegbar` (microphone and model ready), `geweckt` (awake: „Robi“ was just said on its own, the next sentence needs no name), `gehoert` (last sentence understood, or `null`), `befehl` (recognized command, for a few seconds, otherwise `null`), `pause` (why the microphone is deliberately closed right now, e.g. „Mapping läuft“; then `verfuegbar` is `false`, otherwise `null`). See "Speech commands in detail". Missing on older servers.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `healthbot` | Healthbot short form (new 05.11.): `aktiv`, `zustand` (state: `bereit`, `anfahrt`, `gesamtbild`, `ansprechen`, `nachfrage`, `hilfe`, `hilfe_suchen`, `hinfuehren`, `ansprechbar`, `unauffaellig`, `keine_person`, `abgebrochen`), `schritt` (current step as text), `alarm`, `wache` (watch on). Everything else in `GET /healthbot/status`. Missing on older servers. |
| `sturz`                | Fall detection link (new 03.12.), always present: `aktiv` (fall watch on), `verbunden` (detector answers), `raum` (name or null), `alarm` (detector has a latched alarm), `konfidenz` (current fall probability 0–1), `aktivitaet` (detector class: `empty`/`still`/`walking`/`movement`/`sitting`/`lying`/`fall`), `letzter` (`{id, zeit, reaktion}` of the last alarm or null). Details under `GET /sturz/status`. |
| `kamera_neigung`       | Tilt servo of the person camera (new 18.11.), only present when `CAMERA_TILT_ENABLED`: `verfuegbar`, `winkel` (current tilt, degrees, + = up), `ziel` (where it is moving to), `auto`, `min`/`max` (range), `verfolgt` (auto is keeping a person in the frame right now).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| `karte`                | Only present when a map exists (new 04.11.): `name` (saved map, `null` for the live map during mapping), `live`, `pose` (pose **in the map frame**, not to be confused with `pose` above in the odometry frame; `null` while unknown), `sicher` (confident; `goto` only works then), `text`, `fahrt` (running or last map-based drive: `art` (kind) `"heim"` (home) / `"ziel"` (goal) / `"zurueck"` (way back, new 05.11.), `ziel` (goal), `rest_m` (remaining distance), `grund` (reason), `wartet` (new 05.11.: „wartet auf Ortung“ while it stands and searches for its pose, otherwise `null`), `vermutet` (new 05.11.: `true` while it follows a guessed path through the unknown, see "Guessed paths")). New 05.11.: `kartieren` (always-on mapping: `aktiv`, `zustand` `"integriert"` (writing) / `"bestaetigt"` (confirming the pose) / `"eingefroren"` (frozen, the map does not change) / `"pausiert"` (paused) / `"start"` (no map yet, founding one at standstill) / `"aus"` (off), `grund` (German reason); `null` when switched off), `mission` (anchor `[x, y, radians]` or `null`), `spur_m` (trail length in m since the mission start, else in total). See "Using the map" under Mapping. |

**`collision`**: on connect and after every change, fields as in
`state.collision`.

**`alert`**: messages for humans.

```json
{
  "type": "alert",
  "level": "warning",
  "text": "Hindernis in 0.31 m -- Fahrt gesperrt"
}
```

`level` is `"info"`, `"warning"` or `"emergency"`. `emergency` comes from
the healthbot when a person needs help: „Healthbot: Person in 3.18 braucht
Hilfe – …“ with the room or corridor labelled on `/map` at the person, else
„Person bei (x, y)“ with map coordinates (changed 10.12.). The text is meant
for display, not for parsing. To react to an event, read the fields in
`state` instead (for example, `homing` switches to `false` when homing
ends).

**`vitals`**: relayed ESP data: `{"type": "vitals", "bpm": 72, "motion": true}`

**`error`**: response to an unusable message: `{"type": "error", "text": "…"}`

**`pong`**: response to `ping`.

### Homing in detail

`home` drives straight to the start point. Thanks to the mecanum wheels the
robot does not need to turn for this. The values are in `config.py`:

- speed `HOME_SPEED` (0.25 m/s), slower from 0.4 m before the goal
- arrived when closer than `HOME_TOLERANCE_M` (0.12 m)
- gives up after `HOME_TIMEOUT_S` (60 s)
- **drives around obstacles** (new 03.11., F3): if something is in the way
  to the start point, it slides diagonally past it (up to 75° off the goal
  direction, centered in doorways) and then returns to the connecting line.
  Without a map, i.e. around individual obstacles, not through mazes. If
  there is no room anywhere for 3 s, it stops: „Hindernis in 0.40 m, noch
  3.00 m bis zum Startpunkt“ or „kein Weg frei, …“
- **if it is lifted**, it aborts („hochgehoben -- Position stimmt nicht
  mehr“): dead reckoning knows nothing about being carried
- without a fresh lidar scan it stops, as before, as soon as something is
  closer than 0.45 m in the direction of travel
- ends with an `alert` „Heimfahrt: …“ and `state.homing = false`

**With a map (new 04.11.):** if a map is loaded and `state.karte.sicher`
is set, `home` no longer drives in a straight line but along a planned path
to the **map's origin** (where mapping began, or where `set_home` was last
pressed) -- through doors, into other rooms. The same drive is behind
`goto`. Differences from the drive without a map:

- speed `NAV_DRIVE_SPEED` (0.25 m/s), turns slowly into the direction of
  travel, at the goal into the requested heading if one was given
- arrived at `NAV_GOAL_TOLERANCE_M` (0.15 m)
- if something the map does not know is in the way, it slides past as
  above; if that does not work for `NAV_BLOCKED_S` (3 s), it marks the spot
  as a wall for 60 s and plans around it (at most 5 times)
- if it loses its pose in the map for more than 4 s, or is lifted, it stops
  (`alert` „… Lage in der Karte verloren“)
- time limit based on path length (12 s per meter, at least 60 s)
- ends with `alert` „Heimfahrt: …“ or „Fahrt zum Ziel: …“

### Autonomous driving in detail

`explore` starts test 1: the robot drives randomly through the room and
avoids everything the lidar sees. Values in `config.py` (`EXPLORE_*`):

- straight ahead at `EXPLORE_SPEED` (0.2 m/s), slower from 0.9 m before an
  obstacle; slides sideways away from nearby walls
- "free" means a 40 cm wide corridor (`EXPLORE_HALF_WIDTH_M`), not a cone
  -- so it does not squeeze into gaps narrower than itself
- below `EXPLORE_STOP_M` (0.4 m) in front: stop and turn toward the most
  open direction. The turn is controlled by the measured angle from the
  board's turn rate (since 03.11.); it stops `EXPLORE_TURN_LEAD_DEG`
  (8°) before the target because it coasts. A time limit
  (`EXPLORE_TURN_TIME_FACTOR`) catches hangs. Only without a measurement
  does it turn by time as before (`EXPLORE_TURN_FACTOR`). Afterwards it
  waits for a fresh scan instead of continuing on the old picture.
- points closer than `EXPLORE_NEAR_M`: it first waits `EXPLORE_NEAR_WAIT_S`
  (3 s), because often a person has stepped up. If it is still not clear,
  it **unsticks itself** (state `befreit sich`): slowly sideways or
  backward toward the most open direction, without turning, so the rear
  does not swing out.
- **Stuck detection:** if it is commanded to drive but the board reports
  hardly any speed, or the lidar picture all around does not change over
  `EXPLORE_STUCK_S` (1.5 s), it unsticks itself the same way.
- **Depth camera (since 04.11.):** while exploring, mapping and (since
  01.12., `NAV_USE_DEPTH`) on every drive to a goal or home, including the
  healthbot's drives, the depth channel of the Orbbec Astra runs as well
  (following and interaction still drive on the lidar and the drive guard). Anything standing between 4 and
  40 cm above the floor (chair legs, table edges, boxes below the lidar
  plane) becomes obstacle points. The Astra only measures from ~0.6 m.
  Therefore an **obstacle memory** remembers the points and updates them
  with the robot's own motion until it has passed (`DEPTH_MEMORY_S`, 30 s).
  Avoidance, mapping drive, the detour and path follower of drives to a
  goal or home, and the drive guard see them like lidar points.
  Without the camera or in the simulation, only this addition is missing.
- **Progress watch (since 04.11., both modes):** every 0.5 s it compares
  the motion the watchdog sent to the motors over the last ~2 s with the
  motion actually driven according to lidar matching (ICP). If less than
  30 % arrived (`PROGRESS_SHARE`), it is stuck. It then places a **phantom
  obstacle** at that spot (expires after `PROGRESS_PHANTOM_S`, 30 s) and
  unsticks itself away from the obstacle. If the surroundings are ambiguous
  for matching (long corridor), it makes no judgment.
- **Stuck on a drive to a goal or home (since 01.12.):** the same progress
  watch runs there. After `NAV_STUCK_VERDICTS` (2) verdicts in a row, about
  4 s without progress, it places the phantom, backs off ~30 cm
  (`NAV_UNSTICK_S`, `NAV_UNSTICK_SPEED`) diagonally to the side where there
  is room, alternating sides, and tries another way: by map it marks the
  spot as blocked and plans around it, without a map the detour picks
  another direction; if the detour then finds no way it moves aside again.
  After `NAV_STUCK_MAX_TRIES` (6) tries the drive ends with „festgefahren“.
- Only after `EXPLORE_UNSTICK_MAX` (3) consecutive failed unstick attempts
  does the drive end with „festgefahren“ (stuck). During mapping the
  attempts are reset when none was needed for `PROGRESS_RECOVERED_S` (15 s).
- **Detours in arcs (since 03.11., F2):** in front of an obstacle it
  simulates possible arcs (turn rate, some sideways sliding) a little more
  than a second ahead and takes the best one where its outline keeps
  clearance everywhere. Afterwards it steers back onto the old course. Only
  when no safe arc fits does it stop and turn.
- **Doors and gaps:** when turning, it picks the middle of an open area
  instead of a direction just past the frame.
- **Short-term memory:** points that slip out of the field of view while
  driving past (e.g. a door frame beside it) are kept for a few seconds
  (`AVOID_MEMORY_S`).
- every 4–10 s it turns off randomly so it does not always follow the same
  track -- but not while something is closer than `AVOID_NARROW_M` (0.45 m)
  (door, narrow passage): first get through
- **Lifted** (state `hochgehoben`): if the lidar picture all around changes
  at once (tilted, carried), it stops. Once it stands still again, it starts
  over and forgets memory and course. No alarm; the drive continues.
- if a **person** stands up to 1 m in front of it, it waits
  `EXPLORE_PERSON_WAIT_S` (2 s) before avoiding
- if the lidar delivers nothing for more than 3 s, the drive ends
- any drive input ≠ 0, `stop`, `home`, `set_home` or the disconnection of
  the last client ends it. Zero commands from the app are ignored.
- ends with `alert` „Autonomes Fahren beendet: …“ and `autonomie.aktiv = false`

Obstacles are detected even without a running drive (up to 3 m) and roughly
classified: `Wand` (wall), `Stuhl` (chair: thin legs close together),
`Tisch` (table: thin legs 0.6–1.8 m apart), `Mensch` (person: two thick legs
or a camera hit), `Bein (Mensch?)` (leg, person?), `Bein (Stuhl/Tisch?)`
(leg, chair/table?), `Objekt` (object). This is a rule of thumb on a single
lidar plane, not object recognition.

If OpenCV is installed, the person camera (Logitech C270, see
[Camera](#camera)) looks for people during the drive. Lidar obstacles in their direction are then labeled
`Mensch` with `quelle: "Kamera+Lidar"`. Without OpenCV everything else keeps working.
Since 23.11. the boxes come from the pose detection on the Hailo when it works
(YOLOv8-Pose, no CPU load for the detection); otherwise, or with
`PERSON_DETECT_BACKEND = "hog"`, the OpenCV HOG detector runs on the CPU
(2 frames/s). The boxes have the same format either way.

`state.autonomie`:

```json
{
  "aktiv": true,
  "verfuegbar": true,
  "zustand": "faehrt",
  "text": "frei: 1.8 m",
  "frei_vorn": 1.83,
  "dauer_s": 42,
  "ausweichen": 5,
  "menschen": 1,
  "befreien": 0,
  "tiefe": 14,
  "festgefahren": 0,
  "grund": null,
  "hindernisse": [
    {
      "art": "Stuhl",
      "winkel": 31.5,
      "abstand": 0.84,
      "breite": 0.41,
      "x": 0.71,
      "y": 0.44,
      "quelle": "Lidar"
    }
  ],
  "personen": [{ "x1": 0.41, "y1": 0.1, "x2": 0.62, "y2": 0.95, "score": 1.2 }],
  "personenerkennung": {
    "verfuegbar": true,
    "aktiv": true,
    "fehler": null,
    "kamera": "personen",
    "verfahren": "hailo",
    "letzte_erkennung_vor_s": 0.3
  }
}
```

| Field                                | Meaning                                                                                                                                                                                                                                                                    |
| ------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `aktiv`                              | an autonomous drive is running (active)                                                                                                                                                                                                                                    |
| `verfuegbar`                         | lidar present, `explore` possible (available)                                                                                                                                                                                                                              |
| `modus`                              | `zufall` (random, `explore`) or `karte` (mapping drive, see [Mapping](#mapping-slam)); `null` when off                                                                                                                                                                     |
| `kartierfahrt`                       | only in mode `karte`: `{"schritt", "text", "randweg_m", "bahnen"}` (step, text, wall-follow distance in m, lanes)                                                                                                                                                          |
| `zustand`                            | state: `faehrt` (driving), `dreht` (turning), `wartet` (waiting), `wartet auf Mensch` (waiting for person), `wartet auf Lidar` (waiting for lidar), `befreit sich` (unsticking, new 03.11.), `hochgehoben` (lifted, new 03.11., F2), `kartiert` (mapping); `null` when off |
| `text`                               | explanation for display                                                                                                                                                                                                                                                    |
| `frei_vorn`                          | free distance in the corridor in front of the robot (m)                                                                                                                                                                                                                    |
| `dauer_s`                            | duration of the current drive (s)                                                                                                                                                                                                                                          |
| `ausweichen`, `menschen`, `befreien` | counters for this drive: avoidance maneuvers, people encountered, unstick attempts (`befreien` new 03.11., missing on older servers)                                                                                                                                       |
| `tiefe`                              | points in the obstacle memory (depth camera and phantoms); `null` without depth camera (new 04.11.)                                                                                                                                                                        |
| `festgefahren`                       | how often the progress watch detected being stuck during this drive (new 04.11.)                                                                                                                                                                                           |
| `grund`                              | why the last drive ended (reason)                                                                                                                                                                                                                                          |
| `hindernisse`                        | the 12 nearest obstacles, nearest first. `art` (kind), `winkel` in degrees as for the lidar, `abstand` (distance, m), `breite` (width, m), `x`/`y` center in robot coordinates (m), `quelle` (source)                                                                      |
| `personen`                           | person boxes in the person camera image, relative to the image size (0..1)                                                                                                                                                                                                 |
| `personenerkennung` | whether camera person detection works; `fehler` (error) e.g. „opencv fehlt“; `kamera`: which camera image the boxes refer to (name as in `/cameras`); `verfahren` (method, new 23.11.): `hailo` (pose boxes), `hog` (CPU fallback) or `null` (none available) |
| `objekterkennung` | camera object detection (new 23.11.), see "Object detection": `verfuegbar`, `aktiv`, `fehler`, `kamera`, `modell`, `rechenzeit_ms`, `letzte_erkennung_vor_s`, `anzahl` |

### Interaction in detail

`interaction_start` turns interaction mode on. The robot then stands still
and waits for a hand signal in front of the camera (mode `bereit`, ready).
The body keypoints are computed by the Hailo chip (YOLOv8-Pose); it only
works while the mode is on. **Use only on the floor.**

**Soft start:** after switching on, only pose detection warms up for
`INTERACTION_STARTUP_S` (5 s); the robot stands still and stays silent
(`text`: „startet …“). Then it says the start sentence (e.g.
„Jetzt folge ich dir.“) and only starts moving once the sentence is
finished. Commands during this time (follow, stop …) apply afterwards.
Reason: pose detection, speaking and motors at the same time made the USB
power supply collapse.

| Hand signal | How                                          | Mode afterwards                                                                      |
| ----------- | -------------------------------------------- | ------------------------------------------------------------------------------------ |
| Follow      | hold one arm above your head (1 s)           | `folgen` (following): stays `FOLLOW_DISTANCE_M` (1.0 m) behind the person            |
| Stop        | hold both hands above your shoulders (0.4 s) | `bereit` (ready): stops immediately                                                  |
| Come here   | wave up and down in front of your body       | `herkommen` (come here): approaches to `COME_HERE_DISTANCE_M` (0.7 m), then `bereit` |
| Go away     | swipe your hand sideways                     | `weggehen` (go away): `GO_AWAY_DISTANCE_M` (1.0 m) backward, then `bereit`           |

- The direction to the person comes from the camera, the distance from the
  lidar (the person's cluster in that direction; a chair in front does not
  count).
- If it loses the person while following for longer than `FOLLOW_LOST_S`
  (2 s), it searches by turning (mode `sucht`, searching): turn for
  `FOLLOW_SEARCH_TURN_S`, hold still for `FOLLOW_SEARCH_PAUSE_S` (the image
  blurs while turning). It searches until it sees someone again; with
  `FOLLOW_SEARCH_S` > 0 it gives up after that many seconds.
- Safety as for autonomous driving: forward only with a free driving lane,
  backward only with free space behind, without fresh lidar data it stands
  still. `herkommen` and `weggehen` end after at most
  `INTERACTION_BEHAVIOR_MAX_S` (20 s).
- Any drive input ≠ 0, `stop`, `explore`, `home`, `set_home` or the
  disconnection of the last client ends the mode. Zero commands from the app
  are ignored.
- Recognized gestures and mode changes arrive as `alert` (info), the end as
  „Interaktion beendet: …“.

`state.interaktion`:

```json
{
  "aktiv": true,
  "verfuegbar": true,
  "modus": "folgen",
  "text": "hält Abstand (1.20 m)",
  "person": { "winkel": -8.5, "abstand": 1.2 },
  "personen": 1,
  "geste": "folgen",
  "grund": null,
  "pausiert": false,
  "ziel": { "zustand": "following", "id": 3, "sicherheit": 1.0, "grund": null }
}
```

| Field        | Meaning                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `aktiv`      | interaction mode is on (active)                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| `verfuegbar` | lidar and pose detection present, `interaction_start` possible (available)                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| `modus`      | `bereit` (ready), `folgen` (following), `herkommen` (coming here), `weggehen` (going away), `sucht` (searching); `null` when off                                                                                                                                                                                                                                                                                                                                                                            |
| `text`       | explanation for display; while following, coming here and going away, new (03.11., F3) e.g. „umfährt Hindernis (links, 0.62 m)“ (detouring around obstacle) or „hochgehoben -- wartet, bis er wieder steht“ (lifted, waiting until it stands again)                                                                                                                                                                                                                                                         |
| `person`     | tracked person: `winkel` in degrees as for the lidar, `abstand` (distance) in m (`null` if the lidar sees nothing there); `null` without a person                                                                                                                                                                                                                                                                                                                                                           |
| `personen`   | how many people the camera currently sees                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| `geste`      | last recognized gesture (`folgen`, `stopp`, `herkommen`, `weggehen`), for a few seconds, otherwise `null`                                                                                                                                                                                                                                                                                                                                                                                                   |
| `grund`      | why the mode last ended (reason); „hochgehoben -- angehalten“ (new 03.11., F3) if it was lifted while driving -- afterwards `bereit` and the announcement „Ich wurde hochgehoben. Ich bleibe stehen.“                                                                                                                                                                                                                                                                                                       |
| `pausiert`   | `true` after `follow_pause` (paused): stands still, mode and target are kept. Any mode change (including the stop gesture) ends the pause. Missing on older servers.                                                                                                                                                                                                                                                                                                                                        |
| `ziel`       | whom it follows (target lock 03.11., simplified 04.11.): `zustand` (state) is `idle`, `acquiring_target`, `following`, `target_temporarily_lost` or `searching_for_target` (`safe_stop` only from servers before 04.11.). `id` is the internal track ID (changes when the person was briefly out of view; do not display it), `sicherheit` (confidence) is 1 while following, `grund` says why it stopped (e.g. „Person nicht wiedergefunden“). Details in `docs/interaction.md`. Missing on older servers. |

### Camera tilt in detail

New 18.11. A servo on the expansion board (`CAMERA_TILT_CHANNEL`, default
port S1) tilts the person camera up and down (`sensors/camera_tilt.py`).

- Angle 0 = horizontal, positive = up, range `CAMERA_TILT_MIN_DEG` ..
  `CAMERA_TILT_MAX_DEG` (−30° .. +60°, up to 23.11. ±30°). Mapped to the servo with
  `CAMERA_TILT_SERVO_CENTER_DEG` (90) and `CAMERA_TILT_SERVO_SIGN`.
- **Auto** (default on, `CAMERA_TILT_AUTO`): while interaction runs
  (following, come here, ready) it keeps the head of the person in question
  at `CAMERA_TILT_HEAD_Y` (30 %) of the image height, leaving room for raised
  arms. Nobody in view for `CAMERA_TILT_RETURN_S`: slowly back to
  `CAMERA_TILT_HOME_DEG`.
- Manual tilting (`winkel`, `schritt`) switches auto off; `auto: true`
  switches it on again.
- Moves at most `CAMERA_TILT_SPEED_DEG_S` (60°/s). After a USB dropout the
  angle is sent again. The servo does not move the robot, so it does not go
  through the watchdog.

### Voice in detail

A USB loudspeaker is attached to the robot. The robot briefly says on its
own what it is doing: „Ich bin bereit.“ at startup, „Ich folge dir.“,
„Ich komme.“, „Da bin ich.“, „Wo bist du?“, „Okay, ich halte an.“, and
„Halt.“ on `stop`. With `say` any text can be read aloud.

**Volume:** one slider for everything, `VOLUME` (0–100 %) on the settings
page (group „Ton & Lautstärke“, `POST /einstellungen`). The loudspeaker's
mixer is fixed at 100 %; volume is reduced in software. The music volume
(`/mukke/volume`) is a fraction of it.

- The voice is a neural Azure voice (`VOICE_CLOUD_VOICE`, since 09.12.;
  Piper was removed). Each sentence is cached on the robot after the first
  time and then plays instantly, also offline. A new sentence needs the key
  and internet; if the cloud gives no audio within `VOICE_CLOUD_TIMEOUT_S`
  (3 s), espeak-ng speaks it as an emergency voice. After a failure the
  cloud pauses for `VOICE_CLOUD_RETRY_S` (60 s).
- Without aplay the text only goes to the log (`verfuegbar: false`). In the
  simulation (`--mock`) it is only logged, but `spricht` behaves as for
  real.
- Sentences go into a small queue (`VOICE_MAX_QUEUE`, 3). When it is full,
  the oldest sentence is dropped. The same sentence within
  `VOICE_REPEAT_S` (4 s) is swallowed.
- `spricht` stays true for `VOICE_TAIL_S` (0.4 s) after each sentence.
  Speech recognition does not listen during this time.

### Precise drive commands in detail

`move` and `turn` drive a specific distance or turn by a specific angle,
and really do so: the measurement is done with the lidar, not by time or
wheel revolutions (`navigation/maneuver.py`).

- At the start it records a lidar scan while standing still. Each further
  scan is matched against it (ICP); this yields how far it has really moved
  and turned. Slipping mecanum wheels and the unusable gyro therefore do not
  matter. Wheels and drive command only estimate the time between two
  scans.
- **Driving straight:** besides the remaining distance, the controller also
  keeps the lateral deviation and the heading at zero. It corrects
  deviations by strafing sideways (mecanum) instead of steering.
- **At the end it measures again while standing still** (while driving, a
  lidar revolution is distorted) and corrects up to
  `MANEUVER_MAX_CORRECTIONS` times. Target: `MANEUVER_TOLERANCE_M` (3 cm)
  and `MANEUVER_TOLERANCE_DEG` (2°). In the simulation with deliberately
  slipping drive it was off by 1–2 cm and 1–2°.
- Speed `MANEUVER_SPEED` (0.2 m/s), turning `MANEUVER_TURN` (0.6 rad/s).
- **Safety:** it stops when something comes closer than `EXPLORE_STOP_M`
  (0.4 m) in the direction of travel and when the lidar fails to recognize
  the surroundings for `MANEUVER_BLIND_S` (2 s). It only turns if, over the
  whole angle, no corner of the footprint comes closer than
  `GUARD_MARGIN_M` to anything (checked beforehand). In addition, every
  command passes through the drive guard; if it blocks for
  `MANEUVER_BLOCKED_S` (1.5 s) in a row, it gives up and says why.
- `GET /manoever/status`: `aktiv` (active), `art` (kind), `wert` (value),
  `text` (progress), `grund` (how the last one ended), `erfolgreich`
  (successful), `gefahren_m` (distance driven), `gedreht_grad` (angle
  turned; according to the lidar, relative to the start), `abgleiche`
  (matches), `fehlschlaege` (failures).

### Speech commands in detail

The robot listens through the USB microphone (Vosk, offline). Commands only
count with the wake word **„Robi“** in the same sentence. „Stopp“,
„Halt“ and „Bleib stehen“ also count without the wake word, as does „La da da“.
If Vosk is unsure (word confidence below `SPEECH_MIN_CONFIDENCE` or mostly
unknown words) or it hears more than wake word plus phrase (word salad such
as „robin hallo hause zu weg ruby“), only stop counts. While MUKKE is
playing, every command except stop needs the wake word and a higher
confidence (`SPEECH_MIN_CONFIDENCE_MUSIC`). Otherwise music and
conversations would turn into commands. „Robi“ on its own does nothing
(since 07.12.): noise kept turning into a lone „ruby“ and the robot answered
„Ja?“ to nobody. `SPEECH_WAKE_ALONE = True` switches the old behaviour back
on: then „Robi“ alone gets a „Ja?“ after 1 s (`SPEECH_WAKE_REPLY`) and the
command alone counts for 5 s (`SPEECH_WAKE_WINDOW_S`).

| Command      | Examples (German phrases)                                                                                                                      | Acts like                                                                  |
| ------------ | ---------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| `folgen`     | „Robi, folgen“, „Robi, folge mir“, „Robi, komm mit“                                                                                            | `follow`                                                                   |
| `herkommen`  | „Robi, komm her“                                                                                                                               | `interaction_start`, then mode `herkommen`                                 |
| `weggehen`   | „Robi, geh weg“, „Robi, zurück“                                                                                                                | `interaction_start`, then mode `weggehen`                                  |
| `stopp`      | „Stopp“, „Halt“                                                                                                                                | during interaction: mode `bereit` (interaction stays on); otherwise `stop` |
| `nach_hause` | „Robi, fahr nach Hause“                                                                                                                        | `home`                                                                     |
| `erkunden`   | „Robi, erkunde“                                                                                                                                | `explore`                                                                  |
| `musik_aus`  | „Robi, Musik aus“, „Robi, Ruhe“                                                                                                                | `POST /mukke/stop`                                                         |
| `ladada`     | „La da da“ (without wake word)                                                                                                                 | `POST /mukke/play` with `SPEECH_LADADA_URL`                                |
| `beatbox`    | „Robi, Beatbox“                                                                                                                                | `POST /mukke/play` with `SPEECH_BEATBOX_URL`                               |
| `start`      | „Hallo Robi“                                                                                                                                   | `interaction_start`                                                        |
| `aus`        | „Robi, gute Nacht“                                                                                                                             | `interaction_stop`, cancel homing/explorer                                 |
| `manoever`   | „Robi, fahr zwei Meter vor“, „Robi, einen halben Meter nach links“, „Robi, dreh dich um neunzig Grad nach rechts“, „Robi, dreh dich um“ (180°) | `move` or `turn`; it announces what it is doing                            |

- Commands are executed through the same paths as the app's commands, with
  the same checks and messages. If a command is refused, the warning goes to
  all clients and the robot says „Das geht gerade nicht.“.
- Every recognized command produces `alert` (info) „Sprachbefehl: <Text>“.
- Without Vosk, model or microphone, recognition is off
  (`sprache.verfuegbar: false`); everything else keeps running.
  `GET /sprache/status` gives the reason.

---

## HTTP

### Camera

The robot operates all cameras it finds, each with its own image. Each one
has a name:

| Name              | Camera                                 | Used for                                  |
| ----------------- | -------------------------------------- | ----------------------------------------- |
| `orientierung`    | Orbbec, color image                    | Orientation, driving. **Default camera.** |
| `personen`        | Logitech C270                          | Person detection                          |
| `usb1`, `usb2`, … | further USB cameras                    | nothing fixed                             |
| `csi`             | camera on the ribbon cable, if present | nothing fixed                             |

`orientierung` and `personen` are always listed, even if the camera is
currently missing (then `geoeffnet: false`, not opened). The robot keeps
looking for them in the background. Assignment is by USB ID
(`config.CAMERA_ROLES`).

| Endpoint                                                   | Returns                                                                                                                                                                           |
| ---------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /cameras`                                             | all cameras with state and addresses, see below                                                                                                                                   |
| `GET /camera/<name>/stream`                                | MJPEG stream (`multipart/x-mixed-replace`) of this camera. Usable directly in `<img src>`, up to `CAMERA_FPS` frames/s (default 15, at most 30, adjustable on the settings page). |
| `GET /camera/<name>/snapshot`                              | a single frame (usually `image/jpeg`). `503` as long as none is available yet. Good for image processing: just fetch at the desired rate.                                         |
| `GET /camera/<name>/status`                                | diagnostics for this camera, see below                                                                                                                                            |
| `GET /camera/stream`, `/camera/snapshot`, `/camera/status` | the same for the default camera (`config.CAMERA_DEFAULT`)                                                                                                                         |

An unknown name returns `404`. Default resolution 640×480. If the camera is
disabled (`CAMERA_ENABLED = False`), `stream` and `snapshot` respond with
`503`. In simulation mode each camera delivers a moving test image as
`image/png`, with its own bar color.

`/cameras`:

```json
{
  "standard": "orientierung",
  "personen": "personen",
  "tiefe": [
    { "name": "tiefe", "kamera": "Tiefe", "basis": "/tiefe", "quelle": "orientierung" },
    {
      "name": "tiefe-ueber",
      "kamera": "Tiefe + Farbbild",
      "basis": "/tiefe/ueberlagert",
      "quelle": "orientierung"
    }
  ],
  "objekte": [
    { "name": "objekte", "kamera": "Objekte (KI)", "basis": "/objekte", "quelle": "personen" }
  ],
  "kameras": [
    {
      "name": "orientierung",
      "kamera": "Orbbec (Farbbild)",
      "geoeffnet": true,
      "stream": "/camera/orientierung/stream",
      "snapshot": "/camera/orientierung/snapshot",
      "...": "wie /camera/status"
    },
    {
      "name": "personen",
      "kamera": "Logitech C270",
      "geoeffnet": false,
      "letzter_fehler": "Öffnen fehlgeschlagen: nicht angeschlossen (USB 046d)",
      "...": "..."
    }
  ]
}
```

`standard` is the default camera. `personen` is the name of the camera
whose image the person boxes from `state.autonomie.personen` refer to.
`tiefe` (new 04.11.) lists the views of the depth camera, empty without it.
Image at `<basis>/stream` or `<basis>/snapshot`, see [Depth camera](#depth-camera).

`/camera/status` or `/camera/<name>/status`:

```json
{
  "kamera": "Orbbec (Farbbild)",
  "geoeffnet": true,
  "thread_laeuft": true,
  "bilder_gesamt": 5321,
  "letztes_bild_vor_s": 0.1,
  "bildgroesse_bytes": 41230,
  "format": "image/jpeg",
  "letzter_fehler": null,
  "neu_geoeffnet": 0,
  "name": "orientierung",
  "geraet": "/dev/video0",
  "fov_deg": 66.0,
  "fps_ist": 14.8,
  "fps_soll": 15
}
```

`geraet` is the device currently in use. It can change after a USB dropout.
`fov_deg` is the horizontal field of view in degrees. `fps_soll` is the
configured frame rate (`CAMERA_FPS`), `fps_ist` the rate actually achieved.
The cameras manage at most 30 fps, the Logitech only about 15 in low light.
Other fields: `thread_laeuft` (capture thread running), `bilder_gesamt`
(total frames), `letztes_bild_vor_s` (seconds since the last frame),
`bildgroesse_bytes` (frame size), `letzter_fehler` (last error),
`neu_geoeffnet` (number of reopens).

### Lidar

**`GET /lidar/scan`**: the last complete revolution.

```json
{
  "punkte": [
    [0.0, 1.52],
    [1.1, 1.53],
    [358.9, 1.51]
  ],
  "alter_s": 0.12
}
```

- `punkte` (points): list of `[angle_deg, distance_m]`, conventions see
  above. A few hundred points per revolution; the lidar spins about 5.5
  times per second. Angle rounded to 0.1°, distance to 1 cm.
- `alter_s`: age of the scan in seconds.
- If no current scan is available (older than 3 s or lidar faulty), you get
  `{"punkte": [], "hinweis": "Lidar: <Grund>"}` instead (`hinweis` = hint
  with the reason).

Converting to x/y (meters, robot at the center, x forward, y left):

```python
import math
xy = [(m * math.cos(math.radians(g)), m * math.sin(math.radians(g))) for g, m in scan["punkte"]]
```

**`GET /lidar/status`**: diagnostics and localization state.

```json
{
  "lidar": "RPLIDAR A1",
  "geoeffnet": true,
  "thread_laeuft": true,
  "umdrehungen": 1204,
  "punkte_letzte_runde": 312,
  "letzte_runde_vor_s": 0.1,
  "letzter_fehler": null,
  "neu_verbunden": 0,
  "runden_uebersprungen": 0,
  "ortung": {
    "lidar_vorhanden": true,
    "referenz_aufgenommen": true,
    "referenzpunkte": 318,
    "korrekturen": 85,
    "verworfen": 3,
    "letztes_residuum_m": 0.031,
    "letzte_korrektur_m": 0.004
  }
}
```

`runden_uebersprungen` (new 10.12.) counts old revolutions the block
reader dropped to stay current (`LIDAR_BULK_READ`, decision E21); null with
the rplidar library's reader or in the simulation.

`ortung` is the localization against the start-point scan.
`letztes_residuum_m` (last residual) says how well the current scan fits
the reference from the start point. Below 0.05 is good.

### Depth camera

The camera only runs during autonomous drives (power on the USB hub). It is
integrated via OpenNI2; for setup see [hardware.md](hardware.md#depth-camera-orbbec-astra).

**`GET /tiefe/status`**:

```json
{
  "kamera": {
    "verfuegbar": true,
    "verbunden": true,
    "aktiv_fuer": ["erkunder"],
    "bilder_pro_s": 7.6,
    "hindernisse": 12,
    "frei_zellen": 230,
    "naechstes": [0.71, 0.12],
    "boden_erkannt": true,
    "kamera_hoehe_m": 0.214,
    "neigung_grad": -1.5,
    "bildwinkel_grad": 57.9,
    "fehler": null
  },
  "hinweis": null,
  "gedaechtnis": { "punkte": 14, "phantome": 0, "rahmen": "lidar" },
  "fortschritt_aktiv": true
}
```

- `kamera` is `null` in the simulation or without OpenNI2 (the reason is
  then in `hinweis`).
- `boden_erkannt` (floor detected): a floor plane was found in the image.
  Then the heights are correct, and `kamera_hoehe_m`/`neigung_grad` show the
  measured mounting height and tilt. Without a floor it computes more
  cautiously: 5 cm more minimum height, only up to 1.3 m.
- `gedaechtnis.rahmen`: the frame in which the obstacle memory stores the
  points, `lidar` (lidar odometry, during mapping) or `rad` (wheel
  odometry).
- `fortschritt_aktiv`: whether the progress watch is running.

**`POST /tiefe/test`**: switches the camera on for 20 s to check floor
detection and mounting pose while standing still.

**Object detection** (new 23.11., `sensors/objects.py`): YOLOv8m with the
80 COCO classes runs on the Hailo-10H (`OBJECTS_HEF`), through the forward
camera `OBJECTS_CAMERA` (Logitech C270), next to the pose detection
(shared chip, round robin). Not via hailo-apps: their GStreamer pipelines
open the camera themselves, which already belongs to this server. It only
computes while someone needs it: an open object view, or the person
detection running (driving, `OBJECTS_WITH_PEOPLE`).

| Endpoint | Returns |
|---|---|
| `GET /objekte/stream` | MJPEG: camera image with a box and German name plus confidence around each detected object; without Hailo the plain image with the reason |
| `GET /objekte/snapshot` | a single frame of it (JPEG) |
| `GET /objekte/status` | `verfuegbar`, `aktiv`, `fehler`, `kamera`, `modell`, `rechenzeit_ms`, `letzte_erkennung_vor_s`, `anzahl`, and `objekte`: `[{klasse, score, box: [x1, y1, x2, y2] 0..1, winkel: [from, to] degrees, left +}]` |

`GET /cameras` lists the view under `objekte` (`[{name, kamera, basis, quelle}]`,
like `tiefe`); the app offers it as the mode „Objekte (KI)“. The view shows
the live camera image (`OBJECTS_STREAM_FPS`) with the boxes of the latest
detection (`OBJECTS_HZ`, at most `OBJECTS_MAX_AGE_S` old), so it stays fluid
although the Hailo computes fewer images per second. The boxes may trail a
moving object by up to one detection (about 0.1 s).
Objects standing on the floor (person, chair, table, sofa, bed, plant, …)
name the lidar obstacles in their direction: `state.autonomie.hindernisse[]`
then has e.g. `art: "Stuhl"`, `quelle: "Kamera+Lidar"` instead of the shape
guess; the narrowest box wins. `state.autonomie.objekterkennung` carries the
status (as `/objekte/status` without the list).

**Viewing the depth image** (new 04.11., needs OpenCV on the Pi):

| Endpoint                          | Returns                                                                           |
| --------------------------------- | --------------------------------------------------------------------------------- |
| `GET /tiefe/stream`               | MJPEG: depth image in color                                                       |
| `GET /tiefe/snapshot`             | a single frame of it (JPEG)                                                       |
| `GET /tiefe/ueberlagert/stream`   | the same, semi-transparent over the Orbbec's color image (`DEPTH_OVERLAY_CAMERA`) |
| `GET /tiefe/ueberlagert/snapshot` | a single frame of it                                                              |

Red is near, blue far (`DEPTH_VIEW_NEAR_M` to `DEPTH_VIEW_FAR_M`). Black
means no measurement: closer than ~0.6 m, too far, reflective. Magenta
counts as an obstacle. In addition there is the distance at the image center
(crosshair), the nearest obstacle and whether the floor is detected. Anyone
watching switches the camera on; after closing, it turns off again. The
overlay only roughly lines up, because the cameras have different fields of
view and sit 2–3 cm apart. It can be adjusted with `DEPTH_OVERLAY_SHIFT_PX`
and `DEPTH_OVERLAY_ZOOM`.

**Camera panel of the app** (new 23.11.): all cameras are always shown side
by side. The mode buttons „Farbe“, „Tiefe“, „Tiefe + Farbbild“, „Objekte
(KI)“ only change the tile of the camera named in the view's `quelle`
(new field in `/cameras`, the camera the view belongs to); the other
cameras keep their colour image. Without `quelle` the default camera takes
the view.

### Autonomous driving

| Endpoint                | Returns                                                       |
| ----------------------- | ------------------------------------------------------------- |
| `GET /autonomie/status` | the same as `state.autonomie`, for checking without WebSocket |

### Settings

The settings from `config.py` that can be changed at runtime (speed, camera
frame rate, lidar, autonomy …). In the web app the gear icon at the top
right opens them as a dialog; as a separate page they are available at
`/einstellungen`.

| Endpoint               | Returns                                                                                                                                                                     |
| ---------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /settings`        | all settings grouped in blocks, with value, default and limits                                                                                                              |
| `POST /settings`       | Body `{"CAMERA_FPS": 20, "EXPLORE_SPEED": 0.15}`: sets the values. All or nothing: if one is invalid, you get `400` with `{"fehler": "…"}` (error), and nothing is changed. |
| `POST /settings/reset` | Body `{"keys": ["CAMERA_FPS"]}` for individual values, `{}` for all: back to the values from `config.py`                                                                    |

`GET /settings`:

```json
{
  "gruppen": [
    {
      "id": "kamera",
      "titel": "Kameras",
      "text": "…",
      "einstellungen": [
        {
          "key": "CAMERA_FPS",
          "label": "Bilder pro Sekunde",
          "typ": "int",
          "wert": 15,
          "standard": 15,
          "min": 1,
          "max": 30,
          "schritt": 1,
          "einheit": "fps",
          "optionen": null,
          "hilfe": "…",
          "neustart": false
        }
      ]
    }
  ]
}
```

- `gruppen` are the blocks (groups), each with `id`, `titel` (title),
  `text` and `einstellungen` (settings). Per setting: `key`, `label`,
  `typ` (type), `wert` (value), `standard` (default), `min`, `max`,
  `schritt` (step), `einheit` (unit), `optionen` (options), `hilfe` (help
  text), `neustart` (restart).
- `typ`: `bool`, `int`, `float` or `auswahl` (choice; the allowed values
  are then in `optionen`).
- `neustart: true`: only takes effect after a server restart.
- The response to both `POST`s is the same list, plus `geaendert` (which
  values actually changed) and `neustart_noetig` (restart needed).

Changes take effect immediately and are saved in `robot/settings.json`.
The file only contains deviations from the defaults. Delete it and you are
back to the values from `config.py`. If the speed limits change, the robot
sends a new `limits` to all clients. It also reports every change as an
`alert` (`info`).

Changes are only possible from a page loaded from the robot itself: CORS
only allows `GET` for foreign pages.

### Interaction

| Endpoint                  | Returns                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /interaktion/status` | the same as `state.interaktion`, plus `pose`: `verfuegbar` (available), `simuliert` (simulated), `aktiv` (active), `fehler` (error), `fps`, `bilder` (frames), `letzte_erkennung_vor_s` (seconds since last detection), `kamera` (which camera image the keypoints refer to, name as in `/cameras`)                                                                                                                                                                         |
| `GET /interaktion/pose`   | `personen`: detected people, largest first, each with `box` [x1, y1, x2, y2] and `kp` (17 × [x, y, confidence], COCO order), relative to the image size (0..1), plus `score`, `winkel` (angle), `id` (internal track ID, `null` while the tracker does not know the person yet; do not display it as a person number, it changes after every gap) and `ziel` (`true` for the person it follows); `skelett`: point pairs to connect (skeleton). Empty while the mode is off. |

### Drive recorder

New 03.11. The server always keeps the last minute (`RECORDING_BUFFER_S`)
in memory: every lidar scan, every drive command before and after the
watchdog's limits (`soll`, `safe`, `quelle`), hard stops, board speed and
pose (20 Hz) and state changes (explorer, interaction, homing). Only
`record_save` (button „Fahrt speichern“ in the web app) writes it to
`RECORDING_FOLDER` (default `~/.rosmaster/aufzeichnungen/`); the newest
`RECORDING_MAX_FILES` are kept. Purpose: review conspicuous drives on your
own computer with `scripts/replay.py` and test new avoidance logic against
them.

| Endpoint                         | Returns                                                                                                                                                                                                                                             |
| -------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /aufzeichnung/status`       | `aktiv` (active), `puffer_s` (buffer length), `ereignisse` (events), `scans`, `dauer_s` (what is currently in the buffer), `ordner` (folder), `gespeichert` (saved since start), `letzte_datei` (last file). When disabled only `{"aktiv": false}`. |
| `GET /aufzeichnung/liste`        | `dateien` (files): each with `name`, `bytes`, `zeit` (time), newest first                                                                                                                                                                           |
| `GET /aufzeichnung/datei/<name>` | the file for download (`application/gzip`). Unknown or invalid name `404`.                                                                                                                                                                          |

File format: gzip-compressed JSON Lines. The first line is the header
(`version`, `erstellt` (created), `notiz` (note), `dauer_s`, `antrieb`
(drive), `mock`, `lidar`, `config` with the driving-related settings),
followed by one event per line with `t` (seconds since the first event) and
`art` (kind):

| `art`     | Fields                                                                                                                                               |
| --------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| `scan`    | `zeit` (end of revolution), `dauer` (duration), `w` (angle in tenths of a degree), `r` (distance in mm)                                              |
| `befehl`  | command: `quelle` (source), `soll` (requested) and `safe` (each `[vx, vy, omega]`)                                                                   |
| `stop`    | – (hard stop via the watchdog)                                                                                                                       |
| `odo`     | `v` (board speed), `pose` (`[x, y, theta_grad]`, theta in degrees), `ist` (current command), `misst` (whether `v` is measured rather than estimated) |
| `zustand` | state: `erkunder` (explorer), `erkunder_text`, `erkunder_grund`, `interaktion`, `heimfahrt` (homing) – only on change                                |

```bash
curl -O http://<robot>:8000/aufzeichnung/datei/fahrt_20261103_141500.jsonl.gz
python scripts/replay.py fahrt_20261103_141500.jsonl.gz --svg fahrt.svg --erkunder
```

### Diagnostics

Collects everything that can go wrong on the X3 (battery, voltage drops,
USB overcurrent and disconnects, undervoltage, temperature, device
failures, errors in the log) and turns it into problems with an explanation
and steps to take. The page for it is `/diagnose`.

| Endpoint                         | Returns                                                                                                                                                                                                                                                       |
| -------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /diagnose/status`           | overall state, problems, readings, devices, timeline, battery history (see below)                                                                                                                                                                             |
| `GET /diagnose/protokoll?nach=N` | server log lines with number > `N`: `{"zeilen": [{"id", "zeit", "stufe", "quelle", "text"}], "letzte_id"}` (lines with id, time, level, source, text). `letzte_id` is always the server's latest number; if it is smaller than `N`, the server was restarted. |
| `POST /diagnose/quittieren`      | Body `{"id": "akku_schwach"}` or `{"alle": true}`: mark as seen (acknowledge). Without either, `400`.                                                                                                                                                         |

`GET /diagnose/status` (abridged):

```json
{
  "zeit": 1793260800.0,
  "simulation": false,
  "gesamt": { "stufe": "warnung", "text": "Läuft, aber etwas stimmt nicht." },
  "probleme": [
    {
      "id": "akku_schwach",
      "schwere": "warnung",
      "titel": "Akku schwach (11.0 V)",
      "was": "…",
      "tun": ["Bald laden.", "…"],
      "seit": 1793260700.0,
      "zuletzt": 1793260800.0,
      "anzahl": 1,
      "besteht": true,
      "zustand": true,
      "quittiert": false,
      "vor_s": 0.0
    }
  ],
  "messwerte": { "akku_v": 11.0, "akku_prozent": 23, "temp_c": 61.2, "…": "…" },
  "geraete": [{ "name": "Lidar", "ok": true, "text": "7.6 Hz", "neu": 0 }],
  "ereignisse": [
    {
      "id": 3,
      "zeit": 1793260790.0,
      "art": "spannung",
      "schwere": "warnung",
      "text": "Spannungseinbruch: 12.1 V → 11.3 V (beim Fahren)"
    }
  ],
  "akku_verlauf": [[1793260700.0, 11.4]],
  "schwellen": {
    "akku_warn_v": 11.1,
    "akku_kritisch_v": 10.5,
    "temp_warn_c": 75.0,
    "cpu_max_mhz": 2000
  },
  "quellen": {
    "kernel_log": "ok",
    "usb_zaehler": true,
    "vcgencmd": true,
    "akku": true
  }
}
```

- Top-level fields: `gesamt` (overall), `probleme` (problems), `messwerte`
  (readings), `geraete` (devices), `ereignisse` (events), `akku_verlauf`
  (battery history), `schwellen` (thresholds), `quellen` (data sources).
  Per problem: `titel` (title), `was` (what happened), `tun` (what to do),
  `seit` (since), `zuletzt` (last seen), `anzahl` (count), `quittiert`
  (acknowledged), `vor_s` (seconds ago).
- `gesamt.stufe`: `kritisch` (critical), `warnung` (warning) or `ok`; only
  counts unacknowledged problems.
- `schwere` (severity): `kritisch`, `warnung` or `hinweis` (hint).
- `zustand: true`: a condition (battery, lidar gone …); `besteht` says
  whether it currently applies. `zustand: false`: a one-off incident (USB
  overcurrent), visible for `PROBLEM_WINDOW_S` seconds.
- Acknowledged lasts until the next _new_ occurrence.
- `quellen.kernel_log`: `ok`, `keine Berechtigung` (no permission: add the
  user to the `systemd-journal` group), `nicht vorhanden` (not present:
  Windows, simulation) or `Fehler beim Lesen` (read error).
- The warning thresholds can be set via `/settings` (block `diagnose`).
- `absturz` (since 29.10.): crash and hang capture. Fields:
  - `aktiv`, `ordner`: whether it records and where to
    (`~/.rosmaster/diagnose/`).
  - `boot`, `journal_dauerhaft`: boot ID; whether the kernel log survives
    reboots (persistent journal).
  - `vorher`: explanation if the previous run did not end cleanly
    (`art`: `pi_neustart` (Pi reboot), `segfault`, `speicher` (memory),
    `prozess_weg` (process gone); plus `titel`, `was`, `tun`, log lines,
    `dump`), otherwise `null`.
  - `laeufe`: the last server runs (`pid`, `boot`, `start`, `zuletzt`,
    `ende`; `ende: null` = not ended cleanly).
  - `haenger`, `puls_max_s`, `puls_alter_s`: how often and how long the
    event loop stalled; `blockiert` (`zeit`, `dauer_s`, `stapel` = stack)
    shows where it last hung.
  - `speicher` (`server_mb`, `threads`, `dateien`, `frei_mb`, `gesamt_mb`)
    and `speicher_verlauf`: to detect a memory leak.
  - `usb_ports`, `usb_ports_neu`, `usb_pro_min`: overcurrent counters per
    root port, new ones since startup and rate per minute. From
    `USB_STORM_PER_MIN` on, the page reports a persistent USB overload.

### Telegram

`POST /telegram/send` sends a message from the Pi to its one configured
Telegram chat. Body: `{"text": "Hallo", "markdown": false}`. Set
`markdown` to `true` for ordinary Markdown; it is converted to Telegram
message entities. The browser's Telegram dialog accepts typed text or loads
a Markdown file into the editor before sending. Maximum: 4096 UTF-16 code
units. Success is `{"ok": true}`; invalid input, missing configuration or
delivery errors return HTTP 400 with `{"fehler": "..."}`. Requests must
use `Content-Type: application/json`, otherwise the server returns 415.

The server also polls Telegram for commands. It accepts commands only from
`TELEGRAM_CHAT_ID`; messages from every other chat are ignored.

| Command                | Action                                                                          |
| ---------------------- | ------------------------------------------------------------------------------- |
| `/help`                | show the available commands                                                     |
| `/status`              | report connection, active robot behavior, music and Telegram notification state |
| `/photo`               | send the latest image from the default camera                                   |
| `/map`                 | send the loaded map (main or live) as a png with start and robot position       |
| `/pause`               | stop sending automatic Telegram status notifications                            |
| `/resume`              | resume automatic Telegram status notifications                                  |
| `/stop`                | execute the existing immediate-stop behavior                                    |
| `/follow`              | start following the person in the frame (alias `/follow_start`)                 |
| `/follow_pause`        | pause following and keep the target remembered                                  |
| `/follow_resume`       | continue following the remembered target                                        |
| `/follow_stop`         | stop following and release the target                                           |
| `/play <YouTube-Link>` | play a YouTube link through MUKKE                                               |
| `/music_pause`         | pause MUKKE                                                                     |
| `/music_resume`        | continue paused MUKKE                                                           |
| `/music_stop`          | stop MUKKE                                                                      |
| `/music_status`        | report the current MUKKE state                                                  |

`/pause` and `/resume` affect Telegram notification delivery only. They do
not stop motors or change an active drive. `/stop` remains the real emergency
stop. `/photo` returns a Telegram photo when the default camera has a frame;
otherwise it returns „Noch kein aktuelles Kamerabild“. `/map` renders the
currently loaded occupancy map with `mapping/map_image.py` (x right, y up;
green start, blue robot) and answers „Es ist keine
Karte geladen.“ when there is none. `/follow` needs lidar and pose
detection, like the `follow` WebSocket command it uses.

When the healthbot decides a person needs help, it sends a Telegram report
instead of the bare emergency alert (the alert still reaches the web app):
reason, room (since 10.12. first the room or corridor labelled on `/map`
at the person, then the fall detector's room when the person lies within
`TELEGRAM_HELP_ROOM_RADIUS_M` of it; with a room the heading reads
„🚨 NOTFALL in 3.18: Person braucht Hilfe“), position on the map, flagged signs,
verdict, trigger, time and what the robot does next. If a map is loaded, a
png of it follows with the person as a large red dot and the robot as a
blue dot. Both respect `/pause`. The report comes from `Healthbot.on_help(info)`,
which the server sets.

Setup on the Pi:

1. Create a bot with BotFather and start a private chat with it (or add it
   to the desired group). Obtain that chat's ID using Telegram's Bot API.
2. Install the project dependencies, including `telegramify-markdown`, with
   `robot/.venv/bin/pip install -e robot`. A newly created virtual environment
   installs these automatically on the next `python main.py` start. Existing
   environments are not reinstalled automatically; use the command above
   when adding Telegram to an older environment.
3. Copy `robot/telegram-secrets.example.json` to
   `robot/telegram-secrets.json` **on the Pi** and fill in `bot_token` and
   `chat_id`. Restrict access with `chmod 600 robot/telegram-secrets.json`.
   This file is Git-ignored; transfer it securely or create it directly on
   the Pi, never commit it. The environment variables `TELEGRAM_BOT_TOKEN`
   and `TELEGRAM_CHAT_ID` override the corresponding file values.
4. Restart the server. It needs internet access to reach Telegram.

For a private chat, send the bot a message first. To find the chat ID,
temporarily fill in the token in the Pi's secrets file, then run:

```bash
robot/.venv/bin/python - <<'PY'
import json
from urllib.request import urlopen

with open("robot/telegram-secrets.json", encoding="utf-8") as source:
  token = json.load(source)["bot_token"]
try:
  with urlopen(f"https://api.telegram.org/bot{token}/getUpdates", timeout=5) as response:
    updates = json.load(response)["result"]
  for update in updates:
    message = update.get("message") or update.get("channel_post") or {}
    if "chat" in message:
      print(message["chat"]["id"])
except Exception:
  print("Could not retrieve updates; check the token and internet connection")
PY
```

Enter the appropriate ID as `chat_id`; do not share the token. `getUpdates`
requires that no webhook is configured for the bot.

#### Telegram commands

The robot can receive `/pause`, `/resume`, and `/status` in the configured
chat. `/pause` blocks outgoing messages, including web-app requests, until
`/resume`; command confirmations are still sent. The pause state survives a
server restart. It does not change driving or other emergency channels.

Commands are disabled until `allowed_user_ids` contains at least one numeric
Telegram **user ID**, separate from the chat ID. Add IDs to the existing
Pi-local secret file, for example:

```json
{
  "bot_token": "your-bot-token",
  "chat_id": "-1001234567890",
  "allowed_user_ids": [123456789]
}
```

Alternatively set `TELEGRAM_ALLOWED_USER_IDS` to comma-separated user IDs.
Only those users in the configured numeric chat can operate the commands.
In a group with several bots, use `/pause@YourBotName`, `/resume@YourBotName`
or `/status@YourBotName`. The command names are in `config.py`; registering
the commands with BotFather's `/setcommands` makes them visible in Telegram's
menu but is not required. In a group, Telegram privacy mode still allows
bot-addressed commands.

To obtain a user ID, stop other bot clients and the robot server, send
`/start@YourBotName` in the configured chat, and run the following on the Pi.
It prints only the chat and sender IDs, never the token or message text:

```bash
robot/.venv/bin/python - <<'PY'
import json
from urllib.request import urlopen

try:
  with open("robot/telegram-secrets.json", encoding="utf-8") as source:
    token = json.load(source)["bot_token"]
  with urlopen(f"https://api.telegram.org/bot{token}/getUpdates", timeout=5) as response:
    updates = json.load(response)["result"]
  for update in updates:
    message = update.get("message") or {}
    chat, sender = message.get("chat") or {}, message.get("from") or {}
    if "id" in chat and "id" in sender:
      print("chat_id:", chat["id"], "user_id:", sender["id"])
except Exception:
  print("Could not retrieve updates; check the token and internet connection")
PY
```

Add only trusted users' IDs, then start the server. It polls Telegram in a
background thread when the allowlist is nonempty; mock mode does not poll.
Telegram permits one `getUpdates` consumer per bot and rejects polling when
a webhook is configured. Do not run another bot client or the ID lookup at
the same time. If delivery fails, the robot retries polling; it never relies
on Telegram for safe driving.

To show the commands in Telegram's menu, send `/setcommands` to BotFather,
select the bot, and send:

```text
pause - Nachrichten pausieren
resume - Nachrichten aktivieren
status - Status anzeigen
```

Other Python code may call `rosmaster_assist.telegram.send_message(text,
markdown=False)`; callers must handle `TelegramError` and run it outside
the event loop. This does not automatically connect any robot event to
Telegram. Telegram delivery can fail and must not be the only emergency
notification. The server has no authentication: anyone with network access
can send to the configured chat, so keep it on a trusted network.

### Music („MUKKE“)

Plays the audio of a YouTube link on the robot's USB loudspeaker. Playback
happens on the robot, not in the browser. In the web app, the „MUKKE“
button at the top left opens the dialog for it.

| Endpoint             | Returns                                                                                                                                                                                                             |
| -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /mukke/status`  | `laeuft` (playing), `pausiert` (paused), `titel` (title), `url`, `lautstaerke` (volume, 0–100), `fehler` (why nothing played last time), `verfuegbar` (available) and `hinweis` (what is missing, e.g. „mpv fehlt“) |
| `POST /mukke/play`   | Body `{"url": "https://youtu.be/…"}`. Replaces whatever is playing. Only links from youtube.com, music.youtube.com and youtu.be, otherwise `400` with `{"fehler": "…"}`.                                            |
| `POST /mukke/pause`  | toggle pause                                                                                                                                                                                                        |
| `POST /mukke/stop`   | stop                                                                                                                                                                                                                |
| `POST /mukke/volume` | Body `{"lautstaerke": 70}`: fraction of the overall volume `VOLUME` (mpv gets both multiplied)                                                                                                                      |

All `POST`s respond with the new state, like `/mukke/status`. It takes a few
seconds until the title is known (yt-dlp first has to find the audio track).
Requirements on the Pi: `mpv` and `yt-dlp`, see `docs/hardware.md`.

### Voice

| Endpoint             | Returns                                                                                                                                                                                                                                                                                                                                                                                  |
| -------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /stimme/status` | `aktiviert` (enabled), `verfuegbar` (available), `simuliert` (simulated), `ausgabe` (output: `cloud`, `text`, `simuliert`), `geraet` (ALSA name), `spricht` (speaking), `warteschlange` (queued sentences), `zuletzt` (last sentence), `gesagt` (sentences spoken), `verworfen` (sentences dropped), `fehler` (error, e.g. a message from aplay if the loudspeaker is missing), `cloud` (null without cloud voice, e.g. in the mock; otherwise `zustand` (state: `bereit`, `kein Schlüssel`, `Pause (…)`, `aus`), `stimme` (voice), `region`, `cache_saetze` (cached sentences), `cache_mb`, `laedt` (downloads running), `erste_audio_s` (seconds to the first audio of the last download), `fehler`, and counters `aus_cache` (played from the cache), `aus_cloud` (streamed), `notstimme` (espeak-ng stood in), `geladen` (downloaded), `fehlgeschlagen` (failed)) |

### Speech commands

| Endpoint                | Returns                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| ----------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /sprache/status`   | `aktiviert` (enabled), `verfuegbar` (available), `simuliert` (simulated), `zustand` (state: `aus` off, `laedt` loading, `hoert` listening, `fehler` error, `simuliert`, `pausiert` paused), `pause` (why the microphone is deliberately closed right now, e.g. „Mapping läuft“, otherwise `null`), `mikrofon` (device name), `modell` (path), `weckwort` (wake word), `geweckt` (awake), `zuletzt_gehoert` (last heard), `letzter_befehl` (last command), `erkannt` (recognized count), `konfidenz` (lowest word confidence of the last sentence, 0..1), `verworfen` (rejected count), `zuletzt_verworfen` (last rejected: command, text, reason), `befehle` (all phrases per command), `fehler` (e.g. „vosk fehlt (pip install vosk sounddevice)“, „Vosk-Modell fehlt: …“ or „kein Mikrofon gefunden (vorhanden: …)“), `filter` (speech filter on the open microphone stream, `null` when off or not listening: `aktiv`, `verstaerkung_db` gain in dB, `snr_db` speech-to-noise of the last block, `uebersteuert` share of clipped input samples — above 0 means the capture gain is too high) |
| `GET /sprache/live`     | Live transcript (app: switch „Mikrofon mitlesen“, polls 4 times per second): `verfuegbar`, `zustand`, `mikrofon`, `rate` (Hz), `pegel` (level, 0..1, −60 dBFS to full scale), `teil` (partial: what Vosk understands of the current sentence so far), `taub` (deaf: it is speaking itself and evaluates nothing), `geweckt`, `ereignisse` (last sentences: `zeit` (Unix time), `text`, `ergebnis` (result) = `befehl` (command) / `verworfen` (rejected) / `weckwort` (wake word) / `ohne` (none), plus `befehl` and, for `verworfen`, the `grund` (reason)). The server only computes level and `teil` while someone is polling.                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| `WS /sprache/ton`       | Live listening (app: switch „Mikrofon mithören“): first a text message `{"rate": 16000}` (`null` while no microphone is open; resent on every change and, without audio, every second as a heartbeat: if nothing at all arrives for 5 s, the app reconnects), then the audio as binary messages (what the speech recognition hears, i.e. after the speech filter when it is on), 16 bit little-endian, mono, blocks of 0.25 s. If the browser cannot keep up, blocks are dropped (`SPEECH_SOUND_BUFFER`). Data is only sent while someone is connected.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| `WS /sprache/durchsage` | Announcement (app: switch „Über den Roboter sprechen“): audio from the browser microphone live through the robot's loudspeaker. The server first replies `{"bereit": true                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       | false, "grund": …}`(ready, reason), and again later if the loudspeaker fails or comes back. The client sends`{"rate": 16000}`and then raw audio as binary messages (16 bit little-endian, mono). Runs in the voice queue: music pauses, speech recognition stops listening for the duration, a stop aborts it. After`ANNOUNCE_PAUSE_S`(2 s) without audio, the loudspeaker is free again. Browsers only grant microphone access over HTTPS, so the same app additionally runs at`https://<robot>:8443` (`HTTPS_PORT`, self-signed certificate in `~/.rosmaster/https`; confirm the browser warning once). |

### Mapping (SLAM)

The map is built by slam_toolbox in the ROS container `x3`. The server
feeds in lidar and position itself (E8 in [`decisions.md`](decisions.md)).
User interface: `GET /map`.

| Endpoint                                   | Returns                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| ------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /api/mapping/status`                  | state (see below)                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| `POST /api/mapping/start`                  | starts scan feed, map reception and SLAM; errors come back as 503 with text. Always-on mapping saves the main map first and pauses                                                                                                                                                                                                                                                                                                                          |
| `POST /api/mapping/stop`                   | stops everything again (including the mapping drive); the last map remains available                                                                                                                                                                                                                                                                                                                                                                        |
| `POST /api/mapping/fahrt/start`            | start the mapping drive (while slam runs or always-on mapping has a map and tracks, otherwise 409 with reason)                                                                                                                                                                                                                                                                                                                                              |
| `POST /api/mapping/fahrt/stop`             | stop the mapping drive                                                                                                                                                                                                                                                                                                                                                                                                                                      |
| `GET /api/mapping/map`                     | last map (`nav_msgs/OccupancyGrid`, cells as Base64), 404 before the first one                                                                                                                                                                                                                                                                                                                                                                              |
| `POST /api/mapping/save`                   | saves the last map as PGM + YAML, body `{"name": "wohnzimmer"}`                                                                                                                                                                                                                                                                                                                                                                                             |
| `GET /api/mapping/maps`                    | saved maps                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| `POST /api/mapping/laden`                  | load a saved map to drive in it, body `{"name": "wohnzimmer"}`; 404 unknown, 409 during mapping                                                                                                                                                                                                                                                                                                                                                             |
| `GET /api/mapping/ortung`                  | pose in the map, trail, running drive, open frontiers (see "Using the map")                                                                                                                                                                                                                                                                                                                                                                                 |
| `POST /api/mapping/ziel`                   | drive to a point, body `{"x": 2.5, "y": -1.0, "winkel": 90}` (`winkel` optional); 409 with reason if not possible                                                                                                                                                                                                                                                                                                                                           |
| `POST /api/mapping/ziel/stop`              | cancel the goal drive                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `POST /api/mapping/pose`                   | "I am here", body as for `ziel`: search for the pose there                                                                                                                                                                                                                                                                                                                                                                                                  |
| `POST /api/mapping/person` | healthbot check at a point on the map (new 23.11.), body `{"x": 2.5, "y": -1.0}`: same checks as `ziel`, then `health_check` with `rahmen: "karte"`; 409 with reason if not possible (also „Healthbot prüft schon“). `POST /api/mapping/ziel/stop` also cancels it |
| `GET /api/mapping/live`                    | always-on mapping in detail (new 05.11., see "Always-on mapping")                                                                                                                                                                                                                                                                                                                                                                                           |
| `POST /api/mapping/live`                   | on/off, body `{"aktiv": false}`; returns the same as `GET`                                                                                                                                                                                                                                                                                                                                                                                                  |
| `POST /api/mapping/mission/start`          | „Missionsstart hier“; 409 with reason without a confident pose in the main map                                                                                                                                                                                                                                                                                                                                                                              |
| `POST /api/mapping/zurueck`                | way back, body `{"ziel": "mission"}` or `{"ziel": "home"}`; 409 with reason, 422 for another `ziel`                                                                                                                                                                                                                                                                                                                                                         |
| `POST /api/mapping/hauptkarte/neu`         | begin a new main map (the old one goes to `backups/`); it starts at the next standstill; 409 during mapping                                                                                                                                                                                                                                                                                                                                                 |
| `POST /api/mapping/hauptkarte/uebernehmen` | after SLAM: the SLAM map becomes the main map (old one to `backups/`), the pose stays                                                                                                                                                                                                                                                                                                                                                                       |
| `POST /api/mapping/hauptkarte/verwerfen`   | after SLAM: back to the main map, the pose is searched where the odometry expects it                                                                                                                                                                                                                                                                                                                                                                        |
| `GET /api/mapping/fotos`                   | photos of the current map (new 18.11., see "Photos on the map"): `karte`, `auto` (always `false` since 24.11.), `verfuegbar`, `fotos` (list of `id`, `datei`, `x`, `y` (m, map frame), `winkel` (heading in degrees, 0 = map x axis, counter-clockwise), `zeit` (unix seconds), `quelle` `"auto"`/`"hand"`, `kamera`, `url`)                                                                                                                                                              |
| `POST /api/mapping/panorama`               | turn on the spot and take an all-round panorama here (new 18.11., see "Panoramas"); optional body `{"kamera": "<name from CAMERA_ROLES>", "neigung": <deg, + = up>}` (new 23.11., missing = the last one used; `neigung` only applies to the camera on the tilt servo and is clamped to its limits); cancels other drives; returns as `GET /api/mapping/ortung`; 409 with reason (no map, pose uncertain, no camera/lidar, unknown camera, already running) |
| `POST /api/mapping/panorama/stop`          | cancel the panorama                                                                                                                                                                                                                                                                                                                                                                                                                                         |
| `GET /api/mapping/fotos/{karte}/{datei}`   | the photo as JPEG; 404 if unknown                                                                                                                                                                                                                                                                                                                                                                                                                           |
| `POST /api/mapping/fotos`                  | take a photo now ("Foto hier"); returns the entry; 409 with reason without a map, with an uncertain pose or without a fresh camera image                                                                                                                                                                                                                                                                                                                    |
| `DELETE /api/mapping/fotos/{id}`           | delete a photo; 404 if unknown                                                                                                                                                                                                                                                                                                                                                                                                                              |
| `GET /api/mapping/beschriftungen` | room and corridor labels of the current map (new 10.12., see "Room and corridor labels"): `karte` (null without a stored map), `beschriftungen` (list of `id`, `name`, `art` `"raum"`/`"flur"`, `punkte` (polygon corners `[[x, y], …]`, m, map frame; older rectangle labels get their four corners), `x0`, `y0`, `x1`, `y1` (bounding box, `x0 <= x1`, `y0 <= y1`)), `stand` |
| `POST /api/mapping/beschriftungen` | add a label, body `{"name": "3.18", "art": "raum", "punkte": [[x, y], …]}` (3 to `MAP_LABEL_POINTS_MAX` corners in order; a repeated first corner at the end is dropped) or as before `"x0": …, "y0": …, "x1": …, "y1": …` (two opposite corners of a rectangle); returns the entry; 409 without a stored map in which the pose is known, 400 with reason (empty or too long name, unknown `art`, rectangle side shorter than `MAP_LABEL_MIN_SIZE_M` or polygon area below its square, crossing edges, more than `MAP_LABEL_MAX`) |
| `DELETE /api/mapping/beschriftungen/{id}` | delete a label, returns `{"geloescht": id}`; 404 if unknown |
| `GET /api/mapping/raum3d` | 3D map of the current map (new 24.11., see "3D map"): `verfuegbar`, `aufnahme`, `karte`, `anzahl` (shown blocks), `bloecke_gesamt`, `mit_farbe` (blocks with a colour), `farbkamera`, `live` (pcs on the live stream), `roh` (`{aktiv, bilder}`), `voll`, `voxel_m`, `stand`, `text`, `fehler`, `bilder_pro_s` (images per second taken, raised during a 3D scan), `rechenzeit_ms` (computing time of the last image) |
| `GET /api/mapping/raum3d/bloecke` | the shown blocks, binary, 16 bytes each, little-endian: int16 `ix, iy, iz, 0`, then uint8 `r, g, b, a` (`a` = 255 with colour, 0 without), then int8 `nx, ny, nz, n` (surface normal times 127, `n` = 127 with normal, 0 without; test branch `feat/3d-surfaces`, before 12 bytes without normal); index times `voxel_m` = lower corner of the block in the map frame, z = height above the floor |
| `POST /api/mapping/raum3d/aufnahme` | body `{"aktiv": true}`: keep the depth camera on for the 3D map (until switched off or the server restarts); 409 without depth camera |
| `DELETE /api/mapping/raum3d` | delete the 3D map of the current map |
| `POST /api/mapping/raum3d/roh` | body `{"aktiv": true}`: raw recording for the surface model on/off (test branch `feat/3d-surfaces`, see "3D map"); 409 with reason without depth camera or map |
| `GET /api/mapping/raum3d/roh` | raw recordings of the current map: `karte`, `laeuft` (running session or `null`), `sitzungen` (`[{name, bilder, mb}]`) |
| `GET /api/mapping/raum3d/roh/{name}.zip` | one raw recording as ZIP (for `scripts/build_mesh.py`); 404 if unknown |
| `DELETE /api/mapping/raum3d/roh/{name}` | delete a raw recording; 404 if unknown |
| `POST /api/mapping/raum3d/scan` | 3D scan (test branch `feat/3d-surfaces`, see "3D scan"): body `{"ziel_prozent": 80, "max_minuten": 20, "roh": true}` (all optional, defaults `COVERAGE_DEFAULT_PCT`, `COVERAGE_MAX_MIN`, `false`; `roh` = also a raw recording for the pc mesh, started and stopped by the scan); the robot drives through the loaded map by itself until that share of the walls is in the 3D map. Returns the display state; 409 with reason without depth camera, map, confident pose or drive |
| `POST /api/mapping/raum3d/scan/stop` | end the 3D scan (also: "Fahrt abbrechen", emergency stop, any manual drive input, starting another drive mode) |
| `GET /api/mapping/raum3d/abdeckung` | coverage now: `prozent`, `gesamt` (wall cells counted), `gesehen` and `fehlt` (`[[x, y], ...]` wall cell centres, at most `COVERAGE_DRAW_MAX` each), `text` (reason when not computable) |
| `WS /api/mapping/raum3d/live` | live images for building the mesh on a pc (test branch `feat/3d-surfaces`): text `{"type": "meta", ...}` (as `meta.json`, again when the map changes), `{"type": "status", "text", "karte"}` every `MAP3D_LIVE_STATUS_S` while no image comes, `{"type": "fehler", "text"}` then close without depth camera; binary = one image: uint32 LE header length, json header (as a `frames.jsonl` line plus `tiefe_bytes`, `farbe_bytes`), depth png, colour jpeg. The depth camera stays on while a client is connected |
| `WS /api/mapping/ws`                       | `{"type": "status"}` every 3 s, `{"type": "map"}` on every new map, `{"type": "fahrt"}` on changes of the mapping drive, `{"type": "ortung"}` on changes of the pose (content as `GET /api/mapping/ortung`)                                                                                                                                                                                                                                                 |

**3D scan** (`mapping/coverage_scan.py`, test branch `feat/3d-surfaces`).
The display packet (`GET /api/mapping/ortung`, `/api/mapping/ws`) has
`raumscan`: `verfuegbar`, `aktiv`, `text`, `ziel_prozent`, `prozent`,
`gesehen`/`gesamt` (wall cells), `stellen` (spots looked around at),
`naechste` ([x, y] while driving there), `besucht`, `dauer_s`, `rest_s`,
`grund` (why the last scan ended), `roh` (raw recording runs along). *Coverage:* the walls of the 2D map that
border the free area the robot can reach from where it stands (passages
narrower than `COVERAGE_OPEN_M` cut off, which removes lidar streaks through
doors); a wall cell is seen when the 3D map has blocks within
`COVERAGE_SEEN_TOL_M` of it, at least `COVERAGE_MIN_Z_M` above the floor. It
comes from the stored blocks, so it includes earlier recordings. *Next spot:*
grid of free spots with `COVERAGE_CLEARANCE_M` room (plus where it stands),
`COVERAGE_RAYS` rays each through the 2D map; a ray scores if the first wall
it hits is unseen and between `MAP3D_MIN_M` and `COVERAGE_RANGE_M` away
(unknown cells block). Score = rays / (1 + distance / `COVERAGE_DISTANCE_SCALE_M`).
*Drive:* the goal drive (`Homing`) to the spot, then once around in
`COVERAGE_TURN_STEP_DEG` maneuver turns with `COVERAGE_DWELL_S` standing
still after each (the 3D map takes no images while turning faster than
`MAP3D_MAX_OMEGA`, a block needs `MAP3D_MIN_HITS` images); while the scan runs
the 3D map takes `COVERAGE_MAP3D_HZ` images per second instead of `MAP3D_HZ`. The turning steps
skip the maneuver's correction rounds (`COVERAGE_TURN_CORRECTIONS`); a step
that turned at least half way counts, so a few degrees off do not end the
look-around.
With `PC` live stream (`scripts/build_mesh.py --live`) the mesh grows during
the scan. Ends when the
share is reached, after the time limit, when no spot sees at least
`COVERAGE_MIN_GAIN` rays of unseen wall, after `COVERAGE_MAX_FAILURES` spots
in a row not reached, or when the pose stays unsure for
`COVERAGE_LOST_WAIT_S`. The depth camera is on for the 3D map while it runs.

`GET /api/mapping/map` and the `map` packets deliver the map **the robot is
currently driving with**: the live map of the mapping run or, if a saved map
is loaded, that one. Next to `<name>.pgm` and `<name>.yaml`, `save` writes a
`<name>.json` with the map's origin (`{"start": [x, y, radians]}`).

For feedback in the status:

```json
{
  "aktiv": true,
  "mapping_running": true,
  "map_available": false,
  "hinweis": "SLAM läuft, warte auf die erste Karte (6 s). 31 Scans an ROS gegeben.",
  "hinweis_fehler": false,
  "einspeisung": {
    "laeuft": true,
    "bereit": true,
    "scans": 31,
    "letzter_scan_vor_s": 0.1,
    "lidar_scan_vor_s": 0.1,
    "neustarts": 0,
    "fehler": null
  },
  "slam_log": ["[INFO] [launch]: ...", "..."]
}
```

`hinweis` (hint) names the first step that is stuck: lidar, hand-off to
ROS, SLAM process, map reception. With `hinweis_fehler` the cause is usually
in `slam_log`. `einspeisung` is the scan feed into ROS. In addition there
are `lidar_odometrie` (position from lidar matching, number of successful
and rejected matches) and `fahrt` (`aktiv`, `text`, `schritt` (step),
`bahnen` (lanes), `dauer_s`, `grund` (reason) of the last mapping drive).

**Mapping drive.** The robot covers the room like a robot vacuum: to the
nearest wall, once all the way around with the wall on its right, then lanes
parallel to that wall, each `MAPPING_DRIVE_LANE_SPACING_M` (0.8 m) further
into the room, up to the opposite wall. On the lanes it does not turn
around, but drives forward, slides sideways and drives back in reverse
(mecanum). A lap shorter than `MAPPING_DRIVE_ISLAND_M` (5 m) counts as an
obstacle in the middle of the room: it leaves it and looks for the wall.
Values: `MAPPING_DRIVE_*` in `config.py`.

**When it may start (changed 10.12.):** while slam runs, or with always-on
mapping (E14) as soon as the main map is loaded and the lidar odometry runs.
In the second case it writes into the main map; a map paused by the user is
resumed. Refused (409) while a new map is still being founded („erst kurz
stillhalten“) and while a slam map waits to be adopted or discarded. On
`/map` the button „Kartierfahrt starten“ sits in the „Dauerkartierung“
section (before, only inside the collapsed slam box).

**Room by room (new 04.11.):** when the room is done, it does not stop. It
drives to the next spot where the map turns into the unknown (open door,
corridor, shadow behind furniture; a "frontier", „Lücke“ in the UI), looks
around there and seeks the next one -- until no reachable one is left. Then
it drives back to the origin and reports „Kartierfahrt fertig -- Karte
vollständig (n Lücken angefahren), zurück am Ausgangspunkt“. Even when it
cannot progress in the room (no wall in sight, stuck, the drive guard lets
nothing through), the drive no longer ends but moves on to the next
frontier. It skips unreachable frontiers; only after `FRONTIER_MAX_ERRORS`
(6) consecutive failures does it give up. `fahrt.luecken` counts the
frontiers visited. Values: `FRONTIER_*`, `MAPPING_DRIVE_RETURN`. Maximum
duration is now `MAPPING_DRIVE_MAX_S` = 1 h.

Technically it is a mode of the explorer (`state.autonomie.modus =
"karte"`). Therefore the same things end it as `explore`: `stop`,
`explore_stop`, any drive input ≠ 0, `home`, `set_home`, interaction and
`POST /api/mapping/stop`. The end is reported by `alert` „Autonomes Fahren
beendet: Kartierfahrt fertig -- …“. What **no longer** ends it (new 04.11.):

- _Page closed:_ only when neither a `/map` page nor the app is connected
  does it stop, and even then only after `MAP_WATCHER_WAIT_S` (20 s). A
  phone whose screen briefly turns off therefore no longer ends it.
- _Drive briefly gone (USB reset):_ it stops and continues after
  reconnecting (directly to the next frontier) if that happens within
  `MAPPING_DRIVE_RESUME_S` (60 s). `fahrt.unterbrochen` (interrupted) is
  `true` during that time. A `stop` discards the resumption.
- _Lidar briefly gone:_ it waits up to `MAPPING_DRIVE_LIDAR_WAIT_S` (30 s);
  for random exploring it stays at 3 s.

**Photos on the map (new 18.11.).** „📷 Foto hier“ on `/map` takes a photo
with `MAP_PHOTO_CAMERA` (the Orbbec, wide and fixed forward) while the pose
in the main map or a loaded map is confident. Automatic photos while driving
were removed on 24.11. (not needed, they filled the map); `auto` stays in the
replies as `false`, `POST /api/mapping/fotos/auto` is gone. Photos are
stored beside the map in `<name>_bilder/` (JPEGs plus `index.json`). The
index remembers the map's frame id; when the main map is replaced, the old
folder is set aside as `<name>_bilder.<stamp>.alt`. On `/map` every photo
is a small yellow arrow pointing where the camera looked; a click shows it.
`GET /api/mapping/ortung` contains `fotos`: `verfuegbar`, `auto`, `karte`,
`anzahl`, `stand` (counter, changes with every new or deleted photo),
`fehler`.

**Room and corridor labels (new 10.12.).** In the section „Räume und
Flure“ on `/map` you type a name („3.18“, „Flur 3. OG“), pick Raum or Flur
and tap the corners of the room on the map one after another (new 10.12., before: a dragged rectangle); tapping the first corner again or „Fertig“ closes the shape, „Punkt zurück“ removes the last corner, dragging moves the map. The labels belong to the stored map
(main map or a loaded one) and lie beside it in
`<name>_beschriftungen.json`; the live map of a mapping drive cannot be
labelled. As with the photos, the file remembers the map's frame id: when
the main map is replaced, the old file is set aside as
`<name>_beschriftungen.json.<stamp>.alt`. Where labels overlap (a room
inside a corridor), the smallest area counts. Used for: the healthbot's
emergency alert and Telegram report name the room at the person („NOTFALL
in 3.18“), and the helper search drives to points in labelled corridors
first. `GET /api/mapping/ortung` contains `beschriftungen`: `karte`,
`anzahl`, `stand` (counter, changes with every new or deleted label), or
null if labels are not set up. Limits: `MAP_LABEL_NAME_MAX` (40
characters), `MAP_LABEL_MIN_SIZE_M` (0.5 m), `MAP_LABEL_MAX` (200 per map), `MAP_LABEL_POINTS_MAX` (64 corners).

**Panoramas (new 18.11.).** „🔄 Rundum-Panorama hier“ on `/map` (or `POST
/api/mapping/panorama`): the robot turns on the spot in `PANORAMA_SHOTS`
(12) steps of 30°, rests `PANORAMA_SETTLE_S` and takes an Orbbec photo
after each. The turns are precise drive commands (lidar-measured, watchdog,
drive guard, room check); emergency stop, manual driving and every other
drive end the panorama, also between two turns. While it runs no automatic
photos are taken and the single turns are not reported as „Fahrbefehl“.
The shots are not stitched by image features (they fail on white walls and
cost CPU) but projected onto a cylinder at the heading the lidar measured
for each (about 0.5 s on the Pi). Each column comes almost only from the shot that looked most directly at it (`PANORAMA_BLEND_POWER`, soft seam of about ±3°), so close objects do not show twice despite parallax; a brightness factor per shot (least squares over the overlaps, `PANORAMA_GAIN*`) evens out exposure jumps. With `PANORAMA_KEEP_SHOTS` (off since 23.11.) the 12 single shots are kept in `<id>/00.jpg …` beside the panorama, their headings in `einzelbilder` (`datei`, `winkel`, `neigung`) of the entry, for re-stitching or a 3D model later; otherwise `einzelbilder` is empty. Columns run clockwise
from left to right, the centre looks along the first shot. The panorama is
stored with the photos (`art: "panorama"`, `aufnahmen`, `winkel` = heading
of the centre) and shown on `/map` as a light blue ring; a click opens a
viewer you can drag around 360°. `GET /api/mapping/ortung` contains
`panorama`: `verfuegbar`, `aktiv`, `text`, `schritt`, `von`, `grund`,
`kamera` (name of the selected camera), `kameras` (`[{name, label}]`) and
`neigung` (`{kamera, winkel, min, max}` for the camera on the tilt servo,
`null` without servo).

**3D map (new 24.11., `mapping/room3d.py`).** While the pose in the main
map or a loaded map is confident, the depth images of the Orbbec go into a
3D map of blocks (`MAP3D_VOXEL_M`, 5 cm) in the map frame: each image
(`MAP3D_HZ`, 2 per second) is turned into points in the robot frame, the
height is taken above the floor plane the depth camera sees, and the points
are moved to the map pose at the image's capture time (pose now, moved back
by the wheel odometry). Only points between `MAP3D_MIN_M` and `MAP3D_MAX_M`
(0.5–3 m) and up to `MAP3D_MAX_HEIGHT_M` count; no images while turning
faster than `MAP3D_MAX_OMEGA`. A block is shown once `MAP3D_MIN_HITS`
images saw it. The depth camera only runs while someone needs it: „● 3D
aufnehmen“ on `/map` keeps it on; with `MAP3D_WHEN_DEPTH_ON` the map also
grows whenever autonomous driving or the mapping drive has it on anyway.
Stored beside the map as `<name>_3d.npz` (every `MAP3D_SAVE_S` and on
shutdown); set aside as `<name>_3d.<stamp>.alt.npz` when the main map is
replaced or the block size changed. At most `MAP3D_MAX_VOXELS` blocks per
map, then only existing ones are strengthened. „🧊 3D-Ansicht“ opens a
WebGL view (no library): drag to rotate, right-drag or shift-drag to pan,
wheel or pinch to zoom, double click to fit; colour = height, a slider cuts
off everything above a height to look into rooms, the robot is a green
column. While open it reloads when `stand` moves. `GET /api/mapping/ortung`
contains `raum3d` (as `GET /api/mapping/raum3d`). Not removed yet: people
or doors that moved stay in the map until it is deleted.

Colour (new 24.11.): the colour image of `MAP3D_COLOR_CAMERA` (the Orbbec's
own) gives every point its colour if it was taken at most
`MAP3D_COLOR_MAX_DT_S` from the depth image. Depth pixels are placed in the
colour image with the same box as the overlay view `/tiefe/ueberlagert`
(fields of view plus `DEPTH_OVERLAY_SHIFT_PX` / `DEPTH_OVERLAY_ZOOM`): if the
overlay lines up, the colours do too; if colours sit beside the edges, adjust
those two values. Per block a running average over about
`MAP3D_COLOR_AVG_N` images. The view shows the real colours („echte
Farben“, switchable to height colours); blocks without colour (older
recordings) keep the height colour.

Surfaces and raw recording (test branch `feat/3d-surfaces`, 24.11.):
blocks are 3 cm (`MAP3D_VOXEL_M`, shown from `MAP3D_MIN_HITS` = 3 images).
Every point gets a surface normal from its neighbours in the depth image
(none across depth jumps larger than `MAP3D_NORMAL_MAX_JUMP_M` per pixel
step), averaged per block. The view draws each block as a round disc along
the surface with light shading („Flächen“, off = cubes as before). „⏺
Rohaufnahme fürs 3D-Modell“ additionally stores every image that goes into
the blocks in `<name>_roh/<stamp>/`: `NNNNN_tiefe.png` (16-bit, mm),
`NNNNN_farbe.jpg`, `frames.jsonl` (per image `i`, `t`, `pose` [x, y,
heading rad] in the map frame at capture time, `boden` [a, b, c] floor
plane, `farbe` {`box` [x0, y0, w, h] of the depth image in the colour
image, `groesse`}) and `meta.json` (depth size, fields of view, camera
mounting, range, and `karte2d`: the 2D occupancy grid with `aufloesung`,
`ursprung` [x, y], `breite`, `hoehe`, `frei_max`, `belegt_min`, `data_b64`
int8 per cell, row 0 = lowest y; also in the live `meta` message). At most `MAP3D_RAW_MAX_FRAMES` images. Download as ZIP
on `/map`; `python scripts/build_mesh.py <zip>` on a pc (needs `pip install
open3d opencv-python numpy`) fuses them into a coloured mesh (`.ply`, TSDF
fusion with marching cubes; options `--voxel`, `--trunc`, `--every`,
`--show`). The script adds a grey floor at height 0 from the free cells of
`karte2d` (the Astra often measures no shiny floor): thin lidar streaks are
removed, only free regions the robot drove in are kept, gaps up to `--floor-holes` m² enclosed by floor are filled (furniture legs; `--floor-cell`
tile size, `--no-floor`; `--karte-von HOST` fetches the map from
`/api/mapping/map` for recordings without `karte2d`). Walk through the model in first person: `python scripts/walk_mesh.py <model>.ply` (W/A/S/D walk, arrow keys look, R/F eye height, C walls solid on/off, starts at the robot's first pose). Live: `python scripts/build_mesh.py --live 10.42.0.62` (also
`pip install websockets`) connects to `WS /api/mapping/raum3d/live`, fuses
every image as it arrives and shows the growing model in a window (surface
refreshed every `--refresh` s, robot as a small coordinate cross); the
received images are kept in `live_<time>/` in the raw recording format, the
mesh goes to `live_<time>.ply` when the window is closed or on Ctrl+C. Each
client has its own queue of `MAP3D_LIVE_QUEUE` images: a slow pc misses
images, the robot never waits. `GET /api/mapping/raum3d` contains `live`
(number of connected clients).

**Choosing the camera (new 23.11.).** A selection field next to the
panorama button on `/map` picks the camera; the default is
`PANORAMA_CAMERA` (Orbbec, wider view). For the C270 on the tilt servo a
slider „Kamerawinkel“ sets its tilt for the turn (default
`PANORAMA_TILT_DEG` = 15° up, shows walls and furniture instead of floor).
The servo moves there first (`PANORAMA_TILT_WAIT_S`) and back to its
previous angle or auto mode afterwards. Stitching turns every ray by the
measured tilt of its shot, so vertical edges stay vertical and the seams
show no saw-tooth; the panorama is then cropped to the rows every
direction saw. The entry stores `kamera` and `neigung`, each single shot
its `neigung` too.

**Using the map (new 04.11.).** When a map exists, the robot knows where it
is in it. During mapping this applies immediately; afterwards (mapping
stopped) the map and the pose are kept, so it can drive in it right away. A
saved map is loaded with `POST /api/mapping/laden` or `map_load` (on the
`/map` page: the dropdown under „Karte nutzen“, new 23.11.; it replaces the
old list at the bottom and is locked during mapping); it then
looks for its pose at the map's origin, and if it cannot find itself there,
you show it with `POST /api/mapping/pose` or `map_pose` (on the `/map`
page: „Hier stehe ich“, tap, drag for the heading). Localization matches the
lidar scan against the map several times per second and thereby corrects
the odometry drift (E12). It would rather say "don't know" than something
wrong: it cannot tell apart two identical empty rooms (or one that looks the
same rotated by 180°); then it asks.

`GET /api/mapping/ortung`:

```json
{
  "ortung": {
    "karte": true,
    "name": "wohnung",
    "live": false,
    "pose": { "x": 2.1, "y": -0.4, "winkel": 87.0 },
    "sicher": true,
    "sucht": false,
    "text": "Lage in der Karte bekannt",
    "anteil": 0.93,
    "residuum_m": 0.031,
    "start": [0.0, 0.0, 0.0],
    "abgleiche": 412,
    "verworfen": 3
  },
  "spur": [[0.0, 0.0], [0.1, 0.02], "..."],
  "fahrt": {
    "aktiv": true,
    "art": "ziel",
    "nach_karte": true,
    "ziel": [3.5, -1.0],
    "weg": [
      [1.2, 1.8],
      [3.5, -1.0]
    ],
    "rest_m": 2.4,
    "grund": null
  },
  "kartierfahrt": { "weg": [], "ziel": null },
  "luecken": [[1.4, 1.85]],
  "healthbot": {"aktiv": true, "zustand": "anfahrt", "schritt": "fährt zur gemeldeten Stelle",
                "ziel": [2.5, -1.0], "radius_m": 1.5, "fahrt": {"aktiv": true, "weg": ["..."]},
                "opfer": null, "suchpunkte": [], "suchpunkt": null,
                "blickpunkte": [[2.5, 0.0, true]],
                "personen": [{"x": 2.4, "y": -0.9, "haltung": "liegt", "liegt": true}]}
}
```

`healthbot` (since 24.11., all in the map frame, empty without a map
check): `opfer` where the person on the floor lies once help is fetched,
`suchpunkte` the helper search points and `suchpunkt` the index of the one
it drives to, `blickpunkte` viewpoints around the spot as `[x, y, reached]`,
`personen` the people the camera currently sees, placed by camera direction
and lidar distance, with `haltung` (posture) and `liegt` (on the floor).

`anteil` (share) is the fraction of lidar points that hit a wall of the
map; below `NAV_MIN_SHARE` (0.45) a match does not count. `sicher`
(confident) means: one matched within the last 4 s. `sucht`: it is
searching for its pose. `start` is the map's origin, `abgleiche`/`verworfen`
count accepted/rejected matches. `spur` (trail) is the path driven (one
point per 10 cm), `fahrt.weg` the planned path, `luecken` (frontiers) are the
open transitions into the unknown (only while a `/map` page is open). The
`/map` page shows all of this on the map and has the buttons „Hierhin
fahren“ (drive here), „Hier stehe ich“ (I am here), „Person prüfen“ (check
a person, see "Healthbot"), „Zum Ausgangspunkt“ (to the origin) and „Fahrt
abbrechen“ (cancel drive). `healthbot` is `null` without a healthbot; `ziel`
and `fahrt` are only set for a check started in the map frame (`fahrt` is
the healthbot's own drive, `fahrt` above stays the goal drive). Values:
`NAV_*` in `config.py`.

**Always-on mapping (new 05.11., E14).** Without a separate mapping mode the
robot maps on every drive, into one **main map** (`LIVE_MAP_NAME` =
`hauptkarte`, under `data/maps/`; the active one is named in `_aktiv.json`).
It is loaded at server start; the pose is searched where it last stood
(0.5 m, then 1.5 m around it), then at the origin, then in the whole map. If
there is no map yet, it founds one as soon as the robot stands still for a
moment; that spot becomes the origin. A scan only goes into the map when the
pose passes a strict test (the integrate gate: good match, enough known
walls in view, no ambiguous corridor, no jump, consistent with the odometry,
not turning fast, not lifted or carried, lidar not just reconnected) -- and
only once the next two scans pass too. A scan that is a little off is only
skipped (`grund` says why, the map keeps growing); on real doubt the map
**freezes** (`zustand: "eingefroren"`) and stays bit for bit unchanged;
after 5 strict matches over at least 1.5 s it writes again (new 05.11.: was
10 over 3 s, which kept the map standing still on the robot). Walls
that were sure at load time can be weakened by a bad session at most to
"unknown", never to "free". It saves every `LIVE_MAP_SAVE_S` (60 s) when
something changed and on shutdown (`.npz` with the grid, plus `.pgm/.yaml`
and `.json` as with `save`); the last confident pose every 10 s. A saved
map loaded with `laden`/`map_load` becomes the main map and grows on. A tap
with „Hierhin fahren“ only works into known free space ("Ziel liegt
außerhalb der bekannten Karte" otherwise).

`GET /api/mapping/live` (also `kartieren` in `GET /api/mapping/ortung`):

```json
{
  "aktiv": true,
  "zustand": "bestaetigt",
  "grund": "Lage nach der Suche noch nicht bestätigt",
  "bestaetigt": 4,
  "von": 10,
  "name": "hauptkarte",
  "groesse_m": [12.0, 8.0],
  "aufnahmen": 412,
  "eingefroren_mal": 2,
  "pausiert_von": [],
  "zu_gross": false,
  "ms": { "eintragen": 2.7, "schnappschuss": 48.0 },
  "waechst": true,
  "gespeichert": 1793880534.1,
  "speicherfehler": null,
  "slam_karte": false
}
```

`bestaetigt`/`von`: confirmation progress. `pausiert_von`: who paused
(`"nutzer"`, `"slam"`). `zu_gross`: the map reached `LIVE_MAP_MAX_SIZE_M` and
does not grow further. `ms`: measured time per scan / per snapshot.
`slam_karte`: SLAM has stopped and its map is still loaded -- adopt or
discard it. SLAM stays optional as a first mapping with loop closure (large
apartments with round trips): while it runs, always-on mapping pauses.

**Way back (new 05.11.).** While the pose in the main map is confident it
drops a breadcrumb every 0.2 m („streng“ (strict) while the gate is writing);
a lost pose breaks the trail. `mission_start` sets the anchor `mission`;
`return` drives back along the trail: the planner prefers the cells along
the strict trail and lets the robot pass there with 0.20 m instead of 0.25 m
wall clearance (walls always stay walls); if it finds no path at all, it
drives the trail backwards. On every goal drive the cells along the trail
driven with a confident pose count as passable.

**Guessed paths (new 05.11.).** If no path leads through known free space --
e.g. two areas were mapped but the link between them was never scanned --
the planner guesses the likely one: unknown cells and narrow spots down to
`NAV_GUESS_CLEARANCE_M` (0.20 m) become drivable, unknown ones at
`NAV_GUESS_UNKNOWN_COST` (4×) the price; the trail driven itself
(`BREADCRUMB_CORE_M`) is passable even where the map has a wall -- a door
leaf, a person or noise when it was mapped. The robot drives it
(`fahrt.vermutet: true`, drawn in orange on `/map`) and replans every
`NAV_GUESS_REPLAN_S` (2 s) without stopping, while the map grows on site: as
soon as a sure path exists it takes it; if something is in the way it plans
around it; if not even a guess is left it stops with „kein Weg -- vor Ort ist
dort kein Durchgang“. Collision avoidance applies as always. Off with
`NAV_GUESS_PATHS = False`.

If the pose gets unsure on any map drive, it no
longer gives up after 4 s: it stops (`fahrt.wartet`), searches near the
trail, turns ±30° after 5 s, and continues after 3 good matches; after
`NAV_RELOCALIZE_WAIT_S` (20 s) it gives up and asks to be shown with „Hier
stehe ich“. `GET /api/mapping/ortung` additionally contains `kartieren`,
`brotkrumen` (`[[x, y, strict, piece], ...]`, the newest 600) and `anker`
(`{"mission": [x, y, radians]}`). Values: `LIVE_*`, `BREADCRUMB_*`,
`NAV_RELOCALIZE_*` in `config.py`.

**In the simulation** (`--mock`) there is neither Docker nor slam_toolbox;
the server then builds the map itself from the simulated lidar
(`mapping/simulation.py`, `status.simulation = true`). With
`ROSMASTER_MOCK_WOHNUNG=1` the imaginary room becomes an apartment with two
rooms, a door and furniture -- for trying out the room-to-room continuation.

### Healthbot

The healthbot checks whether a person is fine: drive there, overview from the
camera pose (lying? on the floor? moving?), address them by voice, call for
help if there is no answer (alarm music, `alert` `emergency`). Commands go over the WebSocket (`health_check`, `health_stop`,
`health_wache`); the page `GET /healthbot` shows the run.

**Nudging removed (09.12.).** The robot no longer touches the person: the
step `anstupsen` and all `HEALTH_NUDGE_*` settings are gone (decision E19).
Whoever lies, is on the floor or sits slumped and gives no understood answer
gets help right away. If the wheels spin against the person while closing in,
it backs off `HEALTH_HELP_BACK_M`. The status fields `stupser` (always `[]`)
and `stupsen_aktiv` (always `false`) stay for older clients; the state
`anstupsen` no longer occurs. The sections on earlier robot tests below
describe nudging as it was then.

| Endpoint                     | Returns                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| ---------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GET /healthbot`             | page with the run: steps with reasons, traffic lights of the four signs, camera image with the person                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| `GET /healthbot/status`      | `aktiv`, `zustand`, `schritt`, `timeline` (steps `{zeit, zustand, text}`), `checks` (the four signs, each `{name, titel, zustand, text, ...}`), `urteil` (verdict), `ziel` (target), `alarm`, `stupser` (always `[]` since 09.12.), `wache`, `stupsen_aktiv` (always `false` since 09.12.), `person` (`{box, kp, winkel}` from the current frame while the check looks at the person, otherwise `null`; no longer set on the way home), `kamera` (camera the keypoints belong to, overlay only on `/camera/<kamera>/stream`); in `--mock` also `simulation` and `szenen` (scene names) |
| `POST /healthbot/simulation` | only `--mock`: `{"szene": "liegt", "x": 2.0, "y": 0.5}` puts a simulated person into the scene (`x`/`y` optional). 400 with `fehler` for an unknown scene, 404 without mock.                                                                                                                                                                                                                                                                                                                                                                             |

Every finished check (any outcome) is stored as a run like the tests below
(`typ: "health"`), so it can be looked at later without the robot. The
record has `target_frame` (`"odom"`/`"karte"`); `ziel` in the status has
`rahmen`.

**Point on the map (new 23.11.).** On the `/map` page „🧍 Person prüfen“ and
a tap on the map (`POST /api/mapping/person`) start a check in the map
frame: it drives there by map (arrives early when blocked within
`HEALTH_BLOCKED_ENOUGH_M`), turns towards the point and only picks a person
whose position (lidar distance in their direction + map pose) lies within
`HEALTH_AREA_RADIUS_M` of it; someone elsewhere in the room is ignored.
Someone lying on the floor is below the lidar plane: from outside the area
it is enough that the line of sight passes through it, and from inside the
area (a check „here“) they count for the person search as soon as the
camera sees them (the approach watch keeps the lidar check, so it does not
stop for someone lying elsewhere in the room). The
page draws the area and the drive. To address the person it turns until
their face (keypoints nose/eyes) is centred for up to `HEALTH_FACE_S`, the
camera tilt follows the person under check (eye contact) and holds still
while it watches for movement. It goes home by map.

**Map choice on the healthbot page (new 23.11.).** A dropdown above the map
on `GET /healthbot` offers „Ohne Karte (Odometrie)“, the map in use (or
„Live-Karte“) and every saved map. Picking a saved map loads it
(`POST /api/mapping/laden`). With a map chosen, the page draws the map
pose (`state.karte.pose`), a tap sets a goal in the map frame and „Zum Ziel
fahren & prüfen“ sends `health_check` with `rahmen: "karte"`; the button is
locked while `karte.sicher` is false. Without a map it works as before in
the odometry frame. A goal tapped in one frame is dropped when the frame
changes.

**Healthbot map drawn like `/map` (changed 24.11.).** The map on the
healthbot page now uses the same drawing as `/map` (`webapp/mapview.js`):
the whole occupancy grid from `GET /api/mapping/map`, x to the right, y up,
the pose, start, healthbot area and drive from `GET /api/mapping/ortung`.
A line above the map names what is shown („Angezeigt: Karte „…“ · Lage
sicher“ or odometry without map). In the map frame a tap either sets the
person's place or, with „Hier stehe ich“, the robot's pose
(`POST /api/mapping/pose`). „Zum Ziel fahren & prüfen“ in the map frame posts
`POST /api/mapping/person`, so the healthbot page and `/map` share the same
checks and reasons. A WebSocket `health_check` with `rahmen: "karte"` also
goes through these checks (`MapControl.check_person`), and drives by map use
the breadcrumb corridor of goal drives; the way home leads back to where the
check started.

**After the robot test of 24.11.** Changes from the first test with people:

- **Area search.** If nobody lying is seen from where the robot arrived
  (person behind a table or sofa), it drives to up to
  `HEALTH_VIEWPOINT_MAX` viewpoints on a circle of `HEALTH_VIEWPOINT_RADIUS_M`
  around the spot (`HEALTH_VIEWPOINT_STEP_DEG` apart, each looked at for
  `HEALTH_VIEWPOINT_SEARCH_S`). With a map, points too close to walls
  (`HEALTH_VIEWPOINT_CLEARANCE_M`) are skipped. Only then does it look for
  anyone at all, facing the spot again. The record lists them in `viewpoints`.
- **Several people.** Of all people in the image the one on the floor is
  chosen (`pick_patient`: lying before slumped before sitting before
  standing, then the nearer one in the area), no longer the largest box.
- **Nudging.** Whoever lies, is on the floor or sits slumped and does not
  answer gets nudged. Closing in starts at `HEALTH_APPROACH_SPEED` (0.18 m/s)
  and slows down within `HEALTH_APPROACH_SLOWDOWN_M`, never below
  `HEALTH_APPROACH_MIN_SPEED` (the motors do not start at smaller values).
- **Answers count.** The answer to „Geht es Ihnen gut?“ is interpreted:
  words from `HEALTH_WORDS_WELL` („ja“, „mir geht es gut“, …) mean
  responsive, words from `HEALTH_WORDS_UNWELL` („nein“, „schlecht“,
  „Schmerzen“, „nicht gut“, …) raise the alarm without nudging
  (`grund` „sagt, dass es ihr nicht gut geht“). Unwell words win. Someone on
  the floor who says they are well is asked once more. The record has
  `wellbeing_interpretation`, `posture`.
- **Speaker dropouts.** A sentence that did not come out (USB reset) is said
  once more; before a question it waits up to `HEALTH_AUDIO_WAIT_S` for the
  speaker or microphone to come back.
- **Drive lost.** When the drive connection drops during a check, the check
  pauses (its time limits stand still). When the drive is back it stays
  paused until lidar, pose frames and, driving by map, the map position are
  back too (a USB hub reset takes them along), at most `HEALTH_RECOVER_S`,
  then goes on where it was. A helper lost during the outage is first looked
  for again on the spot; while leading it says `HEALTH_HELPER_RESUME_CALL`.
  Drive back within `HEALTH_DRIVE_RECONNECT_S`: nothing else happens; later,
  before the alarm the check is cancelled. Once a person needs help it is
  never cancelled for this: it calls for help with music (emergency alert
  „Antrieb ausgefallen“) and keeps waiting up to `HEALTH_HELP_DRIVE_WAIT_S`;
  when the drive is back the music stops and it goes on fetching help,
  otherwise it ends in `hilfe` with the music on. The record counts the
  dropouts in `drive_losses`.
- **Gentle stops while fetching help.** Planned stops in the helper search
  brake along the watchdog ramp instead of cutting the motors, and short gaps
  in the helper's detection are bridged by coasting (`HEALTH_HELPER_COAST_S`):
  stop/go reset the USB hub and the board dropped off.
- **Faster.** The healthbot's own drives (to the spot, viewpoints, home,
  helper search) use `HEALTH_DRIVE_SPEED` (0.35 m/s, still capped by
  `AUTONOMOUS_MAX_SPEED`); turning while searching uses `HEALTH_SEARCH_OMEGA`
  0.5 rad/s. When someone is in the image who does not count yet and is not
  clearly upright, it holds still for `HEALTH_SUSPECT_HOLD_S` and then turns
  on at `HEALTH_SUSPECT_OMEGA_FACTOR` of that speed instead of sweeping past,
  at most `HEALTH_SUSPECT_MAX_S` per search.
- **Fetching help** (`HEALTH_FETCH_HELP`, on). After the alarm the state is
  `hilfe_suchen`: the robot looks for an upright person at least
  `HEALTH_HELPER_MIN_FROM_VICTIM_M` from the victim. It first turns on the
  spot, then drives to search points across the mapped area
  (`HEALTH_HELPER_POINT_SPACING_M`, `HEALTH_HELPER_POINTS_MAX`, each turned for
  `HEALTH_HELPER_LOOK_S`), for at most `HEALTH_HELPER_SEARCH_S`. It drives up
  to `HEALTH_HELPER_TALK_M` to the helper and says `HEALTH_HELPER_CALL`. Then
  `hinfuehren`: it drives to the victim at `HEALTH_LEAD_SPEED` and checks
  with the lidar behind it (`HEALTH_FOLLOW_MAX_M`, ±`HEALTH_FOLLOW_HALF_DEG`)
  whether someone follows. Nobody behind for `HEALTH_FOLLOW_LOST_S`: it
  stops, says `HEALTH_HELPER_WAIT_CALL` and waits up to `HEALTH_LEAD_WAIT_S`,
  at most `HEALTH_LEAD_TRIES` times, then goes on alone. At the victim it
  says `HEALTH_HELPER_ARRIVED`. Nobody found: `HEALTH_HELPER_NONE`, home and
  alarm music as before. Without a map it turns on the spot and then looks
  from where the check started (someone reported it from there). The
  record has `helper` (`opfer`, `gefunden`, `gefolgt`).

**Helper search away from the person (01.12.).** Anyone in the same room
would have noticed the person on the floor already, so the helper search no
longer starts there. With a map the search points are at least
`HEALTH_HELPER_POINT_MIN_FROM_VICTIM_M` (5 m) from the person, nearest first;
a map without such points (a single room) falls back to
`HEALTH_HELPER_POINT_FALLBACK_M` (2.5 m). Without a map it drives straight
back to where the check started and looks around there; it only looks around
on the spot when the check started there.

**Robot test of 10.12.** The way to the person was shown correctly on
`/map`, but the robot drove criss-cross into chair rows, lost the helper
while leading and stopped every ~30 s for ~2 s (decision E21):

- **Shortest way for the alarm.** `HEALTH_RANDOM_ROUTE` now only applies to
  search drives (viewpoints around the spot, helper search points). The
  drive to the spot, to the person, leading and home always take the
  shortest route, and so does the drive back to where the check started
  (the first helper search point).
- **Furniture in the planner.** Map routes also avoid tables and chairs
  from the 3D map (`NAV_USE_FURNITURE`, `NAV_FURNITURE_*`) as a soft
  obstacle and prefer open aisles (`NAV_OPEN_DISTANCE_M`, `NAV_OPEN_COST`).
- **Close-in by map.** A person found farther than `HEALTH_CLOSE_PLAN_M`
  (2 m) is approached along a planned route to `HEALTH_CLOSE_TARGET_M`
  (1.0 m) from them (step „fährt über die Karte hin“), then looked for again
  for up to `HEALTH_CLOSE_PLAN_SEARCH_S`; the last bit is straight as
  before. Nearer, or without a map, it closes in straight. Since E20 the
  depth camera measures the distance; the robot keeps between
  `HEALTH_CLOSE_MIN_M` (0.7 m) and `HEALTH_CLOSE_MAX_M` (1.3 m).
- **Leading in reverse.** With a map, `hinfuehren` reverses to the victim
  along the planned route (`HEALTH_LEAD_REVERSE`): the front lidar
  (±`HEALTH_FOLLOW_HALF_DEG`, up to `HEALTH_FOLLOW_MAX_M`) and the camera (an
  upright person within `HEALTH_FOLLOW_CAMERA_M`) watch the helper. It stops
  `HEALTH_LEAD_STOP_M` (1.2 m) short of the victim, so it ends with its back
  to them. The record's `helper` gets `rueckwaerts`. Without a map it drives
  forward as before.
- **Helper search.** Points in a corridor labelled on `/map` come first
  (after the start place in round 1).
- **No more blind spells.** The lidar is read in blocks (`LIDAR_BULK_READ`);
  a guard stop for a missing scan no longer counts as blocked, so it does
  not plan a detour into the next row.

**Robot test of 09.12.** A person found farther than `HEALTH_CLOSE_MAX_M`
(1.6 m) is first approached to `HEALTH_CLOSE_TARGET_M` (1.1 m) before the
observation (step „fährt näher heran“), keeping them centred, drive guard
on, at most `HEALTH_CLOSE_MAX_S`. The distance is the smaller of the lidar
and the size in the image (`HEALTH_SIZE_*`), since the lidar passes over
someone lying.

**Robot test of 07.12.** Follow-up fixes:

- **Helper walking away.** Once it drives to a helper, only
  `HEALTH_HELPER_DROP_FRAMES` (5) frames in a row of them lying give them up
  (seen from behind the posture is often unclear). When lost it turns towards
  the last bearing and looks for a helper candidate again in both cameras;
  `HEALTH_HELPER_LOST_S` is 4 s.
- **Search points in room middles.** Per grid cell `search.search_points`
  takes the freest spot from a distance field (`search.room_field`) in which
  unknown cells and the map edge count as walls. It needs
  `HEALTH_HELPER_POINT_CLEARANCE_M` (1.0 m); narrow places fall back to
  `HEALTH_HELPER_POINT_MIN_CLEARANCE_M` (0.6 m). The order is a short tour
  by path length around walls (nearest neighbour plus 2-opt), so one room is
  done before the next; unreachable points are dropped. With
  `HEALTH_RANDOM_ROUTE` the grid is shifted at random per search and round;
  round 1 starts at the spot where the check began, later rounds are planned
  from the current pose (decision E19).
- **Second camera.** `HEALTH_WIDE_CAMERA` (`"orientierung"`, the fixed Orbbec
  colour camera, 66° against 45° of the C270; `None` = off) gets its own pose
  detection on the shared Hailo, active only during a check (not in the
  mock). Person search, approach watch and the helper search, confirmation
  and chase use the tilt camera first and the wide one for people the tilt
  camera does not see yet; the same person in both is tied by bearing
  (`HEALTH_WIDE_MATCH_DEG`, 10°). Centred only in the wide camera for
  `HEALTH_WIDE_TAKEOVER_S` (1.5 s): the check runs through the wide camera
  and never mixes frames of both cameras. The status `kamera` then names the
  wide camera. The tilt servo ignores wide-camera keypoints; suspects seen
  only in the wide camera are turned towards.
- **Only understood answers count.** `assessment.understood()` accepts
  wellbeing/answer words or `HEALTH_WORDS_RESPONSE`; other text („nur
  Unverständliches gehört“) is no answer, so scraps of nearby talk no longer
  skip the nudging. A nudge reaction by voice needs an understood answer too;
  a lying person who gives no clear answer to the follow-up is nudged before
  the alarm.
- **Localization after a jump.** A homing map drive ignores the lift alarm
  while the map tracking is sure and its last scan was accepted, but not a
  second alarm within `NAV_LIFT_TRUST_MAP_S` (5 s), which counts as really
  lifted. The lost search around the prediction needs `NAV_LOST_MIN_SHARE`
  (0.7); after `NAV_LOST_GLOBAL_AFTER` failed stages the radius grows by
  `NAV_LOST_RADIUS_GROW` (×2) up to
  `NAV_LOST_MAX_RADIUS_M` (3 m). The whole map is only searched with
  `NAV_LOST_GLOBAL` (default `False`): a similar room elsewhere fits as well
  (07.12.: a wrong pose at x=9.5).

**Fourth robot test of 24.11.** Follow-up fixes:

- **Stops before the reported spot.** The spot is where the person lies, so
  the drive there is watched: it ends `HEALTH_SPOT_STANDOFF_M` (1.2 m) before
  the spot (homing `last_reason` „kurz vor der Stelle“), or as soon as someone
  lying in the spot's area is confirmed over `HEALTH_SPOT_CONFIRM_FRAMES`
  frames within `HEALTH_SPOT_WATCH_M` of it („liegende Person in Sicht“).
  Before, it drove onto the spot; when that lay just behind the person it
  drove round them and into their legs.
- **Wheel slip.** Odometry counts on when the wheels spin against a body. Now
  the lidar checks it: if the wheels gained at least `HEALTH_SLIP_MIN_WAY_M`
  within `HEALTH_SLIP_WINDOW_S` while the median distance ahead (points within
  ±`HEALTH_SLIP_HALF_DEG`) shrank by less than `HEALTH_SLIP_RATIO` of that,
  the robot is blocked. Closing in then ends („Räder drehen durch -- steht an
  der Person“) and a nudge ends with `Kontakt`. Windows turning more than
  `HEALTH_SLIP_MAX_TURN_DEG` do not count.
- **Room to turn.** When no nudge brought a reaction, or it could not get
  close, it backs off `HEALTH_HELP_BACK_M` (0.3 m) before looking for help.
- **Search rounds.** The helper search repeats its points until
  `HEALTH_HELPER_SEARCH_S` is up and calls `HEALTH_HELPER_ROUND_CALL` at the
  start of each further round; the record's `helper` gets `runden`. Before,
  it gave up after one round (18 s in the test).

**Third robot test of 24.11.** Follow-up fixes:

- **Nudge reaches the person.** `HEALTH_NUDGE_SPEED` is 0.09 m/s, above the
  motor minimum `HEALTH_APPROACH_MIN_SPEED`; at 0.05 the wheels crept and
  stalled, and the stall counted as `Kontakt` after 10–13 cm without touching
  anyone. Contact now means: driving at full nudge speed while odometry gains
  less than `HEALTH_NUDGE_STALL_M` within `HEALTH_NUDGE_CONTACT_S`. A command
  the guard scaled below the motor minimum counts as the guard holding.
  `HEALTH_NUDGE_MARGIN_M` 0 means the drive guard does not hold for obstacles
  during the nudge at all; the depth is limited by odometry
  (`HEALTH_NUDGE_DEPTH_M` past the measured air), time and the dead man's
  switch.
- **Helper search over larger distances.** Search points
  `HEALTH_HELPER_POINT_SPACING_M` (5 m) apart, `HEALTH_HELPER_SEARCH_S` 180 s.
  While driving to a search point it watches the camera: an upright person
  confirmed over `HEALTH_HELPER_CONFIRM_FRAMES` frames ends the drive (homing
  `last_reason` „Person unterwegs gesehen“). On spotting a helper it calls
  `HEALTH_HELPER_HAIL` at once without stopping.
- **Chase and call.** If the helper gets `HEALTH_HELPER_AWAY_M` further than
  the nearest they have been, it follows at `HEALTH_HELPER_CHASE_SPEED` and
  calls one of `HEALTH_HELPER_STOP_CALLS` every `HEALTH_HELPER_STOP_CALL_S`,
  for up to `HEALTH_HELPER_CHASE_S`, until it is within `HEALTH_HELPER_TALK_M`;
  then `HEALTH_HELPER_CALL` and leading as before. Out of sight it turns
  towards where they were last seen and gives up after
  `HEALTH_HELPER_LOST_S`. The record's `helper` gets `hinterher: true`.

**Second robot test of 24.11.** Follow-up fixes:

- **Helper is never the victim.** A helper must look upright (`sitzt`,
  `steht`, `aufrecht`; an unclear posture does not count) in
  `HEALTH_HELPER_CONFIRM_FRAMES` frames in a row, be at least
  `HEALTH_HELPER_MIN_FROM_VICTIM_M` from the victim by lidar, and must not be
  in the direction of the victim (within the angle a circle of
  `HEALTH_HELPER_SIGHT_M` around the victim covers). With a map it first
  drives away: search points closer than
  `HEALTH_HELPER_POINT_MIN_FROM_VICTIM_M` to the victim are left out.
  Someone who stops looking upright while it drives up, or is lost for
  `HEALTH_HELPER_LOST_S`,
  is dropped and the search goes on (it used to stop doing anything).
  Reaching the helper: `HEALTH_HELPER_TALK_M`, or the drive guard holding for
  `HEALTH_HELPER_HOLD_S`, or `HEALTH_HELPER_APPROACH_S` passed.
- **Nudging with missing scans.** While closing in, a missing or stale scan
  no longer ends the approach: it goes on with the last distance minus the
  way driven, for up to `HEALTH_APPROACH_BLIND_S`.
- **Map drives.** A jump in the lidar picture (lift check) stops the drive,
  searches the pose again and plans anew, up to `NAV_LIFT_PAUSES` times per
  drive; before, fast driving or turning ended map drives. Healthbot goals in
  or behind a wall move up to `HEALTH_GOAL_SNAP_M` to the nearest drivable
  spot (`goal_snap_m` of homing, `snap_m` of `plan_path`).
- **Battery.** Autonomous drives slow down (`AUTONOMOUS_BATTERY_FACTOR`) only
  when the battery stays below `BATTERY_WARN_V` for `BATTERY_LOW_HOLD_S`; a
  dip while the motors start no longer halves the speed.

How "lying" is decided (since 23.11.): the person under check is tracked
from frame to frame (a second person walking past does not take over). The
torso angle, the box shape and, for a body lying along the camera's line of
sight, hips above the shoulders or a strongly shortened torso
(`HEALTH_FORESHORTEN_RATIO`) count as lying. Over the observation all frames
vote (`HEALTH_LYING_SHARE`); the `text` of the `liegend` sign then ends with
„(in k von n Bildern liegend)“. Motion is measured on the nose and the
middles of the left/right keypoint pairs (the model often swaps left and
right on someone lying), only on points with at least
`HEALTH_MOTION_KP_MIN_CONF`, as the median distance from their median
position (single outlier frames do not count), mean of the three most mobile
points, against `HEALTH_MOTIONLESS_PX` (10 px). The threshold scales with the
size of the person in the image (`HEALTH_MOTIONLESS_REF_DIAG_PX`). The watch tolerates
the person being lost for up to `HEALTH_AUTO_GAP_S`.

### Fall detection (wifi CSI)

A second Raspberry Pi with an ESP32-C5 detects falls from how the wifi signal
passes through one room (channel state information); it runs its own HTTP
server (port 8080, `GET /api/v1/fall`, see the API_DOKU of that project).
The robot polls it every `FALL_LINK_POLL_S` (0.5 s, `health/fall_link.py`).
There is one detector, so there is one room: a point on the main map set by
hand in advance.

On a **new** alarm (`active_alert.id` not seen before):

- fall watch on and room set: the healthbot check starts at the room point
  like `health_check` with `rahmen: "karte"` (source `"sturz"`), the alarm is
  acknowledged at the detector (`POST /api/v1/fall/acknowledge`, `by`
  `FALL_LINK_BY`) and an `alert` (emergency) goes to all;
- the check does not start (no map, pose unknown, healthbot busy …):
  `alert` (warning) with the reason, no acknowledgement; it is tried again
  quietly every `FALL_LINK_RETRY_S` (3 s) as long as the detector still
  reports the alarm, so a fall during another check is not lost;
- fall watch off: `alert` (warning), the robot stays put.

An alarm already latched at the first answer of the detector, or before the
watch was switched on, is ignored: it is not a reason to drive off (the
`alert` on switching the watch on says so). The watch
is off after every server start. A detector that does not answer is shown as
`verbunden: false` and polled again; the robot does not care otherwise.

With `--mock` and no address the link simulates quiet values; `POST
/sturz/test` then simulates a fall (latched `FALL_LINK_SIM_LATCH_S`).

| Method | Path | Body | Answer |
|---|---|---|---|
| GET | `/sturz/status` | – | `url`, `kamera_url` (MJPEG stream of the detector's room camera or null), `simulation`, `verbunden`, `fehler`, `aktiv`, `raum` (`{name, x, y}` map frame or null), `konfidenz`, `schwelle`, `aktivitaet`, `aktivitaet_text` (German), `klassen` (probability per class), `klassen_text` (German labels), `warm`, `alarm` (the detector's `active_alert` or null), `verlauf` (`[[seconds ago (negative), confidence], …]`, last `FALL_LINK_HISTORY_S`), `alarm_marken` (new 10.12.: one entry per new alarm of the detector, armed or not, `[[seconds ago (negative), alarm confidence or null, test], …]`, same window; a fall triggered by hand on the detector does not raise `konfidenz`, so the chart marks it from here), `ereignisse` (last alarms, newest first: `id`, `zeit` (unix s), `konfidenz`, `test`, `reaktion`) |
| POST | `/sturz/einstellungen` | `{"url": "http://10.42.0.80:8080" \| null, "raum": {"name", "x", "y"} \| null}`, both optional | status as above; 400 `{"fehler"}` if malformed. Kept in `FALL_LINK_STATE_PATH` (`~/.rosmaster/sturz.json`) |
| POST | `/sturz/raum/hier` | `{"name": "Küche"}` (optional) | room point = current map pose; 409 if the pose is not confident |
| POST | `/sturz/test` | – | triggers a test alarm at the detector (`POST /api/v1/fall/test-alert`) or in the simulation; 409 `{"fehler"}` if unreachable |

The presentation (`/praesentation`, slide "Sturzerkennung") shows the curve,
the classes and the room camera, has the fall watch switch, a test fall and a
collapsed setup form; after an alarm that sends the robot it switches to the
healthbot slide.

### Condition detection (live view on `/healthbot`)

Live view of the condition detection, without starting a check (new 23.11.):
which detector delivers the person boxes, all people with their keypoints,
"lying" for the tracked person per frame and as a vote over the last
`CONDITION_VIEW_HISTORY_S`, its posture, its movement, the watch, the
healthbot state and the last pose model comparison. Since 24.11. it is part
of the healthbot page (sections „Zustand live“, „Wache“, „Erkennung“,
„Modellvergleich“, switch „Live-Erkennung“); the old page `/zustand` only
redirects there.

While the page asks (switch on), the pose detection runs (user `zustand-seite`, see
`PoseDetection.activate`); without a request for `CONDITION_VIEW_LEASE_S`
the server switches it off again, so the Hailo is free.

| Endpoint | Returns |
|---|---|
| `GET /zustand` | redirect to `/healthbot` (since 24.11.) |
| `GET /zustand/status` | `seite_aktiv`; `erkennung` (`personenboxen` = `PersonDetection` status with `verfahren`, `pose` = pose status, `modell` = HEF file name); `skelett` (keypoint pairs); `personen` (each `{box, kp, score, winkel, verfolgt, liegend}`, `liegend` is a sign as in `checks`); `zustand` (`liegend` this frame, `liegend_ueber_zeit` vote, `bewegung`, each a sign; `haltung` (posture over the frames, see below), `rumpfwinkel`, `bilder`, `zeitraum_s`, `schwellen`); `wache` (`{an, liegt_seit_s, noetig_s}`); `healthbot` (`aktiv`, `zustand`, `schritt`, `alarm`, `urteil`); `modellvergleich` (see below or `null`) |
| `POST /zustand/benchmark` | stores a pose model comparison, sent by `scripts/bench_pose.py`: `{"bild": "...", "modelle": [{"modell": "yolov8s_pose_h10.hef", "hailo_ms": 12.3, ...}]}`, 1 to 8 models, only numbers and texts as values. The server adds `zeit` (Unix time) and keeps it in `CONDITION_BENCHMARK_FILE`. 400 with `fehler` if invalid. |

Keypoints and boxes are fractions of the image (0..1), as in
`/interaktion/pose`.

**Posture and the motionless sign (new 24.11.).** `haltung` is one of
`liegt`, `zusammengesackt` (head at or below the shoulders), `sitzt` (torso
above `HEALTH_UPRIGHT_DEG`, thighs flatter than `HEALTH_SIT_THIGH_DEG`),
`steht` and `aufrecht` (upright, legs not in the image), taken as the most
frequent posture over the frames. Sitting or standing still is not a warning
sign: `bewegung` is then `ok` with the text „ruhig, sitzt aufrecht (kein
Warnzeichen)“ and carries the key `haltung`. Motionless only counts lying or
slumped. Someone sitting quietly on an office chair therefore never adds a
sign, and neither the check nor the watch raise an alarm for it (the watch
only reacts to lying anyway).

### Test runs

Reproducible measurements for camera, pose and microphone: the robot announces
each phase („Stell dich links neben mich …“; left/right always seen from the
test person) and records readings, images and sound. The page `GET /tests`
guides through it. While a microphone test runs, recognized speech commands are
not executed (this includes a spoken „Robi, stopp“; use the stop button).

Tests never drive, with one exception: `mikro_fahrt` (new 05.11.) spins the
wheels while the robot stands on its stand, to measure how much motor noise
hurts speech recognition (stopped, slow 0.15 m/s, fast 0.35 m/s, turning
1.0 rad/s; `TESTS_MOTOR_*`; forward and turning only). It needs `podest: true`
in the start request, runs through the watchdog (dead man's switch), and ends
on `POST /tests/stop`, any drive input ≠ 0, `stop`, `move`/`turn`,
`explore`, `interaction_start`/`follow`, `home`, `goto`, `map_load`,
`health_check`/`health_stop`/`health_wache`, and when the last client
disconnects. The verdict lists hits per wheel condition, e.g.
`aus 2/2, langsam 2/2, schnell 1/2, drehen 0/2`.

| Endpoint                    | Returns                                                                                                                                                                                                                                                                                                                                                                              |
| --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `GET /tests`                | the tests page                                                                                                                                                                                                                                                                                                                                                                       |
| `GET /tests/katalog`        | `{"kategorien": {key: name}, "tests": [{id, kategorie, titel, kurz, art, faehrt?, anleitung[], phasen[{name, titel, anweisung, dauer_s, satz?, bedingung?, fahrt?}]}]}`; `faehrt: true` = the test spins the wheels, then each phase has `bedingung` (wheel condition) and `fahrt` (`{vx, vy, omega}` or `null`)                                                                     |
| `GET /tests/status`         | the running test: `aktiv`, `test`, `titel`, `art`, `phase`, `phase_titel`, `anweisung`, `satz`, `rest_s`, `live` (current readings), `gehoert` (microphone); always `letzter` (last run), `meldung`, `ordner` (folder on the Pi), `simulation`, `token` (GitHub token present) and `upload` (`auto`, `laeuft`, `ausstehend` = runs not uploaded yet, `letzter`, `fehler`, `hinweis`) |
| `GET /tests/liste`          | `{"laeufe": [...]}`, newest first: `name`, `typ` (`"test"` / `"health"`), `test`, `titel`, `kategorie`, `beginn`, `abgebrochen`, `urteil`, `notiz`, `phasen[{titel, kurz}]`, `bytes`, `hochgeladen`, `upload_commit`, `upload_zeit`, `upload_fehler`                                                                                                                                 |
| `POST /tests/start`         | `{"test": "<id>", "podest": true}` starts a test (`podest` only needed for tests with `faehrt`); 400 with `fehler` if unknown, already running, a sensor is missing, the stand was not confirmed, or (for `faehrt`) another drive or the healthbot watch is active                                                                                                                   |
| `POST /tests/stop`          | cancel the running test (the run is still stored, marked `abgebrochen`)                                                                                                                                                                                                                                                                                                              |
| `POST /tests/notiz`         | `{"name": "<run>", "text": "…"}`: note on a run (what stood out); counts as a change, so the run is uploaded again                                                                                                                                                                                                                                                                   |
| `GET /tests/zip?name=<run>` | the run folder as a ZIP                                                                                                                                                                                                                                                                                                                                                              |
| `POST /tests/hochladen`     | `{"namen": [...]}` (optional, without = all new ones) uploads runs to GitHub; `{ok, hochgeladen[], commit, fehler}`                                                                                                                                                                                                                                                                  |
| `POST /tests/loeschen`      | `{"namen": [...]}` or `{"alle": true}` deletes runs on the robot (copies on the `testdaten` branch stay); refused while a test runs or an upload is in progress; `{ok, geloescht[], fehler}`, 400 if nothing was deleted                                                                                                                                                             |

**Storage.** Each run is a folder `~/.rosmaster/tests/<date>_<time>_<test>/`
on the Pi (`TESTS_FOLDER`) with `ergebnis.json` (readings, summary per phase,
verdict, note, and in `meta` the code commit/branch, the computer, all scalar
settings and the test definition, so old runs stay comparable after
thresholds change), `bilder/` and, for microphone tests, two WAV files:
`ton.wav` is what the speech recognition hears (after the speech filter),
`ton_roh.wav` the unfiltered input, to see clipping and to replay the run
with other filter settings. Each microphone sample also stores `filter`
(the values from `/sprache/status`), and the phase summary adds
`uebersteuert_max` (largest clipped share; above 0 the capture gain is too
high) and `verstaerkung_db` (filter gain distribution).

**Upload.** After every run the robot pushes all runs that are not uploaded
yet to the branch `testdaten` of the repository (`TESTS_GIT_BRANCH`,
`TESTS_GIT_AUTO_UPLOAD`), each into `tests/<name>/`, plus `index.json` and
`README.md` (a table GitHub renders). The Pi's working tree and branch stay
untouched (separate git index, `commit-tree`). It needs a GitHub token with
write access in `~/.rosmaster/github_token` (`TESTS_GIT_TOKEN_FILE`, file only
readable by the user); the token travels as an HTTP header, never in the URL,
the log or the git config. Without a token, or when GitHub is not reachable,
runs stay pending and go along with the next upload. In `--mock` nothing is
uploaded automatically.

**Results without the robot.** Everything uploaded is on GitHub:

- Browse: <https://github.com/TheEmpire002/SPE-ROSMASTER-X3/tree/testdaten>
  (README with all runs, newest first).
- Machine-readable: `index.json` with `{branch, erzeugt, anzahl, laeufe: [{name, datum, typ, test, titel, urteil, abgebrochen, simulation, notiz, code_commit, pfad}]}`.
  Raw: `https://raw.githubusercontent.com/TheEmpire002/SPE-ROSMASTER-X3/testdaten/index.json`,
  one run: `.../testdaten/tests/<name>/ergebnis.json`.
- Locally without touching your branch:

```bash
git fetch origin testdaten
git show origin/testdaten:index.json
git worktree add ../testdaten origin/testdaten   # all files as a folder
```

```python
import json, urllib.request
base = "https://raw.githubusercontent.com/TheEmpire002/SPE-ROSMASTER-X3/testdaten/"
index = json.load(urllib.request.urlopen(base + "index.json"))
run = json.load(urllib.request.urlopen(base + index["laeufe"][0]["pfad"] + "ergebnis.json"))
```

### Miscellaneous

| Endpoint                     | Returns                                         |
| ---------------------------- | ----------------------------------------------- |
| `GET /`                      | the bundled web app                             |
| `GET /einstellungen`         | the web app's settings page                     |
| `GET /diagnose`, `GET /logs` | the web app's diagnostics page                  |
| `GET /tests`, `GET /healthbot` | test runs and healthbot pages (see above); `GET /zustand` redirects to `/healthbot` |
| `GET /praesentation`         | presenter mode: slides that show the robot station by station, with live demos (see below) |
| `GET /static/...`            | its files (`webapp/`)                           |
| `GET /docs`                  | automatically generated HTTP overview (FastAPI) |

**Presenter mode (`/praesentation`).** A slide show for presenting the robot
to an audience (`webapp/praesentation.*`, own WebGL model in
`webapp/robot3d.js`, no internet needed). 15 stations: title, hardware
(only the parts the team added), architecture, driving, lidar, map, 3D
room, AI (with person tracking), interaction, speech (with the live
microphone feed and its problems), fall detection, healthbot, Telegram
(scripted chat with the help map), problems ("Problemchen und
Wehwehchen"), thanks. Each station shows live data and has buttons
that send the normal commands over `/ws` (`move`, `turn`, `goto`, `home`,
`collision`, `interaction_start`, `follow`, `say`, `health_check`, ...), so
the watchdog and all limits apply as usual. It uses no new endpoints.

The look follows the team's slide deck (Siemens colours, animated
interstitials between slides). Each `<section>` picks its interstitial with
`data-transition` (`lidar` default, `assemble`, `circuit`, `drive`, `grid`,
`depth`, `detect`, `wave`, `pulse`; the styles live in the `TRANSITIONS` map
in `praesentation.js`) and its origin point with `data-sweep`. Animations use GSAP 3.13 (free standard
license), stored in `webapp/vendor/` because the robot network has no
internet. `webapp/presenter-data/` holds the recorded office map and the
office point cloud from the deck (title slide, 3D slide). The page is a
1920 × 1080 stage that scales to any screen.

- **Manual driving on every slide:** hold W/A/S/D/Q/E. The page sends
  `drive` at 10 Hz while keys are held and one zero `drive` on release
  (the dead man's switch catches anything lost). Default 0.2 m/s and
  0.8 rad/s, with Shift 0.4 m/s and 1.5 rad/s, always clamped to the
  server's `limits`. Releasing the window (blur, tab switch) stops.
  The HUD at the bottom shows the pressed keys and the speed.
- **Helping the localization (map slide):** the mode „Hier stehe ich“
  sends `map_pose`: click on Robi's real position, drag for the heading.
  When the localization is unsure, a banner offers exactly this. Mouse
  wheel zooms, right-drag pans, right-click shows the whole map; a normal
  click sends `goto`.
- **3D slide:** switch between the recorded office („Aufnahme Büro“) and
  the live blocks from the robot.
- **Healthbot slide:** the six steps, the four checks and the camera of the
  pose detection with its overlay (boxes, skeleton, „liegt“ in red, the
  judged person as „Healthbot prüft“). While the slide is shown it polls
  `/healthbot/status` and `/zustand/status`; the latter keeps the pose
  detection on, as on the `/healthbot` page. Camera and map take turns in
  two tiles: the big one on the right and a small one bottom left. The map
  (from `/api/mapping/ws`, like the map slide) shows Robi and his track, the
  healthbot's own route (`healthbot.fahrt`), the check area, „Verletzte
  Person“ (found person, or the reported spot until then), viewpoints, the
  numbered helper search points with the path still ahead, and the people
  the camera sees. The big tile follows the phase: map while the healthbot
  drives, the main camera (`standard` from `/cameras`) while it looks
  around (`anfahrt` without a drive, `hilfe`, `hilfe_suchen`), otherwise the
  pose camera with the overlay. A click on the small tile (or `K`/`C` in
  operator mode) swaps until the next phase; its × (or Shift+`K`) switches
  the map off completely, remembered in the browser. The big „NOTFALL“ goes
  away after 10 s; the verdict stays on the camera.
  „Check hier starten“ (and `G`) sends `health_check` in the map frame at
  Robi's pose when a map is loaded and the localization is sure, otherwise
  without a frame. Only in the map frame does the helper search use points
  far from the person (`HEALTH_HELPER_POINT_MIN_FROM_VICTIM_M`); without it
  Robi looks for a helper where the check started.
- **Operator mode („Regie“), the fallback when a live demo fails:** a tap on
  `^` (the key left of 1) arms it. Armed, only a small dot and the result of
  the last key show at the bottom left; the key list appears while `^` is
  held. Another tap disarms it. The keys send normal commands (so the
  watchdog applies) or override only what the slide shows:

  | Key (armed)  | Where       | Action |
  | ------------ | ----------- | ------ |
  | `O`          | everywhere  | `map_pose` at the remembered spot („I am standing here“) |
  | Shift+`O`    | everywhere  | remember the current pose as that spot (browser storage; do it before the talk) |
  | `T`          | everywhere  | type a sentence, Enter sends `say` |
  | `B`          | everywhere  | type a command, Enter sends `speech` (as if heard; during a check it is the person's answer) |
  | `M` · `H` · `X` | everywhere | `say_stop` · `home` · quiet cancel (`stop`, `health_stop`, `goto_cancel`, `say_stop`) |
  | `G` · `J` · `L` | healthbot | `health_check` · answer „ja“ (`speech`) · simulated person (mock) |
  | `1`–`6` · `.` `,` | healthbot | show this step / next / previous (display only) |
  | `7` · `8` · `0` | healthbot | show the emergency alarm · show „ansprechbar“ · back to the live display |
  | `R`          | healthbot   | `say` the sentence of the shown step |
  | `K` · `C`    | healthbot   | swap map and camera · main camera ⇄ pose camera (display only) |
  | Shift+`K`    | healthbot   | map tile off / on |
  | `1` `2` `3` `4` `0` | interaction | `interaction_start`, `follow`, `follow_pause`, `follow_resume`, `interaction_stop` |
  | `+` · `-`    | interaction | `camera_tilt` ±5° |
  | Shift+`1`–`4` · Shift+`0` | interaction | show a gesture as recognised · back to live (display only) |

  W/A/S/D/Q/E, the slide keys and Esc keep working while armed.

| Key                              | Action                                         |
| -------------------------------- | ---------------------------------------------- |
| W A S D · Q E (hold)             | drive forward/left/back/right, turn left/right |
| Shift + drive key                | drive fast                                     |
| → · ↓ · Space · PageDown · `n`   | next step or slide (clicker)                   |
| ← · ↑ · PageUp · `p` · Backspace | back                                           |
| Home / End                       | first / last slide                             |
| Esc (or the „STOPP“ button)      | emergency stop: sends `stop` and `health_stop` |
| `F`                              | full screen                                    |

`#5` in the URL opens slide 5; `?alle` shows all steps at once (rehearsal).
On the mock server the healthbot slide also offers the simulated person.

---

## Developing without the robot

```bash
python main.py --mock
```

starts the same server on your own computer at `http://localhost:8000`.
All endpoints and messages behave as on the robot:

- **Drive:** simulated, with deliberate wheel slip. Drive commands appear
  in the log.
- **Lidar:** scans an imaginary room (8 × 6 m with a pillar) that moves in
  accordance with the motion. Localization, homing and collision avoidance
  can be fully tried out with it. With `ROSMASTER_MOCK_WOHNUNG=1`: two rooms
  with a door, a cupboard and a sofa.
- **Mapping:** without Docker; the map is built in Python from the
  simulated lidar. Mapping drive, localization and goal drive work as on the
  robot.
- **Camera:** one moving test image per camera (`orientierung`, `personen`).

`driver: "mock"` in the `state` message shows that you are in the
simulation.

---

## Extending

If you add new features in your own branch:

**New WebSocket command**

1. Add it to the header comment in `protocol.py` (that is the contract).
2. Add a branch `if kind == "…":` in `_handle()` in `api/server.py`.
3. Update this file (`docs/api.md`).

**New HTTP endpoint**: in `create_app()` in `api/server.py`, next to the
existing `@app.get(...)`. It then appears automatically under `/docs`.

**Do not restructure existing messages.** The web app and the ESP rely on
the field names. Add a new field or a new `type` instead; additional fields
do not disturb any existing client.

**Always drive through the watchdog.** Anyone generating drive commands
themselves (such as an autonomy block in the server) calls
`watchdog.submit(DriveCommand(...))`, never the driver directly. Only then
do limiting and the dead man's switch apply. See `navigation/homing.py` as
the model.

**Where things are** (`robot/src/rosmaster_assist/`):

| File                      | Content                                                                        |
| ------------------------- | ------------------------------------------------------------------------------ |
| `protocol.py`             | message format, `DriveCommand`                                                 |
| `api/server.py`           | all endpoints, WebSocket handling, background loops                            |
| `config.py`               | all limits and settings in one place                                           |
| `safety/watchdog.py`      | limiting, dead man's switch and acceleration ramp                              |
| `safety/collision.py`     | collision avoidance during manual driving (via the drive guard)                |
| `safety/drive_guard.py`   | footprint-based collision check for all drives                                 |
| `navigation/odometry.py`  | position estimation                                                            |
| `navigation/localizer.py` | lidar matching against the start-point scan                                    |
| `navigation/homing.py`    | homing                                                                         |
| `navigation/maneuver.py`  | precise drive commands (`move`, `turn`); the lidar measures distance and angle |
| `sensors/lidar.py`        | reading the lidar (real and simulated)                                         |
| `sensors/camera.py`       | camera (CSI, USB, test image)                                                  |
| `drive/`                  | motor drivers (real and simulated)                                             |
