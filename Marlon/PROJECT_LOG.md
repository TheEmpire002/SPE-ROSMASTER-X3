# Project log – helper robot on the ROSMASTER X3

This file is our **living final documentation**. Every work step is recorded
here: what we did, why, what came out of it and what went wrong. At the end of
the project it is the basis for the final report and the presentation.

> **Rule:** Append new entries at the bottom of the project diary (newest
> last), with a date. Technical details for developers are in `docs/` – this
> file holds the story behind them and what we learned from it.

---

## 1. Goal and starting point

**Goal:** A helper robot that moves around an apartment, perceives people and
interacts with them. It is controlled via an app, drives back to its start
point on its own, explores autonomously and is meant to react to gestures and
speech in the future.

**Platform:** Yahboom ROSMASTER X3 with these components:

- mecanum wheels,
- Raspberry Pi 5 (16 GB) with Hailo-10H AI accelerator (AI HAT+ 2),
- RPLIDAR A1,
- Orbbec depth camera and Logitech C270,
- expansion board (STM32) for motors, IMU and lights.

**Team and focus areas:**

| Who                   | Focus                                                                  |
| --------------------- | ---------------------------------------------------------------------- |
| Ben (Tr3nben)         | FastAPI server, web app, driver, lidar localization, homing, API docs  |
| Marlon Wehr           | Autonomous driving, sensor check and hardware analysis, interaction/AI |
| Magnus Luciano Schell | Repo maintenance, ESP32 CSI (branch `ESP32-CSI`)                       |

**Fundamental decision:** We do not use ROS in the main system, but pure
Python with a FastAPI server as the only way in and out (see
`docs/decisions.md`, E1/E2). ROS2 Foxy is still in Docker on the Pi, but only
serves as a comparison.

---

## 2. Project diary

### 27.10.2026 – Basic framework (Ben)

- **What:**
  - FastAPI server with WebSocket protocol, web app with drive controls and camera image.
  - Watchdog (dead man's switch after 0.5 s), speed limit.
  - Lidar localization via scan matching, homing to the start point, collision avoidance when driving by hand.
- **Why:** one channel for everything, and everyone can develop without the robot (`--mock`).
- **Result:** The robot can be controlled from a browser at `http://10.42.0.62:8000`.
- **Problems:**
  - At first the Orbbec camera delivered only a single image and had to be forced to MJPG.
  - USB devices disconnected every now and then. Ben therefore built in automatic reconnecting.

### 27.10.2026 – First autonomy attempt with ROS2 (Marlon)

- **What:** a lidar explorer (`Marlon/autonomous_driving/x3_explorer.py`) in the
  ROS2 Docker container, started with one command via `x3.sh`.
- **Result:** The robot drove, but collided.
- **Cause:** The lidar was mirrored left/right and rotated by −90°
  (fix in commit 59013a5: `--no-flip --front-offset -90`).
- **Problems:**
  - The driver node hung after USB resets without reporting an error.
  - The start order lidar → driver mattered.
- **Lesson:** The mounting orientation of every sensor is checked first with a simple hand test.

### 28.10.2026 – Sensor check and hardware analysis (Marlon)

All results are in [`sensorcheck_2026-10-28/SUMMARY.md`](sensorcheck_2026-10-28/SUMMARY.md),
the raw data in `robot-protokolle/2026-10-28_sensorcheck/`.

- **USB resets – cause found:**
  - They did not happen because of a flat battery, but on **CPU load spikes at 2.4 GHz**.
  - The over-current message came on all ports at the same time. Presumably the hub feeds back through the expansion board (backfeed).
  - At 2.0 GHz the resets were gone in the measurement. In the later test, however, a few lidar resets did occur, see below.
- **Lidar:** front = raw angle −90°. The real scan rate is 7.5–7.8 Hz.
- **Gyro z:** large bias of +0.389 rad/s and wrong sign. Only usable with correction.
- **Odometry:** It is accurate. The drive command alone overestimates the motion by 10–30 %.
- **Battery:** 10.1–10.3 V – charge soon.

### 28.10.2026 – Autonomous driving test 1 in Ben's server (Marlon)

- **What:**
  - The explorer now runs directly in the FastAPI server instead of in ROS2: `navigation/explorer.py`.
  - It drives randomly, picks free directions and names obstacles by their lidar shape (wall, chair, table, person): `navigation/obstacles.py`.
  - It detects people via the camera (OpenCV HOG): `sensors/people.py`.
  - The web app has its own panel for it; the commands are `explore` and `explore_stop`.
- **Why:** one system instead of two. The same safety (watchdog, emergency stop) applies to all ways of driving.
- **Test without the robot:** `python Marlon/autonomous_driving/test_obstacles.py` simulates a room. All cases pass.
- **Result:**
  - PR #3 is merged into main.
  - On the real robot, lidar, camera, person detection and autonomy status work.
  - The lidar orientation matches the camera image.
- **Problems:**
  - At the first real start the robot was standing **on the table**. We aborted, because the lidar cannot see edges or drops. From now on autonomous driving runs **only on the floor**.
  - Even at 2.0 GHz there were two lidar resets (11:12 and 11:13). Ben's code reconnects on its own. The real solution, however, remains in hardware: a hub without backfeed.

### 28.10.2026 – Concept "interactive robot" (Marlon)

- **Inventory on the Pi:**
  - The AI chip is a **Hailo-10H** (40 TOPS, 8 GB of its own memory). It can run image models and small language models.
  - A pose model ships with it (`yolov8s_pose_h10.hef`, 17 body keypoints).
  - The Logitech C270 is mounted at the front and tilted slightly upwards.
  - For listening and speaking, a USB microphone and a USB speaker have been mounted since 28.10.
- **Decisions:**
  - Gestures for version 1: follow/stop and come here/go away.
  - They are detected from the body pose on the Hailo instead of with a hand model. That also works at 1–4 m distance and leaves the CPU free.
  - Speech: it listens (Vosk, offline) and answers with a voice (Piper, offline) through the speaker, and additionally as text in the app.
  - "Thinking" runs **hybrid**: Claude API when there is internet, otherwise locally (later the LLM on the Hailo), as a last resort template sentences.
  - **The language model never controls directly.** Driving always goes through behavior and watchdog.
- **"Consciousness":**
  - A mind layer with inner state: energy, curiosity, mood, attention.
  - Plus a memory of recent events and a visible stream of thoughts in the app.
  - Plus expressive movements and the voice.
- **Plan in stages:**
  1. Docs
  2. Perception
  3. Behavior
  4. Speech
  5. Mind and thinking
  6. Local LLM, faces
- **Developer docs:** [`docs/interaction.md`](../docs/interaction.md)

### 28.10.2026 – Rebuild: microphone and speaker, docs created (Marlon)

- **What:**
  - A USB microphone (C-Media) and a USB speaker ("UACDemoV1.0") are mounted. The robot therefore gets a voice already in version 1 (Piper, offline).
  - The C270 was unplugged during the rebuild and goes back to its place at the front.
  - This project log, `docs/interaction.md` and decisions E5/E6 are created.
- **Findings:**
  - After the reboot the Pi ran at 2.4 GHz again, because the clock limit only applied until the next reboot.
  - Shortly after booting, `dmesg` already showed 61 over-current messages on all buses.
  - The USB power supply thus remains the biggest hardware risk.

### 28.10.2026 – Clock permanently at 2.0 GHz, overheating (Marlon, agreed with Ben)

- **What:**
  - `/boot/firmware/config.txt` now contains `arm_freq=2000`, with a comment and a reference to `docs/hardware.md`.
  - The backup is called `config.txt.vor-arm_freq-2026-10-28`. To undo: delete the line.
- **Why:** The limit set at runtime was lost on every reboot (see previous entry).
- **Code changes:**
  - Ben's server needs no change, because its loops are timed by the clock and not by computing time.
  - `scripts/check_hardware.py` now shows CPU clock, temperature and throttling. It warns when the limit is missing, e.g. after a new image.
- **Findings:**
  - Another session had started `sudo dpkg --configure -a`. That built an nvidia driver module (DKMS), which is pointless on the Pi.
  - As a result the Pi ran at 84 °C and throttled to 1.5 GHz (`throttled=0xe0006`). Board and lidar kept dropping off USB.
  - Lesson: do not drive and do not test while the Pi is compiling. The USB resets also depend on temperature, not only on the clock.

### 28.10.2026 – Interaction stages 2 and 3: hand signals and behavior (Marlon)

- **What:**
  - `sensors/pose.py`: body pose with YOLOv8 pose on the Hailo-10H, 10 frames/s, 17 body keypoints per person. The Hailo is only active while the interaction is running and is reopened after errors. In the mock, a simulated person acts out the gestures.
  - `interaction/gestures.py`: detects follow (arm above the head), stop (both hands above the shoulders), come here (waving) and go away (sideways swipe).
  - `interaction/behavior.py`: follow at 1.0 m, come here up to 0.7 m, go away 1 m backwards, stop. Direction from the camera, distance from the lidar.
  - Server and web app: commands `interaction_start/stop`, `follow/follow_stop`, field `state.interaktion`, endpoints `/interaktion/status` and `/interaktion/pose`. New panel "Interaktion"; the skeleton is drawn over the camera image.
- **Why this way:**
  - Gestures from the body pose instead of a hand model (E5): the Hailo computes them, the CPU stays free, and arms are visible even from 2–3 m away.
  - The wiring is a copy of the explorer pattern. Only one program steers at a time, and any manual input cancels.
- **Problem and solution:**
  - In the first test, waving also triggered "go away". Cause: all measures are computed in shoulder widths. If the person briefly turns sideways, the shoulder width becomes tiny in one frame, and a small hand movement looks huge.
  - Solution: take the median of the shoulder width over the time window.
  - The "arm held horizontally forward" as stop was dropped. In 2D it looks almost like a hanging arm.
- **Result (local, mock):**
  - `test_gestures.py` and `test_obstacles.py`: all passed. Smoke test: 19 of 19.
  - Sequence in the mock: come here → "bin da", go away → "Abstand genommen", follow, stop. Cancelling via manual control and via "Autonom fahren" works.
- **Open:** check on the Pi whether the Hailo delivers the pose (`/interaktion/status`, fps). Then the driving test **on the floor**.

### 28.10.2026 – Speech output through the USB speaker (Marlon)

- **What:**
  - `interaction/voice.py`: The robot speaks through the USB speaker (ALSA "UACDemoV10"). Chain: Piper (offline, voice `de_DE-thorsten-medium`) → `aplay`. If Piper is missing, espeak-ng speaks, otherwise it only logs.
  - The behavior announces what it is doing: „Ich folge dir.“, „Ich komme.“, „Da bin ich.“, „Wo bist du?“, „Da bist du ja.“, „Okay, ich halte an.“. On an emergency stop it says „Halt.“, on server start „Ich bin bereit.“ (audible self-test).
  - Server: new commands `say {text, vorrang}` and `say_stop`, field `state.stimme`, endpoint `/stimme/status`. Settings `VOICE_*` in `config.py`.
  - Web app: display "Stimme" (what it is saying right now) and a field "Sagen" in the interaction area.
  - Docs: `docs/api.md`, `interaction.md`, `hardware.md` (setting up Piper), `architecture.md`, new decision E7.
- **Why this way:**
  - Offline, so that announcements and „Halt.“ work without internet too, like the reflexes (E6).
  - A separate thread with a queue: a sentence takes 1–2 s, and the server and the drive loop must not wait that long.
  - Piper and aplay run as separate processes. If one crashes or the speaker is missing, the server keeps running, and a stop can cut off the current sentence immediately.
  - The speaker is addressed by its name instead of the card number and thus survives USB resets.
  - Identical sentences within 4 s are swallowed, the queue holds at most 3. Otherwise it would keep saying „Wo bist du? Da bist du ja.“ non-stop while following.
- **Problem and solution:**
  - Anyone typing in the new text field would have steered the robot: the web app drives with the arrow/WASD keys, and the space bar is the emergency stop. Solution: keyboard control ignores keys while a text field has focus.
  - Without a speaker the voice reported `spricht = true` although nothing could be heard. Later that would have muted speech recognition for no reason. Now `spricht` is only true when sound actually comes out.
- **Result (local, without speaker):**
  - `Marlon/interaction/test_voice.py`: 17 checks passed (queue, priority, fallback to text, sentences on gestures). `test_gestures.py` still passes.
  - Smoke test of the server in the mock: „Ich bin bereit.“ at start, `say`, greeting on "Interaktion an", announcements for the gestures, „Halt.“ on stop.
- **Open:** install Piper and the model on the Pi (instructions in `docs/hardware.md`). Then check whether the speaker can be heard, how long the delay until sound is and whether the volume is right.

### 28.10.2026 – Full check on the Pi, camera fixed to the C270 (Marlon)

- **What:** Checked everything on the Pi, with `robot-protokolle/` as reference. Plus a test of the image chain camera → Hailo pose without server and without drive.
- **Findings from the previous start:**
  - The C270 was missing, only the Orbbec was there.
  - 299 over-current messages in 9 minutes. Board, lidar and hub kept dropping off, and the server got no image.
  - After rebooting with the C270 plugged back in, this was gone.
- **Findings now:**
  - Clock 2.0 GHz active, not throttled, ~51 °C.
  - All devices present: C270 (`video0`/`video1`), Orbbec RGB (`video2`), board (CH340), lidar (CP2102, `/dev/rplidar`), microphone FongLun, speaker UACDemoV10.
  - Over-current only during boot, plus once at s 241 on all ports at the same time. That fits the hub's backfeed.
  - Afterwards `ttyUSB0`/`ttyUSB1` swapped places. The driver still finds the board, because it searches via `/dev/serial/by-id` and excludes the lidar via `/dev/rplidar`.
  - espeak-ng is installed, Piper is still missing. So for now the voice speaks with the fallback voice.
- **Result of the pose test:**
  - The C270 was selected automatically (V4L2, MJPG 640×480).
  - Hailo ready, stable **10 fps** (393 frames in 40 s), 1–2 people detected.
  - **Not a single new over-current message under Hailo load.**
- **Problem and solution:**
  - Until now the camera was selected only by index (`CAMERA_INDEX = 0`). If the Orbbec registered first after a reset, it would be `video0`, and gestures would be searched for in the wrong camera.
  - New: `CAMERA_NAME = "C270"` in `config.py`. The camera with this name is tried first. If it is missing, the old order applies.

### 28.10.2026 – "Everything crashes": cause NVIDIA build, packages removed (Marlon)

- **Occasion:** Camera, motor and lidar kept failing for the team.
- **Findings (uptime ~21 min):**
  - `lsusb` showed only the root hubs. Since s 1234 there were constant over-current messages, ~4900 counts at the end.
  - 83 °C, throttling (`throttled=0xe0008`), load ~6.7.
  - The cause was again `sudo dpkg --configure -a` from a laptop session. An `apt install mpg123` had failed at 13:32 because dpkg still wanted to configure the nvidia package, and afterwards `dkms` built the nvidia module with `make -j4`. That happens again with every `apt` call.
  - **The loop sustained itself:** every re-registration of the devices (Orbbec, lidar motor) triggered the next overload. The hub ports reported `cannot reset (err -71)`. This time the C270 dropped off too, although it is plugged directly into the Pi.
- **What:**
  - Stopped the build. Removed `nvidia-kernel-dkms` with `dpkg --purge` so that it does not start again. Then `dpkg --configure -a` and deleted all 44 nvidia/cuda packages (`apt-get purge`). Checked beforehand with `apt-get -s`: no Hailo package affected, `hailo1x_pci` stays in DKMS, `/dev/hailo0` is there.
  - Installed `mpg123`, `dpkg --audit` is clean.
  - `scripts/check_hardware.py` now has the section "USB power". It shows whether new over-current messages are coming in right now and whether the Pi is installing or compiling in the background.
- **Result:**
  - About 2 min after the build ended, the loop stopped on its own; no reboot was needed.
  - All devices are back (hub, board, lidar, Orbbec, C270, microphone, speaker), the symlinks are correct.
  - Afterwards 0 new over-current messages, 61 °C.
- **New insight:** On the Pi 5, all four USB sockets hang on **one** shared power switch (1.6 A in total). That "all ports at the same time" report therefore does not prove backfeed. It only shows that the sum of all devices exceeded the limit. Hardware recommendations in `docs/hardware.md`, section "USB resets".

### 28.10.2026 – Stress test without Orbbec, with a full battery (Marlon)

- **Occasion:** Check whether the first hardware measures (battery full at 12.0 V, Orbbec unplugged) are enough.
- **What:** Planned a 15-min test: lidar, voice and driving alternating (announcement, 3 s each turning left and right with omega ±0.6, 2 s each forward and back at 0.1 m/s, 4 s pause). Every 10 s the over-current counter, USB disconnects (`journalctl`), temperature and load were recorded. The C270 was not plugged in, **so Hailo pose and gestures were not tested**.
- **Result:**
  - At rest (only lidar, voice, board) **no** new message for minutes.
  - While driving, **+160 over-current messages and 83 USB disconnects** in 4.5 min, with increasing frequency. The speaker dropped out at times. Test aborted after 4.5 min so that no endless loop develops.
  - **Every reset began 0–5 s after the start of a turn**, i.e. when all four motors start up at the same time. Driving straight at 0.1 m/s did not trigger any.
  - 55–62 °C, load ≤ 1.5, no throttling. So heat and computing load are not the cause this time.
- **Conclusion:** The inrush current of the motors pulls down the 5 V supply that the Pi and the hub also run on. This cannot be fixed with software alone. It needs the separate 5 V supply from `docs/hardware.md` ("What to do on the robot", point 4).
- **Software bugs found along the way, fixed:**
  - **Drive commands could go to the lidar.** After a dropout the lidar re-registered one second before the board. Ben's driver then took "the only device" and connected to the lidar. Now the driver picks `/dev/myserial` first (udev rule via vendor and product ID) and always excludes the lidar. Checked on the Pi: every reconnect went through `/dev/myserial`.
  - **Ctrl+C did not stop the server.** uvicorn waited forever for the camera stream to end, which never ends. Because of that the cleanup (motors off) did not run either. Now open connections are cut after 3 s (`SHUTDOWN_TIMEOUT_S`). Checked on the Pi with an open stream: stopped after 4 s, cleanup complete.
- **Afterwards: endless loop even when standing still.** After restarting the server (old version) the counter rose from 5129 to 5752 in 4 min without the robot driving. With the server stopped, the counter stopped immediately. Cause: after every successful reconnect the lidar motor starts up, the inrush current triggers the next dip, and the wait time started at 1 s again every time. So the server restarted the motor every few seconds.
  - **Fixed:** If the lidar fails again within 60 s after reconnecting (`LIDAR_STABLE_S`), the wait time keeps growing (1 → 2 → 4 … 30 s) instead of starting over. Checked locally with a fake lidar.
  - The lidar port on the hub (1-1.4) then stopped registering at all. Then the only help is replugging the lidar cable or switching the robot off and on.

### 29.10.2026 – Cross-check: lab power supply instead of battery (Marlon)

- **Occasion:** Check whether the resets while turning are caused by the battery. For this the robot is connected to a lab power supply instead of the battery. The Orbbec was plugged in again, the C270 was not.
- **Setup:** Robot **on a pedestal** so that it does not roll away. The wheels spin freely in the air, so the motors run without load.
- **What:** Started the new version from the laptop on the Pi (with the lidar fix `LIDAR_STABLE_S`), first watched 2 min at rest, then the same stress test as on 28.10. for 5 min (210 s driving, turns with omega ±0.6, forward/back at 0.1 m/s).
- **Result:**
  - At rest: no message. The 25 over-current messages since the start all came from switching on.
  - Driving: **0 over-current messages, 0 USB disconnects** (battery on 28.10.: +160 and 83 in 4.5 min). Lidar without reconnecting (2333 revolutions), 51 °C, no throttling. It really did drive: the odometry moved, and the lidar localization corrected 1277 times.
  - When plugging and unplugging the C270 and the speaker during operation, all USB devices dropped off for 3 s shortly afterwards (+18 messages). The server survives that. _Clarified later:_ the event coincided with stopping the server, and the cause was a software bug (Hailo start during shutdown, see next entry), not the replugging.
- **Conclusion (at first):** The cause was supposedly the supply from the battery; the power supply held the voltage.
- **Corrected by the battery cross-check (next entry):** On the pedestal there are 0 resets with the battery as well. So the difference to 28.10. is not battery versus power supply, but mainly the **load on the wheels**. Orbbec and computing load are still ruled out.

### 29.10.2026 – Cross-check: full battery on the pedestal, shutdown bug fixed (Marlon)

- **Occasion:** The power supply test ran on the pedestal. So it was open whether the power supply helps or just the missing load. Therefore the same test with the battery in the same setup.
- **Setup:**
  - Robot **on the pedestal**, wheels free in the air (as in the power supply test).
  - **Battery charged to 100 %**, measured via the board (`get_battery_voltage`): 12.3 V before the test, 12.2–12.3 V afterwards.
  - Orbbec **and** C270 plugged in, speaker plugged in. The server fetched images from the C270 the whole time.
  - Version from the laptop (with `LIDAR_STABLE_S`), Hailo pose off because the interaction was not running.
- **What:** Watched 2 min at rest, then the same stress test as on 28.10. and with the power supply: 5 min, of which 210 s driving (announcement, 3 s each turning with omega ±0.6, 2 s each forward and back at 0.1 m/s, 4 s pause).
- **Result:**
  - At rest: no new message.
  - Driving: **0 over-current messages, 0 USB disconnects** (counter stayed at 19 from switching on).
  - Lidar 3335 revolutions without reconnecting, camera 6566 frames without reopening, 50–53 °C, no throttling (`throttled=0x0`).
- **Comparison:**

  | Date   | Setup                          | Supply           | Voltage | Over-current / disconnects while driving |
  | ------ | ------------------------------ | ---------------- | ------- | ---------------------------------------- |
  | 28.10. | no pedestal, wheels under load | battery          | 12.0 V  | +160 / 83 in 4.5 min                     |
  | 29.10. | pedestal, wheels free          | lab power supply | –       | 0 / 0 in 210 s                           |
  | 29.10. | pedestal, wheels free          | battery          | 12.3 V  | 0 / 0 in 210 s                           |

- **Conclusion:** Without load on the wheels, the battery is enough too. The resets occur when the motors start up against load: then the inrush current is much higher than with freely spinning wheels. Whether the power supply absorbs this under load will only be shown by a **test on the floor**. First on the power supply, then on the battery. Other differences to 28.10.: the lidar fix `LIDAR_STABLE_S` was not yet in place then, and the battery had 12.0 instead of 12.3 V.
- **Shutdown bug found and fixed:**
  - **Observation:** When stopping the server, all USB devices dropped off twice for about 2 s (most recently +12 messages at 08:15:06). The event from the power supply test, which we had blamed on the replugging, also happened during shutdown.
  - **Cause:** `PoseDetection.stop()` wakes up the pose thread so that it exits. But the thread did not check afterwards whether it should stop, and first opened the Hailo. The HailoRT log says "Creating vdevice" at 08:15:06.890, in the same second as the overload. Starting up the Hailo briefly draws a lot of current.
  - **Fixed** in `sensors/pose.py`: after waking up, the thread exits if `stop()` woke it. Started and stopped twice on the Pi: counter 31 → 31, no more Hailo start during shutdown.

### 29.10.2026 – Diagnostics page: all failures in one place (Marlon)

- **What:**
  - New page `/diagnose` (also `/logs`), reachable via the button "Diagnose" at the top of the main page; "Steuerung" leads back from there. A dot on the button already shows on the main page when something is wrong (yellow = warning, blinking red = critical).
  - `diagnostics.py` collects in the background: battery voltage (new: `read_battery()` in the driver) with history and voltage drops, the Pi's USB overload counter, undervoltage and throttling (`vcgencmd get_throttled`), temperature and clock, USB disconnects from the kernel log, state of drive, lidar, cameras and Hailo, errors from the server log, hanging build processes (`dpkg`, `cc1` …).
  - From this it derives **problems in plain language**: what happened, what it means, "Was tun?" as steps. Problems can be marked as seen; if one occurs again afterwards, it reappears.
  - Plus a timeline (what happened when – to spot connections like "voltage drop while driving → USB disconnect"), the server log with filter and search, and "Bericht kopieren" (everything as text for a chat or a report).
  - The warning thresholds (battery, voltage drop, temperature) are on the settings page in the block "Diagnose & Warnschwellen" and take effect immediately.
- **Why:** With every dropout we had to look into `dmesg`, `vcgencmd` and the server output via SSH and piece the times together ourselves (see battery and power supply tests). Now everyone on the team sees at a glance what is going on and what to do.
- **Problems and solutions:**
  - Right after start the page reported lidar and camera as failed because they were still starting up. Solution: 15 s startup time (`DIAG_STARTUP_S`).
  - After a server restart the browser would no longer have fetched new log lines (line numbers start at 1 again). Solution: the server always reports its last number; if it is smaller than the known one, the browser reloads.
- **Result (local, mock):** `Marlon/diagnostics/test_diagnostics.py` 9 of 9 passed (battery, acknowledging, incidents, kernel log, undervoltage, log buffer); smoke test 19 of 19; all pages respond.
- **Merging with main:** In parallel Ben had built in the music feature "MUKKE", in the same places (server endpoints, `config.py`, button at the top left, CSS, `docs/api.md`). The conflicts were only "both appended something"; both parts are kept, the buttons Diagnose and MUKKE sit side by side. Afterwards again: tests 9/9, smoke test 19/19, `/diagnose` and `/mukke/status` respond.
- **Open:** check on the Pi whether the kernel log, the overload counter and `vcgencmd` are read. For the kernel log, `pi` must be in the group `systemd-journal` (`sudo usermod -aG systemd-journal pi`, then log in again).

### 29.10.2026 – Smooth driving and debounced gestures (Marlon)

- **What:**
  - **Acceleration ramp in the watchdog:** drive commands no longer jump onto the motors but are ramped up with limited acceleration (0.8 m/s², turning 3 rad/s²) and braked faster (2 m/s², 6 rad/s²). A change of direction first brakes to zero. `stop()` (emergency stop, stop gesture, dead man's switch) stays immediate. Settings `RAMP_*` in `config.py`, can be switched off with `RAMP_ACTIVE = False`.
  - **Calmer following:** camera angle smoothed, dead zone of 3°, smooth transition between turning and driving instead of hard switching, smaller turning gain (`FOLLOW_KP_W` 1.2). If the person is briefly gone, the last command coasts out over 0.5 s instead of jumping to zero (with a check whether the front or back is free). If the lidar distance is missing in one tick, the last good value applies briefly. The state "person very close" has a hysteresis.
  - **Debounced gestures:** come here and go away only count when the person is standing still (shoulders barely move, size barely changes), facing the camera, and the robot itself is standing; plus confirmed twice in a row. Stop and follow are exempt.
- **Why:**
  - When steering by gesture and while following, the USB hub failed and the motors ran jerkily. Both have the same cause: hard jumps in the drive command (person briefly not detected → immediately 0, back again → immediately full speed; jittering angle → `omega` jumps back and forth). Every step draws a current spike from the battery, the voltage drops, the hub resets (see sensor check and diagnostics page).
  - While following, the robot sometimes switched behavior without anyone giving a signal: people walking swing their arms, and that looked like come here/go away. When the robot drives, the whole image also shakes.
- **Result (local, mock):** `Marlon/interaction/test_gestures.py` 69 checks passed (new: coasting, coasting in front of an obstacle, smooth transition, dead zone, smoothing, hysteresis, walking with swinging arms, walking past, from behind, moving robot, ramp in the watchdog); `test_diagnostics.py` 9/9; smoke test 19/19.
- **Problems and solutions:**
  - The gesture test already crashed before the change (`'Pose' object has no attribute 'fov_deg'`): since the camera switch, the behavior asks the pose detection for the field of view, and the test dummy did not know it yet. Dummy extended; the real code was fine.
  - The smoke test (Ben's `scripts/smoke_test.py`) checked the speed limit by waiting for `vx = 5.0` in the status. With the ramp that takes a good 6 s. Adjusted: in the simulation it waits up to 10 s and drives in a circle meanwhile (straight ahead would add up to 15 m and the robot would end up outside the imaginary room); on the real robot it only checks for 1 s that the limit is never exceeded, instead of full speed across the room.
  - "homing starts" in the smoke test occasionally fails when the same mock server is tested several times in a row: the simulated robot drives through the imaginary walls, the localization then ends up near the start point, and homing is finished before the next status shows it. For comparison without the ramp: 3 of 5 runs failed, with the ramp 1 of 4. So this existed before; with a freshly started server the test passes.
- **Open:** test on the Pi on the floor whether following runs more calmly and the USB resets while following stay away (keep `dmesg -w` running, watch `/diagnose`). If acceleration feels too sluggish: increase `RAMP_ACCEL_XY`.

### 29.10.2026 – Voice commands "Robi" and drive-loss abort on gesture start fixed (Marlon)

- **What:**
  - **Versions merged:** the not yet pushed commits from the branch `interaktion` (gestures, voice, diagnostics, smooth driving) went into the new branch `sprache`, which is based on the current `main`.
  - **Hailo stays warm:** the pose detection opens the Hailo already at server start and keeps it open (`POSE_KEEP_WARM = True`). It still only computes while the interaction is on.
  - **Drive gone ≠ interaction off:** if the board drops out, the behavior stops and goes to `bereit`; the interaction stays on. Drive modes (follow, come here, go away, search) are refused as long as `driver.connected` is false; it then says „Ich habe keine Verbindung zu meinen Rädern.“. After reconnecting, it continues with the next gesture.
  - **Voice commands with the wake word "Robi"** (`interaction/speech.py`): USB microphone → Vosk (offline, small German model) with a fixed grammar. Commands: follow („Robi, folgen“, „folge mir“, „komm mit“), come here, go away/back, drive home, explore, music off/quiet, „Hallo Robi“ (interaction on), „Robi, gute Nacht“ (everything off). „Stopp“, „Halt“, „Bleib stehen“ also work without the wake word. They are executed through the same paths as the app commands. New: command `speech {text}` (text instead of microphone, also in the mock), `state.sprache`, `GET /sprache/status`, field "Hören" in the app. Dependencies as the optional extra `pip install -e "robot[sprache]"`.
- **Why:**
  - When switching on gesture control, "Keine Verbindung zum Antrieb" often came up and the interaction was immediately off again. Cause 1: the Hailo was only started up when switching on; that briefly draws a lot of current, and the board disconnects at the hub (same pattern as when stopping the server). Cause 2: on every drive loss, the server ended the whole interaction mode instead of just stopping.
  - Voice commands are the second input besides gestures (stage 4 in the concept). The wake word prevents conversations in the room from making the robot drive off; stop does not need it, so that stopping always works.
- **Result (local, mock):** `test_speech.py` 41 checks (wake word, wake window, precedence, grammar against the model's vocabulary, no crash without Vosk/microphone); `test_gestures.py` 76 (new: drive modes refused without drive, `drive_lost` leaves the interaction on); `test_voice.py` 17; `test_diagnostics.py` 9/9. `/sprache/status` and `speech` checked in the mock.
- **Problems and solutions:**
  - „Musik stopp“ was recognized as stop: the commands now have a precedence, music off comes before stop.
  - Words the Vosk model does not know would make the grammar invalid. They are filtered against `graph/words.txt`; for "Robi" there are variants („robbie“, „ruby“ …).
  - Music (mpv) and voice (aplay) share the speaker exclusively, and the microphone hears the music. „Robi, Musik aus“ helps; a clean solution (shared mixer) is open. _Addendum: solved, music pauses while speaking (see below)._
  - Smoke test "homing starts" is still flaky as described on 29.10. (repeated runs against the same mock server); not caused by this change.
- **Addendum – "Sanft fahren" in the settings:** the acceleration ramp can now be switched off in the app under settings → "Fahren & Motoren" ("Sanft fahren") and adjusted (Anfahren, Bremsen, Andrehen, Drehung stoppen). Until now that was only possible in `config.py` with a restart. The watchdog reads the values every tick, so the change takes effect immediately and survives a restart via `robot/settings.json`. Checked: a jump to 0.3 m/s arrives as 0.08 with the ramp, as 0.3 immediately without; values outside the limits are rejected.
- **Addendum – "microphone not detected":** on the Pi, `/sprache/status` showed the error "sounddevice fehlt": `main.py` only installed the required packages, not the speech packages. Now `main.py` sets up the voice commands itself when starting with real hardware (`vosk`, `sounddevice`, model to `~`; without internet the server simply starts without speech). Only `libportaudio2` still needs a one-time `sudo apt`, which `main.py` points out; if it is missing, `/sprache/status` now reports this clearly instead of the listening thread dying silently. Testing with the real model revealed a second bug: the small model has no `graph/words.txt`, so the filter for unknown words never applied (316 Vosk warnings; the test had created the file itself). Now the server asks Vosk directly (`vosk_model_find_word`); as wake words "robbie", "ruby", "robin" remain, all command phrases are in the model. Checked on the laptop: installation, download, unpacking, second start without download (1.6 s), grammar without warnings.
- **Open:** install Vosk and the model on the Pi (`docs/hardware.md`, "Microphone and voice commands"), check `/sprache/status`, test „Robi, folgen“ on the floor. When switching on gestures, keep `dmesg -w` running: does the reset stay away?

---

### 29.10.2026 – `sprache` in `main`, music pauses while speaking, "La da da"

- **What:**
  - Merged branch `sprache` into `main` (no conflicts; MUKKE, diagnostics page and camera roles from `main` stay).
  - **Music and voice share the speaker:** when the robot speaks, MUKKE stops mpv before the first sentence, remembers the position and restarts there after the last sentence (`Mukke.interrupt()`/`resume()`, callbacks `before_speaking`/`after_speech` of the voice). In the app the song keeps running during that time.
  - **Voice command „La da da“** (`ladada`, also „la la la“, without wake word): plays the song from `SPEECH_LADADA_URL` via MUKKE. If it is already playing, nothing happens.
- **Why:** The speaker's ALSA device can only be opened once: when music was playing, the voice failed with "Device or resource busy". Pausing is not enough, mpv keeps the device open even while paused.
- **Problems and solutions:** The microphone hears the music; if the song itself contains „la la la“, it would start over again and again. Therefore „La da da“ is ignored while exactly this song is playing.
- **Addendum – „Robi, Beatbox“:** plays the song from `SPEECH_BEATBOX_URL` (with wake word). The song commands now go through a shared branch in the server. "Beatbox" is probably not in the Vosk model; variants („beat box“, „bit box“ …) are stored, unknown ones are dropped.
- **Open:** test on the Pi: music on, „Robi, hallo“ → music pauses, answer, music continues. „La da da“ without Robi. Whether Vosk reliably hears „la da da“ is shown by `/sprache/status` (`zuletzt_gehoert`).

### 29.10.2026 – Hunting "random crashes" via SSH (Marlon)

- **What:** After replugging to the other board, the robot kept crashing seemingly at random (on the power supply, on the pedestal). Measured on the Pi via SSH and reviewed the code for crash sources.
- **Findings on the Pi (no server running, wheels still):**
  - Supply and system healthy: `throttled=0x0`, 5.05–5.08 V, 47 °C, 14 GB RAM free.
  - **Permanent USB overload:** 49–65 over-current messages per 10 s, from the first second after booting. All 6 root ports count up, the hub ports do not.
  - The lidar does not register at all (`error -32`/`-71`), `/dev/rplidar` is missing.
  - The journal was only kept in RAM; logs from earlier crashes were gone.
- **Result:** The cause is hardware or rather the USB power supply (backfeed via the hub on the board, or a defective lidar/cable), not the code. Every overload briefly disconnects all devices, which looks like a crash in the app. Narrowing it down in four steps (unplug all USB devices, plug them back in one by one with the lidar last, swap the lidar cable, unplug the board USB), see `docs/hardware.md`.
- **Made the code more robust** (weak spots that could look like crashes):
  - Server loops (status, hardware, odometry, map matching) catch errors and keep running instead of ending silently; all background tasks are monitored.
  - A hanging WebSocket client no longer slows down the status for everyone else (parallel sending with timeout `WS_SEND_TIMEOUT_S`).
  - An error in a single app message no longer drops the connection.
  - If the board fails at start, the server starts anyway (the driver reconnects later); the serial port is closed again in that case.
  - `main.py` explains how the server ended (SIGKILL, segfault, SIGHUP …).
- **Crash recording** (`crash.py`, `/diagnose` → "Abstürze & Hänger"): every server run with boot ID, log as a file, segfault dump, event loop heartbeat with stack on hangs, memory history, USB overload per minute and per port. At the next start the page says whether the Pi rebooted, the server was killed hard or crashed. The findings of this investigation are shown permanently on the page.
- **Checked on the Pi (branch `fehlersuche-abstuerze`):** the server starts even without the board, `/diagnose` shows "Abstürze & Hänger" and the findings. Measured live: **247 USB overloads per minute while standing still**, all six root ports keep counting, cameras, lidar and board keep disconnecting. The message `Rosmaster object has no attribute ser` in the log is harmless (the Yahboom library does not clean up properly after a failed open).
- **Open:** the four narrowing-down steps on the robot; make the journal persistent (command in `docs/hardware.md`); start the server in `tmux` so that a closed SSH window does not stop it.
- **Addendum – started in mock mode:** `main.py` checks at start whether the board answers. Because of the USB overload, `/dev/myserial` was often missing at exactly that moment; then the server ran in the simulation („Es bewegt sich nichts“), and `--real` aborted. Now: if `Rosmaster_Lib` is installed (= we are on the robot), it always starts for real and only warns; the driver connects as soon as the board is back. Simulation only on Windows, without the lib or with `--mock`.

### 03.11.2026 – Robot switches the interaction on by itself

- **What:** Speech recognition checks every sentence before it counts as a command (`SpeechRecognition._interpret`). While music is playing, only stop and „Musik aus“ count. If Vosk is unsure about a word (`SPEECH_MIN_CONFIDENCE` = 0.7) or more than half of the sentence was unknown (`SPEECH_MAX_UNK_SHARE`), only stop counts. The same applies to word salad: wake word twice, or words besides the wake word and the phrase (`SPEECH_MAX_EXTRA_WORDS` = 0). `/sprache/status` now shows `konfidenz`, `verworfen` and `zuletzt_verworfen`.
- **Why:** The robot started the interaction without anyone doing anything. Cause: Vosk with a fixed grammar turns _any_ noise into an allowed sentence. The microphone hears its own music (MUKKE) and conversations in the room. Until now it was only muted while the voice was speaking. The server log from the morning (analysed via SSH) contains four such commands within two minutes that nobody said: „aufwachen morgen“ → `start`, „robin hallo hause zu weg ruby“ → `weggehen`, „heim ruby zurück“ → `weggehen`, „ruby komm da fahr mir la ruby leise box“ → `herkommen`. Each of them switched the interaction on, two made the robot drive.
- **Result:** Checked on the Pi with the original sentences: all four are rejected; „robbie komm her“, „folge mir robbie“, „robbie fahr nach hause“, „stopp“ and „halt an“ still work.
- **Open:** check on the Pi which confidences real commands get (`/sprache/status`, field `konfidenz`). If real commands are rejected, lower `SPEECH_MIN_CONFIDENCE`. The C270 was used as the microphone (the USB microphone was not plugged in); it picks up from further away and with more noise.

### 03.11.2026 – USB overload investigated via SSH

- **What:** Analysed the kernel log, the supply and the server log on the Pi (uptime 15 min, server running while standing still).
- **Result:**
  - Over 400 "over-current" messages in 15 min, always on **all** root ports at the same time (including the empty `usb4-port1`). The shared 1.6 A switch of the Pi's sockets trips, not a single device.
  - The Pi's own supply is fine: `throttled=0x0`, EXT5V 5.09 V, 51 °C, `arm_freq=2000`, `usb_max_current_enable=1`, `PSU_MAX_CURRENT=5000`. Nothing more can be unlocked in software.
  - Already 24 overloads **before** the server start (during boot all devices register at the same time). The first collapse during the run came in the same second in which the Hailo, the lidar motor, both cameras and the announcement „Ich bin bereit“ started. After that an endless loop (devices register, draw inrush current, the switch trips again).
  - The **Orbbec is plugged in again** (it had been unplugged since 28.10.). It is the biggest consumer on the hub and brings its own internal hub (Genesys `05e3:0608`).
  - **The hub:** VIA VL817 (`2109:2817`/`0817`, firmware 0.50), reports itself as _self powered_ (0 mA from the Pi). We were told it is the outdated V1 with power problems. That fits the pattern (overload on all Pi ports at the same time, including empty ones). The version cannot be read out via software.
  - The USB microphone is not plugged in; speech recognition uses the C270's microphone.
  - Pitfall when reading the logs: the Pi has no real-time clock. Until network time kicks in, the log shows old times (today "29.10. 15:04" instead of 07:5x).
- **Conclusion:** As on 28./29.10.: the cause is the shared 5 V supply, only hardware helps (`docs/hardware.md`, "What to do on the robot", point 4: active hub with its own supply, or cut VBUS between Pi and hub). Until then, unplug the Orbbec again. Given the hint about the V1 hub, replacing it with a newer version or a hub with a clean supply of its own is the obvious step. Cross-check first: remove the hub, connect board and lidar directly to the Pi.
- **Addendum – driver board V1:** the hint "V1 with power problems" referred to the driver board (Yahboom ROS Driver Board). According to Yahboom, only V3.0 supports the Pi 5's power protocol (5.1 V/5 A). Confirmed on the Pi: nothing was negotiated (`usbpd_power_data_objects` = 0). The 5 A are only set by hand in the EEPROM (`PSU_MAX_CURRENT=5000`), so the Pi allows 1.6 A for USB, which the V1 board does not deliver under load. Board firmware 2.4, battery 11.9 V. A firmware update does not help: the firmware controls motors and IMU, the supply is hardware. Remedy: board V3.0 or a separate 5 V/5 A converter with the Pi 5 protocol for the Pi.

### 03.11.2026 – "Robi" audible again, more natural voice

- **What:**
  - **"Robi" after a command:** the last command in the test was „Robi, Beatbox“. After that, the rule from the morning only let stop and „Musik aus“ through while music was playing; even the wake word was dropped. So the robot was deaf until the end of the song. Now, while music plays, any command counts if it has the wake word and Vosk is confident (`SPEECH_MIN_CONFIDENCE_MUSIC` = 0.85).
  - **"Robi" alone gets an answer:** after 1 s it says „Ja?“, unless the command has already come. Until now there was no audible feedback; you did not know whether it had listened. The wake window (5 s) only starts counting down once it has finished speaking. A "Robi" in the middle of word salad no longer wakes it.
  - **Voice:** set up Piper with the voice "Thorsten medium" on the Pi (`~/piper/`). Until now Piper was missing and the server spoke with espeak-ng, which is why it sounded so robotic. The server now also finds Piper in the release folder (`VOICE_PIPER`).
- **Result:** Speed measured on the Pi: "medium" about twice as fast as real time, "high" slower than real time (5.7 s for 3.5 s of speech), hence medium. Test scripts `test_speech.py` and `test_voice.py` passed on the Pi.
- **Open:** try on the robot: „Robi“ → „Ja?“ → „folge mir“; during a song „Robi, stopp“ and „Robi, komm her“. Judge the sound of the new voice in the room.
- **Side finding:** the crash recording (`~/.rosmaster/diagnose/server.log`) only exists on the branch `fehlersuche-abstuerze`. On `main` the server therefore wrote no log, only to the terminal. Merged into `main` the same day (conflicts only in the docs, both sides kept).

### 03.11.2026 – Female voice, and why Thorsten did not speak

- **What:** Switched the voice to "Kerstin" (female, `de_DE-kerstin-low`). Piper now computes on only one CPU core (`VOICE_CORES`, via `taskset`), the volume is at 70 instead of 80 %. When started with `sudo`, `main.py` uses the home directory of the actual user.
- **Why:** Thorsten did not speak for two reasons:
  1. **Over-current while speaking:** in the log every longer sentence broke off with `aplay: write error: No such device`. In the same second the kernel log showed an over-current storm; all USB devices dropped off, including the speaker. Piper on four cores plus the speaker at 80 % was a load jump that the weak supply (driver board V1) could not absorb.
  2. **Start with `sudo`:** the server then ran as root, `~` pointed to `/root`, Piper was not found, and it spoke with espeak again.
- **Result:** Measured on the Pi: with only one core Piper is hardly slower (1.27 instead of 1.28 s for 3.5 s of speech). A test sentence with Kerstin at 70 % played completely and without a single new over-current message (7 before, 7 after). `test_voice.py` passed.
- **Open:** watch during operation whether USB failures still occur while speaking (`/diagnose`). The real remedy remains the supply (board V3.0 or a separate 5 V/5 A converter).

### 03.11.2026 – Crash on "folge mir": soft start, one volume control

- **What:**
  - **Soft start of the interaction:** first only the pose detection warms up for 5 s (`INTERACTION_STARTUP_S`, silent, standing still), then it says „Jetzt folge ich dir.“, and it only drives once the sentence has finished. Commands during this time (e.g. stop) apply afterwards.
  - **One volume control:** `VOLUME` on the settings page (group "Ton & Lautstärke") applies to voice and music. The speaker's mixer is always at 100 % (`SOUND_MIXER`) and is set again before every sequence of sentences (after a USB dropout the speaker comes back with its default value). Lowering the volume happens in software: the server scales down Piper audio, espeak gets `-a`, mpv gets music control × overall volume.
- **Why:** At 08:50:25 the log showed everything in the same second: „ruby folge mir“ → interaction on, pose detection on, announcement „Ich folge dir.“, motors on. One second later the USB supply collapsed, shortly after that the whole Pi rebooted (uptime afterwards 5 min). One after the other instead of all at once spreads out the load jumps.
- **Result:** On the Pi: `test_gestures.py` (with new checks for the soft start), `test_speech.py` and `test_voice.py` passed. Real sentence via the `Voice` class with volume 60 % in software: Piper speaks, mixer is at 100 %, no new over-current message (16 before, 16 after).
- **Open:** test on the floor: „Robi, folge mir“ → 5 s silence → „Jetzt folge ich dir.“ → drive off, watching `/diagnose` meanwhile. Adjust the volume in the room.

### 03.11.2026 – Microphone live in the app

- **What:** Two switches in the "Interaktion" area of the web app:
  - **Live transcript ("Mitlesen"):** level bar, what Vosk currently understands in the ongoing sentence, and the last 15 sentences with a verdict (command, rejected with reason, wake word, no command). New: `GET /sprache/live`, the app polls 4x per second.
  - **Live audio ("Mithören"):** the sound of the robot's microphone in the browser. New: WebSocket `/sprache/ton` (raw audio 16 bit mono, playback with the Web Audio API). If playback lags behind, it jumps ahead instead of getting later and later.
- **Why:** With the false triggers, what the robot had heard was only visible in the log. Now you can listen live and see why a sentence did (not) count as a command. This also helps when tuning the confidence thresholds.
- **Cost:** the server only computes level and interim text while someone is reading along (it stops 3 s after the last request), and only sends audio to connected listeners. Switched off, neither costs anything.
- **Result:** Checked on the Pi with a second server in simulation mode: `/sprache/live` delivers, `mikro.js` is served, the audio WebSocket responds (without a microphone with `{"rate": null}`; found and fixed a bug along the way: the first message was missing, so the app would have shown "verbinde …" forever). Typed sentences appear in the feed with a verdict. Test scripts passed.
- **Open:** try with a real microphone after restarting the server (audio, delay).

### 03.11.2026 – Voice commands after a crash: failsafe

- **What:** Speech recognition now also recovers from a USB dropout when no error message comes:
  - The microphone is read via a callback with a queue instead of a blocking `read()`. If no audio comes for 3 s (`SPEECH_HANG_S`), it is reopened. If closing the dead stream hangs, it is left behind.
  - 5 s of nothing but exact zeros (`SPEECH_SILENT_S`) count as a dead stream.
  - If recognition runs on the C270 after a dropout, it switches back to the USB microphone as soon as that has registered again.
- **Why:** After a crash the robot no longer reacted to speech. On the running server, `/sprache/live` showed a frozen level, state "hoert" and no new sentences; `/sprache/ton` delivered no audio. In the kernel log the USB microphone had disconnected and reconnected at 09:12 and 09:13. The listening thread hung in `stream.read()`, without an error. The old failsafe (retry every 3 s) only applies on an error message and therefore never kicked in.
- **Result:** On the Pi: reading via callback with the real microphone works (no pure zeros, so no false triggering of the silence detection). New test in `test_speech.py`: a stream that never delivers is detected after the deadline and closed. All three test scripts passed.
- **Open:** restart the server and, on a real dropout, look for "stream hangs" and "microphone back" in the log.

### 03.11.2026 – Live audio stays on, even after commands and hangs

- **What:**
  - **Server:** a guard over the listening thread. If it makes no progress for 15 s (e.g. even opening the microphone hangs in PortAudio), the guard starts a new one, at most three times in a row. The Vosk model is not reloaded for this. Without audio, the audio WebSocket sends a sign of life every second.
  - **App:** live audio reconnects by itself when nothing arrives for 5 s, even if the connection was not closed cleanly (Pi hangs). The live transcript polls with a 2 s deadline. If the browser pauses the audio, it resumes with the next packet.
- **Why:** After a command you could no longer listen in. The robot answers a command, the speaker draws current, and the USB microphone drops off (eight times in eight seconds in the kernel log). With the old code the listening thread then hung forever.
- **Result:** On the running server after the restart: „Robi, folge mir“ → microphone drops off while speaking → after 3 s "microphone back", recognition keeps listening. New test: a listening thread that hangs forever when opening is replaced three times, after that `/sprache/status` reports „Server neu starten“. All test scripts passed.
- **Open:** The real cause remains the supply (board V3.0 or a separate 5 V/5 A converter). Until then there is a gap of about 3 s in the live audio after every sentence the robot says.

### 03.11.2026 – Slow after following: drive priority; search until found

- **What:**
  - **Drive priority:** while one device steers, the server ignores the zeros of all other connections for 0.5 s (`DRIVE_PRIORITY_S`). "stop" still works from every device.
  - **Search:** if it loses the person while following, it turns in a circle until it sees someone again (`FOLLOW_SEARCH_S` = 0, previously it gave up after 6 s). It turns in steps of about 40° with a short pause in between, because the camera image blurs while turning.
- **Why slow:** In the log the drive commands alternated several times per second: full speed, 0, full speed, 0. At the same time two devices were connected (10.42.0.60 and 10.42.0.206). The web app sends "vx=0" ten times per second even when standing still (dead man's switch). One device steered, the other braked in between, and it drove stuttering at about half speed. It only became noticeable after following, because during the interaction the server discards the zeros anyway. The acceleration ramp was switched off on the settings page, so every zero hit with full force.
- **Result:** On the Pi: test for the drive priority (device A drives, device B sends zeros → only A counts, A lets go → stop). `test_gestures.py` with new checks: search pauses briefly after turning, keeps turning, is still searching after 5 min, follows as soon as someone is there. With a time limit it still gives up. All test scripts passed.
- **Side finding:** The Pi rebooted again at about 09:41 (uptime afterwards 4 min), with many emergency stops in the log before that.
- **Open:** test on the floor: lose the person, it searches in a circle, finds them again. Driving with two open apps.

### 03.11.2026 – Announcement: speaking through the robot

- **What:** New switch "Über den Roboter sprechen" in the app. The microphone of a laptop or phone goes live through the robot's speaker.
  - Browser: microphone with echo and noise suppression, downsampled to 16 kHz, as raw audio over the WebSocket `/sprache/durchsage`.
  - Robot: the announcement sits in the voice's queue. Music pauses, speech recognition stops listening, a stop cancels, the central volume applies. After 2 s of silence the speaker is free again.
  - Additionally HTTPS on port 8443 with a self-generated certificate. Without HTTPS, browsers do not grant access to the microphone; under `http://` the app shows a link there.
- **Why:** The wish to talk to people through the robot without standing next to it.
- **Result:** On the real speaker: played a test tone via the announcement, speech recognition stops listening meanwhile, no new over-current message. With a second server (simulation): HTTP on 8100 and HTTPS on 8443 run at the same time, the certificate was generated, the announcement arrives via `wss://`, Ctrl+C stops cleanly. `test_voice.py` with new checks: the announcement keeps "spricht" set, ends with its end, after a pause and on a stop. Found and fixed: if the speaker was busy, every audio packet would have started a new aplay. Now the server waits 2 s and reports it to the app.
- **Open:** try it in the browser on a laptop and a phone (certificate warning, delay, volume).

### 03.11.2026 – Precise drive commands: "2 meters forward", "turn 90 degrees"

- **What:** New commands that drive a distance or an angle precisely:
  - App: panel "Genau fahren" (enter distance or angle, choose direction), messages `move` and `turn`.
  - Speech: „Robi, fahr zwei Meter vor“, „Robi, einen halben Meter nach links“, „Robi, dreh dich um neunzig Grad nach rechts“, „Robi, dreh dich um“. It announces what it is doing and speaks up if it did not work.
  - New module `navigation/maneuver.py`.
- **How:**
  - The lidar measures: every scan is laid onto the one from the start (ICP); from that follows how far it really drove or turned. Wheels and drive command only estimate the time between two scans.
  - When driving straight, the controller also keeps the lateral deviation and the heading at zero. Mecanum compensates sideways.
  - At the end it measures again while standing still and corrects. While driving, a lidar revolution is distorted.
  - The camera is not needed: it only looks forward and does not measure distances.
- **Why lidar:** Driving by time is no good. The drive command overestimates the motion by 10–30 %, mecanum slips when turning, and the gyro has a bias and the wrong sign (sensor check 28.10.).
- **Result:** Simulation with a deliberately slipping drive (turns 20 % less than commanded, the wheels report even less), `Marlon/autonomous_driving/test_maneuver.py`:
  - 1 m forward, 0.5 m sideways, 0.3 m back: 1–2 cm off, straight.
  - Turning 90°, 180°, 360°: 1–2° off. Without the lidar it would have been about 18° at 90°.
  - In front of the wall it stops and reports it. Cancelling stops immediately.
  - With a simulation server on the Pi: command from the app and voice command go through, the announcement comes. The larger Vosk grammar (2209 sentences) builds in 0.01 s.
- **Problems along the way:**
  - At first the reference scan changed every 25°. Each change added about 0.2° of error; after 360° it was 3.4° off. Now it matches against the start scan and only changes on a bad match.
  - It stopped just inside the tolerance (2.9 of 3 cm). Now it drives up to half the tolerance.
  - Found: if port 8443 was taken, the HTTPS part brought down the whole server. Now HTTP keeps running anyway.
- **Open:** test on the floor (real lidar, carpet/smooth floor). Adjust speed and tolerances if needed. In large empty rooms or long corridors the lidar finds less to hold on to.

### 03.11.2026 – Floor test of precise drive commands, turning improved

- **What:** First test on the floor, via app, via speech and via remote control over SSH.
- **Result:**
  - 1 m and 2 m forward: 1 cm off according to the lidar. Voice commands („Robi, fahr zwei Meter nach vorne“) go through.
  - Turning in open space: 45° accurate to 0.1°, 90° left to 0.9°, 90° right to 1.1°, 180° to 0.4°, 360° to 0.0°. Meanwhile it drifts 3–12 cm (mecanum).
- **Problems:**
  - When turning it often said „Das hat nicht ganz geklappt“. There were two causes behind this:
    - Something was closer than 30 cm (legs, furniture). It then does not turn, for safety reasons.
    - It corrected three times (+1.3°, +2.2°, +1.7°) without moving. The estimate already considered 1–2° done after one tick, although the ramp was only outputting 0.3 rad/s and the motors did not start from standstill.
  - Solved:
    - From standstill, a turn only counts after `MANEUVER_STARTUP_S` (0.25 s).
    - It now says the reason: „Zum Drehen ist es mir hier zu eng“, „Da ist etwas im Weg …“, „Fast geschafft, ich liege 2 Grad daneben“.
  - Found along the way:
    - `motor.py` in the repo on the Pi drives the board directly. If it runs next to the server, both fight over the port and the motion measurement fails (log 10:51).
    - `server.log` belongs to root; since the server runs as `pi`, nothing ends up in it anymore.
- **Open:** check the improved version on the floor. Cross-check the angle with a line on the floor; so far the lidar only checks itself.

### 03.11.2026 – Speech recognition only via the plugged-in microphone

- **Problem:** Sometimes speech recognition listened through the microphone of the Logitech C270. That sounds so bad that hardly any command got through.
- **Cause:** `SPEECH_MICROPHONE_NAMES` contained "C270" as the last fallback. If the USB microphone was briefly gone after a USB dropout, the retry took the C270.
- **What:** Removed "C270" from the list; the plugged-in FongLun ("USB Microphone", card 5 on the Pi) comes first. New `SPEECH_MICROPHONE_NEVER` (C270, Logi, WebCam, Orbbec): the automatic search never takes these devices, even if a generic name like "Microphone" matches. If the USB microphone is gone, recognition would rather be off and searches again every 3 s.
- **Result:** Checked on the Pi with the real device names: C270 and Orbbec are filtered out; only "pulse" and "default" remain, which match no name. The running server keeps the USB microphone occupied (`/sprache/status`: "USB Microphone (hw:5,0)").
- **Open:** after the next server restart, check in `/sprache/status` that `mikrofon` is the USB microphone. Unplug the microphone briefly: recognition must report "kein Mikrofon" instead of switching to the C270.

### 03.11.2026 – Autonomy step A: heading, timestamps, speed limits (Marlon, with Claude)

- **What:** First step of the improvement plan for following and exploring (branch `autonom`). Fix the basics before rebuilding the target lock and the explorer.
- **Why:** The board's IMU attitude permanently delivers 0 (sensor check 28.10.). The odometry took this value as the heading, so `theta` stood still while turning. That explains "theta in the server ≈ 0", why the explorer only turns by time and why homing can compute the wrong direction.
- **Changes:**
  - Odometry integrates the turn rate measured by the board (`ODOM_IMU_HEADING = False`). If the IMU is switched on, a plausibility check tests it: if its angle stands still while turning, it is discarded, with a warning in the log (visible on `/diagnose`). New: `odometry.velocity()` for the later person tracker.
  - Timestamps: the camera remembers the capture time per frame (`latest_with_time()`, `latest()` stays). The pose `timestamp` is now the capture time instead of the processing time. `Scan` knows its duration and `mid_time`.
  - Speed limits: `MAX_SPEED_*` from an ineffective 5.0 to 1.0 m/s and 3.0 rad/s. Following, exploring and homing register with the watchdog as `source="autonom"` and are limited to 0.35 m/s / 1.2 rad/s, below `BATTERY_WARN_V` to half of that.
- **Result:** New test `Marlon/autonomous_driving/test_odometry.py` passes (90° turn despite IMU = 0, driving straight afterwards in +y, frozen IMU discarded, manual and autonomous limits, battery throttling). `test_gestures`, `test_voice`, `test_speech`, `test_obstacles` and `test_diagnostics` still pass. Smoke test 18/19, exactly as before; "homing starts" fails even without the changes (see open points).
- **Problems:** The first smoke runs showed 14/19, because `main.py --mock` automatically opens a browser: the web app connects and sends its own drive and stop commands in between. With `--no-browser` the tests run cleanly.
- **Open:** 90° turn test on the floor against the lidar (is `theta` right?).

### 03.11.2026 – Autonomy step B: target lock while following (Marlon, with Claude)

- **What:** Person tracker with track IDs and a target lock with a state machine (`interaction/target.py`, new). The pose delivers a color feature of the torso; the mock pose shows a second person at times.
- **Why:** While following, the robot jumped over to other people. The association only used the camera angle, and after every search it took the largest person in the image.
- **Changes:**
  - Tracker: Kalman on the angle, own rotation subtracted using the odometry, greedy association.
  - `TargetLock` with the states idle → acquiring_target → following ↔ target_temporarily_lost → searching_for_target → safe_stop. Re-finding only with a matching feature, a clear margin and 5 confirmed frames. When in doubt, it stands still.
  - Gestures are detected per person: the follow gesture makes the person gesturing the target. While following, only the target's gestures count; anyone may say stop.
  - New field `state.interaktion.ziel`. The feature stays in the robot (not in `/interaktion/pose`), only in RAM.
- **Result:** New test `Marlon/interaction/test_target.py` passes, as do all previous tests (`test_gestures`, `test_speech`, `test_voice`, `test_obstacles`, `test_odometry`, `test_diagnostics`, `test_explorer_sim`). Smoke test 18/19, unchanged.
- **Problems:** Two test assumptions were wrong, not the code. Without own rotation the association does not break, because the gate grows along; the test now checks the estimated velocity. After 1 s of occlusion the track is still alive, so the target is back immediately; it is now checked short (immediately) and long (2 s, new confirmation).
- **Deliberately different from the plan:** the times are still called `FOLLOW_LOST_S`/`FOLLOW_SEARCH_S`. It already starts driving during acquisition as soon as the target is unambiguous.
- **Open:** ~~tapping in the web app (step C)~~ (done, see below), floor test with two people (crossing, occluding, same clothes).

### 03.11.2026 – Autonomy step C: choose target, pause and release in the web app (Marlon, with Claude)

- **What:** The web app can determine the target when following: tap a person in the camera image, pause/resume, release, display of the target state.
- **Why:** The robot is controlled via the web interface. With several people, the target lock from step B refuses a start without a selection; that needs an unambiguous selection in the app.
- **Changes:**
  - `protocol.py` only extended: `follow` with optional `ziel_id`, new `follow_pause` and `follow_resume`. New field `state.interaktion.pausiert`.
  - `/interaktion/pose` delivers `id` (track ID) and `ziel` per person; the feature still stays in the robot.
  - `behavior.py`: `follow(target_id)` also changes the target while following; a lost ID is refused. Pause stops, tracker and lock keep running. Every mode change ends the pause. `follow_stop` acknowledges a `safe_stop`.
  - Web app: people can be tapped (hit test on the box, smallest wins), target green, others gray, "Person N" above the head, row "Ziel", buttons "Pause/Weiter" and "Loslassen". A separate button "Neu wählen" is not needed, because tapping does exactly that.
- **Result:** `test_target.py` extended by 27 checks, everything passes; all other tests too. Smoke test 19/19. Checked in the mock: wrong `ziel_id` is rejected, pause/resume, unknown ID, `id`/`ziel` in `/interaktion/pose`.
- **Problems:** Two test failures were due to the test: the text "folgt Person N" is replaced by the drive text in the next tick, and one test phase ran backwards in time (the pause took longer than assumed). The stop gesture during the pause works.
- **Open:** try tapping on a phone/tablet (hit area), floor test with two people.

### 03.11.2026 – Autonomy step D: explorer without getting stuck (Marlon, with Claude)

- **What:** The explorer (`navigation/explorer.py`) turns by measured angle, waits for a fresh scan after turning, frees itself when points are too close and detects when it is stuck.
- **Why:** Until now it stood still without a time limit when points were closer than 0.22 m, turned only by time (the heading was missing, see step A) and gave up after six failed attempts with "festgefahren".
- **Changes:**
  - Turning: target from the board's turn rate, stop 8° early (overrun), time limit as an emergency brake, without measurement by time as before.
  - Close points: first wait 3 s (usually a person), then slowly sideways/backwards in the freest direction, without turning. New state `befreit sich`, counter `befreien` in `state.autonomie`.
  - Stuck detection: the board reports hardly any speed despite a drive command, or the lidar picture all around (12 beams) changes in at most one direction for 1.5 s. Then unsticking; only after three unsuccessful unstick attempts does the drive end.
  - All values as `EXPLORE_*` in `config.py`.
- **Result:** New test `Marlon/autonomous_driving/test_explorer.py` (simulated room with walls and obstacles, with and without board measurement): turn angle, unsticking instead of a permanent stop, getting stuck, no false alarms in the room and in the mock room. All other tests pass, smoke test 19/19. 20 s of exploring in the mock: drives, no unsticking, turn +163° for a target of +170°.
- **Problems:** The first stuck check only looked forward. If it drives diagonally along a wall, that distance stays the same: false alarm. Hence now the picture all around. In the mock there was still a false alarm afterwards, because beams at the range limit dropped out and only the unchanging side walls remained; now a beam appearing/disappearing also counts as motion.
- **Limits:** It does not detect spinning wheels in open space without board measurement (too few beams in range). A person moving next to it can mask the lidar check; the board and close-range checks remain.
- **Open:** floor test: turn angle against the lidar, unsticking from a corner, getting stuck (e.g. on a chair leg).

### 03.11.2026 – Autonomy step E: braking distance check and follow distance (Marlon, with Claude)

- **What:** A central guard in the watchdog brakes all autonomous drive commands according to braking distance. When following, the distance to the person comes from their lidar cluster instead of the smallest value in the field of view.
- **Why:** Explorer, homing and following each checked obstacles themselves, with different rules; a bug in one module would have taken effect unbraked. When following, a chair in front of the person counted as their distance, and the robot stopped although they kept walking.
- **Changes:**
  - `AutonomSchutz` (`safety/collision.py`): allowed speed from `v·t + v²/(2a) = free − margin`, `t` = latency + age of the scan, free path in the drive corridor in the direction of travel (`free_in_direction`). The direction is kept, only the speed drops. Without a scan or with a scan older than 0.5 s, only turning. Only applies with `source="autonom"`, manual control unchanged. Can be switched off with `AUTONOMOUS_GUARD_ACTIVE`.
  - Braking goes through the ramp, not `stop()`, because of the current spikes (USB resets).
  - Following (`interaction/behavior.py`): clusters from `navigation/obstacles.py` within the box area, precedence person → matches the last distance → not a furniture leg → angle. Without clusters, the minimum as before. Its own obstacle detection, because the server's works with person angles and there a chair would also be called "Mensch".
  - Values: `AUTONOM_SCHUTZ_*`, `FOLLOW_CLUSTER_*` in `config.py`.
- **Result:** New test `Marlon/autonomous_driving/test_guard.py`: braking formula, wall in front/to the side, backwards and sideways free, diagonal keeps its direction, outdated scan, watchdog only for autonomous; following: person behind a chair leg (1.45 m instead of 0.79 m), two objects with/without last distance, only a wall → minimum. All other tests pass, smoke test 19/19. 40 s of exploring in the mock: drives, no intervention by the guard, no getting stuck.
- **Problems:** The first test scenes were chosen too strictly (with a wall at 0.5 m, 0.52 m/s is still allowed by the formula); scenes adjusted, the formula stayed. `Scan.min_distance` does not skip beams without an echo (r = 0); avoided in the test, check on the robot whether such beams arrive.
- **Open:** floor test; measure `AUTONOM_SCHUTZ_BREMSEN` and `AUTONOM_SCHUTZ_LATENZ_S` on the robot (braking distance from 0.3 m/s).

### 03.11.2026 – Autonomy step F1: drive recorder and replay (Marlon, with Claude)

- **What:** The server always keeps the last minute of driving in memory (lidar scans, drive commands before and after the limits, stops, board speed, pose, states). The button "Fahrt speichern" in the web app writes it to a file. `scripts/replay.py` replays it on your own computer.
- **Why:** Next, the robot is supposed to drive around doors and obstacles skilfully and notice when it is lifted. That needs real drives for checking; otherwise the new logic is only built against the simulation. A lidar map or GPS localization was deliberately postponed for this; indoors GPS does not help.
- **Changes:**
  - New module `recording.py`: ring buffer (`RECORDING_BUFFER_S` = 60 s), saving as gzip JSON lines via a temporary file, only the newest `RECORDING_MAX_FILES` are kept; plus `load`, `Playback` (plays back scans and odometry with correct timing, with the same interface as lidar and odometry) and `replay_explorer`.
  - The watchdog reports every command and every stop to the recorder; an error there is caught and does not disturb driving. Scans, odometry and states are collected by a separate loop in the server at the odometry rate.
  - New command `record_save` (only added) and endpoints `/aufzeichnung/status`, `/liste`, `/datei/<name>` (only valid file names, no path tricks).
  - `scripts/replay.py`: summary (scan rate, gaps in the lidar, how often the braking distance guard braked, state changes), SVG with path and lidar points, comparison with the current explorer.
- **Result:** New test `Marlon/autonomous_driving/test_recording.py`: buffer, duplicate scans, save/load, cleanup, file names, watchdog hook (also with a deliberately broken recorder), playback. A 30 s explorer drive in the simulation is recorded, saved and replayed: 600 of 600 ticks identical. On the mock server: saving, listing, downloading and playing back work. All other tests pass.
- **Problems:** Playback is only identical with the same randomness. Without it, it was 59 % in the simulation (the explorer rolls dice for wander times); for real drives therefore only the rate counts. The smoke test "homing starts" fails in about 2 of 3 runs, with and without this change (cross-checked against the version of step E); cause still open.
- **Open:** record a few drives on the robot with doors, narrow spots and lifting; check whether recording puts a noticeable load on the Pi. Then step F2: local avoidance, checked against these recordings. Investigate the flaky smoke test "homing starts".

### 03.11.2026 – Autonomy step F2: local avoidance and lifting (Marlon, with Claude)

- **What:** The explorer drives around obstacles in arcs instead of stopping and turning. It approaches doors through the middle. It briefly remembers what slips out of view next to it, and detects when it is lifted or carried somewhere else.
- **Why:** In everyday use the robot gets picked up, and doors and other obstacles are in the way. Before, it turned around in front of every obstacle, got through doors badly and, after being put down, continued with outdated assumptions. GPS does not help indoors, a lidar map comes later. Hence local, using only what lidar and board deliver.
- **Changes:**
  - New module `navigation/avoidance.py`:
    - Short-term memory for lidar points (3 s, 1 m radius), carried along using the board speed.
    - Arc planning: turn rates and some sideways shifting computed a good second ahead, the robot's outline checked with a margin, then back onto the course.
    - Gap or door search (middle of free areas).
    - Lift detection (share of changed 10° sectors, own motion subtracted).
  - `explorer.py`:
    - Drives with `plan_arc`; only turns when no safe arc fits.
    - Picks gap centers when turning.
    - New state `hochgehoben`: stops, then forgets memory, course and counters.
    - No random change of direction while something is closer than 0.45 m (`AVOID_NARROW_M`).
  - Values as `AVOID_*` in `config.py`; `docs/api.md` and `docs/architecture.md` extended.
- **Result:**
  - New test `Marlon/autonomous_driving/test_avoidance.py` (simulated world with walls, circles, tilting and carrying), all cases pass:
    - Door search: door found, the direction safely passes both posts.
    - Avoiding without turning around, with and without measured turn rate; corridor.
    - Three door passages through the middle (shift ≤ 2 cm, ≥ 0.33 m clearance).
    - Free door search from the room: 4 of 4 runs through within 120 s.
    - Lifting and putting down detected (before 5.6 s); no false alarm in the room.
  - All previous tests pass; replay still 600/600 identical. Smoke test 19/19, apart from the known flakiness of "homing starts".
- **Problems:**
  - The free door search never succeeded at first. It arrived in front of the door in the middle and then turned around exactly there. The reason was not the avoidance, but the random change of direction that happened to be due right then. Solution: the change waits until the narrow spot is behind it.
  - Slow carrying went unnoticed from scan to scan, because the picture changed too little. Solution: with a measured pose it compares over a window of 1 s (`LIFT_WINDOW_S`). Measured: driving in the room at most 11 % changed sectors, carrying 40–83 %.
  - **Limits:**
    - Without board speed only the scan-to-scan comparison remains. Then its own driving already changes up to 22 %, so slow carrying can go unnoticed.
    - Lifted vertically, without tilting, the lidar picture hardly changes. It does not detect that.
  - The door center of the free area lies a few degrees off the geometric center (30° instead of 26.6°). The post still stays outside the drive corridor, so the test checks this clearance instead of the angle.
- **Open:**
  - Record drives through doors and with lifting on the robot and check them against the new explorer with `scripts/replay.py`.
  - Re-measure the rear dimension (`AVOID_REAR_M`).
  - Tune the weights of the arc scoring on real drives.

---

### 03.11.2026 – Autonomy step F3: detour while following and homing (Marlon, with Claude)

- **What:** The avoidance from F2 now also applies to follow, come here, go away and homing. If something is in the way, it shifts diagonally past it and takes doors through the middle. If it is lifted meanwhile, it stops.
- **Why:** Until now only the explorer could avoid obstacles. When following, it stopped in front of a chair and lost the person; homing stopped in front of every obstacle.
- **Changes:**
  - `navigation/avoidance.py`: new function `choose_direction` (free direction as close as possible to the goal, with margin, middle in narrow spots, preference for the side chosen last).
  - `interaction/behavior.py`: detour and lift detection for follow, come here and go away. Lifted → READY with an announcement.
  - `navigation/homing.py`: detour instead of stopping. Only when there is no room anywhere for 3 s does it stop and report how far it still is. Lifted → abort. Without a fresh scan, as before.
  - `navigation/localizer.py`: `scan()` returns the last fresh scan.
  - Values `DETOUR_*` and `HOME_DETOUR_WAIT_S` in `config.py`; `docs/api.md` and `docs/architecture.md` extended.
- **Result:**
  - New test `Marlon/autonomous_driving/test_detour.py`, all cases pass:
    - Following around a chair: swerves sideways, at least 0.25 m of clearance, gets to 1.17 m from the person.
    - Following through a door: 0.25 m clearance to the posts, final distance 1.16 m.
    - Homing around a box: gets to 0.12 m from the start point, 0.25 m clearance.
    - Dead end: stops with "Hindernis in 0.40 m, noch 3.00 m bis zum Startpunkt".
    - Lifting detected while following and while homing.
  - All 13 test scripts pass. Smoke test 18/19, only the known flakiness of "homing starts".
- **Problems:**
  - When following around the chair, it stopped at its corner with "etwas sehr nah". After shifting past, it checked straight ahead without a margin and swung back too early. Solution: the straight-ahead check uses the same margin as the avoidance.
  - A test case "wall across in front" was set up wrong: diagonally past a finite wall, 1 m really is free. The test now requires 2 m.
  - **Limits:** Homing has no map. It gets around individual obstacles, not through labyrinths. After being lifted it aborts, because the position is no longer right.
- **Open:**
  - Record following around chairs and through doors on the robot and check with `scripts/replay.py`.

### 03.11.2026 – Branch `autonom` merged into `main`

- **What:** Merged autonomy steps A to F3 into `main`. In case of contradictions, `main` takes precedence.
- **Conflicts:** All of them in `server.py`, `config.py`, `settings.py` and `behavior.py` were additions from both sides. Both are kept:
  - `server.py`: precise drive commands (`Maneuver`, drive priority via `sender`) next to `AutonomSchutz`, the drive recorder and odometry for explorer and interaction.
  - `behavior.py`: the soft start from `main` takes precedence. Following via the app during the startup only starts after the announcement; after that, target selection by tapping applies. When searching, `FOLLOW_SEARCH_S = 0` stays "without time limit" (from `main`), and in addition the target lock stops safely when giving up.
- **Adjusted:** The precise drive commands now send `source="autonom"`. So the tighter speed limit and the central braking distance check apply to them as for following, exploring and homing. Before, they went through as manual control.
- **Result:** All changed files parsed on the Pi, the whole package can be imported.
- **Open:** check on the floor: precise drive commands, following with soft start and tapping. The branch `feat-mapping` has its own central check with the drive guard. At the next sync with `main`, the drive guard and `AutonomSchutz` must be merged into one layer.

### 03.11.2026 – Mapping: SLAM got no lidar data

- **Problem:** On `/map` mapping could be started, but no map ever appeared, and there was no feedback.
- **Cause:** The mapping module only started slam_toolbox in the container `x3`. That is only the map builder and needs `/scan` and the position as TF. Those would come from `sllidar_node` and `yahboomcar_bringup`, which must not run on our setup because our server has lidar and board open. So slam_toolbox waited forever. That nobody noticed was due to three things: the start counted as successful if the process was still alive after 0.3 s. The SLAM log lay unnoticed in the container. And there was no time limit for the first map.
- **What:**
  - New `mapping/scan_feed.py`: our server passes scans and odometry via `docker exec -i` as JSON lines to a small ROS node in the container. It publishes `/scan`, `/odom`, `/tf` and `/tf_static` for slam_toolbox (decision E8).
  - The scan is put onto a fixed grid of 360 beams, because slam_toolbox discards scans with a changing beam count. The position at the time of measurement is sent along. Jumps caused by a newly set start point are masked out.
  - Before the start it checks whether slam_toolbox is installed. The status names the first step that fails (lidar, feed, SLAM, map). The page shows this together with the SLAM log.
  - When the server stops, stopping the mapping only runs after the robot has stopped, and inside a `try`. An error in it (Docker not there) used to skip disconnecting the hardware.
- **Result:** Tested on the laptop with dummies instead of Docker and ROS: grid, jump compensation, feeding the real node script (against re-created ROS classes), restart after a crashed node, all hint texts. Not yet on the robot.
- **Open:** check on the Pi: `docker exec x3 bash -lc "source /opt/ros/foxy/setup.bash; ros2 pkg prefix slam_toolbox"`, then start mapping, drive through the room, save the map.

### 03.11.2026 – Mapping drive like a robot vacuum, rotation from the lidar

- **Problem 1:** During mapping the robot did not drive. SLAM builds the map only from what the lidar sees; standing still, that is a single viewpoint with shadows behind every piece of furniture.
- **Problem 2:** The odometry knows no rotation. The IMU always reports 0 as the heading, so the position does not rotate when the robot turns. SLAM would have twisted the map at the first turn.
- **What:**
  - `navigation/scan_odometry.py`: every lidar scan is laid onto one taken shortly before via ICP. That yields distance and above all rotation. The wheels only provide the initial guess. The feed into ROS now uses this position.
  - `navigation/mapping_drive.py` as a second mode of the explorer: to the nearest wall, once all the way around with the wall on the right, then lanes 0.8 m apart up to the opposite wall. On the lanes it does not turn but drives forward, slides sideways, drives backwards (mecanum). It holds the lane direction to the direction of the walls, which it measures anew in every scan.
  - Page `/map`: checkbox "nach dem Start automatisch abfahren", button "Kartierfahrt starten/anhalten", display of the current step. If the last `/map` page closes, it stops.
  - Because the drive is a mode of the explorer, emergency stop, manual intervention, homing, interaction and drive loss end it as before.
- **Result (simulation, room 8 × 6 m with a pillar, 12 % wheel slip):** complete drive in 4 min: 27 m around, then 6 lanes, ending at the opposite wall. Deviation at the end: lidar odometry 0.3 m and 4.5°, wheels alone 4.1 m and 49°. Found and fixed along the way:
  - The pillar was the nearest thing; it drove around it and took that for the room → island detection (loop under 5 m).
  - Lanes were slanted because they followed the drift → alignment with the walls.
  - Wall direction failed at 3 cm of measurement noise → longer wall segments, since then at most 1° error.
- **Open:** check on the floor. First watch at low speed: wall following, corners, shift, backward lanes. Then check whether "once all the way around" is detected, and what the map looks like.

### 03.11.2026 – Drive guard based on the footprint, old map gone

- **Problem 1:** Collision avoidance did not work reliably. It checked a cone from the lidar center (misses table legs next to the wheels) and blocked hard at the limit (with 0.22 s of delay it keeps rolling). Turning was always allowed, scans could be 2 s old. Autonomous drives only checked individual directions.
- **Problem 2:** After a new start the old map was still there. If SLAM from an earlier run was still running in the container, it was simply reused, with the old map and the old origin. Map reception and page kept the last map.
- **What:**
  - New `safety/drive_guard.py`: for every command it computes ahead where the robot's footprint will go, also in an arc and when turning. It brakes continuously so that the stopping distance fits into free space. Driving away stays allowed.
  - The guard always applies to explorer, mapping drive, homing and interaction (in the watchdog), and to manual control when the obstacle stop is on. The control keeps its meaning.
  - New values in `config.py` (`ROBOT_*`, `GUARD_*`). The clearance for autonomous driving is adjustable on the settings page; the old cone angle is gone.
  - If an autonomous drive does not get past the obstacle for 10 s, it gives up.
  - Every mapping start is a new map: end the old SLAM process, clear map reception and page.
  - Mapping drive: if it is too narrow sideways during the shift (furniture instead of a wall), it drives back up to 2.5 m along the lane and shifts there. Before, it stopped too early at the pillar.
- **Result (simulation):** full speed towards a wall with 0.22 s of command delay: at 0.2, 0.5 and 0.8 m/s it stops 6 cm in front of the edge every time. A table leg at the front right is detected; the old cone would have missed it. Turning close to a wall is blocked, driving away is not. The mapping drive with the guard now covers the whole room (6 lanes, also next to the pillar). At the end the lidar odometry is 0.19 m and 3° off reality.
- **Open:** re-measure `ROBOT_REAR_M` on the robot. Check on the floor: switch on the obstacle stop in the app and drive towards a wall, a chair and a table leg. The lidar does not see low obstacles.

### 03.11.2026 – Mapping branch brought onto main, precise drive commands with drive guard

- **What:** Rebased the branch `feat-mapping` onto the current state of `main`. In the meantime the precise drive commands (`maneuver.py`) had been added there. There were conflicts only in this diary, in `server.py` and in `navigation/__init__.py`. In all three cases both sides are kept.
- **Adapted to the drive guard:**
  - The precise drive commands sent their commands to the watchdog without the drive guard. Now, like all autonomous drives, they run with `schutz=True`. If the guard blocks for 1.5 s in a row (`MANEUVER_BLOCKED_S`), the command gives up and says that something is in the way.
  - Before turning, a circle of 30 cm around the lidar used to be checked. In the floor test it often blocked for no reason when legs or furniture were in front, although the robot only protrudes 15 cm at the front. Now `DriveGuard.turn_free()` checks the footprint over the whole angle. The old circle only applies when there is no drive guard.
  - When a mapping drive starts, it cancels a running precise drive command. Before, two programs would have steered at the same time.
  - `test_maneuver.py` wires up the drive guard like the server.
- **Open:** check on the floor: "90 Grad drehen" with furniture 20–30 cm in front of the robot (must work now) and right next to a wall (must be refused). Run `test_maneuver.py` on the Pi.

### 03.11.2026 – One guard layer: drive guard and AutonomSchutz merged

- **Problem:** After merging `autonom` into `main` there were two central checks for autonomous driving in the watchdog: Marlon's `AutonomSchutz` (`quelle="autonom"`) and the drive guard from `feat-mapping` (`schutz=True`). Both would have checked twice and differently.
- **Comparison:**
  - `AutonomSchutz`: speed according to the braking distance to the nearest point in a strip in the direction of travel. Turning always allowed, arcs not computed ahead. Well integrated: speed limit, battery throttle, drive recorder, can be switched off.
  - Drive guard: computes the footprint ahead, also in an arc and when turning. Exactly then the X3 bumps its corners (exploring, turning around while mapping, "90 Grad drehen").
- **Decision:** Marlon's interface stays (`source="autonom"`, `AUTONOMOUS_GUARD_ACTIVE`), and inside it the drive guard does the checking. `AutonomSchutz` and `schutz=True` are dropped. Taken over from `AutonomSchutz`: age of the oldest scan point, preparing the points once per scan, counting interventions and logging them debounced (decision E10).
- **Shared footprint:** the arc planner and the drive guard computed with different dimensions (rear 0.15 instead of 0.17 m, sides 0.13 instead of 0.125 m) and margins (5 and 6 cm). At the sides and the rear the drive guard would have been stricter than the planner and would have braked its arcs. Now `AVOID_*` uses the `ROBOT_*` values, and the drive guard margin is lowered to 4 cm, below the planner's 5 cm.
- **Rebase:** rebased `feat-mapping` onto `main`. In the explorer, Marlon's sequence (lidar check, lifting, close range, unsticking) remains the frame; the mapping drive hooks in after it. So unsticking and lifting also apply while mapping.
- **Result:** On the Pi the whole package can be imported, the test scripts compile. `test_guard.py` now checks the drive guard (new as well: turning next to the wall, table leg next to the wheel).
- **Open:** run `test_guard.py`, `test_explorer.py`, `test_avoidance.py`, `test_detour.py` and `test_maneuver.py` on the Pi. On the floor: exploring and following in narrow rooms. The drive guard now also blocks turns in which a corner would bump, which `AutonomSchutz` always let through. Re-measure the rear dimension `ROBOT_REAR_M`.

### 04.11.2026 – Depth camera and progress watch against getting stuck

- **Problem:** While mapping, the robot got stuck on chair legs and similar things that the lidar does not see on its plane, or sees too late. The wheels turned, it did not move, and the map stopped growing. The explorer's stuck detection only applied to random driving, not to the mapping drive.
- **What:**
  - **Depth camera** (`sensors/depth.py`): the depth channel of the Orbbec Astra runs via our own ctypes binding to Orbbec's OpenNI2 (from the Yahboom container, `scripts/setup_orbbec.sh`). The pip package `openni` does not work under Python 3.13. Every frame becomes obstacle points: everything 4–40 cm above the floor. It looks for the floor as a plane in the image and uses it to compensate for the mounting orientation. The camera only runs during autonomous drives, because its projector draws a lot of current on the USB hub.
  - **Obstacle memory** (`navigation/obstacle_memory.py`): the Astra only measures from 0.6 m. So a chair leg disappears from the image shortly before it matters. The memory keeps the points and moves them along with its own motion, using the lidar odometry while mapping. Explorer, mapping drive and drive guard see them like lidar points.
  - **Progress watch** (`navigation/progress.py`): it compares the motion output by the watchdog with the motion measured by lidar matching (ICP). If less than 30 % arrives over 2 s, it is stuck. Then it places a phantom obstacle at that spot (30 s) and pushes itself free in the opposite direction. Applies in both modes. So that it does not judge wrongly in long corridors, the match is computed twice and must be unambiguous.
  - New: `GET /tiefe/status`, `POST /tiefe/test` (camera on for 20 s), the fields `tiefe` and `festgefahren` in `state.autonomie`. Decision E11.
  - **Viewing the depth image:** `/tiefe/stream` shows the depth in color (red near, blue far, black no measurement), obstacles in magenta, plus the distance in the image center. `/tiefe/ueberlagert/stream` overlays this on the Orbbec's color image. Both can be selected in the app's camera switcher. So you can see directly what the camera measures and what counts as an obstacle.
- **Result (on the Pi, standing still):** the camera connects, delivers ~7.5 frames/s, switches off when nobody needs it, and reports obstacles at 0.58–1.33 m. The floor was not detected during the test (robot was standing raised).
- **Open:**
  - On the floor `/tiefe/test` and `/tiefe/status`: must `boden_erkannt` be true? Is `kamera_hoehe_m` right? Hand on the left → `naechstes` with positive y.
  - Re-measure camera height and position (`DEPTH_CAMERA_*`).
  - Mapping drive with chairs in the room.
  - Watch the log for "Progress watch" to see whether it errs in open space.
  - Watch for USB resets while the camera is running.

### 04.11.2026 – Faster tests and helpers for working with AI (Marlon, with Claude)

- **What:**
  - New script `scripts/run_tests.py`: it starts all test scripts at the same time, writes one line per script and shows the full output only for failures. With a name filter only individual tests run (`python scripts/run_tests.py target gestures`).
  - Four subagents for Claude Code in `.claude/agents/`: `test-runner` (run tests), `smoke-tester` (check the server in the mock on port 8037), `rule-checker` (diff against the AGENTS.md rules) and `doc-writer` (project diary and `docs/`).
- **Why:** One after the other, the 14 tests took over ten minutes, and the pages of output from the passed checks used up a lot of context when working with the AI. The subagents do routine work with smaller models without filling up the main conversation.
- **Result:** All 14 tests in about 6.5 minutes. The slowest script (`test_avoidance.py`) determines the duration.
- **Problems:** In the first run after merging `main`, two tests failed. On `main` the robot now searches without a time limit, and a re-find only counts after several confirmed frames. The tests were adjusted accordingly.

### 04.11.2026 – Four tests repaired after the mapping merge (Marlon, with Claude)

- **What:** `test_explorer.py`, `test_avoidance.py`, `test_recording.py` and `test_guard.py` failed on `main`, even on the unchanged state of `origin/main`. All four were outdated tests, not a bug in the robot code.
- **Why:**
  - The new progress watch (`navigation/progress.py`) reads `watchdog.current_command`. The watchdog dummies in the three explorer tests did not have this field. They now remember the last accepted command, like the real watchdog.
  - `test_guard.py` "wall on the left: braked sideways to the left": the drive guard margin was deliberately reduced from 6 to 4 cm. With a wall at 0.30 m that leaves 13.5 cm of room, and the stopping distance at 0.25 m/s is about 13 cm. So the drive guard rightly does not have to brake there. The test now places the wall at 0.25 m; there it brakes to 0.16 m/s.
- **Result:** 14/14 tests passed.
- **Problems:** The full run now takes about 12.5 instead of 6.5 minutes. The progress watch now really runs along in the explorer tests, and `test_avoidance.py` alone needs 747 s.
- **Open:** check whether `test_avoidance.py` can be shortened.

### 04.11.2026 – Autonomy F4: remembered person and faster re-finding (Marlon, with Claude)

- **What:** The robot remembers the appearance of the person who last triggered following, and takes them again at the next "follow" without tapping. If it loses the person, it finds them again faster: shorter deadline if they disappeared at the image edge, lidar hint for the search direction, holding still while checking a candidate, and faster confirmation on a clear match.
- **Why:** User request: „er soll auch der selben person hinterherfahren und sich merken, wer den folgenbefehl gegeben hat. außerdem, wenn er die person verloren hat, muss diese schneller gefunden werden.“ Until now, with several people in the image, it always refused without tapping, and after losing someone it turned blindly at a fixed rhythm, regardless of where the person last was or what the lidar saw.
- **Changes:**
  - `TargetLock` (`interaction/target.py`): new field `remembered` (color histogram of the torso, RAM only) with a timestamp. Starting "follow" without tapping with several people visible: if the remembered person clearly matches, they are taken, otherwise "bitte antippen" as before. When tapping (`acquire(..., feature=...)`), the feature of the chosen person is the reference immediately, so a brief track loss during acquisition does not lose them. `forget()` deletes the remembered person in addition to the normal `release()`; it is kept on the stop gesture and a safe stop, and expires after `TARGET_REMEMBER_S` = 120 s.
  - If a candidate clearly matches when re-finding (distance below half the threshold, margin to the second best at least twice as large), `TARGET_CONFIRM_FAST_FRAMES` = 3 instead of 5 confirmation frames are enough.
  - `behavior.py`: if the person disappeared near the image edge in the state "kurz weg" (`|angle| > FOV/2 − TARGET_EDGE_DEG`, 8°), the search already starts after `FOLLOW_LOST_EDGE_S` = 0.7 s instead of `FOLLOW_LOST_S`. When searching, it turns towards a lidar person cluster (pair of legs) instead of blindly towards the last side if the cluster lies outside the camera image; if it is in the image, it holds still for `TARGET_HINT_S` = 1.5 s to look, then back to the fixed search rhythm. The lidar never takes over the target, only the viewing direction. While the lock checks a candidate (`checking_candidate`), the robot holds still instead of turning further.
  - New values in `config.py`: `TARGET_REMEMBER_S`, `TARGET_CONFIRM_FAST_FRAMES`, `TARGET_EDGE_DEG`, `FOLLOW_LOST_EDGE_S`, `TARGET_HINT_S`.
  - `docs/api.md` stays unchanged, no new command and no new field in the protocol.
- **Result:** `Marlon/interaction/test_target.py` extended with cases for remembering, expiry after `TARGET_REMEMBER_S`, deletion on release, reference directly on tapping, image-edge deadline, lidar hint, holding still while checking and fast confirmation. All tests passed.
- **Problems:** The shortened deadline at the image edge would have kicked in right after a mode change with a still outdated angle; therefore it only applies in the state "kurz weg" (`TEMPORARILY_LOST`), not right at the start of the search.
- **Open:** floor test: have the same person selected again via "follow" without tapping after releasing; check the lidar hint with a real pair of legs behind the robot.

### 04.11.2026 – Mapping no longer stops, the map gets used: pose, goal drive (with Claude)

- **What:** Two wishes: „Das Mapping soll nicht stoppen“ and „wenn die Karte fertig ist, soll man darauf sehen, wo er ist, und ihn zu einem Punkt schicken können“.
  - **Mapping drive room by room:** after the room (or when it cannot get any further there), it drives to the next spot where the map turns into the unknown ("frontier": open door, corridor, shadow behind furniture), until no reachable one is left. Then it drives back to the origin and reports "Karte vollständig".
  - **Perseverance:** stuck or blocked by the drive guard now means "give up this frontier, take the next one" instead of the end. Without watchers (no `/map` page, no app) it only stops after 20 s, not at the first connection drop. After a USB reset of the drive it continues by itself within 60 s. It waits 30 instead of 3 s for the lidar.
  - **Pose in the map** (`navigation/map_localization.py`): the lidar scan is laid onto a precomputed distance field of the map 4 times per second (`mapping/occ_map.py`); this compensates for the drift of the lidar odometry. After loading a saved map it searches for itself at the origin; if it does not find itself, you show it on the map ("Hier stehe ich").
  - **Goal drive** (`navigation/path_planning.py` with A\*, `navigation/path_follower.py`): a point on the map, and it drives a planned path there, through the middle of doors, around unexpected things (blocked spots count as a wall for 60 s, then replan). Runs as homing with a goal, so that emergency stop, manual control and connection loss end it without extra code paths. With a map, "Nach Hause" also drives this path.
  - **Page `/map`:** robot, driven trail, planned path, goal and open frontiers on the map; buttons "Hierhin fahren", "Hier stehe ich" (drag = heading), "Zum Ausgangspunkt", "Fahrt abbrechen"; saved maps with "Laden".
  - **Protocol:** new commands `goto`, `goto_cancel`, `map_pose`, `map_load`, new field `state.karte`, new endpoints under `/api/mapping/` (`docs/api.md`). Rationale: E12.
  - **Simulation:** in `--mock` the map is built in Python (`mapping/simulation.py`), without Docker. With `ROSMASTER_MOCK_WOHNUNG=1` the lidar simulates two rooms with a door, a cupboard and a sofa.
- **Why:** The map was being built, but nobody used it. The mapping drive ended after the first room or at the first obstacle. It also ended when the phone screen turned off or the board briefly dropped off USB; on the X3 that happens often (voltage drops).
- **Result:**
  - `Marlon/autonomous_driving/test_map.py`: 29 checks passed. They cover the distance field, save/load, localization (pulling back, search, ambiguity), drift compensation, planning through the door, frontiers, path follower and the continuation of the mapping drive.
  - End to end in the simulation (apartment, real time, via the HTTP API like the `/map` page):
    - Room covered, 3 frontiers visited, drove into the neighboring room, "Karte vollständig", back at the origin. That took 7 minutes.
    - The pose in the map was within 1–6 cm and under 1.5° of the truth the whole time.
    - The map matches the true walls.
    - Drive to a point in the neighboring room: arrived, 5 cm off the truth.
    - Saved map loaded: where it was not standing at the origin, it did not find itself on its own (as it should be). After "Hier stehe ich" the pose was there within 1 s, and the drive back into the first room worked.
- **Problems:**
  - In the first end-to-end run the simulated map was rotated by about 30° and smeared. It had been entered with the pose of the lidar odometry, whose small rotation errors add up with every reference renewal. On the robot slam_toolbox compensates for this with loop closure. The simulation therefore now enters with the true pose, like a good SLAM, and the localization has to compensate for the odometry drift. That is exactly the situation on the robot.
  - Two empty rooms of the same size cannot be told apart by the localization (rotated by 180° or shifted by 4 m, a scan matches to 91 %). The search therefore requires 80 % hits and refuses when a clearly different pose fits almost as well. That is why there is furniture in the test apartment; real rooms are never empty.
  - The planner ended in the middle of a 10 cm cell instead of exactly at the goal (19 cm off); now it ends exactly at the requested point.
- **Open:** check on the robot (see open points). The existing bug "`dauer_s` right after the start = time since server start" was fixed along the way.

### 04.11.2026 – Microphone off during mapping (Marlon, with Claude)

- **What:** While mapping is running, speech recognition closes the microphone and accepts no voice commands. Afterwards it reopens it by itself (`SpeechRecognition.set_pause()`, setting `SPEECH_OFF_WHILE_MAPPING`). For this, `/sprache/status` and `state.sprache` have the new field `pause`; the app shows "Mikrofon aus: Mapping läuft".
- **Why:** The microphone stream loads the USB bus that the lidar also hangs on, and Vosk needs CPU that SLAM is missing. A misheard command („folgen“) would also cancel the mapping drive.
- **How:** The listening thread keeps asking whether mapping is active, instead of being notified at every start and stop. That way the pause ends on every path (page, app, crash, shutdown).
- **Downside:** "Stopp" by voice does not work during mapping either. Stop via the app, `/map` or by hand.
- **Open:** check on the Pi: start mapping, "Speech recognition paused" in the log, after stopping "pause over, reopening the microphone".

### 04.11.2026 – No longer telling people apart when following

- **Problem:** When following, every person got a number („Person 1, 2 …“ in the app). If the followed person left the image and came back, they had to be recognized by their appearance (colour of the upper body). That often failed: they counted as a new person, and the robot stopped with „bitte neu wählen“.
- **What:** The target lock (03.11.) is replaced by a simple `TargetChoice` (`interaction/target.py`). It follows the person in the image. If they are gone, it waits `TARGET_SWITCH_S` (1 s), then follows the person standing where the last one was. During the search it follows the next one who appears. The tracker stays internal, so the gestures of two people stay separate and it does not jump when someone walks past.
  - App: no numbers above the heads, no tapping, target text without number and percentage.
  - Setting „Aussehen-Schwelle“ replaced by „Wechsel nach“ (`TARGET_SWITCH_S`).
  - Interface unchanged: `follow` still accepts `ziel_id` (older clients), `state.interaktion.ziel` and `/interaktion/pose` keep their fields. `safe_stop` no longer occurs.
- **Result:** `test_target.py` rewritten (57 checks, including walking away and coming back), passed on the Pi; `test_gestures.py`, `test_speech.py`, `test_voice.py` as well.
- **Downside:** If several people are there and the followed one walks away, it follows the other one after a second.
- **Merged with F4 (Marlon, same day):** F4 had extended the recognition by appearance (remembered person, faster confirmation). That goes away with the target choice. Kept are the two parts that do not depend on appearance: searching earlier when the person disappeared at the image edge, and turning towards a person the lidar sees while searching. Agreed with the user; please let Marlon know.

### 04.11.2026 – False "lifted" alarms (with Claude)

- **What:** The lift detection (`LiftDetector`, `navigation/avoidance.py`) reported "hochgehoben" now and then although nobody had touched the robot. It now only counts a scan as changed if the change cannot be explained by the robot moving on the floor.
- **Why:** The detector compares each scan with the one from 1 s earlier and takes the own motion out using the wheel odometry. Whatever the odometry got wrong looked like a jump in the scan: rotation errors on a slippery floor, wheels spinning while stuck. Sectors that only sometimes return an echo (window, open door, black furniture) counted as changed as well. A bump over a door sill tilts the lidar for about two scans, which already met the threshold.
- **Changes:**
  - Before raising an alarm, the old scan is aligned onto the new one with the existing scan matcher (starting from the wheel estimate turned by up to ±40° and from "did not move"). If most points fit (`LIFT_FIT_MIN_SHARE` 70 %) and the lidar shows no displacement beyond what the wheels reported (`LIFT_CARRY_M` 0.25 m), it was the odometry, not a lift. A tilted lidar sees floor or ceiling and does not fit; being carried fits, but as a real displacement.
  - A sector seen in only one of the two scans only counts if what was seen is closer than `LIFT_NEAR_M` (3 m).
  - Three changed scans in a row instead of two (`LIFT_SCANS`), with a measured pose. Without one only consecutive scans can be compared, then two stay (`LIFT_SCANS_UNMEASURED`).
- **Result:** new test `Marlon/autonomous_driving/test_lift.py`: turning with the wheels reporting half the rotation, wheels spinning at 0.4 m/s while stuck, flickering far sectors and a two-scan tilt give no alarm any more (two of them did before). Being carried and a tilt of two seconds are still detected, and the alarm clears after setting down. `test_avoidance.py` (lift cases) passes.
- **Problems:** No recording of a real false alarm existed; the cause was narrowed down in simulation. The Recorder ("Fahrt speichern" in the app right after a false alarm) would show the real case.
- **Open:** observe on the robot whether "hochgehoben" still appears without being lifted; if so, save a recording.

### 04.11./05.11.2026 – Code, tests and docs in English (with Claude)

- **What:** The whole codebase is now in English: identifiers, module and file names, comments, docstrings, log messages, tests and documentation (`docs/`, README, AGENTS.md, this log). What users see stays German (web app, `/map` page, alert texts, diagnostics texts, settings labels), as do the robot's spoken sentences and the speech commands. Protocol and API names (message types, JSON fields and values, URLs) are unchanged.
- **Why:** User request ("write all code in english", then "keep the user interface in german"). The new language rule is in AGENTS.md and in E13 (`docs/decisions.md`).
- **How:**
  - Identifiers: a shared glossary and a rename map (about 2270 names, e.g. `Kartierfahrt` → `MappingDrive`, `KARTE_*` → `NAV_*`, `interaktion/` → `interaction/`). A script renamed exactly the code tokens (not strings, not comments) and reported name collisions per scope. Strings that name code (`getattr`, `__slots__`, settings keys, quoted type annotations) were renamed with it; JSON keys stay.
  - Contract checks: the JSON key structure of all GET endpoints and WebSocket messages was recorded before and compared after: unchanged. Request fields and query parameters that come from identifiers keep their German names via aliases (`winkel`, `nach`); obstacle dicts and recorder state keys are now built with explicit German keys.
  - Settings saved on the robot (`robot/settings.json`) still use the old names; `settings.load()` maps them to the new ones (`_OLD_NAMES`).
  - Comments, docstrings, logs and docs were translated afterwards; a token comparison confirmed that no code token changed.
  - Module files renamed (e.g. `kartierfahrt.py` → `mapping_drive.py`), test files and folders too (`Marlon/autonomous_driving/test_map.py`), scripts (`replay.py`, `run_tests.py`, `setup_orbbec.sh`), docs (`architecture.md`, `decisions.md`, `interaction.md`, this file `PROJECT_LOG.md`) and the Claude Code subagents (`test-runner`, `rule-checker`, `doc-writer`).
- **Problems:**
  - Seven `getattr` strings stayed German at first (the script looked only three tokens back). The simulated lidar then got no true pose and the position snapped back to zero; the smoke test showed it, a token comparison of old and new code found the rest.
  - Keyword arguments that become dict keys (`dict(p, zeit=t)` in tests) changed their key with the rename and were rewritten with explicit string keys.
  - Config name prefixes in the recorder header (`"RAMPE_"`) are not whole names and were fixed by hand.
  - A smoke-test check ("Drehen bleibt trotzdem erlaubt") failed only while about 40 Python processes from earlier mock servers were running ("Server hing 1.2 s"); on a quiet machine it passes.
  - Ben's commits from 04.11. (microphone off while mapping, depth camera crash) were made on the old file names; they are contained in the translated files.
- **Open:** Teammates' branches based on the old names will conflict on merge; merge them soon or rebase. The old-name settings migration in `settings.py` can be removed once all robots have saved settings with the new names.

### 18.11.2026 – Tilt servo for the person camera (with Claude)

- **What:** The Logitech C270 now sits on a servo (port S1) and can be tilted up and down from the server; during person following it keeps the person in the frame by itself.
- **Why:** The camera is low on the robot. A person standing about 1 m in front of it reaches beyond the top of the picture, head and raised arms (gestures) are cut off.
- **Changes:**
  - `drive/`: new optional `set_servo(channel, angle)` in `DriveBase`; `RosmasterDriver` uses `set_pwm_servo`, serial writes of drive and servo are serialised by a lock (stop goes through even if the lock is stuck); mock only logs.
  - `sensors/camera_tilt.py`: angle 0 = horizontal, + = up, limits ±30°, at most 60°/s, re-sent after a reconnect. Auto mode keeps the head (nose/eyes, otherwise top of the box) of the person from the interaction at 30 % of the image height. The correction starts from the tilt at the time the image was taken, so the delayed pose does not make it overshoot. Nobody in view for 4 s: slowly back to horizontal.
  - `interaction/behavior.py`: property `target_person` (followed person, in ready mode the largest).
  - Protocol: command `camera_tilt` (`winkel`, `schritt`, `auto`), state field `kamera_neigung`. Web app: slider (sets the angle directly), button „gerade“ and the switch „Kamera folgt der Person“ in the interaction panel.
  - `config.py`: block `CAMERA_TILT_*`. Docs: `docs/api.md`, `docs/hardware.md`, `docs/architecture.md`.
- **Result:** Compiles; not yet tested on the robot.
- **Follow-up:** Servo is a Keyestudio 9g micro servo, control works on the robot. It moved in visible jumps (10 updates/s at 60°/s = 6° per update): now 50 updates/s, about 1° each. The 5° step buttons were replaced by a slider.
- **Problem (18.11. afternoon):** Following stopped working: the robot turned towards the person but never drove forward. Live log of the follow state: mostly „richtet sich aus (Abstand unbekannt)“. The lidar had a 62° blind sector straight ahead (-37° to +25°, no points). Measured over SSH by tilting the camera: 0° and down ~22 points ahead per scan, +15° 7, +30° 6. Tilted up, the camera reaches into the lidar plane; auto mode tilts up when the person is close. First capped tilting up at 5°; reverted after the user found the actual cause, the position of the lidar, and moved it. Range is ±30° again.
- **Also fixed:** music did not resume after the robot spoke (`Mukke._start() got an unexpected keyword argument 'quelle'`, left over from the English rename: remembered keys German, parameters English).
- **Problem (18.11., later):** The robot turned away from the person. Not the prediction (the Kalman filter only re-identifies the person, steering uses the measured angle): in the log the person was at +4° → +19° while the robot turned left (omega > 0) towards them, the angle grew instead of shrinking. Comparing snapshots: the C270 showed the scene mirrored against the Orbbec (partition left/chair right vs. the other way round). The `"flip": "horizontal"` from the old mount mirrors the image on the servo mount; switched off.
- **Keys:** In the web app, holding U tilts the camera up, holding I tilts it down (3° every 100 ms, the servo moves smoothly in between; stops when the window loses focus).
- **Open:** Check whether gestures still work while the camera moves.

---

### 05.11.2026 – Always-on mapping, reliable localization, tap a goal, way back (Marlon, with Claude)

- **What:** The main map now grows during every drive, not only in slam mode. Lidar odometry runs permanently; a gate decides which scans are written; the map is saved and loaded at start; tapping a goal on `/map` plans a path through known free space; the way back follows the breadcrumbs. slam_toolbox stays as an optional first mapping ("Als Hauptkarte übernehmen" or "Verwerfen"). 9 commits on `feat/always-on-mapping`. Rationale: E14 in `docs/decisions.md`.
- **Why:** The map only grew in slam mode, we could not control which scan was written, and "localization confident" only meant "last match under 4 s ago".
- **Changes:**
  - `MapLocalization` hardened (`TrackResult`, constraint and degeneracy from scan normals, search stages, blind distance `NAV_BLIND_MAX_M`, confirm after search).
  - `navigation/integrate_gate.py`: FROZEN → CONFIRMING (10 strict matches, at least 3 s) → INTEGRATING, lag buffer of 2, carried detection by wheel vs lidar speed, max omega 0.15 rad/s.
  - `mapping/live_mapper.py` (log-odds grid, established-cell cap), `mapping/live_store.py` (npz/pgm/yaml/json, 3 backups, atomic writes), incremental distance field `OccupancyMap.derived`.
  - Start search: last pose 0.5 m → 1.5 m → home → whole map; new map from 3 still scans.
  - `navigation/breadcrumbs.py`, corridor planning, homing waits for the pose (turn ±30° after 5 s, give up after 20 s), fallback along the reversed trail.
  - `/map` page: always-on mapping card, mission buttons, trail and freeze overlay.
- **Result:**
  - Simulation test `test_live_sim`: at least 95 % of the wall cells within 10 cm over 6 seeds, pose error 2–4 cm.
  - Kidnap, dropout, carried and corridor cases leave the map bit-identical until the pose is confirmed.
  - Smoke test including mission start → return: 0.12–0.14 m off the start.
  - Slam adopt and discard checked in the mock.
- **Problems:**
  - The gate froze at every turn: the odometry consistency check had a fixed limit, but lidar odometry drifts a little with every turn. Fixed by allowing `LIVE_GATE_DRIFT_DEG_PER_RAD` of heading drift per radian turned.
  - Door turns wrote a rotation error into the map. Fixed with max omega 0.15 rad/s.
  - Corridor ends gave a false constraint. Fixed by taking the constraint from the scan normals.
  - A carried robot wrote scans before the lift detector fired. Fixed with the wheel speed vs lidar speed criterion.
  - Pose saving and autosave wrote the map's json at the same time and collided on the temp file. Fixed with a lock (read-modify-write) and unique temp file names.
  - `from_json` incremented the segment counter twice.
- **Open:** Test on the robot: CPU on `/diagnose` (estimate 10–20 % of one core), map grows when driving by hand, lifting the robot → frozen, restart finds the last pose, mission start → next room → return. No loop closure: large loops may freeze; do the first mapping with slam.
- **First robot test (05.11. afternoon):** the map hardly grew, it froze every few seconds. In the log about half the freezes said "bewegt sich ohne die Räder (getragen?)" at standstill: scans come 0.1–0.15 s apart and the A1's 1–2 cm matching jitter looked like 0.1 m/s; the carry check now measures both speeds over 0.4 s. The other half said "Abgleich widerspricht der Odometrie (5–10 cm)": now such a scan is only skipped, the map freezes only at twice the allowance (8 cm / 3° plus drift) or after 3 s of disagreement; coming back needs 5 strict matches over 1.5 s instead of 10 over 3 s. The spoken "Halt." on every stop is gone (the app sends stop whenever it loses focus).
- **Guessed paths (05.11.):** after mapping two areas the robot said there was no path, although it had driven there: the planner only used known free cells with 0.25 m wall clearance, and the trail only counted on the way back. Now every goal drive treats the confident trail as passable, and if there is still no sure path, the planner guesses the likely one through the unknown (unknown cells 4× as dear, 0.20 m clearance). The robot drives it and replans every 2 s on site without stopping; a sure path replaces it as soon as the map shows one. Tests: two mapped rooms without a known link give a guessed path straight across, a known corridor gives a sure one, a wall never lets a guess through (without a trail).
- **Right room not reachable (05.11.):** on the robot's map `first_big_map` the planner found no path into the room on the right, not even a guess. Diagnosed on the Pi with the saved map: the trail goes through the door at x 4.4–5.6 m, y 5.0 m, but the map has wall cells 2–12 cm next to where the robot drove (door leaf or noise from mapping), so the doorway was too narrow. Now a guessed path may follow the trail itself (`BREADCRUMB_CORE_M` = 0.1 m) even over such wall cells; the lidar checks on site. On the real map: about 17 m via that door, planned in 0.1–0.6 s.

### 05.11.2026 – Health check and test runs moved onto the English main (with Claude)

- **What:** The health check (healthbot) and the test runs from the `tests-panel` branch are being ported to the English code base on branch `test-runs`. First step (groundwork): `HEALTH_*` and `TESTS_*` settings in `config.py`; new commands `health_check`, `health_stop`, `health_wache` and the state field `healthbot` in `protocol.py`; `SafetyWatchdog.submit()` accepts a `margin_m` for the drive guard (nudging); the mock lidar can place extra obstacles; person and pose detection can be switched on by several users at once; pose detection skips images it has already seen and reports none when the camera image is older than `POSE_MAX_FRAME_AGE_S` (still-image problem of the C270).
- **Why:** `tests-panel` was based on the old German names; main has been translated and now has the depth camera and room mapping, which the lying detection should use.
- **Result:** All 16 test scripts pass on the groundwork. Server wiring, health package, test runner, web pages and docs follow in the next steps.
- **Open:** Check on the robot: depth camera setup (`/tiefe/status`), depth at a lying person (only measures from ~0.6 m), camera tilt/height values, two pose instances on the Hailo at once.

### 05.11.2026 – Healthbot and test runs on the English code base, results on GitHub (with Claude)

- **What:** Ported the healthbot (`health/`: drive to a person, overview from the camera pose, address by voice, nudge, call for help; watch mode) and the test-run store (`test_runs.py`: guided reproducible camera/pose/microphone tests, each run stored as `~/.rosmaster/tests/<name>/` with `ergebnis.json` including meta data -- code commit, config snapshot, test definition -- plus images and a WAV file) from the old German branch to the English code base, and wired both into `api/server.py` (`/healthbot*`, `/tests*` endpoints, `health_check`/`health_stop`/`health_wache` commands). Map control now also cancels the healthbot when another mode starts.
- **Why:** Test results must be reachable later (report, comparison) without the robot being on; a separate data branch keeps binary test data out of `main` and feature branches and needs nothing but git and a token.
- **Result:** After every run the robot pushes all not yet uploaded runs to the git branch `testdaten` (`tests/<name>/`, `index.json`, `README.md` table). Uses a separate git index and `commit-tree` so the Pi's working tree and branch stay untouched; the token from `~/.rosmaster/github_token` travels as an HTTP header via `GIT_CONFIG_*` environment variables, never in the URL, log or config; the upload retries once if the remote moved. Pending runs go with the next upload; no auto upload in `--mock`. New settings: `TESTS_FOLDER`, `TESTS_GIT_*` (decision E15 in `docs/decisions.md`). All 17 test scripts pass, smoke test 18/19 (only the known flaky homing check).
- **Problems:** None beyond the known flaky smoke-test check.
- **Open:** Not yet tested on the robot (robot paused). The `testdaten` branch does not exist on GitHub yet; the first upload creates it.

### 05.11.2026 – Tests and healthbot pages in the web app (with Claude)

- **What:** Ported the pages `/tests` (`webapp/tests.html`, `tests.js`) and `/healthbot` (`webapp/healthbot.html`, `healthbot.js`) from the old German branch onto the English code base; links in `index.html`, styles in `style.css`. The tests page guides through a test run, shows live readings and what the microphone heard, lists all runs with note, ZIP and upload state (pending, last upload, error). The healthbot page shows the steps with reasons, the four signs as traffic lights, the camera image with the person and a map to pick the target.
- **Why:** The server endpoints were ported in the previous step; without the pages nobody can start a test or follow a check.
- **Result:** All test scripts pass, smoke test 26/26 with both pages and scripts, rule check clean (no `innerHTML`, all field names match the server, user text German). Also fixed the docs: `health_check` `x`/`y` are in the odometry frame like homing, not in the map frame.
- **Open:** Try both pages on the robot once it runs again.

### 05.11.2026 – New microphone test "mikro_fahrt": speech commands over motor noise (with Claude)

- **What:** New microphone test `mikro_fahrt` (Mikrofon bei drehenden Rädern) on branch `test-runs`. The robot stands on its stand with the wheels in the air; four wheel conditions (aus, langsam vx 0.15 m/s, schnell vx 0.35 m/s = autonomous top speed, drehen omega 1.0 rad/s), each 5 s silence then "Robi, stopp" and "Robi, folge mir" (12 phases, ~3.5 min). The verdict breaks down per condition, e.g. "aus 2/2, langsam 1/2"; every sample records the wheel condition (`motor`), so the level can be compared with the motor noise.
- **Why:** The user reported that motor noise while driving is so loud that speech commands are not understood; this test measures from which speed recognition breaks down, as the basis for fixes (e.g. noise gate, lower speed while listening, mic placement).
- **Changes:** Drives only via `SafetyWatchdog.submit(source="hand")` from a keepalive thread at 10 Hz (`TESTS_MOTOR_KEEPALIVE_HZ`, dead man's switch 0.5 s), marshalled onto the asyncio loop because the watchdog has no lock. `source="hand"` deliberately, because the autonomous drive guard would block with the test person standing in front; acceptable only because the wheels are in the air. Starting requires confirming the stand (web app confirm, field `podest: true`; the server refuses otherwise) and is refused while homing/explorer/interaction/maneuver/healthbot runs. The wheels stop at the end of the last phase, on cancel, on WebSocket disconnect, on any other drive command (`drive` ≠ 0, `stop`, move/turn, explore, home, goto, `health_check`, ...), and when mapping or a goal drive starts. Forward and turning only, never backwards. Spoken "Robi, stopp" does not stop the wheels during the test (commands are only recorded in mic tests) — use the stop button. New settings `TESTS_MOTOR_SLOW_MS`/`FAST_MS`/`OMEGA`/`KEEPALIVE_HZ`; `TESTS_WAV_MAX_S` raised to 240 s.
- **Result:** 20 new checks in `Marlon/diagnostics/test_test_runs.py` pass (with a dummy watchdog: hand source, forward only, keepalive, stop at the end, stop on cancel and no submits afterwards); smoke test 18/19 (the known flaky homing check "position is tracked"); rule check done, fixes applied (wheels now stop before the 2 s listening tail; config comment style).
- **Problems:** None beyond the known flaky smoke-test check.
- **Open:** Run on the robot on its stand, then evaluate the results on the `testdaten` branch.

### 05.11.2026 – Delete stored test runs from the web page (with Claude)

- **What:** Stored test runs can now be deleted from the tests web page: a per-run "Löschen" button, "Ausgewählte löschen" and "Alle löschen" with a confirmation. Backend: `TestRuns.delete()` in `robot/src/rosmaster_assist/test_runs.py` and a new endpoint `POST /tests/loeschen` (`{"namen": [...]}` or `{"alle": true}`; an empty body is rejected so nothing gets wiped by accident).
- **Why:** Old test runs from development piled up in `~/.rosmaster/tests` on the robot; the user wants to clear them without SSH.
- **Changes:** Deletion is local on the robot only, copies already uploaded to the `testdaten` branch stay. Refused while a test is running or an upload holds the lock.
- **Result:** 8 new checks in `Marlon/diagnostics/test_test_runs.py` pass; mock smoke test 18/19 (only the known flaky homing check "position is tracked" fails), the three `/tests/loeschen` cases (empty body, unknown name, `alle`) answer as expected.
- **Problems:** None.
- **Open:** Not yet deployed to the robot (robot paused).

### 05.11.2026 – Live camera images during every test (with Claude)

- **What:** While a test runs, the tests web page shows live tiles of all color cameras from `GET /cameras` (orientierung and personen) below the measured values. MJPEG first, snapshots at 5 fps if the browser decodes nothing; streams are closed when the test ends. Only `webapp/tests.html`, `tests.js`, `style.css`; no server or protocol change.
- **Why:** The tester wants visual feedback during a test, e.g. whether the person is in the picture, without switching to the main page.
- **Changes:** Depth views are left out on purpose: they switch on the projector, which draws a lot of USB current (over-current resets on the X3). A generation counter drops stale `/cameras` answers when a test stops and restarts quickly.
- **Result:** Mock smoke test 19/19; both cameras answer on `/camera/<name>/stream` and `/snapshot`; rule check clean.
- **Problems:** None.
- **Open:** Check on the robot whether two streams during a pose test cost noticeable CPU.

### 05.11.2026 – Speech filter against hum and motor noise (with Claude)

- **What:** New `robot/src/rosmaster_assist/interaction/audio_filter.py` (`SpeechFilter`): STFT with sqrt-Hann window, 50 % overlap; band-pass 200–4500 Hz; minimum-statistics noise estimate with a decision-directed Wiener gain and a floor; AGC only on voiced frames to -20 dBFS, max +24 dB gain; soft tanh limiter. Applied in `SpeechRecognition._listen_until_error` to every mic block before Vosk, after the existing dead-stream zero check; any exception falls back to the raw audio. New settings `SPEECH_FILTER_*` in `config.py`, switch `SPEECH_FILTER_ENABLED`. `/sprache/status` gets a new key `filter` with `aktiv`, `verstaerkung_db`, `snr_db`, `uebersteuert`. Test `Marlon/interaction/test_audio_filter.py` (11 checks). Cost about 2 ms per 250 ms block on the laptop.
- **Why:** The user wants the microphone only for speech commands, with noise gone and the voice loud and clear. Analysis of the mic test runs from 05.11. (`mikro_pegel`, `mikro_befehle`, `mikro_fahrt`) showed a constant hum at 46/52 Hz and harmonics around -19 dBFS, louder than the voice (-28 to -35 dBFS in the speech band), plus motor noise while driving.
- **Result:** Offline replay of the recordings through Vosk (small German model, robot grammar), 18 command phases, hit = confidence >= 0.7: raw audio 0 hits (1 weak); band-pass + AGC only 0 hits; filter with floor 0.1 and noise factor 2.5 gave 1 hit; the chosen settings (floor 0.3, factor 2.0) gave 3–4 hits plus 6 weak ones. 0 false triggers in 7 non-command phases for all variants. Silence dropped from about -19 to about -48 dBFS; speech peaks stayed around -20 dBFS. Run-to-run variance about ±1 dB.
- **Problems:** Fast driving and turning clip the raw signal (-1 to -3 dBFS); this cannot be recovered in software, the ALSA capture gain of the USB microphone needs lowering on the robot (control name still to be checked with `amixer`) until `uebersteuert` stays 0. Commands from farther away mostly fail, so speak closer. The small model is unsure on a quiet "stopp" (confidence 0.4–0.5) and often hears the command word as a second "ruby"/"robbie".
- **Open:** Not yet tested live on the robot (robot paused).

### 05.11.2026 – Raw recording alongside the filtered one in microphone tests (with Claude)

- **What:** Microphone test runs (`mikro_pegel`, `mikro_befehle`, `mikro_fahrt`) now save two recordings: `ton.wav` (what Vosk hears, after the `SpeechFilter`) and `ton_roh.wav` (unfiltered input). Each microphone sample stores `filter` (`aktiv`, `verstaerkung_db`, `snr_db`, `uebersteuert` from `/sprache/status`), and each phase summary adds `uebersteuert_max` and a `verstaerkung_db` distribution. `SpeechRecognition.sound_subscribe(raw=False)` gained the `raw` option, plus a new `filter_stats()` method; the `/sprache/ton` listen-in now plays filtered audio by default.
- **Why:** Since the filter commit the test recording only held filtered audio; for the driving test (wheels spinning on the stand) the raw signal is needed to see input clipping (remedy: lower the ALSA capture gain until `uebersteuert` stays 0) and to replay runs offline with other filter settings.
- **Changes:** `robot/src/rosmaster_assist/test_runs.py` opens one subscription and one WAV file per recording (list instead of single variables); `robot/src/rosmaster_assist/interaction/speech.py` carries a `(queue, wants_raw)` pair per subscription and keeps both the filtered and unfiltered block through `_distribute_audio()`.
- **Result:** `Marlon/diagnostics/test_test_runs.py` extended for both files and the filter summary, all tests pass.
- **Problems:** None so far.
- **Open:** Rerun the three microphone tests on the robot with the filter, compare with the 04.11. runs (offline: raw 0/18 commands, filtered 3–4/18).

### 23.11.2026 – Condition detection: main merged, person boxes from the Hailo, more reliable "lying" (Marlon, with Claude)

- **What:** On branch `zustandserkennung` (not on `main`): merged `test-runs` and the current `main` (decision on test data renumbered to E15). `PersonDetection` now takes its boxes from the YOLOv8s-Pose detection on the Hailo, HOG on the CPU is only the fallback (`PERSON_DETECT_BACKEND`, status field `verfahren`). The healthbot tracks the person under check, lets all observed frames vote on "lying", detects a body lying lengthwise to the camera (hips above the shoulders, shortened torso), scales the motion threshold with the body size, and its watch tolerates short misses. New `scripts/bench_pose.py` compares pose models on the Hailo (time, CPU, keypoint confidence). Decision E16.
- **Why:** HOG cost CPU (CPU spikes → USB resets on the X3) and finds sitting/lying people poorly while the Hailo already ran the pose model. The healthbot decided from a single frame and always took the largest person: a second person walking by counted as movement, one frame with swapped keypoints decided, and a body lying head-towards-camera looked upright.
- **Changes:** `sensors/people.py`, `sensors/pose.py` (`healthy`), `api/server.py` (pose created before the person detection), `health/assessment.py` (`pick`, `lying_over`, `_lying_lengthwise`, `motionless_limit_px`, `LyingWatch`), `health/procedure.py`, `test_runs.py` (HOG kept for comparison, new sample field `liegend_text`), `config.py` (`PERSON_DETECT_BACKEND`, `HEALTH_FORESHORTEN_RATIO`, `HEALTH_LYING_SHARE`, `HEALTH_MOTIONLESS_REF_DIAG_PX`, `HEALTH_AUTO_GAP_S`).
- **Result:** New `Marlon/interaction/test_people_backend.py`; `Marlon/health/test_health.py` extended by detection cases (tracking, lengthwise lying, bowing person stays upright, majority, scaled threshold, watch gaps). Full test suite on the PC passes.
- **Problems:** Robot not reachable from the PC on 23.11. (not on the 10.42.0.x network), so the yolov8s vs yolov8m benchmark could not run yet.
- **Open:** Run `python3 scripts/bench_pose.py` on the robot (standing, server may keep running, Hailo is shared) and decide `POSE_HEF`; check lengthwise lying and the watch on the floor with a real person; check the CPU load on `/diagnose` with the explorer running (HOG should be idle, `verfahren: hailo`).

### 23.11.2026 – Page "Zustandserkennung" (/zustand) for the condition detection (Marlon, with Claude)

- **What:** New page `/zustand`, reached from the start page with the „Zustand“ button and with a link back to the controls. It shows live: whether a person is seen, lying yes/no with the reason (this frame and as a vote over the last 3 s), movement, shoulder/hip confidences, the watch with how long someone has been lying, the healthbot state and alarm; which detector delivers the person boxes (Hailo or HOG), model, fps and frame age; all people over the camera image with skeleton, the judged person green, others grey, lying red, keypoints coloured by confidence; and the yolov8s/yolov8m comparison. Backend `health/live.py` (`ConditionView`), endpoints `GET /zustand/status` and `POST /zustand/benchmark`, `Healthbot.watch_status()`, `scripts/bench_pose.py` now sends its results to the server.
- **Why:** The improved detection could only be followed in the logs or during a healthbot run. The page shows on the robot why it judges "lying" or not, without starting a check, so thresholds can be checked with a real person on the floor.
- **Design:** The page does not sit on the main panel to keep it uncluttered. The pose detection only computes while the page asks (lease of `CONDITION_VIEW_LEASE_S` = 5 s), so an open-and-forgotten tab does not keep the Hailo busy for ever. The benchmark goes to the server over HTTP because the server runs as root and the script as `pi` (different home folders).
- **Result:** New `Marlon/health/test_condition_view.py` (lease, tracking, vote, frames counted once, reset after a gap, upload validation). Checked against the mock server: page and script load, pose switches on with the page and off about 6 s after it closes, smoke test 22/22. Full test suite on the PC: 27/27.
- **Open:** Look at the page on the robot (real Hailo, real camera); run the benchmark so the comparison appears.

### 23.11.2026 – Healthbot page: skeleton beside the person, skeleton stayed after the check (Marlon, with Claude)

- **What:** On the robot, during a healthbot run, the skeleton of the person on the floor sat beside the person in the camera image, and it stayed on the page after the check.
- **Why:** The healthbot page showed `/camera/stream`, the default camera `orientierung`, while the pose detection looks through the camera `personen`; the keypoints of one camera were drawn over the image of the other. After the check the page kept drawing the last stored person (a frozen frame), and the pose detection kept computing on the way home although nothing needs it there.
- **Change:** `GET /healthbot/status` now also sends `kamera` (camera of the keypoints), the page shows that camera's stream. `person` is the current frame of the tracked person and only while the check looks at the person; the pose detection is switched off when the robot heads home. New property `PoseDetection.camera_name`.
- **Result:** `Marlon/health/test_health.py` checks pose off before the drive home, no person after the check and the camera field; health tests and condition view tests pass. The mock smoke test fails „turning is still allowed“ and „vital data is passed on“ on this PC also without this change (timing, server hangs about 3.7 s on imports right after start).
- **Open:** Check on the robot with a person on the floor; look into the two smoke test failures.

### 18.11.2026 – Photos on the map (with Claude)

- **What:** Stage 1 of "modelling the room with pictures": the robot stores photos with position and heading in the map, shown on `/map`.
- **Why:** You can see what a spot looks like, it is good for the presentation, and the photos with poses are the basis for panoramas (stage 2) and a 3D model computed offline (stage 3).
- **Changes:**
  - `mapping/photos.py`: while the pose in the main map or a loaded map is confident, an Orbbec photo every 1 m or 45° of turning, not while turning fast (blur), not if one from almost the same spot and heading exists, at most 500 per map. JPEGs and `index.json` in `<map>_bilder/` beside the map; written in a thread. Bound to the map's frame id: a replaced main map sets the old folder aside instead of showing photos in the wrong places.
  - `api/map_control.py`: tick after tracking, `fotos` in `display()`. `mapping/web.py`: list, file, take, auto on/off, delete. `config.py`: block `MAP_PHOTO_*`.
  - `/map`: section „Fotos“ (count, „📷 Foto hier“, show/hide, automatic on/off), yellow arrows in the camera's direction, click opens the photo with time and position, delete.
  - Docs: `docs/api.md` ("Photos on the map"), `docs/architecture.md`.
- **Result:** Compiles, page JS checked; not yet tested on the robot.
- **Open:** Check on the robot whether the photos are sharp enough while driving and whether the positions fit. Stage 3 (3D offline).

### 18.11.2026 – All-round panoramas on the map (with Claude)

- **What:** Stage 2: „🔄 Rundum-Panorama hier“ on `/map`. The robot turns once on the spot (12 × 30°), takes an Orbbec photo after each turn and stitches a 360° image, stored with the map's photos and viewable on `/map` by dragging.
- **Why:** One picture of a whole spot instead of single directions; basis for a more complete room model.
- **Decision:** No feature-based stitching (OpenCV `Stitcher`): it fails on white walls and costs CPU (USB dropouts). Instead every shot is projected onto a cylinder at the heading the lidar measured for the turn, with soft blending at the overlaps. A heading error shows as a small seam, never as a failed panorama.
- **Changes:** `mapping/panorama.py` (sequence and `stitch`), `MapPhotos.add_panorama`, panorama in `MapControl` (start, cancel with every other drive and the emergency stop, also between two turns), manual driving cancels it (`api/server.py`), `Maneuver.quiet` so the 11 turns are not reported one by one, endpoints `POST /api/mapping/panorama` and `/stop`, `PANORAMA_*` in `config.py`, viewer on `/map`.
- **Result:** Stitching tested on the Pi with a real Orbbec image (12 synthetic headings): order and direction right, 0.27 s, 2322 × 342 px, no black gaps after cropping. The turning sequence itself has not run on the robot yet.
- **Open:** Test on the floor: are the seams small with the measured headings, does exposure jump between shots.

### 23.11.2026 – Healthbot from a point on the map: find the person in the area, eye contact, nudge at the legs (Marlon, with Claude)
- **What:** On the `/map` page „🧍 Person prüfen“ plus a tap on the map starts a healthbot check there. The robot drives there by map, looks for the person only within 1.5 m of the point, turns its face towards them while the camera tilt keeps eye contact, and nudges them at the legs if they stay motionless and do not answer.
- **Why:** Until now `health_check` only knew points in the odometry frame (dead reckoning, drifts over longer drives) and picked any person in view. With the map we already have, the operator can say "check the person over there" directly.
- **Change:** new optional field `rahmen: "karte"` for `health_check` (existing meaning unchanged) and `POST /api/mapping/person` (same checks as a goal drive). `GET /api/mapping/ortung` gets `healthbot` (point, area, drive), the page draws the area and the route; „Fahrt abbrechen“ also ends the check. Healthbot: drives by map (arrives early when blocked close enough, new `blocked_enough_m` in `Homing.start`), filters people by their map position (lidar distance in their direction + map pose), turns until the face keypoints are centred (`HEALTH_FACE_S`), aims at knees/ankles before each nudge and measures the distance there in a narrow lidar window (`HEALTH_NUDGE_AT_LEGS`, `HEALTH_LEG_HALF_DEG`), falls back to the body centre without visible legs, goes home by map. The camera tilt follows the person under check and holds still while the healthbot watches for movement (a moving camera would look like the person moving).
- **Result:** `Marlon/health/test_health.py` has new cases: map frame (by map there and back, face, legs, tilt hold), person outside the area is ignored, start refused without map pose/point, and the tilt hold itself; all health cases pass. In the mock the endpoint refuses without a confident pose, starts after „Hier stehe ich“, refuses a second start, and „Fahrt abbrechen“ ends the check.
- **Open:** Try on the robot with a person on the floor: does the leg aiming hit the legs (camera vs. lidar offset), is 1.5 m a good area radius, and does eye contact work with the tilt servo.

---

### 03.12.2026 – Bidirectional Telegram control (Copilot)

- **What:** Extended the fixed-chat Telegram integration with background `getUpdates` polling and commands for status, photo, notification pause/resume, emergency stop, follow pause/resume/stop, and MUKKE YouTube playback.
- **Why:** The operator should be able to read the robot's current state and control common behaviors remotely without opening the web app.
- **Changes:** `telegram.py` now owns polling, fixed-chat authorization, photo upload and notification gating; `api/server.py` dispatches Telegram commands through existing `_issue_command`, interaction, MUKKE and camera services; `config.py` contains polling timing. Telegram pause/resume intentionally affects notifications only, not motors or the active robot job.
- **Tests:** Existing and new mocked Telegram tests cover sending, Markdown, credentials, HTTP endpoint validation, authorized updates, pause/resume, notification gating, photo upload and command dispatch.
- **Open:** Live Telegram command polling and `/photo` still need verification on the real Pi with valid bot credentials and an active camera.
- **07.12.2026:** Fixed startup so Telegram command polling starts independently of mock/real camera mode. The receiver now logs once when `allowed_user_ids` is empty and recovers after the allowlist becomes available; the focused Telegram suite passes 13/13.

---

### 23.11.2026 – Telegram messaging (Copilot)

- **What:** Added a fixed-chat Telegram sender, an HTTP endpoint and a web dialog for typed messages and Markdown files.
- **Why:** The robot and its operator need a reusable way to send messages to one chat without exposing credentials to the browser or Git.
- **Result:** Markdown is converted into Telegram entities; credentials are read from a Git-ignored Pi-local file or environment variables. Delivery runs outside the server event loop and errors are reported without revealing the token. Mocked sender and endpoint tests passed, as did the mock-server smoke test (22 checks); browser checks covered file loading, feedback and mobile layout.
- **Problems:** Telegram delivery and credentials need a live Pi and a real bot for final verification. No automatic event trigger was configured.

### 23.11.2026 – Virtual environment setup and map cleanup (Copilot)

- **What:** Install project dependencies when creating a virtual environment, with a pending marker to retry interrupted setup. Ignore generated map archives and remove the accidentally tracked mock map from Git.
- **Why:** Existing environments should not trigger package checks on every server start, and simulated maps must not replace the robot's map.
- **Result:** Focused mocked checks cover existing environments, new setup and retries. The previously saved map on the Pi must be backed up before updating, because Git removes the tracked file during the update.
- **Problems:** A new environment still needs package access for its initial setup; an existing environment needs a manual install when new dependencies are introduced.

### 23.11.2026 – Telegram pause commands (Copilot)

- **What:** Added `/pause`, `/resume` and `/status` for the configured Telegram chat, protected by an explicit user-ID allowlist.
- **Why:** A trusted user should be able to stop and resume outgoing messages without accessing the robot.
- **Result:** A background receiver persists the pause state and update offset; command confirmations still work while paused. Mock mode does not poll Telegram and robot driving remains independent.
- **Problems:** Requires an internet connection and exclusive use of Telegram `getUpdates`; real bot and Pi verification remain open.

### 07.12.2026 – Healthbot and localization fixes after the robot test (Marlon, with Claude)

- **What:** Five fixes after the robot test of 07.12. (`health/procedure.py`, `health/assessment.py`, `health/search.py`, `navigation/homing.py`, `navigation/map_localization.py`, `api/server.py`, `config.py`).
  - **Helper walks away:** the log (07.12., 13:37) shows the helper dropped twice as „doch kein Helfer (liegt oder Richtung der Person)“ while still in view: seen from behind the posture was no longer clearly upright, or their way led past the person on the floor. Once it drives to a helper, only `HEALTH_HELPER_DROP_FRAMES` (5) frames in a row of them lying give them up. When it loses them it turns towards the last bearing and looks for a helper candidate again in both cameras. `HEALTH_HELPER_LOST_S` 3 -> 4 s.
  - **Search points near walls:** `HEALTH_HELPER_POINT_CLEARANCE_M` was 0.35 m and the grid cell centres were used, so Robi drove almost into a wall before turning. `search.search_points` now takes the freest spot of each grid cell (room middle) from a distance field in which unknown cells and the map edge count as walls (`search.room_field`). It needs 1.0 m (`HEALTH_HELPER_POINT_CLEARANCE_M`); narrow places fall back to 0.6 m (`HEALTH_HELPER_POINT_MIN_CLEARANCE_M`).
  - **Both cameras:** a second `PoseDetection` runs on the fixed Orbbec colour camera (`HEALTH_WIDE_CAMERA = "orientierung"`, 66° against 45° of the C270 on the tilt servo). It is created in `api/server.py` (not in mock mode), shares the Hailo (shared vdevice) and is only active during a healthbot check. Person search, approach watch, and helper search, confirmation and chase use both: the tilt camera first, the wide one for people the tilt camera does not see yet. The same person in both cameras is tied by bearing (`HEALTH_WIDE_MATCH_DEG`, 10°). If someone is centred only in the wide camera for `HEALTH_WIDE_TAKEOVER_S` (1.5 s), the check runs through the wide camera (person lying low and close below the view of the tilt camera). The check never mixes frames of the two cameras, that would look like movement. The status `kamera` then names the wide camera, so the app shows the right stream; the tilt servo ignores wide-camera keypoints. Suspects seen only in the wide camera: Robi turns towards them.
  - **„All signs red“ without nudging:** the microphone heard scraps of nearby talk („weg / robin“), which counted as an answer (`if heard:`). Robi went to the follow-up question and then straight to the alarm without nudging. New `assessment.understood()` (wellbeing/answer words or `HEALTH_WORDS_RESPONSE`); `answer()` flags unintelligible text as „nur Unverständliches gehört“; the procedure branches only on understood answers; a nudge reaction by voice also needs an understood answer; if the person lies and the follow-up gets no clear answer, Robi nudges first before the alarm (`_follow_up(nudged=...)`).
  - **Localization:** the log showed „Abgleich widerspricht der Odometrie (26 cm, 3°)“, then homing „lidar picture jumped (lifted?)“, then relocalizing; after failed local stages a global search found x=9.50 y=-0.92 (far off, wrong). Now the homing map drive ignores the lift alarm while the map tracking is still sure and its last scan was accepted (`_map_still_matches`). The lost search around the prediction uses `NAV_LOST_MIN_SHARE` 0.7 instead of 0.8. After `NAV_LOST_GLOBAL_AFTER` failed stages the radius doubles up to `NAV_LOST_MAX_RADIUS_M` (3 m) instead of searching the whole map; the global search only runs with `NAV_LOST_GLOBAL` (default `False`).
- **Why:** Robot test of 07.12.: helper dropped while walking away, help search points right at walls, a person lying low not seen by the tilt camera, alarm without nudging after misheard talk, and a wrong pose 9 m away after a small jump.
- **Result:** Not tested locally (decision: test on the robot); the files compile. In `Marlon/health/test_health.py` the `FakeMap`/`WideMap` got the arrays `search_points` now needs, and one expectation changed: the first point is the freest spot of its cell, not the cell centre.
- **Open:** On the robot: Hailo/CPU load with two pose models; whether the Orbbec colour image points straight ahead (bearings match); the helper chase; search points in room middles; whether the localization still finds itself after a jump (otherwise „Hier stehe ich“).

### 09.12.2026 – Healthbot drives closer to a person found from afar (Marlon, with Claude)

- **What:** New step between „Person gefunden“ and the observation (`Healthbot._close_in` in `health/procedure.py`): if the person is farther than `HEALTH_CLOSE_MAX_M` (1.6 m), Robi drives up to `HEALTH_CLOSE_TARGET_M` (1.1 m), keeping them centred (turns on the spot first while they are more than 15° off), slows down just before, at most `HEALTH_CLOSE_MAX_S` (20 s). It stops when the drive guard holds, the person is out of sight for 1.5 s, or it has driven the first estimate minus the target. The distance is the smaller of the lidar distance and a new estimate from the size in the image (`_image_distance`: box height for standing/sitting, longest side for lying/slumped, body sizes `HEALTH_SIZE_*`).
- **Why:** Robot test: when Robi recognised someone well from afar, it stayed far away and observed and spoke from there. The approach to the reported spot ends as soon as someone lying is in sight within `HEALTH_SPOT_WATCH_M` (2.5 m), and from a viewpoint or across the room it can be farther; it only drove closer for nudging. For someone lying the lidar often measures the wall behind them, hence the image estimate.
- **Result:** Not tested locally (test on the robot); the files compile. The log shows „Person etwa X m entfernt -- fährt näher heran“ and „näher heran: <Grund> nach Y m“.
- **Open:** On the robot: whether 1.1 m is a good distance for observing and talking, and whether the image estimate is roughly right (a body foreshortened towards the camera looks farther away, so it rather drives too close, the drive guard stops it).

### 09.12.2026 – Crash investigation, camera frame rate, random healthbot routes (Marlon, with Claude)

- **What:** (1) Looked into crashes when the healthbot runs and a fall is detected. (2) Cameras now capture at 15 fps by default; the rate is adjustable on the settings page ("Aufnahmerate der Kameras", 5..30, reopens the cameras on change). New constant `CAMERA_HW_MAX_FPS = 30` is the hardware limit, `CAMERA_MAX_FPS` is now the capture rate (default 15). (3) Each healthbot drive by map takes a random reasonable route (`ROUTE_VARIETY = 1.0`, `ROUTE_VARIETY_SCALE_M = 1.0`, switch `HEALTH_RANDOM_ROUTE` in `config.py`).
- **Why:** (1) The whole Pi rebooted twice today: 14:32 during a healthbot drive to a reported person, 14:47 during a dance maneuver at ±1.4 m/s. The server log ends in null bytes (power cut before flush), no traceback. (2) The cameras read and JPEG-encoded every frame at 30 fps even without viewers, while the stream only used 15; this was most of the idle CPU. (3) A* is deterministic, so the healthbot always drove the same route.
- **Changes:**
  - Crash findings: the Pi has 16 GB RAM with ~1.5 GB used; the server averages ~70% of one core, peaks ~250%; 67 °C, no throttling. USB hub 1-1 re-enumerated ~94 times in 17 minutes (122 dropouts at idle). It carries the expansion board serial (ch341, motors), the USB microphone and the speaker. Conclusion: brownouts/power on that hub, not software overload; loud speech plus motor load during a fall alarm drops the board. Presenter mode is only a web page that opens streams per slide, and the detectors (pose, objects, people, depth) already run on demand only.
  - Camera rate: `config.py` (`CAMERA_HW_MAX_FPS`, `CAMERA_MAX_FPS`), `settings.py` (new setting), `sensors/camera.py`, `api/server.py`.
  - Random routes: `navigation/path_planning.py` adds a smooth, world-anchored random cost surcharge (value noise, up to `ROUTE_VARIETY` times the cell price, blob size `ROUTE_VARIETY_SCALE_M`). `health/procedure.py` and `navigation/homing.py` give each drive a random seed. The seed is fixed per drive, so replans and restarts after a drive loss keep the route; a new drive may take another door or the other side of a table. The surcharge only raises costs, so A* stays exact.
- **Result:** Not yet tested on the robot (to be tested by the team).
- **Problems:** The crash has no software trace; the cause is derived from the USB dropout counts and the log ending in null bytes.
- **Open:** Hardware fix (recommended): plug the board serial directly into a Pi USB port, not into the hub with speaker and microphone; ideally use a powered hub; check the battery sag while driving (12.0 V at rest). On the robot: idle CPU at 15 fps, whether the routes vary as intended and still pass doors safely, and whether the reboots stop after the USB change.

### 09.12.2026 – Healthbot stands still while it speaks (Marlon, with Claude)

- **What:** The healthbot no longer drives while its voice is busy. Before each sentence it brakes along the ramp and waits `HEALTH_QUIET_SETTLE_S` (0.4 s); drive loops hold in `_tick` while a call-out plays, and map drives start only after the sentence. The clock for drive time limits stands still meanwhile, as on a drive loss. Switch: `HEALTH_QUIET_DRIVE` in `config.py`.
- **Why:** Robot log of the 15:20 run: finding and observing the person worked, but every time it spoke while nudging or leading a helper ("Hallo! Hören Sie mich?", "Bitte folgen Sie mir"), the Pi reported a USB overcurrent within a second and board, lidar, cameras, microphone and speaker all dropped out. The volume was at 100 % (default 70). The server did not crash, the healthbot recovered after each dropout.
- **Changes:** `health/procedure.py` (`_hold_for_voice`, `_until_quiet`, called from `_tick`, `_homing_drive` and `_speak`), `config.py`. Not inside `_drive`: a held command there reads as "drive guard holds", which the approach takes for "close enough to nudge". A voice stuck "busy" stops holding after `_SPEAK_MAX_S`.
- **Result:** Not yet tested on the robot.
- **Open:** Calls while chasing a walking helper now stop the robot for the sentence; check that it still catches up. Lower the volume back to 70 % as well.

## 3. Results and measurements

| Topic                                                                | Result                                                                                                                                                                            | Source                                  |
| -------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------- |
| USB resets                                                           | Triggered by CPU load spikes at 2.4 GHz; much rarer at 2.0 GHz                                                                                                                    | Sensor check §1                         |
| Lidar                                                                | front = −90° raw, 7.5–7.8 Hz, 1080 points/scan                                                                                                                                    | Sensor check §2                         |
| Gyro z                                                               | Bias +0.389 rad/s, wrong sign                                                                                                                                                     | Sensor check §3                         |
| Odometry                                                             | 0.27 m measured for 0.30 m target, sideways ~70 %                                                                                                                                 | Sensor check §4                         |
| Obstacle detection                                                   | Wall, chair, table and person correct in the simulation                                                                                                                           | `test_obstacles.py`                     |
| Autonomous driving                                                   | starts and drives on the real robot; floor test still pending                                                                                                                     | 28.10.                                  |
| Gesture detection and behavior                                       | 4 gestures, negative cases (jitter, hello wave, flicker, two people), Hailo decoding and drive logic: 45 checks passed                                                            | `Marlon/interaction/test_gestures.py`   |
| Hailo pose on the Pi                                                 | C270, 10 fps, 1–2 people detected, no over-current message under load                                                                                                             | Full check 28.10.                       |
| Stress test (battery full, without Orbbec)                           | At rest: 0 resets; driving: +160 over-current in 4.5 min, each 0–5 s after the start of a turn                                                                                    | 28.10.                                  |
| Stress test (lab power supply, with Orbbec, **on pedestal**)         | At rest and driving (210 s, same turns): 0 over-current, 0 disconnects                                                                                                            | 29.10.                                  |
| Stress test (battery 100 %/12.3 V, Orbbec and C270, **on pedestal**) | At rest and driving (210 s): 0 over-current, 0 disconnects, lidar and camera without reconnecting                                                                                 | 29.10.                                  |
| Speech output                                                        | Queue, priority/silencing, fallback without Piper, behavior announcements: 17 checks passed; not yet heard on the speaker                                                         | `Marlon/interaction/test_voice.py`      |
| Smooth driving and debounced gestures                                | Ramp, coasting, smoothing, walking/walking past without false triggers: 69 checks passed (29.10.)                                                                                 | `Marlon/interaction/test_gestures.py`   |
| Voice commands "Robi"                                                | Wake word, wake window, precedence, grammar, fault tolerance: 41 checks; gestures incl. drive loss: 76 checks (29.10.); not yet tested with the microphone                        | `Marlon/interaction/test_speech.py`     |
| Using the map (simulation, apartment with 2 rooms)                   | Mapping drive until "Karte vollständig" in 7 min; pose in the map 1–6 cm / under 1.5° off the truth; drive into the neighboring room 5 cm off the goal; 29 checks passed (04.11.) | `Marlon/autonomous_driving/test_map.py` |

---

## 4. Problems and solutions

| Problem                                                                                         | Cause                                                                                                                                                      | Solution / status                                                                                                                                                     |
| ----------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Devices drop off USB                                                                            | CPU load spike at 2.4 GHz, hub backfeed                                                                                                                    | `arm_freq=2000` permanently in config.txt (28.10.), drivers reconnect on their own. **Open:** hub without backfeed or cut VBUS                                        |
| Collisions with the first explorer                                                              | Lidar mirrored and rotated by 90°                                                                                                                          | `LIDAR_ANGLE_OFFSET_DEG = -90`, hand test                                                                                                                             |
| Inaccurate turning                                                                              | Gyro bias/sign, theta in the server ≈ 0                                                                                                                    | Explorer turns by time; gyro correction open                                                                                                                          |
| Robot on the table                                                                              | Lidar cannot see edges                                                                                                                                     | Autonomous driving only on the floor                                                                                                                                  |
| USB failures when hot                                                                           | Pi above 80 °C (compiling), throttling to 1.5 GHz                                                                                                          | Do not drive during builds; `check_hardware.py` shows temperature and throttling                                                                                      |
| Everything keeps crashing (camera, motor, lidar)                                                | Hanging nvidia DKMS build that restarted with every `apt` → heat → USB overload as an endless loop                                                         | nvidia packages removed (28.10.), `check_hardware.py` warns about running builds and new over-current messages                                                        |
| Waving triggered "go away"                                                                      | Shoulder width collapses when turning sideways, measures in shoulder widths become huge                                                                    | Median of the shoulder width over the window (28.10.)                                                                                                                 |
| Typing in the "Sagen" field would have driven the robot                                         | The app's keyboard control reacts to all keys, space bar = emergency stop                                                                                  | Keys in text fields are ignored (28.10.)                                                                                                                              |
| Wrong camera possible                                                                           | `/dev/video*` numbers swap after USB resets, the Orbbec could become `video0`                                                                              | Select the camera by name, `CAMERA_NAME = "C270"` (28.10.)                                                                                                            |
| Server crashes (code -11, segfault in `depth.py`), three times in a row, each ~10 s after start | Orbbec firmware hung (opening fails, then "busy"); the code closed the handle of the failed open, which makes OpenNI2 crash. Reproduced on the Pi (04.11.) | Forget the handle after a failed open instead of closing it; hanging camera: unplug and replug the Orbbec                                                             |
| Resets while turning, despite a full battery and without Orbbec                                 | Inrush current of all four motors under load pulls down the supply. On the pedestal (wheels free) 0 resets, with battery as with power supply (29.10.)     | **Open:** test on the floor (power supply, then battery); if resets remain, separate 5 V supply (DC/DC) for Pi or hub, see `docs/hardware.md`                         |
| All USB devices briefly drop off when stopping the server                                       | Pose thread still opened the Hailo during shutdown, whose startup briefly draws a lot of current                                                           | `_stop` check in `sensors/pose.py`; checked twice on the Pi, 0 messages (29.10.)                                                                                      |
| Driver connected to the lidar                                                                   | After a dropout the lidar was briefly the only serial device                                                                                               | Board via `/dev/myserial`, lidar always excluded (28.10.)                                                                                                             |
| USB endless loop even when standing still                                                       | Lidar motor started again immediately after every reconnect, wait time started at 1 s                                                                      | Wait time keeps growing if it fails again shortly afterwards (`LIDAR_STABLE_S`, 28.10.)                                                                               |
| Ctrl+C did not stop the server                                                                  | uvicorn waited for the endless camera stream, motor stop did not run                                                                                       | `SHUTDOWN_TIMEOUT_S = 3` (28.10.)                                                                                                                                     |
| USB resets and jerking while following                                                          | Hard jumps in the drive command → current spikes → voltage drop                                                                                            | Acceleration ramp in the watchdog, smoothed following with coasting (29.10.). **Open:** floor test on the Pi                                                          |
| Behavior switches while following without a signal                                              | Swinging arms when walking look like come here/go away                                                                                                     | Come here/go away only with a person standing still and facing the robot, and the robot standing (29.10.)                                                             |
| "Keine Verbindung zum Antrieb" when starting gesture control, interaction off immediately       | The Hailo only started up when switching on (current spike → USB reset), and every drive loss ended the whole interaction                                  | Open the Hailo at server start and keep it warm (`POSE_KEEP_WARM`); on drive loss only stop, refuse drive modes without the board (29.10.). **Open:** check on the Pi |
| „Musik stopp“ recognized as stop                                                                | The stop phrase is contained in the music command                                                                                                          | Precedence of the voice commands, music off first (29.10.)                                                                                                            |
| "Random crashes" also on the other board and on the power supply                                | Permanent USB overload even at idle from boot (all root ports), lidar does not register; not a code bug (29.10.)                                           | Server loops more robust, crash recording on `/diagnose`. **Open:** narrow down the culprit (devices one by one, lidar cable, board USB), see `docs/hardware.md`      |
| Server starts in the simulation on the robot                                                    | Board briefly gone during the start check (USB overload), `main.py` fell back to mock (29.10.)                                                             | With `Rosmaster_Lib` installed always start for real, only warn; the driver reconnects                                                                                |
| Failures only traceable via SSH                                                                 | Kernel log, vcgencmd and server log separate                                                                                                               | Diagnostics page `/diagnose` with problems, timeline and log (29.10.)                                                                                                 |
| Push from the laptop hangs                                                                      | Git Credential Manager waits for a login window                                                                                                            | User pushes themselves, the Pi only pulls (`git pull`)                                                                                                                |
| MUKKE: mpv reports "Failed to recognize file format"                                            | mpv's ytdl script does not find yt-dlp in the venv and passes the YouTube link on raw                                                                      | The server resolves the link itself with the yt-dlp library, mpv only gets the direct audio track; YouTube errors appear in the window                                |
| Robot starts the interaction by itself                                                          | Vosk with a grammar turns music and conversations into allowed sentences („robbie hallo“)                                                                  | Confidence and `[unk]` check; while music plays only stop and „Musik aus“ (03.11.)                                                                                    |
| Turning/distance by time inaccurate                                                             | Drive command overestimates by 10–30 %, mecanum slips, gyro unusable                                                                                       | Precise drive commands measure with the lidar (`navigation/maneuver.py`, 03.11.)                                                                                      |
| Drives only slowly and stuttering after following                                               | A second open app keeps sending "vx=0" at idle between the commands of the device steering                                                                 | Drive priority for the steering device, `DRIVE_PRIORITY_S` (03.11.)                                                                                                   |
| Mapping starts, but no map and no feedback                                                      | slam_toolbox got neither `/scan` nor TF, because our server holds lidar and board; the start counted as successful after 0.3 s                             | The server feeds scans and odometry into the container, the status names the failing step (E8, 03.11.). **Open:** check on the Pi                                     |
| No more voice commands after a crash                                                            | The microphone briefly dropped off USB, `stream.read()` hung forever without an error                                                                      | Reading via callback with a deadline, reopening after 3 s without audio; switching back from the C270 to the USB microphone (03.11.)                                  |

### 17.11.2026 – First-time connection instructions (Copilot)

- **What:** Added a Windows-to-Pi walkthrough to the README with IP discovery, SSH login, checkout location, server startup, browser URL and basic hardware safety guidance. Corrected the robot test example to use the checkout path present on the Pi.
- **Why:** The previous instructions assumed the reader already knew the Pi's IP, SSH command and repository path.
- **Result:** A new user can follow the connection flow from PowerShell through opening the web app.
- **Problems:** None.

### 17.11.2026 – Depth camera ctypes field fix (Copilot)

- **What:** Fixed internal field names in `sensors/depth.py` for `_Mode`, `_Frame` and `_SensorInfo`.
- **Why:** The structures declared German field names, but `open_device` and `read` accessed English attributes. Hardware-free reproduction in `test_depth.py` failed on `_SensorInfo.count` and `_Frame.data`.
- **Changes:** Renamed the internal fields to English without changing field order or ctypes. Added a depth troubleshooting note to `docs/hardware.md`; German API fields remain unchanged.
- **Result:** All four unittest cases pass via `scripts/run_tests.py depth` (the runner reports one test script): mode selection, padded frame copying before release, timeout behavior and failed-open handle safety. An additional ABI check confirmed unchanged sizes, alignment and all field offsets on Windows x64: `_Mode` 16 bytes, `_Frame` 80 bytes, `_SensorInfo` 16 bytes.
- **Problems:** No live Pi hardware validation was possible.
- **Open:** Update and restart the server on the Pi, then verify depth with `POST /tiefe/test` followed by `GET /tiefe/status`. A working RGB stream alone does not validate depth.

---

## 5. Open points and outlook

- **Narrow down the USB overload at idle** (29.10.): unplug all devices, plug them back in one by one (lidar last), swap the lidar cable, unplug the board USB; value "USB overloads per minute" on `/diagnose`. Make the journal on the Pi persistent.
- Floor test of the explorer with obstacles.
- Mapping on the Pi: is slam_toolbox present in the container `x3`? Then start it on `/map`, watch the mapping drive on the floor, save the map (E8, E9).
- Using the map on the robot (E12): mapping drive over two rooms until "Karte vollständig"; then check on `/map` whether the displayed pose is right (push the robot to known spots). "Hierhin fahren" through a real door, save the map, restart the server, load the map: does it find itself at the origin? Watch the CPU load with a loaded map on `/diagnose` (lidar odometry then runs permanently).
- **Stress test on the floor** (wheels under load): first on the power supply, then on the battery. On the pedestal there are 0 resets with both (29.10.), so it is open whether the power supply helps under load. If resets remain on the floor, the separate 5 V supply for Pi or hub is needed (see `docs/hardware.md`, "What to do on the robot").
- Repeat the stress test with the interaction switched on (Hailo pose and gestures under driving load).
- Interaction: check the Hailo pose on the Pi, driving test follow/come here on the floor; then stages 4–5 (speech, mind).
- Voice: Piper has been on the Pi since 03.11.; check speaker and volume in the room.
- Voice commands on the Pi: install `libportaudio2`, `pip install -e "robot[sprache]"` and the Vosk model, check `/sprache/status`, test „Robi, folgen“ on the floor; if Vosk recognizes "Robi" poorly, add variants to `SPEECH_WAKE_WORD_VARIANTS`.
- Sharing the speaker: MUKKE and voice block each other (exclusive ALSA device); shared mixer (dmix/PipeWire) open.
- Check whether the drive now stays connected when gestures are switched on (warm Hailo).
- Later: local LLM on the Hailo, recognizing faces.
- Check the diagnostics page on the Pi (kernel log permission, real battery and overload values).
- Check smooth driving on the floor: following without USB resets, ramp not too sluggish.
- Smoke test "homing starts" fails at times in the mock (also without the changes from 03.11.; once 19/19 on the afternoon of 03.11.): the drive before it only covers ~0.02 m, homing ends immediately. Investigate the cause.
- 90° turn test on the floor: check the heading from the board's turn rate against the lidar.
- Calibrate the depth camera on the floor (`/tiefe/test`, floor detected? left/right?) and test the mapping drive with chairs (E11).
- Following on the floor: walking away and coming back (must keep following), crossing with two people and briefly occluding. If it switches to others too quickly, increase `TARGET_SWITCH_S`.

---

## 6. Presentation outline

1. **Task:** a helper robot that moves around and deals with people.
2. **Platform:** X3, Pi 5, Hailo-10H, lidar, cameras (labeled photo).
3. **Architecture:** one server, one protocol, safety at the very bottom (diagram from `docs/architecture.md`).
4. **The way there:** ROS2 attempt → problems → our own Python server (rationale E1).
5. **Debugging as engineering work:**
   - USB resets: hypotheses, measurement, cause (table of clock frequencies).
   - Lidar orientation via hand test.
6. **Autonomous driving:** choosing directions, naming obstacles, live demo or video.
7. **Interaction:** gestures → behavior, stream of thoughts, "seems conscious" (demo).
8. **Lessons learned:**
   - measure first, then guess,
   - anchor safety at the bottom,
   - autonomous only on the floor.
9. **Outlook.**

### 23.11.2026 – Healthbot: drive all the way to the person to nudge, and say so (with Claude)

- **What:** In the test the robot did not reach the lying person to nudge them and said nothing while doing so.
- **Analysis (log 12:49):** Closing in drove at 0.12 m/s for the full 15 s and gave up („kommt nicht nah genug heran“), then went straight to calling for help. The person lies below the lidar plane, so the lidar distance at their bearing was the wall behind (3.25 m) and never reached 0.30 m; 15 s × 0.12 m/s is at most 1.8 m. The nudge step had no speech at all.
- **Fix:** Closing in is limited by `HEALTH_APPROACH_MAX_S` (40 s) and `HEALTH_APPROACH_MAX_M` (4 m) instead of a fixed 15 s; besides the lidar distance and the drive guard holding close, wheels standing although driving now also counts as "at the person". Speech: `HEALTH_NUDGE_ANNOUNCE` before closing in, `HEALTH_NUDGE_CALL` before each nudge; only words after the call count as an answer.
- **Result:** Not yet tested on the robot.

### 23.11.2026 – Better panoramas: sharp seams, even brightness (with Claude)

- **What:** The first real panorama (12 turns, measured headings) showed close chair legs twice and transparent, and brightness jumps between shots. Stitching improved: each column now comes almost only from the shot that looked most directly at it (weight `(1 - angle/half fov)^8`, soft seam about ±3°), plus one brightness factor per shot from the overlaps (least squares, like OpenCV's gain compensator, factors kept near 1). The single shots are now kept with their headings beside the panorama.
- **Why:** The camera is not on the turning axis, so close objects shift between neighbouring shots (parallax); wide blending showed them twice. Each shot is exposed by itself.
- **Result:** Tested on the robot at the same spot (first_big_map, x=3.31, y=0.99): no more ghosting on the chairs and the cupboard, seams hardly visible, brightness even. Stitching takes 0.5 s on the Pi.
- **Open:** Stage 3 (3D offline) could use the stored single shots.

### 23.11.2026 – Panorama: choose the camera, smooth dragging (with Claude)

- **What:** On `/map` a selection field next to the panorama button now chooses the camera (Orbbec or Logitech C270). The C270 sits on the tilt servo, so it is levelled before the turn and its previous angle or auto mode is restored afterwards. The viewer's dragging is smooth again.
- **Why:** The user wanted to choose the camera. The dragging stuttered because the whole panorama was rescaled on every pointer move and the hidden map behind the viewer kept redrawing on every pose update.
- **Changes:** `Panorama` gets all cameras plus the tilt (`start(camera)`, state `kamera`/`kameras`), optional body `{"kamera": ...}` on `POST /api/mapping/panorama`, `PANORAMA_CAMERA`, `PANORAMA_TILT_WAIT_S`. Viewer: scaled once to the view height into a canvas, at most one redraw per screen frame (`requestAnimationFrame`), map drawing paused while the viewer is open.
- **Result:** Tested on the robot (first_big_map, x=2.08, y=0.95): with the C270 the turn and the stitching work (0.5 s, 3641 × 342 px because of the narrower view); the C270 shows more of the room above the floor than the Orbbec. Both cameras appear in the selection field. The smooth dragging is still to be confirmed by the user in the browser.

### 23.11.2026 – Panorama with a tilted camera (with Claude)

- **What:** For the C270 on the tilt servo the camera angle of a panorama is now adjustable (slider „Kamerawinkel“ on `/map`, default `PANORAMA_TILT_DEG` = 15° up). Before, the camera was always levelled.
- **Why:** The user wanted to choose the angle; level, the C270 sees mostly floor. A tilted camera cannot simply be put on the cylinder: vertical edges lean in opposite directions at the image's left and right edge, so every seam would show a saw-tooth.
- **How:** Stitching turns each panorama ray by the tilt measured for its shot before it is looked up in the image (rotation about the camera's horizontal axis). The panorama is drawn taller and then cropped to the rows every direction saw, instead of the fixed 0.95 crop factor.
- **Result:** Re-stitched the stored Orbbec shots with tilt 0: same image as before (the crop works). Real run with the C270 at 15° (x=3.32, y=1.53): vertical edges (door, cupboards, windows) straight, seams clean, windows and ceiling visible instead of floor. The picture looks higher than 15°, so the servo's zero is probably not exactly level; a lower angle on the slider helps.

### 23.11.2026 – Goal drive took a 21 m detour instead of the door (with Claude)

- **What:** A goal about 3 m away behind a door (door identical to the one used) was planned as a 21 m detour around half the floor.
- **Analysis:** Re-planned on the Pi with the saved map: the planner itself was right, the map had the door as wall. Even after driving through the door by hand there were wall cells right on the trail in the doorway (5 cm away, partly on it). They are old, established wall cells (door closed or people standing there while mapping); the always-on mapping deliberately only weakens such cells to "unknown" per session, and the planner never drives through unknown while a detour exists. The breadcrumb corridor did not help either (needs 20 cm clearance).
- **Fix:** Every scan written now also clears the cells under the robot (radius half the robot width, `LIVE_MAP_FOOTPRINT_CLEAR_M`), session-start value included so the protection cap does not pull them back. Where the robot stands there is no wall; writing only happens behind the integrate gate. A door that is closed later becomes a wall again after a few hits.
- **Result:** The real mapper code on the Pi with the saved map and the hand-driven trail replayed: 20.9 m before, 11.7 m after, through the door, the same route as driven by hand. Costs 0.06 ms per scan.
- **Open:** "Try the short way first, take the long one if it is blocked" already works through the block-and-replan of the goal drive, as long as the short way is in the map.

### 23.11.2026 – Closed door: plan around it instead of running into it (with Claude)

- **What:** With the door closed again the robot still tried to go through it instead of taking the other door.
- **Analysis (log):** In front of the closed door it lost its pose four times (the scene no longer matched the map with the door open), twice ambiguous between the spots in front of the two identical doors. Every time the pose came back it planned anew through the door; the 3 s "blocked" timer was restarted by each pose loss, so the block never fired until the time ran out.
- **Fix:** Look-ahead on goal drives: about once a second the fresh scan is checked for points on the next 2.5 m of the route that the map does not know; seen at the same spot twice in a row, the spot is blocked for 60 s and the route replanned at once. Survives a pose loss, also runs right after the pose comes back.
- **Result:** Check tested on the Pi with a synthetic closed door across the route through the door: detected at the door; open door and a single stray point ignored. Test on the floor by the user pending.
- **Open:** The ambiguity between the two identical doors (localization) if it keeps coming up.

### 23.11.2026 – Map photos cleared, single shots off

- **What:** At the user's request all photos and panoramas of `first_big_map` were deleted on the robot (folder `first_big_map_bilder`), and the single shots of a panorama are no longer kept (`PANORAMA_KEEP_SHOTS = False`).
- **Why:** The test images are no longer needed; the single shots are not used for now.

### 23.11.2026 – Camera tilt up to 60°

- **What:** Upper tilt limit of the C270 raised from 30° to 60° (`CAMERA_TILT_MAX_DEG`, servo 150°) at the user's request; the sliders in the web app and on `/map` take the limits from the server.
- **Open:** Check on the robot that the servo and the cable reach 60° without straining.

### 23.11.2026 – Object detection on the Hailo with its own view (with Claude)

- **What:** New branch `feat/object-detection`. The camera now recognises objects (80 COCO classes: person, chair, table, sofa, bottle, …) with YOLOv8m on the Hailo-10H. New window „Objekte (KI)“ in the app's camera switcher: the Orbbec colour image with a box and German name around each object. The lidar obstacles take the camera's name in their direction („Stuhl“, „Tisch“, „Sofa“, quelle „Kamera+Lidar“) instead of the shape rule of thumb.
- **Why:** The previous "object detection" was only a rule of thumb on the lidar plane (leg widths and spacing) and often wrong; the camera sees what it is.
- **Decision:** HailoRT directly (like the pose detection, shared chip with round robin), not hailo-apps: their GStreamer pipelines open the camera themselves, but the camera already belongs to the server (stream, people, map photos). The model with NMS on the chip (`yolov8m_h10.hef`) delivers finished boxes per class, so the CPU only scales the image. It only computes while the view is open or the person detection runs (driving).
- **Changes:** `sensors/objects.py`, `pose._Hailo` takes the model as parameter, `PersonDetection.active`, `obstacles.classify(labels=...)` with `ObstacleDetection.labels_source`, endpoints `/objekte/stream|snapshot|status`, `objekte` in `/cameras`, `state.autonomie.objekterkennung`, `OBJECTS_*` in `config.py`, camera switcher in `app.js`.
- **Result:** On the Pi (next to the running server and its pose model on the shared chip): the model returns a list of 80 per-class arrays, 26-27 ms per frame on the Hailo-10H. Sample images: person 92 %, four cars 73-89 % with correctly placed boxes; the empty room in front of the robot gives no ghost boxes at score 0.4.
- **Problem:** with objects close together the labels covered each other. Labels are now drawn after all boxes, best score first, and each moves (above, inside, below the box) until it overlaps no earlier label; smaller font.
- **Open:** live test of the „Objekte (KI)“ view in the app on the robot.

### 23.11.2026 – Camera panel with modes, fluid object view, fewer panels (with Claude)

- **What:** The app's camera panel always shows both cameras side by side. The buttons „Farbe“, „Tiefe“, „Tiefe + Farbbild“, „Objekte (KI)“ are now modes: they only change the tile of the camera the view belongs to (the Orbbec), the C270 keeps its colour image. `/cameras` names that camera in the new field `quelle`. The panels „Lidar“, „Autonomes Fahren“ (with the obstacle list) and „Zustand“ (speeds, pulse) are removed from the main page; the code behind them in `app.js` is gone too, only the autonomy state for the person boxes and the window-leave rule stays. With the panel the buttons „Autonom fahren“ and „Fahrt speichern“ left the main page: driving autonomously starts by voice („Robi, erkunde“), a drive recording via the `record_save` command.
- **Why:** On the robot the detection itself worked well, but the object view was very slow: it only showed a new image when a detection had finished. The removed panels were rarely used and made the page long.
- **Change:** The object view now draws the latest boxes onto the live camera image (`OBJECTS_STREAM_FPS` = 15) instead of the detection frame; the detection runs at 10 Hz instead of 5 (27 ms per frame on the Hailo), boxes count for 1 s.
- **Result:** Pending the test on the robot.

### 23.11.2026 – Object detection through the Logitech C270 (with Claude)

- **What:** `OBJECTS_CAMERA` from the Orbbec colour image (`orientierung`) to the Logitech C270 (`personen`). The mode „Objekte (KI)“ now switches the C270 tile, the Orbbec keeps its colour image.
- **Why:** Requested after the test on the robot: the detection should use the Logitech.
- **Note:** The C270 has a narrower field of view (45° instead of 66°), so fewer lidar obstacles get a camera name; the angles use the camera's own `fov_deg`. When the tilt servo looks up or down, the left/right angles stay correct.

### 23.11.2026 – Fix: status messages broke with the object detection (with Claude)

- **Problem:** On main the app seemed to crash (noticed when entering a spoken sentence). The server kept running, but every status message failed with `NameError: name 'objects' is not defined`: `_status_loop` is a separate function and did not receive the object detection, so the app got no more state while connected.
- **Fix:** `objects` is passed into `_status_loop` like the other services. Checked with an AST scan that no other top-level function in `server.py` uses it without receiving it.
- **Also seen:** at the same moment the USB microphone (usb 1-1.1) dropped out and did not re-enumerate (error -71); that is the known USB dropout, not this bug.

### 24.11.2026 – 3D map from the depth camera (with Claude)

- **What:** New branch `feat/3d-map`. While the robot knows its pose in the map, the Orbbec depth images go into a 3D map of 5 cm blocks in the map frame (`mapping/room3d.py`). On `/map`: „● 3D aufnehmen“ (keeps the depth camera on) and „🧊 3D-Ansicht“, a 3D view to rotate, zoom and pan, coloured by height, with a slider that cuts off the ceiling and the robot as a green column. Stored per map as `<name>_3d.npz`.
- **Why:** Requested: a 3D map of the rooms. The parts were already there: the depth camera delivers points in the robot frame with floor detection, the lidar localization a reliable 2D pose; on a flat floor x, y and heading are enough.
- **Decisions:** Pose at the image's capture time (localization now, moved back with the wheel odometry), no images while turning fast, so walls do not smear. A block only counts from 2 images on (noise). Range 0.5–3 m, beyond that the Astra gets noisy. The view is a small own WebGL renderer (blocks as square points) instead of three.js: the robot's network has no internet, and it is about 250 lines. Blocks go to the browser as binary int16 (6 bytes per block instead of ~30 in JSON). The camera to robot projection was split out of `depth.evaluate` (`robot_points`) so both use the same.
- **Risk:** The depth projector draws current on the USB hub; long recordings may bring the known USB dropouts. The camera only runs while recording or while autonomous driving needs it anyway.
- **Result:** Pending the test on the robot.
- **Open:** colour from the colour image (stage 2); clearing blocks of things that moved (people, doors).

### 24.11.2026 – 3D map in real colours (with Claude)

- **Result of the first test:** The 3D map from the depth camera already looked good on the robot (walls and furniture recognisable).
- **What:** The blocks now get their colour from the Orbbec colour image taken at about the same moment. In the 3D view „echte Farben“ (on by default) shows them, otherwise the height colours as before. Stored with the blocks in `<name>_3d.npz`; the block download grew from 6 to 12 bytes per block (colour plus alignment).
- **How:** Depth pixels are placed in the colour image with the same geometry as the overlay view „Tiefe + Farbbild“ (moved into `depth_view.overlay_box`, used by both). So the existing correction `DEPTH_OVERLAY_SHIFT_PX`/`ZOOM` fixes both, and you can check the alignment in the app. Colour image at most 0.15 s apart from the depth image, else no colour. Per block a running average over about 8 images, which evens out changing light and auto exposure.
- **Check:** On the Pi with a fake depth image (wall at 2 m) and a colour image half red, half blue: left in the image ends up left in the map (red), right blue; colours survive saving and loading.
- **Result:** Pending the test on the robot. Not merged into main yet (on request).

### 24.11.2026 – Automatic map photos removed (with Claude)

- **What:** The robot no longer takes photos by itself while driving: `MapPhotos.tick`, the checkbox „beim Fahren automatisch fotografieren“ on `/map`, `POST /api/mapping/fotos/auto` and the settings `MAP_PHOTO_AUTO`, `MAP_PHOTO_EVERY_*`, `MAP_PHOTO_SIMILAR_*`, `MAP_PHOTO_MAX_OMEGA`, `MAP_PHOTO_MIN_INTERVAL_S`, `MAP_PHOTO_MAX` are gone. „Foto hier“ by hand and the panoramas stay. The field `auto` stays in the replies (always `false`) so clients do not break.
- **Why:** Requested: not needed, they filled the map with arrows (157 photos in `first_big_map` after a few drives).
- **Photos on the robot:** `hauptkarte_bilder` (1 photo) deleted. `first_big_map_bilder` (157 automatic photos, no panoramas) still to delete by hand, deleting was blocked by the permission check.

### 24.11.2026 – 3D map as surfaces, and a real 3D model on the pc (test, with Claude)

- **What:** Test branch `feat/3d-surfaces` (from `feat/3d-map`), two steps to make the 3D map look like the room:
  1. _Finer and rounder:_ 3 cm blocks instead of 5 cm. Every block gets a surface direction (normal from the neighbouring depth pixels), the 3D view draws round discs along the surface with light shading („Flächen“, switchable back to cubes).
  2. _Real surfaces:_ „⏺ Rohaufnahme fürs 3D-Modell“ on `/map` stores the depth image, colour image and map pose of every image that goes into the 3D map; downloadable as ZIP. `scripts/build_mesh.py` on the pc fuses them with Open3D into a coloured mesh (TSDF fusion + marching cubes, the method behind KinectFusion) and writes a `.ply` for MeshLab, Blender or PowerPoint.
- **Why:** The coloured block map shows the room, but blocky. Surfaces need either oriented discs (live) or a real fusion (too heavy for the Pi, so on the pc from the raw recording).
- **Decisions:** Normals per depth image (cheap, the image is a grid), none across depth jumps (edges would get wrong directions). Discs as WebGL points: an ellipse squashed along the view-space normal, no extra geometry. Raw images through a writer thread with a small queue: if the SD card is slow, images are skipped instead of holding up the localization. The pc script uses exactly the robot's geometry (camera mounting, floor plane, pose); checked against `robot_points` with a random depth image: deviation below 1 µm, with and without camera tilt.
- **Check:** On the Pi with fake inputs (flat wall 2 m ahead, robot looking along +y): the wall lands at y ≈ 4.05 m, normal (0, -1, 0) towards the robot, raw recording with 4 images packs correctly into the ZIP (16-bit depth, colour, pose, colour box).
- **Result:** Pending the test on the robot and a first mesh on the pc.

### 24.11.2026 – Live 3D model on the pc while the robot drives (test, with Claude)

- **What:** WebSocket `/api/mapping/raum3d/live` on the robot sends every image that goes into the 3D map (depth png, colour jpeg, map pose, floor plane) to connected pcs. `python scripts/build_mesh.py --live 10.42.0.62` fuses them as they arrive and shows the model growing in an Open3D window, with the robot as a small cross; closing the window writes the `.ply`. The received images are also saved in the raw recording format, so the model can be rebuilt offline with other settings.
- **Why:** Offline you only see gaps at home on the pc. Live you see "behind the sofa is missing" during the drive and can drive there. The computing stays on the pc: fusion and surface extraction would slow down localization, lidar and the Hailo on the Pi.
- **Decisions:** One small queue per pc; a slow pc or a Wi-Fi dropout loses images in the live model, the robot never waits. One binary message per image (header length, json header, png, jpeg), about 35-100 kB. The surface in the window is extracted every 3 s (extracting costs more than adding an image). Offline and live share the same fusion code in the script.
- **Check:** On the Pi: the robot's message is read back by the pc's parser losslessly (depth identical bit for bit, jpeg identical, without colour too). End to end with the real router, a fake depth camera and a websocket client: meta message, then images; while connected the depth camera is on for the stream, after disconnecting it is released again. Rule check fixes: the pc script keeps the session when the robot closes the connection, add/remove of listeners cannot switch the camera off under a new client, disconnects are noticed right away. The Open3D window is not tested yet (no open3d on this pc).
- **Result:** Pending the test with the robot.

### 24.11.2026 – First live run: mesh fixed, result checked (with Claude)

- **What happened:** First live run on the robot: 513 images arrived on the pc (510 with colour), but the model was empty and no `.ply` was written.
- **Cause:** Open3D's `ScalableTSDFVolume` stays empty with Open3D 0.20 and numpy 2.5 (Windows), even with one image at the identity pose; the fixed-size `UniformTSDFVolume` works with the same image. So a library problem, not our data or geometry.
- **Fix:** `build_mesh.py` now uses the tensor `VoxelBlockGrid` (grows by itself). Images with fewer than 500 measured pixels within range are skipped, Open3D aborts on those (looking down a long hallway). Colours clipped to 0..1.
- **Result:** From the 513 live images: 503 fused, 189,000 triangles in 7 s. Walls straight, corners right-angled, upright, colours on walls and furniture: the robot's pose was consistent during the drive. With `--max-range 4` the walls reach 1.65 m instead of 1.25 m, but get more frayed.
- **Limits seen:** No floor: the depth camera did not detect the floor in any image (`boden` null), probably a shiny or dark floor the Astra cannot measure. Walls only up to ~1.3 m: the camera looks straight ahead from 22 cm with ±22.5° vertical field of view, at 3 m it cannot see higher.

### 24.11.2026 – Floor for the 3D model from the 2D map (test, with Claude)

- **What:** `build_mesh.py` adds a grey floor at height 0 under the free cells of the 2D lidar map. The robot now puts the 2D map into `meta.json` and the live `meta` message (`karte2d`); for older recordings `--karte-von 10.42.0.62` fetches it from the robot. In the live window the floor grows with the robot's path.
- **Why:** The depth camera measured no floor in the first live run (shiny floor), so the model floated in the air. The lidar map already knows where the floor is.
- **Decisions:** Tiles of 5 cm (`--floor-cell`), a tile is floor if most of its map cells are free. Lidar rays through doors leave thin free streaks outside the room ("star" in the first try): a morphological opening removes them, then only connected free regions containing a robot position are kept.
- **Result:** The first live run (513 images) rebuilt with the floor: about 54,000 floor tiles under the walls and furniture, no streaks outside.

### 24.11.2026 – Autonomous 3D scan up to a chosen share of the walls (test, with Claude)

- **What:** On `/map` under 3D-Karte: „Selbst scannen bis … % der Wände, höchstens … min“ and „🤖 3D-Scan starten“. In a loaded map with a confident pose the robot drives by itself to the spot from which it sees the most walls still missing in 3D, turns slowly once around there, and repeats until the share is reached. A checkbox draws the walls on the map: green = in 3D, red = still missing; the spots it scanned and the next one are purple. Endpoints `POST /api/mapping/raum3d/scan`, `/scan/stop`, `GET /api/mapping/raum3d/abdeckung`.
- **Why:** Requested: the robot should build the 3D map, the raw images and the mesh (live stream to the pc) on an existing map by itself, instead of being driven around by hand.
- **Decisions:** The share is measured on the walls of the 2D map, only those bordering the free area the robot can reach (thin lidar streaks through doors cut off). It is computed from the stored 3D blocks, so it survives restarts and counts drives by hand too. The next spot comes from rays through the 2D map from candidate spots (turning once around sees in all directions), weighed against the distance. Driving uses the existing goal drive (planner, avoidance, watchdog); turning in 40° maneuver steps with 2 s standing still after each, because the maneuver turns faster than the 3D map accepts and a block needs 3 images. Homing and maneuver got a `cancelled` flag, so the scan can tell "a person stopped it" (end) from "spot not reachable" (try another spot). Every manual input, emergency stop, „Fahrt abbrechen“ or another drive mode ends it; without a watcher it stops like the goal drive.
- **Check:** With the real map `first_big_map` and its stored 3D blocks on the pc: 4488 wall cells counted, 38 % already in 3D, the first spot chosen is in the right-hand room where almost all walls are missing; one choice takes 0.5 s on the pc (runs in a thread on the Pi).
- **Result:** Pending the test on the robot.

### 24.11.2026 – 3D view did not open any more (fix, with Claude)

- **Problem:** Tapping „🧊 3D-Ansicht“ on `/map` showed nothing. The browser refused the shaders: the uniform `uSurfaces` (switch for the discs, added with the surfaces) had high precision in the vertex shader and medium in the fragment shader; strict WebGL implementations do not link that.
- **Fix:** `uSurfaces` declared `mediump` in both shaders.
- **Check:** In headless Chrome (SwiftShader) the old shaders fail with exactly the message the robot's page showed, the new ones link.

### 24.11.2026 – Depth camera mounting measured and set (with Claude)

- **What:** `DEPTH_CAMERA_HEIGHT_M` 0.22 → 0.14 m (measured with a ruler), tilt stays 0°: the camera was set level by hand; before it pointed about 10° down while the config said 0°.
- **Why:** Without a detected floor every height comes from these values. 10° of wrong tilt lifts a point 2 m away by about 35 cm, 8 cm of wrong height shifts everything; obstacle detection and the 3D map both suffer.
- **Found on the way:** The depth image has no values on the lab floor at all (lower half of the image black, also with the camera level): the dark floor swallows the Astra's infrared pattern. So the floor detection cannot correct the mounting here; an early "floor found, 18.5 cm" was a fit on a few stray points.
- **Result:** Pending: 3D maps recorded before this change have wrong heights and should be deleted and scanned again.

### 24.11.2026 – 3D scan faster, raw recording for the mesh along (test, with Claude)

- **What:** Checkbox „dabei Rohaufnahme fürs 3D-Modell“ (on by default): the scan starts a raw recording itself and stops it at the end, so the images for the pc mesh are always there; with `build_mesh.py --live` the mesh grows on the pc during the scan anyway. Looking around per spot: 7 steps of 51° with 1 s standing still instead of 9 × 40° with 2 s; during the scan the 3D map takes an image on every localization tick (4 per second instead of 2).
- **Why:** Requested: build the mesh at the same time and scan faster. Looking around took about 36 s per spot, now about 22 s.
- **Decisions:** The localization ticks at 4 Hz, so only 4 or 2 images per second are possible; 4 only during the scan, because every image costs computing time in the tick. The status shows the computing time per image (`rechenzeit_ms`) to watch the load on the Pi. Steps stay below the camera's 58° so neighbouring views overlap and blocks still get 3 images.
- **Result:** Pending the test on the robot.

### 24.11.2026 – First big 3D scan evaluated, turning steps fixed (with Claude)

- **Run:** `first_big_map`, goal 95 %, 14 min, 12 spots looked around at, 2105 raw images (85 MB). Ended at 90.1 % because the pose in the map got lost near the end. Computing time 23 ms per image at 4 images/s: no load problem.
- **Result:** Clearly better than before the camera fix: walls continuous and upright over the whole floor, desks and chairs recognisable, 3D walls on the lidar walls (a quarter of the blocks within 1 cm, half within 6 cm). Walls up to about 1.35 m (camera geometry). Floor only in a few places (11 % of the blocks below 10 cm): the dark floor returns no depth.
- **Problems found:** (1) Six look-arounds ended early: a turning step a few degrees off after three correction rounds ("fast erledigt") or out of time counted as failed, and the scan went on to the next spot without the missing directions. (2) The correction rounds cost about 1 s each, often several per step. (3) Three drives in the right-hand area ended with "hochgehoben" (lifted), which the lift detector reports when the lidar scan no longer fits the pose; nobody lifted the robot, so it is a pose problem there, not a scan problem.
- **Fix:** During the scan the maneuver does no correction rounds (`COVERAGE_TURN_CORRECTIONS = 0`), and a step counts as soon as it turned at least half way; only "no room to turn" ends a look-around. After a lost pose the scan waits 20 s instead of 10 s for the localization to find it again.

### 24.11.2026 – Live mesh of the big scan checked, floor holes filled (with Claude)

- **Result of the live stream:** 2265 images arrived on the pc during the 90 % scan, 2189 fused; the mesh has about 1 million triangles with the floor from the 2D map. The whole floor is recognisable: closed coloured walls, rooms and corridors, desks and chairs as surfaces. Rebuilding it offline takes about 1.5 min on the pc.
- **Problem:** The floor had holes wherever the lidar map has furniture legs or cells it never saw, so the room looked moth-eaten.
- **Fix:** `build_mesh.py` fills gaps up to `--floor-holes` (default 4 m²) that are enclosed by floor. Gaps open to the outside stay (they may be a doorway or unmapped space).
- **Still visible:** Walls end at about 1.35 m; some wall pieces in the right-hand room are torn into separate sheets, the same area where the localization slipped ("hochgehoben" stops).

### 24.11.2026 – Walking through the 3D model (with Claude)

- **What:** `scripts/walk_mesh.py` opens a model from `build_mesh.py` in first person: eye height 1 m, W/A/S/D to walk, arrow keys to look around, R/F for the eye height, +/- for the speed. Walls are solid (a ray in the walking direction stops you 25 cm before anything in the model), C switches that off. Starts where the robot took its first image.
- **Why:** Requested: move through the scanned room as if walking, not only orbit around it. Good for the presentation.
- **Decisions:** Open3D's visualizer with key callbacks; the camera is set directly every key press, so no extra library is needed (Open3D is installed for `build_mesh.py` anyway). Collision through Open3D's raycasting on the model itself, at knee and eye height.

### 24.11.2026 – Driving from the 3D view, robot as a 3D model (with Claude)

- **What:** In the 3D view on `/map`: „➜ Hierhin fahren“, then tap on the floor: the robot drives there (the same goal drive as on the 2D map, `POST /api/mapping/ziel`, with its checks: confident pose, known free space). „■ Fahrt abbrechen“ stops it. During a drive the planned path is drawn as an orange ribbon on the floor and the goal as a pin. The robot is no longer a green column of points but a small lit 3D model: chassis, top deck, four wheels, lidar, depth camera and a direction arrow.
- **Why:** Requested: send the robot from the 3D map and a nicer look.
- **Decisions:** The tap point is the floor (z = 0) under the finger, computed from the camera of the view; taps above the horizon are refused. Only taps count (no drag, one finger) and only with the button on, so turning the view never starts a drive. The model is drawn by a second small WebGL program for lit triangles; it shares no uniform with the block shader (the precision trap from before). Geometry built in the page, about 2,200 vertices, moved to the pose every frame.
- **Check:** Both shader programs link in headless Chrome; the floor picking and the placed model checked numerically (tap in the middle of the view hits the point the camera looks at, robot at (1, 2) facing 90° lands correctly).

### 24.11.2026 – Page switch no longer stops drives, shorter routes through doors (with Claude)

- **Problem 1:** Drives (goal drive, 3D scan, homing, panorama) were interrupted when switching from the main page to `/map` or another tab, and showed up as stopped by hand. Cause: the main app sent an emergency stop (`stop`) whenever its window lost focus, except during the explorer's autonomous driving. Also keyboard shortcuts like Alt+D (address bar) or Ctrl+S/Ctrl+A reached the page as plain D/S/A, i.e. drive commands (in the log a real case: Q/A/D presses ended a goal drive at 13:35).
- **Fix 1:** On leaving the window the app now always clears manual input and only sends a stop if someone was steering by hand at that moment (key or button held). Keys with Ctrl/Alt/Meta are ignored for driving. If the connection drops, the server still stops the robot; without any page open it stops after `MAP_WATCHER_WAIT_S` as before.
- **Problem 2:** The goal drive sometimes took a much longer route than possible, e.g. through the other of the two doors.
- **Analysis:** Re-planned 566 routes on the current `first_big_map` with the robot's trail. Compared to the shortest drivable route, 67 were more than 10 % longer, up to 65 %. The planner is fine; the price is the problem: every cell closer than 50 cm to a wall cost up to 4 times the normal price (`NAV_WALL_COST = 3`). A doorway is near a wall on both sides over its whole depth, and so are spots between chair and table legs, so a long route through open space was cheaper than the short one.
- **Fix 2:** `NAV_WALL_COST` 3 → 1.5. Same routes: 50 instead of 67 more than 10 % longer, the two big detours (7.7 instead of 5.6 m, 5.6 instead of 4.1 m) now take the shortest way. Paths still keep `NAV_SAFETY_M` (25 cm) everywhere and 32 cm or more in 90 % of the routes (1.0 or lower would get down to 22 cm, too tight).
- **Result:** Pending the test with the two doors on the floor.

### 24.11.2026 – Planner bug: A\* settled for worse routes (with Claude)

- **Problem:** Even with the lower wall cost, a goal drive took the long way round the desks (10.7 m) instead of the short way past their left end (about 5 m), although the robot had driven through there before.
- **Analysis:** The left gap is wide enough (passable with 39 cm to both sides, the trail through it had at least 34 cm), and the planning grid had it open. On the map of that moment the left route cost 33, the chosen one 72, so the search itself was wrong. Cause: A* estimates the remaining price as the plain distance, assuming every cell costs at least 1. Cells on the breadcrumb trail cost only half (`BREADCRUMB_COST_FACTOR`), so the estimate was too high, and A* is then no longer sure to find the cheapest route: it heads for the goal and settles for the first one that gets there.
- **Fix:** The estimate is scaled by the cheapest drivable cell (`path_planning.py`, `Grid.search`), so it never exceeds the true price.
- **Check:** On a frozen copy of the current map with the robot's trail, 39 random routes against an exact reference search (Dijkstra): before 38 of 39 worse than optimal, on average 14 % more expensive, at worst 58 %; after none. 18 instead of 11 ms per plan on the pc. Navigation tests (map, detour, breadcrumbs, maneuver, explorer, explorer simulation) pass.
### 23.11.2026 – Choose saved maps on /map and the healthbot page (Marlon, with Claude)

- **What:** On `/map` a dropdown under „Karte nutzen“ picks one of the saved maps (replaces the list at the bottom). The healthbot page gets a dropdown above its map: without map (odometry), the map in use, or a saved map. With a map chosen it shows the map pose, and a tap plus „Zum Ziel fahren & prüfen“ starts the check in the map frame (`rahmen: "karte"`).
- **Why:** The user wants to pick from the existing maps directly, and on the healthbot page the check should use the map instead of drifting odometry.
- **Result:** No server change, only the two pages (they use `GET /api/mapping/maps`, `POST /api/mapping/laden` and `state.karte`). Checked in the mock: a saved test map shows up, loads, and the state carries its name, pose and `sicher`; both pages serve the dropdown; JS syntax checked with node.
- **Open:** Try it in the browser on the robot (the robot currently runs `feat/object-detection`, the change is on `zustandserkennung`).

### 24.11.2026 – Healthbot page reworked: map like /map, live condition view merged, no alarm for quiet sitting (Marlon, with Claude)

- **What:** Three changes to the healthbot.
  - **Map:** the healthbot page draws its map with the same code as `/map` (new `webapp/mapview.js`): the whole chosen map, x to the right, y up, pose, start, search area and drive from `/api/mapping/ortung`. A line above the map names what is shown. In the map frame a tap sets either the person's place or „Hier stehe ich“. Starting a check in the map frame uses `POST /api/mapping/person`, the same entry as tapping a person on `/map`.
  - **Reused modules:** a check started in the map frame (also over the WebSocket) goes through `MapControl.check_person`. Healthbot drives by map use the breadcrumb corridor of the goal drives, and the robot drives back to where the check started. The obstacle guard, homing and person detection stay as they were; nothing is re-implemented in the healthbot.
  - **One page:** the page „Zustandserkennung“ (`/zustand`) is now part of the healthbot page: sections „Zustand live“, „Wache“, „Erkennung“ and „Modellvergleich“, with a switch „Live-Erkennung“. The camera image shows all people, and during a check the judged person is marked. `/zustand` only redirects, and the start-page button is gone.
  - **Posture:** the assessment now has a posture: liegt, zusammengesackt, sitzt, steht or aufrecht. Someone sitting or standing still is no longer rated „regungslos“.
- **Why:**
  - The healthbot map did not show the chosen map. It was drawn rotated and cut around the robot, so it looked nothing like `/map`.
  - Two pages for one feature were confusing.
  - A photo from the robot showed a person sitting quietly at a desk on an office chair (torso about 79°, head above the shoulders), and the „Bewegung“ sign was red. Sitting still must not count as a warning sign.
- **Result:**
  - All tests pass (27/28; test_telegram only fails locally because the markdown package is missing).
  - New posture test in `test_health.py`.
  - Checked in the mock: `/healthbot` serves, `/zustand` redirects, the map payload and ortung match, and a map goal starts the check and drives there by map.
  - JS syntax checked with node.
  - The photo was assessed and deleted. Now: „ruhig, sitzt aufrecht (kein Warnzeichen)“.
- **Open:** Try it in the browser on the robot (it currently runs `feat/object-detection`, the change is on `zustandserkennung`).

### 24.11.2026 – Healthbot after the robot test: area search, several people, answers, fetching help (Marlon, with Claude)

- **What:**
  - **Area search:** if nobody lying is seen from where it arrived, the robot drives to viewpoints on a circle around the spot (new `health/search.py`) and looks again, e.g. around a table.
  - **Several people:** the person on the floor is chosen over someone sitting or standing (`pick_patient`), instead of the largest box.
  - **Nudging:** slumped people get nudged too; closing in is faster and never slower than the motors can start.
  - **Answers:** „ja / mir geht es gut“ to „Geht es Ihnen gut?“ means responsive, „nein / schlecht / Schmerzen“ means alarm without nudging.
  - **Fetching help:** after the alarm it searches the mapped area for an upright person, asks them to follow („Bitte folgen Sie mir“), checks with the rear lidar that they follow and leads them to the victim. If nobody follows or nobody is found, it falls back to home and alarm music.
  - **Faster:** healthbot drives at 0.35 m/s (was the slow homing speed), search turns 0.5 rad/s.
  - **Robustness:** a sentence lost to a speaker dropout is said again; a short drive dropout pauses the check instead of ending it.
- **Why:** In the robot test a person behind a table was not found, the robot spoke to someone sitting behind the lying person, nobody was nudged, answers to „Geht es Ihnen gut?“ changed nothing, the robot was slow, and it did not fetch help.
- **Result:** All healthbot cases pass, including new ones for every point above (lying preferred, hidden person, answers, speaker dropout, drive lost, helper follows / does not follow / nobody there). Full suite 27/28; test_telegram only fails locally (markdown package missing).
- **Open:** Try it on the robot. The test ran on `feat/3d-surfaces`; the robot needs `zustandserkennung`. Following is detected only by the lidar behind the robot, so a wall or a chair behind it also counts as „follows“.

### 24.11.2026 – Healthbot after the second robot test: helper search, nudging, map drives (Marlon, with Claude)

- **What:**
  - **Helper search:** the person on the floor can no longer become the helper. A helper must look upright over several frames, stand away from the victim, and must not be in the victim's direction. With a map the robot first drives away from the victim, then looks. If the chosen helper turns out wrong or is lost, it searches on instead of standing still.
  - **Nudging:** a single missing lidar scan no longer ends the approach; it estimates the distance from the way driven for up to 3 s.
  - **Map drives:** a jump in the lidar picture no longer ends the drive ("hochgehoben"); it stops, finds its pose again and goes on (up to 3 times). Goals in or behind walls move to the nearest drivable spot (up to 1.5 m).
  - **Battery:** the speed is halved only when the battery stays low for 6 s.
- **Why:** In the second robot test the robot took the lying person (the tester) as the helper and then did nothing, did not nudge (the approach ended at the first missing scan, 0.7 m before the person), map drives ended early, and the robot drove at half speed because one voltage dip below 11.1 V at start-up switched on the battery throttle.
- **Result:** New tests for all points (ghost helper where the victim lies, lidar gaps while nudging, search points away from the victim, goal snap behind a wall, battery dip). Healthbot, map, odometry and detour tests pass; full suite as before except test_telegram (local markdown package missing).
- **Open:** Try it on the robot. Making the map page more interactive is the next step.

### 24.11.2026 – Interactive map page (Marlon, with Claude)

- **What:**
  - **Tap menu:** a tap on the map opens a small menu at that spot: „Hierhin fahren“, „Person hier prüfen“, „Hier stehe ich“. No need to pick a mode on the right first; the buttons there still work.
  - **Aiming preview:** while placing a goal, pose or check point, a ghost (circle and, when dragged, a direction arrow) shows where it lands and which way the robot will face.
  - **Zoom and pan:** pinch zoom with two fingers, buttons + / − / centre on the robot / „Folgen“ (the map keeps the robot in the middle) / fit the whole map. Panning by hand ends „Folgen“.
  - **Live healthbot overlay:** during a check the map shows viewpoints (violet, filled once reached), helper search points (numbered yellow squares, the current one highlighted), the person on the floor (red X) and the people the camera sees (red lying, blue upright, with the posture). New `healthbot` fields in the `ortung` packet: `opfer`, `suchpunkte`, `suchpunkt`, `blickpunkte`, `personen`.
  - **Legend** with the colours and a short hint on how to use the map.
- **Why:** After the second robot test: „Map muss interaktiver werden“; using the map was clumsy and one could not see what the healthbot was doing.
- **Result:** Healthbot tests pass, including a new check that the map view places the person seen near the spot. Checked in headless Chrome against the mock server: tap menu, person check from the menu, overlay with the person seen, zoom and „Folgen“, no script errors.
- **Open:** Try it on a tablet on the robot (pinch zoom only tested by code, not by hand).

### 24.11.2026 – Healthbot after the third robot test: nudge, helper search on the way, chase and call (Marlon, with Claude)

- **What:**
  - **Nudge:** speed 0.05 → 0.09 m/s. Contact is now detected from the way gained over half a second (less than 1 cm while driving at full nudge speed), not from a single speed reading.
  - **Helper search:** search points 5 m apart instead of 1.5 m, search time 180 s. The robot watches for people while driving between points; a confirmed upright person stops the drive and is greeted at once („Hallo! Bitte warten Sie, ich brauche Ihre Hilfe!“).
  - **Chase and call:** if the person walks away, the robot follows faster (0.35 m/s) and calls every 5 s („Bitte bleiben Sie stehen!“ etc.) until it is close enough to ask them to follow; then it leads them as before.
- **Why:** Third robot test: locating the person worked much better, but the robot nudged without touching and the helper search failed. Record analysis: at 0.05 m/s (below the 0.07 m/s the motors need) the wheels crept and stalled, and the stall was taken for contact after 10–13 cm. With 1.5 m spacing there were 12 search points; after 120 s the robot had only reached point 5 and gave up. The drive guard was not the cause: with margin 0 it does not hold during the nudge.
- **Result:** New tests: wheels that do not turn below the motor minimum (nudge still reaches the person, no false contact), wheels blocked by the person (contact), a person seen on the way to a search point, a person walking away (stop call, then follows).
- **Open:** Try it on the robot. The robot still runs the branch feat/3d-surfaces, which does not have these changes; it needs zustandserkennung. The third test had no microphone.

### 24.11.2026 – Healthbot after the fourth robot test: stop before the person, wheel slip, search rounds (Marlon, with Claude)

- **What:**
  - **Approach:** the drive to the reported spot now ends 1.2 m before it, or earlier as soon as the camera sees someone lying there (three frames in a row, within 2.5 m of the spot).
  - **Wheel slip:** while closing in and nudging, the lidar checks whether the robot really moves: if the wheels turn but the distance ahead does not shrink, it is pressed against something. Closing in ends there and a nudge counts as contact.
  - **Room to turn:** after nudges without a reaction (or when it could not get close) it backs off 0.3 m before looking for help.
  - **Search rounds:** the helper search repeats its points until the search time (180 s) is up and calls „Hallo! Ist hier jemand? Hier braucht jemand Hilfe!“ at the start of each further round.
- **Why:** Fourth robot test: the reported spot lay just behind the person; the robot tried to drive there and ran into them. During the nudge it pressed against a leg and did not stop, because the wheels spun on and odometry counted 4 m („nach 4.0 m noch nicht bei der Person“). Pressed against the leg it had no room to turn, looked around twice, said „Ich finde niemanden“ after 18 s and gave up although the search time was 180 s.
- **Result:** New tests: wheels spinning against a person neither lidar nor drive guard see (stops, nudges end with contact, backs off), drive to the spot ending for a person in sight and short of the spot when nobody is in sight, a second search round. All healthbot tests and the map test pass.
- **Open:** Try it on the robot (needs `git pull` and a server restart). The slip threshold (30 % of the wheel way within 1 s) is a guess; check it on carpet.

### 30.11.2026 – Presenter mode `/praesentation` (Marlon, with Claude)

- **What:** A separate slide show for presenting the robot, on branch `feat/presenter`. 13 stations (title, hardware, architecture, driving, lidar, map, 3D room, AI, interaction, speech, healthbot, Telegram, thanks), navigated with the arrow keys or a presentation clicker; each station reveals its points step by step.
  - **3D model:** a low-poly model of Robi built in code with a small WebGL renderer of its own (`webapp/robot3d.js`): mecanum wheels with rollers, Pi with Hailo, lidar with a spinning head, Orbbec, C270 on its servo. Wheels, lidar and camera tilt move with the live state.
  - **Live demos:** buttons send the normal commands (drive, turn, go to a point on the map, home, interaction, say, health check); Esc and the „STOPP“ button stop everything. Live data: lidar radar, map with route, 3D room blocks, AI and depth streams, skeleton overlay, transcript, healthbot timeline and verdict, Telegram message.
- **Why:** For the final presentation we want to show the features one after the other in a way that looks good, instead of jumping between the web app, `/map` and `/healthbot`.
- **Result:** No new endpoints, only the page route. Drive and other commands go through `/ws` and the watchdog; data and a few demos (Telegram message, simulated person, 3D recording) use existing HTTP endpoints. All test scripts and the smoke test pass. Every slide checked in headless Chrome against the mock server (screenshots); fixed label overlap on the hardware slide and the lidar outline crossing the title.
- **Open:** Try it on the robot with the beamer and the clicker (real streams, frame rate of the 3D model on the presenting laptop).

### 30.11.2026 – Presenter mode rework: team deck look, WASDQE driving, localization help (Marlon, with Claude)

- **What:** Reworked `/praesentation` after the first try.
  - **Look:** Siemens colours and the lidar-sweep slide transition from the team's slide deck; recorded office map (title slide, drawn in like on the deck) and office point cloud (3D slide, revealed bottom-up) taken over from the deck. The lidar slide is now a slow-motion top view with the beam painting the points, plus the strip "what arrives in the robot" (one distance per angle). Animations with GSAP (stored locally, free license): text split in, counters, camera flights to each hardware part, wires drawn on the architecture slide.
  - **Driving:** Robi can be driven by hand on every slide with W/A/S/D/Q/E (Shift = fast), so he can be brought wherever he is needed during the talk. A HUD at the bottom shows keys and speed.
  - **Transitions:** a slide change is a short interstitial of its own. The old slide fades out completely; on the empty stage the lidar scans the next slide: range rings, a turning head, a live readout (angle, number of points) and a beam whose rays stop at the edges of the next slide's content (up to four edges per ray, as if the boxes were glass), so its layout builds up as a point outline. The heading decodes letter by letter at the spot where it will stand. Then the slide fades in on top of its points and the scan fades away. Iterations: a first version with effects on top of the slides was too much at once, a calm version with only the beam was too plain; separating the effect onto its own interstitial keeps the slides clean. The old slide is now removed when the transition ends instead of after a fixed time (on a slow laptop it vanished too early). **Per-slide styles:** each slide now has its own interstitial that matches its topic, chosen with `data-transition`: hardware and thank-you slide `assemble` (parts fly in and assemble the layout), architecture and Telegram `circuit` (traces with data packets run from the server to every box), driving and interaction `drive` (a small robot strafes across the stage, its lidar scanning the layout), lidar `lidar` (the original scan), map `grid` (an occupancy grid fills cell by cell), 3D room `depth` (the outline tilts out of 3D into the plane), AI `detect` (a scan line draws detection boxes with class and confidence), speech `wave` (a sound wave morphs into the layout) and healthbot `pulse` (an ECG trace reveals the content). All styles share the same flow (old slide out, effect on the empty stage, new slide in) and were checked headless with screenshots mid-animation.
  - **Localization help:** on the map slide, „Hier stehe ich“ sets Robi's position and heading by click and drag (`map_pose`). A banner appears when he does not know where he is. Zoom and pan on the map.
- **Why:** In the first try Robi could not find himself on the map and there was no way to help him; also he could only be moved with the buttons on the driving slide. The team deck already had the nicer look and real recordings.
- **Result:** Still no new endpoints. Checked in headless Chrome against the mock server: W → `vx` 0.2, Q → `omega` 0.8, Shift+D → `vy` −0.4, release and blur stop; „Hier stehe ich“ sends `map_pose` and the panel switches to "Sucht seine Position"; no JS errors on any of the 13 slides. Layout overlaps found in screenshots fixed.
- **Problems:** `goto` is rejected while the localization is unsure, so the help has to come first. The presenter-data files are large (about 2 MB; the cloud is only loaded on the 3D slide).
- **Open:** Test on the robot with the beamer: driving latency over WLAN, frame rate of the point cloud on the presenting laptop.

### 01.12.2026 – Healthbot: look for a helper away from the person (Marlon, with Claude)

- **What:** The helper search no longer starts next to the person on the floor. With a map, search points must be at least 5 m from the person (2.5 m if the map has none that far); without a map it drives straight back to where the check started and looks around there. Branch `zustandserkennung` first brought up to date with `main` (fast-forward, main already contained it).
- **Why:** After finding the person the robot first looked around close by. That makes little sense: if someone else were in the same room, they would have noticed the person lying there. Help is more likely further away.
- **Result:** New test: without a map the first look-around happens at the start point, not at the person; with a map no search point is closer than 5 m to the person. All healthbot tests and the map test pass.
- **Open:** Try it on the robot. With a small map the fallback of 2.5 m may still keep it in the same room.

### 01.12.2026 – Presenter mode: fail-safe operator keys, healthbot camera with CV (Marlon, with Claude)

- **What:** Two additions to `/praesentation`.
  - **Operator mode („Regie“):** if a feature fails during the talk (healthbot, tracking, localization), the presenter can take over quietly with the keyboard. A tap on `^` arms it; then only a small dot with the result of the last key shows, the key list appears while `^` is held. Global keys: set the position at a remembered spot (`O`, remembered with Shift+`O` before the talk), let Robi say a typed sentence (`T`), send a typed speech command as if heard (`B`), silence, drive home, cancel everything quietly. On the healthbot slide: start the check, answer „ja“ for the person, show any step, the emergency alarm or „ansprechbar“, and let Robi say the sentence of the shown step. On the interaction slide: interaction and follow commands, camera tilt, and show a gesture as recognised. Details and key table in `docs/api.md`.
  - **Healthbot slide:** now shows the steps as a bar, the checks and the camera of the pose detection with its overlay (boxes, skeleton, a lying person in red, the judged person as „Healthbot prüft“).
- **Why:** The presentation must not depend on a feature working on the day. Robot commands still go through `/ws` and the watchdog; where the robot cannot do a step, the operator can at least show it on the slide.
- **Result:** Client only, no new endpoints or messages. Checked in headless Chrome against the mock server: arming, holding and disarming, step and alarm display, `say`/`speech`/`map_pose` messages, gesture display, camera with overlay of the simulated lying person. The „Person simulieren“ button sent an old scene name (`liegt`) and failed with 400; it now uses the names the server reports.
- **Open:** Rehearse on the robot: remember the stage spot with Shift+`O`, try `B` with real commands, check that the overlay sits on the person with the real camera.

### 01.12.2026 – Presenter healthbot slide: minimap, view follows the phase, alarm times out (Marlon, with Claude)

- **What:** The big „NOTFALL“ overlay now fades out after 10 s (the red verdict on the camera stays). A minimap in the corner of the camera shows what Robi plans: his pose, the healthbot's route, the check area, the person on the floor, viewpoints, helper search points and the people the camera sees. The big view follows the phase: the map while the healthbot drives, the main camera while it only looks around, the pose camera with the overlay during the check. A click on the small view, or `K` (map ⇄ camera) and `C` (main ⇄ pose camera) in operator mode, swaps until the next phase. The map label also says „wartet auf Ortung“, which tells the operator to set the position (`O`).
- **Why:** Feedback on the first version: the alarm covered the slide for too long, and the audience could not see what the robot was doing or calculating while it drove or searched.
- **Result:** Client only. Checked in headless Chrome against the mock server with a check in the map frame: during the drive the map goes big with the route and „fährt, noch 2,0 m“, the camera with the overlay shrinks to the corner; the alarm is gone after 10 s; `K` swaps. Finding on the way: the healthbot drives with its own planner, so its route is in `healthbot.fahrt`, not in the top-level `fahrt` of the map feed.
- **Open:** On the robot: check which camera `standard` is during the search, and whether the minimap stays readable on the beamer.

### 01.12.2026 – Presenter healthbot slide: two tiles, map can be switched off, check in the map frame (Marlon, with Claude)

- **What:** Camera and map now take turns in two tiles, the big one on the right and a small one in the free space bottom left; a click on the small tile swaps, its × (or Shift+`K`) switches the map off completely. The map marks „Verletzte Person“ (the found person, or the reported spot until then), Robi's track, and the numbered helper search points with the path still ahead. „Check hier starten“ and `G` now start the check in the map frame at Robi's pose when a map is loaded and the localization is sure.
- **Why:** Feedback: the map inset covered the camera and could not be turned off, and the map did not show the person or the search. Also Robi did not drive away from the person to look for a helper: the far search points (at least 5 m from the person, nearest first) only exist for a check in the map frame, and the presenter started the check without a frame, so the helper search had no points and Robi looked around right next to the person.
- **Result:** Client only. Checked in headless Chrome against the mock server: the button sends `health_check` with `rahmen: "karte"`; after the nudges the helper search drives to „Punkt 1/2 (-1.50, -1.50)“, the map goes big with the dashed search path, the person marker and the track, the camera moves to the small tile; click, × and Shift+`K` work.
- **Open:** On the robot: the check area is a circle of `HEALTH_AREA_RADIUS_M` (1.5 m) around Robi's own position, so the person must lie within it. Without a map Robi still searches where the check started; a lidar-based „drive somewhere farther away first“ for that case would be a server change in `health/procedure.py`.

### 01.12.2026 – Healthbot: no more turning in circles, slower when it suspects someone, sturdier motion measure (Marlon, with Claude)

- **What:** Three fixes in the healthbot (`health/procedure.py`, `health/assessment.py`, `config.py`).
  - **Turning in circles:** in a check in the map frame the person search only takes people inside the check area. For someone lying on the floor with the robot inside the area that was decided by the lidar distance, but the lidar passes over the person and measures the wall behind them: the person counted as outside, was ignored, and the robot kept turning at full speed although the camera saw them. From inside the area someone lying now counts for the person search as soon as the camera sees them (the approach watch keeps the lidar check, so it does not stop for someone lying elsewhere). This became visible because the presenter now starts „Check hier starten“ in the map frame.
  - **Slower when it suspects someone:** if someone is in the image who does not count yet and is not clearly upright (bystanders standing or sitting are turned past at normal speed), it holds still for `HEALTH_SUSPECT_HOLD_S` (1 s, the pose model sees better without motion blur) and then turns on at `HEALTH_SUSPECT_OMEGA_FACTOR` (35 %) of the speed. At most `HEALTH_SUSPECT_MAX_S` (6 s) per search, so a flickering detection does not eat the search time. Once the person counts it swings in and stops when they are centred, as before.
  - **Motion measure:** a person lying still counted as moving. Now it uses the nose and the middles of the left/right pairs (the model often swaps left and right on someone lying), only points with confidence ≥ `HEALTH_MOTION_KP_MIN_CONF` (0.5), the median instead of the RMS (single outlier frames do not count), and `HEALTH_MOTIONLESS_PX` 10 instead of 6.
- **Why:** Robot test: the robot turned in circles although it saw the person and never stopped; „bewegt sich“ came from tracking jitter of someone lying still.
- **Result:** `test_health.py` passes, with two new checks: left/right swaps plus a one-frame glitch on someone lying still are no movement; a lifted arm still is.
- **Open:** On the robot: does it stop at the person now; is 10 px right (the `/healthbot` live view shows the measured motion); the search time `HEALTH_SEARCH_S` stays 18 s, slower turning near a suspect covers less of the circle.

### 03.12.2026 – Drives to a goal and home: depth camera and getting unstuck (Marlon, with Claude)

- **What:** Drives to a goal or home (`navigation/homing.py`, used by goto, home, „zurück“ and the healthbot's drives) now switch the depth camera on and take what it sees below the lidar plane into their detour and path follower, not only into the drive guard. They also got the progress watch the explorer already had: after about 4 s without progress (`NAV_STUCK_VERDICTS` × `PROGRESS_WINDOW_S`) the robot remembers the spot as a phantom obstacle, backs off ~30 cm diagonally to the side where there is room (alternating sides) and tries another way; by map it plans around the spot, without a map the detour picks another direction, and if that finds no way it moves aside again. After `NAV_STUCK_MAX_TRIES` (6) tries it ends with „festgefahren“. The phantom helper moved to `navigation/progress.py` and is shared with the explorer.
- **Why:** Robot test: on a drive it ran into a low object the lidar does not see and kept pushing. The depth camera only ran while exploring, and these drives had no stuck detection, so they pushed until the time ran out (decision E11 claimed otherwise, see the addendum there).
- **Result:** `test_detour.py` has two new cases with an object that stops the robot but is not in the scan: it notices being stuck, tries other ways and gets home (4 tries); walled in, it gives up after 6 tries with „festgefahren“. Two lessons from the simulation: backing off only 10 cm straight back left the remembered spot so close that the detour saw every diagonal blocked, and it then stood in front of the same, wider object again; backing off ~30 cm to the side fixed both.
- **Open:** On the robot: the camera now also runs during goto/home drives (projector current, watch for USB dropouts in `check_hardware.py`); whether 4 s fits; the camera is blind below ~0.6 m, so something low that appears close is only found by the progress watch. Following and interaction still drive without the camera.

### 03.12.2026 – Wifi fall detection sends the healthbot (Marlon, with Claude)

- **What:** Linked the team's CSI fall detection (second Raspberry Pi with an ESP32-C5, own HTTP server on port 8080) to the robot. New module `health/fall_link.py` polls `GET /api/v1/fall` twice a second. When the new "Sturz-Wache" is on and a room is set (one map point, set by hand: "Raum = hier" or x/y), a new alarm starts the healthbot check at that point by map, the alarm is acknowledged at the detector and an emergency alert goes out. New endpoints `/sturz/status`, `/sturz/einstellungen`, `/sturz/raum/hier`, `/sturz/test`, new command `sturz_wache`, new state section `sturz`. In the presentation a new slide "Sturzerkennung" (before the healthbot) shows the confidence curve with the threshold, the activity classes and the detector's room camera, with the watch switch, a test fall, a collapsed setup form and operator keys (U watch, R room = here, 7 test fall, 8 alarm display); after an alarm that sends the robot it switches to the healthbot slide, where the drive and the check are visible.
- **Why:** The fall detection only noticed a fall; now the robot reacts and goes to look. There is only one detector, so one room is enough.
- **Result:** `Marlon/health/test_fall_link.py` (settings, alarm while armed/off, refused check, old alarms ignored, detector unreachable, simulation) passes. With `--mock` and no address the link simulates values and a test fall.
- **Safety:** The watch is off after every start; alarms that were already latched before the start or before arming do not send the robot (switching the watch on says so). A fall that comes while the healthbot is busy or the pose is unknown is tried again every 3 s while the detector still reports it (found in review). The detector dropping out only shows "nicht verbunden".
- **Open:** Test with the real detector in the network (address, latency, whether its camera stream loads in the presentation); the detector's wifi measures on 5 GHz, the robot's hotspot should stay on 2.4 GHz (README of the CSI project).

### 07.12.2026 – Robot no longer answers "Ja?" to noise (Marlon, with Claude)

- **What:** A lone "Robi" no longer wakes the robot (`SPEECH_WAKE_ALONE = False`, new). Commands still need "Robi" in the same sentence ("Robi folgen"); stop still works without it.
- **Why:** The robot kept saying something that sounded like "test" or "f" at random. The server log showed it was the "Ja?" reply to a lone wake word: 37 times in 45 minutes, with nobody talking to it. Vosk only knows the fixed grammar and squeezes any short noise into the closest sentence, and a lone "ruby"/"robin" is one of them; the wobbly microphone port (reconnects every few seconds) makes such noise more likely. A lone wake word was only logged at debug level, which is why it looked random.
- **Result:** Speech test extended (lone "ruby" does not wake, "Robi folge mir" still works, the old wake window still works when switched on). All tests pass except the Telegram markdown test, which needs a library that is missing on the PC.
- **Open:** Try it on the robot; plug the microphone into a different port or hub.

### 09.12.2026 – Healthbot lost the drive while fetching help (with Claude)

- **Problem:** The check itself worked, but often while looking for a helper the board dropped off ("Verbindung zum Antrieb verloren"), and the robot never brought anyone to the person. It seemed to happen when it spotted someone.
- **Cause:** Exactly then the drive switched hard between driving and stopping. Spotting someone on the way to a search point cancelled the drive with `watchdog.stop()` (cuts the motors from 0.35 m/s, bypassing the ramp), and the chase towards the helper did a hard stop every time the walking helper dropped out of the pose detection for a frame, then started again: stop/go at up to 20 Hz. That is the known trigger for USB hub resets on the X3 (current surge, voltage dip, see `RAMP_*` in `config.py`); following got the fix (`FOLLOW_HOLD_S`) long ago, the helper search not. The reset also takes lidar, cameras and audio with it, so afterwards nothing was found.
- **Fix:** `Homing.cancel(gentle=True)` brakes along the ramp; the healthbot uses it for planned ends (person seen on the way, waiting for the helper while leading). New `Healthbot._halt()` brakes along the ramp instead of `watchdog.stop()` in the helper search and chase. In gaps of the detection the chase rolls on with the last command, fading out over `HEALTH_HELPER_COAST_S` (0.5 s). Safety stops (cancel, emergency stop, drive lost) stay hard.
- **Result:** New test `case_helper_flicker` (flickering helper: no hard stop, keeps rolling, ramped stop at the end; soft cancel on sighting); it fails on the old code.
- **Open:** Test on the robot. If it still drops off, the next suspect is speaking while starting to drive (Piper + speaker at the moment it hails the helper, see the over-current note in `docs/hardware.md`); `python scripts/check_hardware.py` shows new over-current messages.

### 09.12.2026 – Healthbot finishes its job after a drive dropout (with Claude)

- **What:** If the board drops off anyway, the check now continues where it was. After the reconnect it stays paused until lidar, pose frames and (driving by map) the map position are back (`HEALTH_RECOVER_S`, 45 s); a helper lost during the outage is looked for again on the spot before the next search point; while leading it asks the helper to keep following (`HEALTH_HELPER_RESUME_CALL`). Once a person needs help, a long outage no longer cancels the check: after `HEALTH_DRIVE_RECONNECT_S` it calls for help with music and keeps waiting (`HEALTH_HELP_DRIVE_WAIT_S`, 10 min); when the drive is back the music stops and it fetches help as before, otherwise it stays and keeps calling. New record field `drive_losses`.
- **Why:** A USB hub reset takes lidar, cameras and audio along, and they come back later than the board. Going on with the board alone, it saw nobody, lost the helper and used up the search time; after 30 s the whole check was cancelled even with someone on the floor.
- **Result:** New test cases `case_drive_recovery` (waits for the camera, then goes on; long outage while fetching help: music, then still brings the helper; drive never back: stays in `hilfe` with music) and a look-again case in `case_helper_flicker`. Full `test_health.py` passes.
- **Open:** Test on the robot by pulling the board's USB plug during the helper search.

### 09.12.2026 – Natural cloud voice with cache and Piper fallback (Marlon, with Claude)

- **What:** New branch `feat/cloud-voice`. The robot can speak with a neural Azure voice (`de-DE-SeraphinaMultilingualNeural`) instead of Piper (`interaction/cloud_voice.py`). Every sentence is cached on the robot after the first time and then plays instantly, also offline. Sentences are fetched as soon as they are queued, audio is streamed, the leading silence the service adds is cut. If the cloud gives no audio within 1.5 s, Piper speaks and the download still fills the cache; after a failure the cloud pauses for 60 s. At the start the important fixed sentences are rendered in advance, and a phrasebook of everything ever said is rendered again after a change of voice. `/stimme/status` has a new `cloud` block.
- **Why:** Piper sounded strange and swallowed short words ("Ja?" turned into an "f"). The worry was that internet speech makes the robot slow: the cache, the prefetch and the 1.5 s fallback keep it at least as fast as before. The Claude API itself produces no audio, so the voice comes from a text-to-speech service; Claude answers could be added later on top.
- **Result:** New test `test_cloud_voice.py` (37 checks, fake server, no network): stream and cache, offline from the cache, Piper fallback and pause, too slow, half downloads not cached, mute while waiting, prefetch, warm-up after a change of voice, size limit. All tests pass except the Telegram markdown test (library missing on the PC).
- **Open:** Create an Azure Speech resource (free tier) and put the key on the robot; give the robot internet; listen to it on the robot and pick voice and rate.

### 09.12.2026 – Rendering the cloud voice on the PC for an offline robot (Marlon, with Claude)

- **What:** `scripts/render_voice.py` renders all of the robot's sentences with Seraphina on the PC and copies the cache onto the robot (`--robot pi@10.42.0.62`, one tar stream over ssh). Sentences come from a scan of the code (fixed strings passed to `say()`, sentences from `config.py`, gesture and start tables), from the test catalog and from the robot's phrasebook. The robot now notes every sentence it says in the phrasebook, also when Piper speaks it or there is no key.
- **Why:** The robot has no internet, but Seraphina should replace Piper for the sentences that are known in advance. With the phrasebook, sentences only known at runtime (distances, angles) are picked up by the next run.
- **Result:** 75 sentences, 2435 characters (under 1 % of the free monthly quota). Tested against a fake server: the first run renders 75 sentences, a second one sends no request. New check in `test_cloud_voice.py`: without a key the sentence still goes into the phrasebook.
- **Open:** Azure key; first real run and listening on the robot.

### 09.12.2026 – Piper removed, the cloud voice is the only voice (Marlon, with Claude)

- **What:** Piper is gone from the code (`interaction/voice.py`, `config.py`: `VOICE_PIPER`, `VOICE_MODEL`, `VOICE_CORES`, `VOICE_SPEED` deleted, Piper volume scaling and sample rate lookup removed). The voice now always plays the Azure voice, from the cache or streamed. Only a sentence without a clip while the cloud does not answer is spoken by espeak-ng as an emergency voice, so a warning is never lost. `ausgabe` in `/stimme/status` is now `cloud`/`text`/`simuliert`, the counter `piper_ersatz` is now `notstimme`. The cloud timeout went from 1.5 s to 3 s because the emergency voice sounds much worse than Piper did. `~/piper` stays on the robot, nothing uses it anymore.
- **Why:** With all 91 known sentences cached, Piper only spoke the odd new sentence, and the mix of two voices sounded like two different robots. One voice, less code, no CPU spike per sentence.
- **Result:** `test_voice.py` and `test_cloud_voice.py` pass (the text-only check now simulates missing aplay). Docs updated (api, hardware, interaction, decisions E7/E18).
- **Open:** Switch the robot to `feat/cloud-voice` and listen.

### 09.12.2026 – Closing in on a far person: slip check (with Claude)

- **Problem:** After merging "drive closer to a person found from afar" (`_close_in`), the wheel slip test failed: with the person invisible to lidar and drive guard, the robot pushed against them while closing in and then a second time when driving up to nudge (0.95 m odometry drift, limit 0.6 m).
- **Fix:** `_close_in` uses the same slip check as the approach and stops when the wheels spin; the nudge approach then knows it already stands at the person and does not push again. Stops on missed detection frames in `_close_in` brake along the ramp (`_halt`), like the helper search.
- **Result:** Full `test_health.py` passes.

### 09.12.2026 – Helper search plans a short tour instead of the same path every time (Marlon, with Claude)

- **What:** `health/search.py` orders the helper search points by path length on the map (breadth-first search on a 0.2 m grid, `HEALTH_HELPER_PATH_STEP_M`): nearest-neighbour tour plus 2-opt, so one room is finished before the robot goes through the door to the next one, and points it cannot reach are dropped. With `HEALTH_RANDOM_ROUTE` the grid gets a random shift per search and per round. Round 1 starts where the check began, later rounds are planned again from where the robot stands. A small pull towards the cell centre keeps two search points of neighbouring cells from landing side by side in a wide room.
- **Why:** The points came from a fixed grid, were sorted by straight-line distance and replayed each round, so every search drove exactly the same path, and a point behind a wall counted as close.
- **Result:** Six new checks in `test_health.py` with a two-room map (one room after the other, other spots with a shifted grid, starting spot first, unreachable room left out). Decision E19.
- **Open:** Try it on the robot with a real map of two rooms.

### 09.12.2026 – Drive guard remembers thin legs (Marlon, with Claude)

- **What:** The drive guard keeps the lidar points of the last `GUARD_MEMORY_S` (0.4 s, about three scans), moved along with the commands it let through; after `GUARD_MEMORY_GAP_S` (0.3 s) without a check the memory is dropped. `GUARD_MARGIN_M` went from 0.04 to 0.08 m, `AVOID_MARGIN_M` (planner) from 0.05 to 0.10 m.
- **Why:** Table and chair legs give the RPLIDAR A1 one point per turn or none, so the robot drove straight into them.
- **Result:** New memory checks in `test_guard.py`. Decision E19. The bigger planner margin broke `test_detour` (homing past something low and invisible): the spot where it got stuck was remembered only as wide as the robot, so the next try hit the same thing a little further over. The remembered spot now reaches `PROGRESS_PHANTOM_SIDE_M` (0.10 m) beyond the robot on each side.
- **Open:** A `GUARD_MARGIN_M` stored on the robot's settings page overrides the new default; check it there. Real test against chair legs. The depth camera is still not used for following or the healthbot's own drives.

### 09.12.2026 – 3D model of the robot rebuilt from photos (Marlon, with Claude)

- **What:** The robot in the presentation mode (`webapp/robot3d.js`) was rebuilt from the photos in `media/`: green plates, black frame with motors, battery underneath, Orbbec bar in front, Pi with Hailo and the white camera mount, speaker, brass pillars and acrylic top plate at the back, gooseneck microphone, lidar on top. Wheels with green rollers. Labels (lidar, camera, Pi, wheels, battery, speaker) point at the new parts; the start view of `praesentation.js` frames the taller robot.
- **Why:** The old model did not look like our robot.
- **Result:** Checked with a headless render from four angles.
- **Open:** Look at it on the presentation screen.

### 09.12.2026 – Anstupsen removed from the healthbot (Marlon, with Claude)

- **What:** The step `anstupsen` is gone: approach, contact detection, aiming at the legs and all `HEALTH_NUDGE_*` settings were deleted (`health/procedure.py`, `config.py`). Whoever lies, is on the floor or sits slumped and gives no understood answer now gets help right away. If the wheels spin against the person while closing in, the robot backs off `HEALTH_HELP_BACK_M` at once. The status fields `stupser` and `stupsen_aktiv` stay (always empty/false) so the web app contract holds; the healthbot page and the presentation no longer show the step.
- **Why:** Nudging never worked reliably on the robot, and a robot that pushes a person is hard to make safe. Using the depth camera to make it precise would have been a lot of work for a step we did not want to keep.
- **Result:** `test_health.py` updated (nudge cases removed, the moving person and the follow-up "hilfe" got their own cases). Decision E19, `docs/api.md` updated.

### 10.12.2026 – Mapping drive starts again without slam, button back on /map (with Claude)

- **Problem 1:** "Neue Karte beginnen" on `/map` failed with „Sicherung der alten Karte fehlgeschlagen -- neue Karte nicht begonnen“. Cause on the robot: the folder `data/maps/backups` (and some `__pycache__` files) belonged to `root`, left over from a server start with `sudo` on 05.11.; the server runs as `pi` and could not write the backup (`PermissionError`). Fix on the Pi: `sudo chown -R pi:pi ~/gitpipeline/SPE-ROSMASTER-X3 ~/.rosmaster`; never start the server with `sudo`.
- **Problem 2:** The automatic mapping drive (wall follow, lanes, frontiers until „Karte vollständig“) was still in the code, but only reachable inside the collapsed box „Erstkartierung mit SLAM (optional)“, and `MapControl.start()` refused it unless slam ran. Since E14 the lidar odometry always runs and the main map grows during every drive, so that rule was a leftover.
- **What:** `MapControl.start()` also starts the drive when always-on mapping has the main map loaded (`_growing`) and the lidar odometry runs; it then resumes a map paused by the user. Refused with a reason while a new map is still being founded (driving would spoil the still scans) and while a slam map waits for adopt/discard. On `/map` the button „Kartierfahrt starten“ with its status line moved into the „Dauerkartierung“ section. `docs/api.md` updated.
- **Result:** Not tested yet (no Python on the laptop).
- **Open:** On the robot: start the mapping drive from the Dauerkartierung, watch whether the integrate gate keeps writing while it turns at walls and on lanes (it skips turns faster than 0.15 rad/s), and whether it reaches „Karte vollständig“.

### 10.12.2026 – Presentation feedback worked in (Marlon, with Claude)

- **What:** Feedback from the test run of the presentation, point by point:
  - 3D model more realistic; the hardware slide only shows what we added (camera with the 3D-printed tilt mount that moves up and down in the model, microphone with sound rings, speaker, Hailo).
  - Driving slide: the Shift arrow no longer runs off the picture.
  - AI slide: the person camera tab is now "Personen-Tracking" with live skeleton and a "Tracking an" button.
  - Gestures: "Winken" removed (too close to "Arm hoch"), new joke in the voice slide.
  - Voice slide: live microphone feed (waveform, what Vosk hears) with badges for the problems (motors humming, robot deaf while speaking, distance, echo); button "Robi, fahr einen Meter nach vorne" as a speech command with action.
  - Fall slide: "Test-Sturz auslösen" removed; every alarm of the wifi team's detector, also one triggered by hand, appears as a red line in the chart (`alarm_marken` in `/sturz/status`).
  - Healthbot: distance from the depth camera, keeps about 1 m both ways (backs off when too close), face centred by the camera tilt (decision E20).
  - Telegram: commands as chips, a scripted chat step by step (/status, emergency text, map with the way, /pause); the real emergency map now draws the way from the start to the person.
  - New slide "Problemchen und Wehwehchen" before the thanks: USB dropouts, microphone, wheel slip, distance, heat, gesture mix-up, each with "Symptom" and "Therapie". So the talk goes features → problems → happy end.
  - Contrast for a dark room: lighter greys, stronger lines, quieter background; dark background kept.
- **Why:** The room light will be off, some text was hard to read; the audience should see what we built, not the Yahboom parts.
- **Result:** `test_health.py` (new: depth distance, settling at 1 m from too close/too far, face tilt), `test_fall_link.py` pass; slides checked with headless renders.
- **Open:** Try the 1 m distance and the help map with the way on the robot; look at the contrast on the real projector.

### 10.12.2026 – Alarm drive the shortest way, leading in reverse, room labels (Marlon, with Claude)

- **What:** Follow-up to the robot test of 10.12. (fall alarm in a seminar room with rows of tables and chairs):
  - Shortest route for the alarm drive: random routes (E17) only for search drives (viewpoints, helper search points). To the spot, to the person, leading, home and back to where the check started now always take the shortest route.
  - Furniture in the planner: tables and chairs from the 3D map count as soft obstacles, routes keep to the open aisles.
  - Close-in by map: a person farther than 2 m is approached along a planned route to about 1 m, then the last bit straight.
  - Leading in reverse: with a map the robot reverses to the person, so the front lidar and the camera keep the helper in view; it stops 1.2 m short.
  - Lidar read in blocks: the rplidar library fell behind the stream and restarted the scan about every 30 s (robot blind for ~2 s). A guard stop for a missing scan no longer counts as "blocked", so no detour into the next row.
  - Room and corridor labels: on `/map` a rectangle with a name ("3.18", "Flur 3. OG") is drawn over the stored map afterwards. The emergency alert and the Telegram report say "NOTFALL in 3.18"; the helper search drives to points in labelled corridors first.
  - Left drift when reversing: no motor trim, because a trim would make the encoder odometry report false turns. Map drives are corrected by the lidar pose; only short moves without a map drift a little.
- **Why:** In the test the way to the person was shown correctly on the map, but the robot drove criss-cross into the chair rows, closed in straight through the rows and lost the helper while leading. Rooms should be named in the alarm.
- **Result:** Decision E21, `docs/api.md` updated. New tests `test_map_labels.py` (43 checks), `test_furniture.py`, `test_lidar_stream.py`; `test_health.py` with close-in by map, reverse leading, room in the alert, corridor first and the shortest way back to the start. Labels checked on the mock server. Full suite 32/33: all test scripts pass except `test_telegram.py` (markdown library missing on this computer, not related).
- **Open:** Robot test in the seminar room: alarm drive, close-in, leading in reverse with a helper. Draw the rooms and the corridor on the stored map.

### 10.12.2026 – Healthbot searches for helpers by map also when started "here" (with Claude)

- **Problem:** In the robot test the healthbot found the person lying, called for help, but then only drove to „Punkt 1/1“ (its start place) and looked around there, round after round, instead of searching other places.
- **Cause:** whether a check drives and searches by map depended only on the reported point (`_target["rahmen"] == "karte"`). A check without a point („prüft hier“: healthbot page, voice, Wi-Fi fall detection) therefore ran by dead reckoning even with a loaded map and a confident pose, and the helper search without a map only knows the start place. The search points themselves were fine: on the robot `search_points()` gave 5–6 points with the same map and pose.
- **What:** new `Healthbot._frame`, fixed at the start of a check: "karte" for a map point, and also for a check without a point while `homing.map_ready`; `_by_map()` uses it. Places that read the reported point while by map now allow it to be missing (`map_view`, `_in_area`: without a point every person counts). A point in the odometry frame stays odometry.
- **Result:** new case `case_check_here_by_map` in `test_health.py`, `test_helper_stops_away` sets the frame; syntax checked on the Pi, not run yet.
- **Also seen in the log:** on `feat/live-map-gate` the express lidar mode delivers ~227 points per revolution instead of ~90, but every ~30 s the library's buffer overflows, a damaged packet restarts the stream and the robot is blind for ~1.5 s (drive guard brakes). Marlon's „lidar read in blocks“ on `feat/cloud-voice` addresses the same symptom; both have to be brought together.
